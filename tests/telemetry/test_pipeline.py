"""Offline regression suite. Uses only native processes, RAM fixtures and loopback TCP."""
import binascii
import copy
import csv
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT/'tools/telemetry'
sys.path.insert(0,str(TOOLS))
from analyze import analyze
from protocol import SchemaDecoder, WireDecoder, HEADER, MAGIC, MASK, INVALID_TIME, fingerprint, layouts
from session import Session
from capture import elf_identity
from generate import validate, FLAGS, unique


def run(*args, **kw):
    p = subprocess.run(args,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.PIPE,**kw)
    if p.returncode:
        raise AssertionError(f'{args}\n{p.stdout!r}\n{p.stderr.decode()}')
    return p.stdout


def frame(gid, seq, stamp, payload):
    head = HEADER.pack(MAGIC,1,gid,len(payload),seq,stamp)
    return head + payload + struct.pack('<H',binascii.crc_hqx(head[2:]+payload,0xffff))


class Pipeline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.work = Path(cls.tmp.name)
        # Isolated source overlay permits incremental config edits without touching the workspace.
        cls.src = cls.work/'src'
        cls.src.mkdir()
        for name in ('Core','Drivers','cmake','CMakeLists.txt','startup_stm32h723xx.s','STM32H723XG_FLASH.ld'):
            (cls.src/name).symlink_to(ROOT/name)
        app = cls.src/'USER_FILE/App'
        app.mkdir(parents=True)
        for name in ('Bsp','Componnet'):
            (app.parent/name).symlink_to(ROOT/'USER_FILE'/name)
        cls.header = app/'app_config.h'
        for source in (ROOT/'USER_FILE/App').iterdir():
            if source.name == cls.header.name:
                cls.header.write_bytes(source.read_bytes())
            else:
                (app/source.name).symlink_to(source)
        tools = cls.src/'tools/telemetry'
        tools.mkdir(parents=True)
        cls.cfg = tools/'telemetry_config.json'
        config = json.loads((TOOLS/cls.cfg.name).read_bytes())
        # The native golden frame uses IMU at 50 Hz; wheel tests exercise
        # both wheel groups. Bench profiles can disable these groups.
        for group in config['groups']:
            if group['name'] in ('imu', 'chassis', 'motor_qzb'):
                group.update(enabled=True, hz=50)
            if group['name'] == 'imu':
                for field in group['fields']:
                    if field['name'] in ('kf_r', 'gyro_raw'):
                        field['enabled'] = True
        cls.cfg.write_text(json.dumps(config))
        for module in ('generate.py', 'protocol.py'):
            (tools/module).symlink_to(TOOLS/module)
        cls.builds = []
        for mode in (0,1):
            dest = cls.work/f'build{mode}'
            run('cmake','-S',cls.src,'-B',dest,'-G','Ninja',f'-DAPP_WHEEL_ENABLE={mode}','-DCMAKE_BUILD_TYPE=Debug')
            run('cmake','--build',dest,'--parallel','8')
            cls.builds.append(dest)
        cls.schema = json.loads((cls.builds[0]/'telemetry/schema.json').read_text())
        cls.layout = layouts(cls.schema)
        cls.elf = cls.builds[0]/'dog_test.elf'
        _,cls.crc,_ = elf_identity(cls.elf)

    def system_frame(self, seq, stamp, **overrides):
        cols, layout = self.layout[0]
        values = dict(schema_tag=int(self.schema['fingerprint'][:16],16),firmware_crc=self.crc,
                      version=1,dwt_status=1,clock_hz=100000000)
        values['attempts.system'] = (seq+1)&MASK
        values.update(overrides)
        return frame(0,seq,stamp,layout.pack(*(values.get(col,0) for col in cols)))

    def native(self,mode,build):
        dest, binary = build/'telemetry', build/'native'
        run('cc','-std=c11','-D_edata=fixture_edata','-DMWSHS_OBSERVE_IQ=1',f'-DAPP_WHEEL_ENABLE={mode}','-Itests/telemetry','-I'+str(dest),
            '-IUSER_FILE/Bsp','-IUSER_FILE/App','-IUSER_FILE/Componnet/control','-IUSER_FILE/Componnet/rtt',
            '-IUSER_FILE/Componnet/motor_Communication_Protocol','tests/telemetry/firmware.c',
            'USER_FILE/App/telemetry.c','USER_FILE/Componnet/rtt/SEGGER_RTT.c',
            dest/'telemetry_generated.c','-o',binary)
        return binary

    def test_native_wire_and_queues(self):
        for mode, build in enumerate(self.builds):
            dest = build/'telemetry'
            binary = build/'native'
            self.native(mode,build)
            schema = json.loads((dest/'schema.json').read_text())
            desc = layouts(schema)
            for validity in ('valid','invalid'):
                data = run(binary,validity)
                decoder = WireDecoder()
                frames = list(decoder.feed(data,True))
                self.assertEqual([f[1] for f in frames],[1,6,0] if mode else [1,0])
                self.assertTrue(all(f[3] == (3 if validity == 'valid' else INVALID_TIME) for f in frames[:-1]))
                self.assertEqual(frames[-1][3], (300 + 202 * (1 << 31)) // 100 if validity == 'valid' else INVALID_TIME)
                if validity == 'valid':
                    golden = 'a55a01013600000000000300000000000000fd000000000000c0bf' + '00'*45 + '6b45'
                    self.assertEqual(data[:74],bytes.fromhex(golden))
                if mode:
                    values = dict(zip(desc[6][0],desc[6][1].unpack(frames[1][4])))
                    self.assertEqual(values['fb.vel.RB'],4.5)
                health = dict(zip(desc[0][0],desc[0][1].unpack(frames[-1][4])))
                self.assertEqual(health['firmware_crc'],binascii.crc32(b'R06!'))
                self.assertEqual(health['schema_tag'],int(schema['fingerprint'][:16],16))

    def test_decoder_and_gate(self):
        pre = self.system_frame(8,800)
        start = self.system_frame(9,900,**{'attempts.imu':MASK})
        payload = bytes(self.layout[1][1].size)
        latest = frame(1,MASK,950,payload)
        wrapped = frame(1,1,999,payload)
        wrong = bytearray(latest)
        wrong[-1] ^= 0x40
        bad = HEADER.pack(MAGIC,1,1,65535,0,0)
        version = HEADER.pack(MAGIC,2,1,2,0,0)
        data = b'x'+pre+bad+version+start+wrong+latest+wrapped+b'\xa5\x5a'
        for chunksize in [1,3,17,len(data)]:
            session = Session(self.schema,dict(elf_flash_crc32=self.crc,next_system_sequence=9))
            accepted = []
            for i in range(0,len(data),chunksize):
                accepted.extend(session.feed(data[i:i+chunksize]))
            list(session.feed(b'',True))
            self.assertEqual([a[1] for a in accepted],[9,MASK,1])
            self.assertEqual(accepted[-1][-1],2)
            self.assertEqual(session.errors['invalid_header'],2)
            self.assertEqual(session.errors['crc'],1)
            self.assertEqual(session.errors['trailing_bytes'],2)
            self.assertEqual(session.counts['prestart_frames'],1)
            self.assertEqual(list(session.feed(self.system_frame(0,1))), [])
            self.assertIn('restart',session.problem)
        for changes in [dict(schema_tag=0),dict(firmware_crc=self.crc^1)]:
            session = Session(self.schema,dict(elf_flash_crc32=self.crc,next_system_sequence=0))
            self.assertEqual(list(session.feed(self.system_frame(1,1,**changes))), [])
            self.assertEqual(session.identity,'mismatch')

    def test_generation(self):
        cfg = json.loads(self.cfg.read_text())
        flags = dict(zip(FLAGS,(0,1,0,1)))
        cases = [(1,'hz',501),(1,'hz',0),(2,'hz',101),(1,'id',0),(1,'unexpected',1)]
        for i,key,val in cases:
            bad = copy.deepcopy(cfg)
            bad['groups'][i][key] = val
            with self.assertRaises(ValueError): validate(bad,flags)
        for key,val in [('type','u24'),('name','__import__("os")'),('axes',['bad_axis'])]:
            bad = copy.deepcopy(cfg)
            bad['groups'][1]['fields'][0][key] = val
            with self.assertRaises(ValueError): validate(bad,flags)
        bad = copy.deepcopy(cfg)
        bad['groups'][1]['fields'] *= 2
        with self.assertRaises(ValueError): validate(bad,flags)
        bad = copy.deepcopy(cfg)
        bad['axes']['xyz'] = [str(i) for i in range(400)]
        with self.assertRaises(ValueError): validate(bad,flags)
        with self.assertRaises(ValueError): json.loads('{"id":1,"id":2}',object_pairs_hook=unique)
        for key,value in [('headers',['../bad.h']),('owner','unknown'),('when','system()')]:
            bad = copy.deepcopy(cfg)
            bad['groups'][1][key] = value
            with self.assertRaises(ValueError): validate(bad,flags)
        for src in ('g_imu.roll; reset()', 'reset()', 'g_imu.roll[]'):
            bad = copy.deepcopy(cfg)
            bad['groups'][1]['fields'][0]['source'] = src
            with self.assertRaises(ValueError): validate(bad,flags)
        bad = copy.deepcopy(cfg)
        fields = bad['groups'][1]['fields']
        fields.extend([dict(fields[0],name='v',axes=['xyz'],source='g_imu.acc[]'),
                       dict(fields[0],name='v.x')])
        with self.assertRaisesRegex(ValueError,'duplicate column'): validate(bad,flags)
        for flag in FLAGS:
            self.assertNotEqual(subprocess.run(['cc','-fsyntax-only','-x','c','-D'+flag+'=2',
                'USER_FILE/App/app_config.h'],cwd=ROOT,capture_output=True).returncode,0)

    def test_linked_tasks(self):
        for wheel, build in enumerate(self.builds):
            names = {line.split()[0] for line in run('arm-none-eabi-nm','-P','--defined-only',
                                                      build/'dog_test.elf').decode().splitlines()}
            self.assertTrue({'app_legs_tick','app_rc_tick','app_motorSHS_tick','app_motorSHS_kill',
                             'bsp_dwt_init','_SEGGER_RTT','ctrl_step','g_next_ctrl'} <= names)
            self.assertTrue({'vmc_force','vmc_torque','gait_trot_foot'}.isdisjoint(names))
            for name in ('app_chassis_init','app_chassis_tick','app_motorQZB_init','app_motorQZB_tick','qzb_rx'):
                self.assertEqual(name in names,bool(wheel),name)
            schema = json.loads((build/'telemetry/schema.json').read_text())
            self.assertEqual(schema['config']['APP_WHEEL_ENABLE'],wheel)
            self.assertEqual(schema['groups'][6]['enabled'],bool(wheel))
            self.assertEqual('chassis' in schema['axes']['task'],bool(wheel))

    def test_telemetry_switch(self):
        for wheel in (0,1):
            dest = self.work/f'switch{wheel}'
            config = ['cmake','-S',self.src,'-B',dest,'-G','Ninja',f'-DAPP_WHEEL_ENABLE={wheel}']
            for enabled in (1,0,1):
                run(*config,f'-DAPP_TELEMETRY_ENABLE={enabled}')
                run('cmake','--build',dest)
                self.assertIn(b'no work to do',run('cmake','--build',dest))
                elf = dest/'dog_test.elf'
                symbols = run('arm-none-eabi-nm','-P','--defined-only',elf).decode().splitlines()
                names = {line.split()[0] for line in symbols}
                self.assertTrue({'g_ctrl','bsp_dwt_init','app_ctrl_tick','app_motorSHS_tick'} <= names)
                self.assertEqual('app_motorQZB_tick' in names,bool(wheel))
                for name in ('_SEGGER_RTT','telemetry_system','isr_slots','telemetry_drain','telemetry_wire_id'):
                    self.assertEqual(name in names,bool(enabled),name)
                self.assertNotIn('main_slots',names)
                for file in ('telemetry_generated.c','telemetry_generated.h','schema.json'):
                    self.assertEqual((dest/'telemetry'/file).exists(),bool(enabled))
                if enabled:
                    schema = json.loads((dest/'telemetry/schema.json').read_text())
                    self.assertEqual(schema['config']['APP_TELEMETRY_ENABLE'],1)
                    self.assertEqual(schema['config']['APP_WHEEL_ENABLE'],wheel)
                else:
                    commands = (dest/'compile_commands.json').read_text()
                    for source in ('telemetry.c','telemetry_generated.c','SEGGER_RTT.c','SEGGER_RTT_ASM_ARMv7M.S'):
                        self.assertNotIn('/'+source,commands)
                    self.assertFalse(any(n.startswith(('telemetry_', 'SEGGER_RTT')) for n in names))
                    with self.assertRaisesRegex(ValueError,'telemetry-enabled'):
                        elf_identity(elf)

    def test_header_switch(self):
        original = self.header.read_text()
        build = self.builds[0]
        schema = build/'telemetry/schema.json'
        try:
            self.header.write_text(original.replace('#define APP_TELEMETRY_ENABLE 1u',
                                                    '#define APP_TELEMETRY_ENABLE 0u'))
            run('cmake','--build',build)
            self.assertFalse(schema.exists())
            with self.assertRaisesRegex(ValueError,'telemetry-enabled'):
                elf_identity(self.elf)
        finally:
            self.header.write_text(original)
            run('cmake','--build',build)
        self.assertEqual(json.loads(schema.read_text()),self.schema)

    def test_generic_schema_stream(self):
        schema = copy.deepcopy(self.schema)
        group = schema['groups'][1]
        group.update(id=241,name='test_sensor')
        schema['groups'] = [group]
        schema['fingerprint'] = fingerprint(schema)
        decoder = SchemaDecoder(schema)
        cols, fmt = decoder.formats[241]
        values = [0]*len(cols)
        values[cols.index('roll')] = -1.25
        stream = frame(241,3,42,fmt.pack(*values)) + frame(240,1,42,b'x') + frame(241,4,44,b'x')
        self.assertEqual(list(decoder.feed(stream[:4])),[])
        result, = decoder.feed(stream[4:], final=True)
        self.assertEqual((result.group_id,result.sequence,result.timestamp_us,result.offset),(241,3,42,0))
        self.assertEqual(result.fields['roll'],-1.25)
        self.assertEqual(decoder.errors['layout'],2)

    def test_watermark_wrap_and_restart(self):
        meta = dict(elf_flash_crc32=self.crc,next_system_sequence=0)
        gate = Session(self.schema,meta)
        stale = self.system_frame(MASK-1,1,firmware_crc=self.crc^1)
        before = self.system_frame(MASK,100)
        fresh = self.system_frame(0,110,**{'attempts.imu':1})
        payload = bytes(self.layout[1][1].size)
        stream = stale+before+fresh+frame(1,0,105,payload)+frame(1,1,120,payload)
        got = list(gate.feed(stream,True))
        self.assertEqual([f.group_id for f in got],[0])
        self.assertIn("discontinuity",gate.problem)
        self.assertEqual(gate.start,len(stale)+len(before))
        self.assertEqual(gate.identity,'matched')
        gate = Session(self.schema,meta)
        self.assertEqual(list(gate.feed(before+self.system_frame(0,1))),[])
        self.assertIn('restart',gate.problem)
        gate = Session(self.schema,meta)
        got = list(gate.feed(fresh + frame(1,1,1,payload)))
        self.assertEqual([f.group_id for f in got],[0])
        self.assertIn('restart',gate.problem)
        # A CRC-valid System with an incompatible layout must still diagnose wrong firmware.
        gate = Session(self.schema,meta)
        self.assertEqual(list(gate.feed(frame(0,0,1,bytes(12)))),[])
        self.assertEqual(gate.identity,'mismatch')

    def test_fixed_v1(self):
        with tempfile.TemporaryDirectory(dir=self.work) as temp:
            folder = Path(temp)
            with zipfile.ZipFile(ROOT/'tests/telemetry/r061_v1.zip') as z:
                z.extractall(folder)
            before = (folder/'raw.bin').read_bytes()
            analyze(folder)
            meta = json.loads((folder/'metadata.json').read_text())
            self.assertEqual((meta['identity'],meta['quality']['prestart_frames']),('matched',2))
            self.assertEqual(meta['ctrl']['observed_max_us'],251)
            with (folder/'data/motor_qzb.csv').open() as f:
                row, = csv.DictReader(f)
            self.assertEqual((row['sequence'],row['fb.vel.RB']),('11','4.5'))
            self.assertEqual((folder/'raw.bin').read_bytes(),before)

    def test_mixed_times(self):
        with tempfile.TemporaryDirectory(dir=self.work) as temp:
            folder = Path(temp)
            data = self.system_frame(1,10)
            for seq,t in enumerate([INVALID_TIME,100,INVALID_TIME,20100,INVALID_TIME]):
                data += frame(1,seq,t,bytes(self.layout[1][1].size))
            (folder/'raw.bin').write_bytes(data)
            (folder/'openocd.log').touch()
            (folder/'schema.json').write_text(json.dumps(self.schema))
            (folder/'metadata.json').write_text(json.dumps(dict(name='mixed',elf_flash_crc32=self.crc,next_system_sequence=1)))
            analyze(folder)
            imu = json.loads((folder/'metadata.json').read_text())['groups_observed']['imu']
            self.assertEqual((imu['frames'],imu['timestamped_frames'],imu['observed_hz'],imu['timestamped_hz']),
                             (5,2,100,50))

    def test_registry_extension(self):
        original = self.cfg.read_bytes()
        cfg = json.loads(original)
        group = copy.deepcopy(cfg['groups'][1])
        group.update(id=203,name='extra_sensor')
        roll = next(f for f in group['fields'] if f['name']=='roll')
        group['fields'] = [dict(roll,name='angle'),dict(roll,name='angle_copy')]
        cfg['groups'].append(group)
        dest = self.builds[0]
        try:
            self.cfg.write_text(json.dumps(cfg))
            run('cmake','--build',dest,'--parallel','8')
            schema = json.loads((dest/'telemetry/schema.json').read_text())
            frames = list(SchemaDecoder(schema).feed(run(self.native(0,dest),'registry'),True))
            self.assertEqual([f.group_id for f in frames],[1,203])
            self.assertEqual(frames[1].fields,{'angle':-1.5,'angle_copy':-1.5})
            group['fields'][0]['type']='u32'
            self.cfg.write_text(json.dumps(cfg))
            failed = subprocess.run(['cmake','--build',dest],capture_output=True)
            self.assertNotEqual(failed.returncode,0)
            self.assertIn(b'extra_sensor.angle type',failed.stdout)
            group['fields'][0].update(type='f32',source='g_imu.acc[]',axes=['leg'])
            self.cfg.write_text(json.dumps(cfg))
            failed = subprocess.run(['cmake','--build',dest],capture_output=True)
            self.assertNotEqual(failed.returncode,0)
            self.assertIn(b'extra_sensor.angle shape',failed.stdout)
        finally:
            self.cfg.write_bytes(original)
            run('cmake','--build',dest)

    def test_archived_r06(self):
        # R06's registry predates APP_TELEMETRY_ENABLE. Derive only from the frozen
        # R06.1 fixture, and pin the fingerprint to the original three-flag wheel ELF.
        with zipfile.ZipFile(ROOT/'tests/telemetry/r061_v1.zip') as z:
            schema = json.loads(z.read('schema.json'))
        del schema['config']['APP_TELEMETRY_ENABLE']
        schema['fingerprint'] = fingerprint(schema)
        self.assertEqual(schema['fingerprint'],'fcefa88b8fbc409d2ea8dc65e98b92a68cb7b5ab9a12eb56750e39e6b7fd3fb6')
        meta = dict(name='r06',elf_flash_crc32=123,next_system_sequence=4,
                    schema_fingerprint=schema['fingerprint'])
        cols,fmt = layouts(schema)[0]
        vals = dict(schema_tag=int(schema['fingerprint'][:16],16),firmware_crc=123,version=1)
        raw = frame(0,4,100,fmt.pack(*(vals.get(c,0) for c in cols)))
        with tempfile.TemporaryDirectory(dir=self.work) as temp:
            folder = Path(temp)
            (folder/'schema.json').write_text(json.dumps(schema))
            (folder/'metadata.json').write_text(json.dumps(meta))
            (folder/'raw.bin').write_bytes(raw)
            (folder/'openocd.log').touch()
            analyze(folder)
            self.assertEqual(json.loads((folder/'metadata.json').read_text())['identity'],'matched')
            meta['schema_fingerprint'] = 'invalid'
            (folder/'metadata.json').write_text(json.dumps(meta))
            with self.assertRaisesRegex(ValueError,'metadata'):
                analyze(folder)

    def test_incremental(self):
        original = self.cfg.read_bytes()
        changed = json.loads(original)
        changed['groups'][1]['hz'] = 25
        try:
            self.cfg.write_text(json.dumps(changed))
            self.assertIn(b'Linking C executable',run('cmake','--build',self.builds[0]))
            schema = json.loads((self.builds[0]/'telemetry/schema.json').read_text())
            self.assertNotEqual(schema['fingerprint'],self.schema['fingerprint'])
            self.assertIn(b'no work to do',run('cmake','--build',self.builds[0]))
            for name in ('telemetry_generated.c','telemetry_generated.h','schema.json'):
                (self.builds[0]/'telemetry'/name).unlink()
                run('cmake','--build',self.builds[0],'--parallel','8')
                self.assertTrue((self.builds[0]/'telemetry'/name).exists())
        finally:
            self.cfg.write_bytes(original)
            run('cmake','--build',self.builds[0])

    def test_compiler_overrides(self):
        dest = self.work/'overrides'
        run('cmake','-G','Ninja','-S',self.src,'-B',dest,
            '-DCMAKE_C_FLAGS=-DAPP_WHEEL_ENABLE=1 -DAPP_RC_ENABLE_DEFAULT=0 -DAPP_CHASSIS_IGNORE_LEGS=1')
        run('cmake','--build',dest)
        schema = json.loads((dest/'telemetry/schema.json').read_text())
        self.assertEqual(schema['config'],dict(zip(FLAGS,(1,0,1,1))))
        self.assertTrue(schema['groups'][4]['enabled'])
        run('cmake','-S',self.src,'-B',dest,'-DCMAKE_C_FLAGS=-DAPP_TELEMETRY_ENABLE=0')
        run('cmake','--build',dest)
        self.assertFalse((dest/'telemetry/schema.json').exists())
        denied = subprocess.run([sys.executable,TOOLS/'generate.py','--compile-commands',
            dest/'compile_commands.json','--out',dest/'manual'],capture_output=True)
        self.assertNotEqual(denied.returncode,0)
        self.assertIn(b'Telemetry disabled',denied.stderr)
        self.assertFalse((dest/'manual/schema.json').exists())

    def test_capture_analyze(self):
        for stop in ('interrupt','disconnect','mismatch','heartbeat','analysis_failure'):
            with self.subTest(stop=stop), tempfile.TemporaryDirectory() as d:
                tmp = Path(d)
                with socket.socket() as port_probe:
                    port_probe.bind(('127.0.0.1',0))
                    port = port_probe.getsockname()[1]
                pre = self.system_frame(2,1000)
                start = self.system_frame(3,2000)
                imu = bytes(self.layout[1][1].size)
                stream = pre+start+frame(1,0,2020,imu)+frame(1,2,2060,imu)+self.system_frame(
                    4,1002000,**{'queue_drop.imu':1,'rtt_drop.imu':2})
                if stop == 'mismatch':
                    stream += self.system_frame(5,2002000,schema_tag=7)
                (tmp/'stream').write_bytes(stream)
                fake = tmp/'fake-openocd'
                fake.write_text('''#!/usr/bin/env python3
import os, socket, sys, time
from pathlib import Path
for server in ("gdb_port", "telnet_port", "tcl_port"):
    assert server + " disabled" in sys.argv
assert "set SWD_KHZ 3600" in sys.argv
assert "set RTT_POLL_MS 20" in sys.argv
d = Path(__file__).parent
(d/'pid').write_text(str(os.getpid()))
with socket.socket() as srv:
    srv.bind(('127.0.0.1',int(os.environ['TEST_PORT'])))
    srv.listen()
    print('R06_WATERMARK 0x00000003',flush=True)
    c, _ = srv.accept()
    with c:
        data = (d/'stream').read_bytes()
        c.sendall(data[:7])
        time.sleep(.04)
        c.sendall(data[7:])
        (d/'sent').touch()
        time.sleep(.2 if os.environ['TEST_STOP'] == 'disconnect' else 15)
''')
                fake.chmod(0o755)
                proc = subprocess.Popen([sys.executable,TOOLS/'capture.py','--name','offline','--elf',self.elf,
                    '--openocd',fake,'--swd-khz','3600','--poll-ms','20','--output',tmp/'captures','--port',str(port),'--timeout','3'],
                    stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=dict(os.environ,TEST_PORT=str(port),TEST_STOP=stop))
                try:
                    if stop in ('interrupt','analysis_failure'):
                        until = time.monotonic()+5
                        while not (tmp/'sent').exists() and proc.poll() is None and time.monotonic()<until:
                            time.sleep(.02)
                        if stop == 'analysis_failure':
                            folder, = (tmp/'captures').iterdir()
                            (folder/'data').touch()  # Force CSV directory creation to fail.
                        if proc.poll() is None:
                            proc.send_signal(signal.SIGINT)
                    out,err = proc.communicate(timeout=8)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()
                self.assertEqual(proc.returncode,2 if stop=='analysis_failure' else int(stop != 'interrupt'),(out,err))
                folder, = [p for p in (tmp/'captures').iterdir() if p.is_dir()]
                meta = json.loads((folder/'metadata.json').read_text())
                if stop in ('interrupt','analysis_failure'):
                    self.assertLessEqual(meta['stop_requested_utc'],meta['end_utc'])
                if stop == 'heartbeat':
                    self.assertIn('heartbeat',meta['error'])
                if stop == 'analysis_failure':
                    self.assertEqual((meta['analysis_status'],meta['end_reason']),('failed','Ctrl+C'))
                    self.assertTrue(meta['analysis_error'])
                    self.assertEqual((folder/'raw.bin').read_bytes(),stream)
                    (folder/'data').unlink()
                    analyze(folder)
                    meta = json.loads((folder/'metadata.json').read_text())
                    self.assertEqual(meta['analysis_status'],'complete')
                self.assertEqual(meta['valid_start_offset'],len(pre))
                self.assertEqual((folder/'raw.bin').read_bytes(),stream)
                self.assertFalse((folder/'data/motor_qzb.csv').exists())
                self.assertEqual((meta['swd_khz'],meta['poll_ms'],meta['physical_swd_hz']), (3600,20,None))
                self.assertEqual(meta['quality']['prestart_frames'],1)
                self.assertEqual(meta['groups_observed']['imu']['gaps'],1)
                self.assertEqual(meta['groups_observed']['imu']['rtt_drop_delta'],2)
                self.assertEqual(meta['identity'],'mismatch' if stop=='mismatch' else 'matched')
                with (folder/'data/imu.csv').open() as f:
                    self.assertEqual([r['sequence'] for r in csv.DictReader(f)],['0','2'])
                zip_path = analyze(folder)
                with zipfile.ZipFile(zip_path) as z:
                    self.assertIsNone(z.testzip())
                    self.assertEqual(z.read(folder.name+'/raw.bin'),stream)
                with self.assertRaises(ProcessLookupError):
                    os.kill(int((tmp/'pid').read_text()),0)

    def test_startup_failure(self):
        with tempfile.TemporaryDirectory() as temp:
            with socket.socket() as port_probe:
                port_probe.bind(('127.0.0.1',0))
                port = port_probe.getsockname()[1]
            result = subprocess.run([sys.executable,TOOLS/'capture.py','--name','failed','--elf',self.elf,
                '--openocd','/bin/false','--output',temp,'--port',str(port)],capture_output=True)
            self.assertEqual(result.returncode,1)
            folder, = [p for p in Path(temp).iterdir() if p.is_dir()]
            meta = json.loads((folder/'metadata.json').read_text())
            self.assertIn('OpenOCD exited',meta['error'])
            self.assertEqual(meta['analysis_status'],'complete')
            self.assertEqual((folder/'raw.bin').stat().st_size,0)

    def test_busy_port(self):
        with tempfile.TemporaryDirectory() as d, socket.socket() as listener:
            listener.bind(('127.0.0.1',0))
            listener.listen()
            port = listener.getsockname()[1]
            # An occupied port must prevent even attempting to run this executable.
            p = subprocess.run([sys.executable,TOOLS/'capture.py','--name','busy','--elf',self.elf,
                '--openocd','/no/such/openocd','--output',d,'--port',str(port)],capture_output=True)
            self.assertNotEqual(p.returncode,0)
            self.assertIn(f'port {port} unavailable',p.stderr.decode())
            folder, = [path for path in Path(d).iterdir() if path.is_dir()]
            self.assertEqual((folder/'raw.bin').stat().st_size,0)
            with socket.create_connection(('127.0.0.1',port),timeout=1):
                client,_ = listener.accept()
                client.close()


if __name__ == '__main__':
    unittest.main(verbosity=2)
