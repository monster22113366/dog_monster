"""Start a local OpenOCD RTT reader and archive an experiment on Ctrl+C."""
import argparse
import datetime as dt
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import time
import zlib

from analyze import analyze, save_json
from protocol import layouts
from session import Session

ROOT = Path(__file__).resolve().parents[2]


def utc():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def elf_identity(path):
    blob = path.read_bytes()
    if blob[:6] != b'\x7fELF\x01\x01':
        raise ValueError('expected little-endian ELF32')
    offset, = struct.unpack_from('<I',blob,28)
    size, count = struct.unpack_from('<HH',blob,42)
    symbols = subprocess.check_output(['arm-none-eabi-nm','-P','--defined-only',path],text=True)
    wanted = {'telemetry_system','g_pfnVectors','_sidata','_edata','_sdata'}
    addresses = {s[0]:int(s[2],16) for line in symbols.splitlines()
                 if (s := line.split()) and s[0] in wanted}
    if 'telemetry_system' not in addresses:
        raise ValueError('ELF has no telemetry_system; capture requires telemetry-enabled firmware')
    start = addresses['g_pfnVectors']
    end = addresses['_sidata'] + addresses['_edata'] - addresses['_sdata']
    crc = 0
    pos = start
    for i in range(count):
        kind, fileoff, _, phys, length, *_ = struct.unpack_from('<8I',blob,offset+i*size)
        if kind == 1 and length and start <= phys < end:
            if phys != pos or phys+length > end or fileoff+length > len(blob):
                raise ValueError('noncontiguous/truncated ELF flash load image')
            crc = zlib.crc32(blob[fileoff:fileoff+length],crc)
            pos += length
    if pos != end:
        raise ValueError('incomplete ELF flash load image')
    return hashlib.sha256(blob).hexdigest(), crc, addresses['telemetry_system']


def check_available(port):
    for comm in Path('/proc').glob('[0-9]*/comm'):
        try:
            if comm.read_text().strip() in ('openocd', 'openocd-wide', 'openocd-eager'):
                raise RuntimeError('an OpenOCD instance is already running')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(('127.0.0.1',port))
        except OSError as e:
            raise RuntimeError(f'local OpenOCD port {port} unavailable') from e


def capture(args):
    sha, crc, watermark_addr = elf_identity(args.elf)
    schema_path = args.schema or args.elf.parent/'telemetry/schema.json'
    schema_bytes = schema_path.read_bytes()
    schema = json.loads(schema_bytes)
    layouts(schema)
    if not re.fullmatch(r'[\w.-]{1,80}',args.name):
        raise ValueError('use a short experiment name without path separators')
    if not 1 <= args.port <= 65535:
        raise ValueError('invalid RTT port')
    if min(args.swd_khz, args.poll_ms) < 1:
        raise ValueError('SWD clock and RTT polling interval must be positive')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        raise ValueError('timeout must be finite and positive')
    def git(*cmd):
        p = subprocess.run(['git','-C',ROOT,*cmd],text=True,capture_output=True)
        return p.stdout.strip() if p.returncode == 0 else None
    directory = args.output/(dt.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+args.name)
    directory.mkdir(parents=True,exist_ok=False)
    (directory/'schema.json').write_bytes(schema_bytes)
    status = git('status','--porcelain')
    meta = dict(name=args.name,start_utc=utc(),stop_requested_utc=None,end_utc=None,git_commit=git('rev-parse','HEAD'),
                git_dirty=None if status is None else bool(status),elf=str(args.elf.resolve()),
                elf_sha256=sha,elf_flash_crc32=crc,config=schema['config'],protocol=schema['version'],
                schema_fingerprint=schema['fingerprint'],control_hz=schema['control_hz'],
                groups={g['name']:dict(enabled=g['enabled'],hz=g['hz']) for g in schema['groups']},
                swd_khz=args.swd_khz,physical_swd_hz=None,poll_ms=args.poll_ms,
                openocd=args.openocd,rtt_port=args.port,probe_serial=args.serial,
                next_system_sequence=None,end_reason='starting',error=None)
    save_json(directory/'metadata.json',meta)
    stopping = None

    def stop(signum, frame):
        nonlocal stopping
        if stopping is None:
            stopping = time.monotonic()
            meta['stop_requested_utc'] = utc()

    proc = sock = None
    total = valid = 0
    previous = signal.signal(signal.SIGINT,stop)
    logpath = directory/'openocd.log'
    try:
        with (directory/'raw.bin').open('xb',buffering=0) as raw, logpath.open('wb') as log:
            check_available(args.port)
            cmd = [args.openocd,'-c','gdb_port disabled','-c','tcl_port disabled',
                   '-c','telnet_port disabled','-c','set FIRMWARE_PATH [env R06_ELF]',
                   '-c',f'set RTT_PORT {args.port}', '-c',f'set SWD_KHZ {args.swd_khz}',
                   '-c',f'set RTT_POLL_MS {args.poll_ms}']
            env = dict(os.environ,R06_ELF=str(args.elf.resolve()))
            if args.serial:
                env['R06_SERIAL'] = args.serial
                cmd += ['-c','set DAP_SERIAL [env R06_SERIAL]']
            cmd += ['-f',str(ROOT/'openocd_rtt.cfg'),'-c',
                    f'echo "R06_WATERMARK [lindex [[target current] read_memory 0x{watermark_addr:x} 32 1] 0]"']
            proc = subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,env=env,
                                    start_new_session=True)
            print(f'Waiting for OpenOCD on localhost:{args.port} → {directory}',flush=True)
            deadline = time.monotonic() + args.timeout
            while stopping is None:
                if proc.poll() is not None:
                    raise RuntimeError(f'OpenOCD exited with {proc.returncode}; see openocd.log')
                match = re.search(rb'^R06_WATERMARK (0x[0-9a-fA-F]+|[0-9]+)\s*$',
                                  logpath.read_bytes(),re.M)
                if match:
                    meta['next_system_sequence'] = int(match[1],0)
                    sock = socket.create_connection(('127.0.0.1',args.port),timeout=1)
                    sock.settimeout(0.15)
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError('OpenOCD startup or read-only watermark timed out')
                time.sleep(0.04)
            session = Session(schema,meta)
            save_json(directory/'metadata.json',meta)
            last_status = last_system = time.monotonic()
            while sock and (stopping is None or time.monotonic()-stopping < 0.4):
                try:
                    block = sock.recv(65536)
                except socket.timeout:
                    block = None
                if block == b'':
                    if stopping is not None:
                        break
                    raise ConnectionError('RTT connection closed')
                if block:
                    raw.write(block)
                    total += len(block)
                    for frame in session.feed(block):
                        if frame.group_id == 0:
                            last_system = time.monotonic()
                        if valid == 0:
                            meta['valid_start_received_utc'] = utc()
                        valid += 1
                    if session.problem:
                        raise ValueError(session.problem)
                if proc.poll() is not None and stopping is None:
                    raise ConnectionError('OpenOCD exited during capture')
                now = time.monotonic()
                if stopping is None and now-last_system > args.timeout:
                    reason = 'System heartbeat interrupted; session continuity unknown' if valid else 'no fresh matching System frame'
                    raise TimeoutError(reason)
                if now-last_status >= 1:
                    print(f'{total} bytes, {valid} accepted frames, identity {session.identity}',flush=True)
                    last_status = now
            meta['end_reason'] = 'Ctrl+C'
    except (OSError, RuntimeError, ValueError) as e:
        meta.update(end_reason='error',error=str(e))
        print(str(e),file=sys.stderr)
    finally:
        meta.update(end_utc=utc(),received_bytes=total)
        if sock:
            sock.close()
        if proc and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        save_json(directory/'metadata.json',meta)
        signal.signal(signal.SIGINT,previous)
    try:
        print(analyze(directory),flush=True)
    except Exception as exc:
        print(f'Offline analysis failed in {directory}: {exc}',file=sys.stderr)
        return 2
    return int(meta['end_reason'] == 'error')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name',required=True)
    parser.add_argument('--elf',type=Path,default=ROOT/'build/Debug/dog_test.elf')
    parser.add_argument('--schema',type=Path,help='default: telemetry/schema.json beside ELF')
    parser.add_argument('--output',type=Path,default=ROOT/'captures')
    lab_openocd = Path.home()/'Projects/swd-performance-lab/bin/openocd-rosys'
    default_openocd = (os.getenv('ROSYS_OPENOCD') or shutil.which('openocd-rosys') or
                       (str(lab_openocd) if os.access(lab_openocd, os.X_OK) else 'openocd'))
    parser.add_argument('--openocd', default=default_openocd)
    parser.add_argument('--swd-khz',type=int,default=20000,help='requested SWD clock in kHz')
    parser.add_argument('--poll-ms',type=int,default=10,help='RTT polling interval in milliseconds')
    parser.add_argument('--port',type=int,default=9090)
    parser.add_argument('--serial',help='USB CMSIS-DAP probe serial number')
    parser.add_argument('--timeout',type=float,default=12)
    sys.exit(capture(parser.parse_args()))
