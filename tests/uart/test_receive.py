"""Decode production C bytes and exercise the Linux receiver through a pseudo-TTY."""
import binascii
import json
import os
from pathlib import Path
import pty
import struct
import subprocess
import sys
import termios
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/uart_bench'))
from receive import Stream, HEADER, SIZE, PAYLOAD

def main(work):
    for rate in (60000,100000,0):
        raw = (work/f'{rate}.bin').read_bytes()
        dec = Stream()
        for pos in range(0,len(raw),137):
            dec.feed(raw[pos:pos+137])
        report = dec.result(.2)
        assert report['first_mcu']['target_Bps']==rate
        assert report['interior_missing']==report['interior_unframed_bytes']==report['interior_crc_errors']==0
        assert report['valid_wire_bytes']==report['raw_bytes']==len(raw)
        assert report['mean_service_cycles']==37 and report['last_mcu']['service_max_cycles']==37
        if rate:
            assert report['valid_wire_bytes']==rate//5
            assert abs(report['mcu_rates']['generated_Bps'] - rate) < 400
            assert report['mcu_rates']['generated_Bps'] == report['mcu_rates']['scheduled_Bps']
        else:
            assert report['valid_frames']>500

    raw = (work/'100000.bin').read_bytes()
    first,second,third = (raw[i*SIZE:(i+1)*SIZE] for i in range(3))
    damaged = second[:-1]+bytes([second[-1]^128])
    stream = first[57:]+first+damaged+third+first[:35]
    dec = Stream()
    for b in stream:
        dec.feed(bytes([b]))
    report = dec.result(1)
    assert (report['prefix_bytes'],report['trailing_bytes'])==(SIZE-57,35)
    assert report['interior_crc_errors']==report['interior_missing']==1
    assert report['valid_frames']==2 and report['interior_unframed_bytes']==SIZE

    def sequence(frame,seq):
        data = bytearray(frame)
        struct.pack_into('<I',data,4,seq)
        data[HEADER.size:-2] = bytes((seq+(seq>>8)+29*i)&255 for i in range(PAYLOAD))
        struct.pack_into('<H',data,SIZE-2,binascii.crc_hqx(data[4:-2],0xffff))
        return data

    dec = Stream()
    dec.feed(sequence(first,0xffffffff)+sequence(second,0))
    assert dec.result(.1)['interior_missing']==0 and dec.backwards==0
    bad_payload = bytearray(second)
    bad_payload[-3] ^= 0x42
    struct.pack_into('<H',bad_payload,SIZE-2,binascii.crc_hqx(bad_payload[4:-2],0xffff))
    dec = Stream()
    dec.feed(first+bad_payload+third)
    assert dec.interior_errors['payload']==1

    master,slave = pty.openpty()
    try:
        proc = subprocess.Popen([sys.executable,ROOT/'tools/uart_bench/receive.py','--device',os.ttyname(slave),
                                 '--duration','.5','--output',work/'captures'],stdout=subprocess.PIPE)
        try:
            deadline=time.monotonic()+3
            while termios.tcgetattr(slave)[4] != termios.B2000000:
                assert proc.poll() is None and time.monotonic()<deadline
                time.sleep(.005)
            time.sleep(.02)
            os.write(master,stream)
            out,_=proc.communicate(timeout=3)
            assert proc.returncode==0,out
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
    finally:
        os.close(slave)
        os.close(master)
    folder,=(work/'captures').iterdir()
    assert (folder/'raw.bin').read_bytes()==stream
    result=json.loads((folder/'result.json').read_text())
    assert result['end_reason']=='duration' and result['interior_missing']==1 and result['valid_frames']==2
    print('PASS: UART DMA lifecycle, SBUS dispatch, three C benchmark rates, decoder and pseudo-TTY capture')


if __name__ == "__main__":
    main(Path(sys.argv[1]))
