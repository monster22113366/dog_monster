"""Measure the independent UART7 benchmark on a Linux CDC/serial device."""
import argparse
import binascii
from collections import Counter
import datetime as dt
import json
import math
import os
from pathlib import Path
import select
import struct
import sys
import termios
import time

MAGIC = b'U7B1'
SIZE = 200
METRICS = ('ms', 'target_Bps', 'due_frames', 'generated_frames', 'skipped_frames', 'enqueued_bytes',
           'completed_bytes', 'uart_errors', 'dropped_bytes', 'ctrl_tick', 'exec_us',
           'exec_max_us', 'overrun_count', 'clock_hz', 'service_calls', 'service_last_cycles',
           'service_max_cycles', 'service_cycles_lo', 'service_cycles_hi')
HEADER = struct.Struct('<4sIH' + 'I'*len(METRICS))
PAYLOAD = SIZE - HEADER.size - 2
MASK = (1 << 32) - 1


class Stream:
    def __init__(self):
        self.buf = bytearray()
        self.offset = self.received = self.frames = 0
        self.first = self.last = self.prev_seq = None
        self.prefix = self.last_end = None
        self.interior_bytes = self.missing = self.duplicates = self.backwards = 0
        self.continuous = True
        self.pending_errors = Counter()
        self.prefix_errors = Counter()
        self.interior_errors = Counter()
        self.exec_peak = None

    def feed(self, block):
        self.received += len(block)
        self.buf.extend(block)
        pos = 0
        while True:
            found = self.buf.find(MAGIC, pos)
            if found < 0:
                pos = max(pos,len(self.buf)-len(MAGIC)+1)
                break
            pos = found
            if len(self.buf)-pos < 10:
                break
            seq, length = struct.unpack_from('<IH',self.buf,pos+4)
            if length != PAYLOAD:
                self.pending_errors['length'] += 1
                pos += 1
                continue
            if len(self.buf)-pos < SIZE:
                break
            frame = self.buf[pos:pos+SIZE]
            if binascii.crc_hqx(frame[4:-2],0xffff) != int.from_bytes(frame[-2:],'little'):
                self.pending_errors['crc'] += 1
                pos += 1
                continue
            if frame[HEADER.size:-2] != bytes((seq+(seq>>8)+29*i)&255 for i in range(PAYLOAD)):
                self.pending_errors['payload'] += 1
                pos += 1
                continue
            metrics = dict(zip(METRICS,HEADER.unpack_from(frame)[3:]))
            at = self.offset+pos
            if self.first is None:
                self.first, self.prefix = metrics, at
                self.prefix_errors.update(self.pending_errors)
            else:
                self.interior_errors.update(self.pending_errors)
                self.interior_bytes += at-self.last_end
                delta = (seq-self.prev_seq)&MASK
                if delta == 0:
                    self.duplicates += 1
                elif delta >= 1 << 31:
                    self.backwards += 1
                    self.continuous = False
                else:
                    self.missing += delta-1
                if ((metrics['ms']-self.last['ms'])&MASK >= 1 << 31 or
                        metrics['target_Bps'] != self.last['target_Bps'] or
                        metrics['clock_hz'] != self.last['clock_hz']):
                    self.continuous = False
            self.pending_errors.clear()
            self.last, self.prev_seq, self.last_end = metrics, seq, at+SIZE
            self.frames += 1
            if metrics['clock_hz']:
                self.exec_peak = max(self.exec_peak or 0, metrics['exec_us'])
            pos += SIZE
        del self.buf[:pos]
        self.offset += pos

    def result(self, seconds):
        elapsed_ms = None
        rates = {}
        overrun = mean_cycles = None
        if self.frames >= 2 and self.continuous:
            def delta(key):
                return (self.last[key]-self.first[key])&MASK
            elapsed_ms = delta('ms')
            if elapsed_ms:
                for name, key, scale in [('scheduled_Bps','due_frames',SIZE),
                                         ('generated_Bps','generated_frames',SIZE),
                                         ('enqueued_Bps','enqueued_bytes',1),
                                         ('uart_completed_Bps','completed_bytes',1)]:
                    rates[name] = delta(key)*scale*1000/elapsed_ms
            if self.last['clock_hz']:
                if self.last['overrun_count'] != MASK:
                    overrun = delta('overrun_count')
                def total(m):
                    return (m['service_cycles_hi'] << 32) | m['service_cycles_lo']
                calls = delta('service_calls')
                if calls:
                    mean_cycles = (total(self.last)-total(self.first))/calls
        return dict(raw_bytes=self.received,valid_frames=self.frames,valid_wire_bytes=self.frames*SIZE,
                    pc_valid_wire_Bps=self.frames*SIZE/seconds if seconds else None,
                    pc_valid_payload_Bps=self.frames*PAYLOAD/seconds if seconds else None,
                    prefix_bytes=self.prefix,trailing_bytes=self.received-self.last_end if self.frames else None,
                    unclassified_bytes=0 if self.frames else self.received,
                    prefix_errors=dict(self.prefix_errors),trailing_or_unclassified_errors=dict(self.pending_errors),
                    interior_crc_errors=self.interior_errors['crc'] if self.frames>=2 else None,
                    interior_errors=dict(self.interior_errors),interior_unframed_bytes=self.interior_bytes,
                    interior_missing=self.missing if self.frames >= 2 else None,
                    duplicates=self.duplicates,backwards=self.backwards,first_last_loss='unknown',
                    mcu_interval_ms=elapsed_ms,mcu_rates=rates,continuity_observed=self.continuous if self.frames>=2 else None,
                    overrun_delta=overrun,sampled_exec_peak_us=self.exec_peak,mean_service_cycles=mean_cycles,
                    first_mcu=self.first,last_mcu=self.last)


def configure(fd, baud):
    speed = getattr(termios,'B'+str(baud),None)
    if speed is None:
        raise ValueError(f'baud rate unsupported by local termios: {baud}')
    attrs = termios.tcgetattr(fd)
    attrs[:6] = [0,0,termios.CLOCAL | termios.CREAD | termios.CS8,0,speed,speed]
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd,termios.TCSANOW,attrs)
    termios.tcflush(fd,termios.TCIFLUSH)


def capture(device, baud, duration, output):
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError('duration must be finite and positive')
    utc = dt.datetime.now(dt.timezone.utc)
    folder = output/utc.strftime('%Y%m%dT%H%M%S_%fZ')
    folder.mkdir(parents=True,exist_ok=False)
    stream = Stream()
    fd = start = window_start = None
    error = None
    reason = 'duration'
    elapsed = 0
    try:
        with (folder/'raw.bin').open('xb') as raw:
            fd = os.open(device,os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
            configure(fd,baud)
            window_start = dt.datetime.now(dt.timezone.utc).isoformat()
            start = time.monotonic()
            while True:
                remaining = start+duration-time.monotonic()
                if remaining <= 0:
                    break
                if select.select([fd],[],[],remaining)[0]:
                    try:
                        data = os.read(fd,8192)
                    except BlockingIOError:
                        continue
                    if not data:
                        raise OSError('serial device disconnected')
                    raw.write(data)
                    stream.feed(data)
    except KeyboardInterrupt:
        reason = 'interrupt'
    except (OSError, ValueError, termios.error) as exc:
        reason, error = 'error',str(exc)
    finally:
        if start is not None:
            elapsed = time.monotonic()-start
        if fd is not None:
            os.close(fd)
    end_utc = dt.datetime.now(dt.timezone.utc).isoformat()
    result = dict(device=str(device),baud=baud,format='8N1',flow_control=False,created_utc=utc.isoformat(),
                  start_utc=window_start,end_utc=end_utc,
                  requested_s=duration,elapsed_s=elapsed,end_reason=reason,error=error,**stream.result(elapsed))
    (folder/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(f"{folder}: {stream.frames} valid frames, {result['pc_valid_wire_Bps']} B/s, end={reason}")
    if error:
        print(error,file=sys.stderr)
    return int(error is not None or not stream.frames)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--device',required=True)
    p.add_argument('--baud',type=int,default=2_000_000)
    p.add_argument('--duration',type=float,default=60)
    p.add_argument('--output',type=Path,default=Path('captures/uart'))
    args = p.parse_args()
    sys.exit(capture(args.device,args.baud,args.duration,args.output))
