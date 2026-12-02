"""Apply the System identity, capture watermark and continuity rules to V1 frames."""
from collections import Counter
import struct

from protocol import MASK, INVALID_TIME, SchemaDecoder


class Session(SchemaDecoder):
    def __init__(self, schema, meta):
        super().__init__(schema)
        if meta.get('schema_fingerprint', schema['fingerprint']) != schema['fingerprint']:
            raise ValueError('metadata and archived schema fingerprint mismatch')
        self.names = {g['id']: g['name'] for g in schema['groups']}
        self.single_fifo = schema.get("producer_order") == "single_fifo"
        self.last_fifo_us = None
        self.previous_system = None
        self.start_timestamp = None
        self.tag = int(schema['fingerprint'][:16], 16)
        self.crc = meta['elf_flash_crc32']
        self.watermark = meta.get('next_system_sequence')
        self.start = None
        self.floor = {}
        self.last = {}
        self.reported = None
        self.identity = 'unknown'
        self.problem = None
        self.counts = Counter()

    def decode(self, frame):
        offset, gid, seq, stamp, payload = frame
        if self.problem:
            return None
        before_start = self.start is None and (gid != 0 or self.watermark is None or
                                                  (seq - self.watermark) & MASK >= 1 << 31)
        if gid == 0:
            reported = struct.unpack_from('<QI', payload) if len(payload) >= 12 else None
            if self.start is None and reported == (self.tag, self.crc):
                previous = self.previous_system
                if previous is not None and self._discontinuous(previous, seq, stamp):
                    self._quarantine(offset)
                    return None
                self.previous_system = seq, previous[1] if previous and stamp == INVALID_TIME else stamp
            if not before_start:
                if reported is None:
                    self.problem = 'invalid System identity prefix'
                    return None
                tag, crc = reported
                self.reported = dict(schema_tag=f'{tag:016x}', firmware_crc32=crc)
                if reported != (self.tag, self.crc):
                    self.identity = 'mismatch'
                    self.problem = 'MCU schema or flash image mismatch'
                    return None
                self.identity = 'matched'
        if before_start:
            self.counts['prestart_frames'] += 1
            return None
        decoded = super().decode(frame)
        if decoded is None:
            if gid == 0:
                self.problem = 'System payload length mismatch'
            return None
        values = decoded.fields
        if self.start is None:
            self.start = offset
            self.start_timestamp = stamp
            # Older V1 archives may deliver an already queued QZB sample after System.
            self.floor = {i: values['attempts.' + name] for i, name in self.names.items()
                          if 'attempts.' + name in values}
        elif gid in self.floor and gid not in self.last and (seq - self.floor[gid]) & MASK >= (1 << 31):
            if self.single_fifo:
                self._quarantine(offset)
            else:
                self.counts['prestart_frames'] += 1
            return None
        elif (self.start_timestamp != INVALID_TIME and stamp != INVALID_TIME and
              stamp < self.start_timestamp):
            # A pre-watermark sample from the other queue was already filtered by sequence.
            self._quarantine(offset)
            return None
        if self.single_fifo and stamp != INVALID_TIME:
            if self.last_fifo_us is not None and stamp < self.last_fifo_us:
                self._quarantine(offset)
                return None
            self.last_fifo_us = stamp
        previous = self.last.get(gid)
        if previous:
            delta = (seq - previous[0]) & MASK
            if self._discontinuous(previous, seq, stamp):
                self._quarantine(offset)
                return None
            if stamp == previous[1] and stamp != INVALID_TIME:
                self.counts['equal_timestamps'] += 1
        else:
            delta = None
        if stamp == INVALID_TIME:
            self.counts['invalid_timestamps'] += 1
        self.last[gid] = seq, previous[1] if previous and stamp == INVALID_TIME else stamp
        return decoded._replace(sequence_delta=delta)

    @staticmethod
    def _discontinuous(previous, seq, stamp):
        delta = (seq - previous[0]) & MASK
        return (delta == 0 or delta >= 1 << 31 or
                (INVALID_TIME not in (stamp, previous[1]) and stamp < previous[1]))

    def _quarantine(self, offset):
        self.counts['session_discontinuity'] += 1
        self.problem = f'suspected MCU restart/discontinuity at raw byte {offset}; remaining stream quarantined'
