"""Incremental V1 wire and schema decoding. Input is bytes from any source."""
import binascii
from collections import Counter
import hashlib
import itertools
import json
import re
import struct
from typing import NamedTuple, Optional

FORMATS = {'u8': 'B', 'i8': 'b', 'u16': 'H', 'i16': 'h', 'u32': 'I', 'i32': 'i', 'u64': 'Q', 'f32': 'f'}
MAX_PAYLOAD = 1024
MAGIC = b'\xa5\x5a'
HEADER = struct.Struct('<2sBBHIQ')
MASK = (1 << 32) - 1
INVALID_TIME = (1 << 64) - 1


def fingerprint(schema):
    data = {k: v for k, v in schema.items() if k != 'fingerprint'}
    return hashlib.sha256(json.dumps(data, ensure_ascii=False, sort_keys=True,
                                     separators=(',', ':')).encode()).hexdigest()


def layouts(schema):
    if schema['version'] != 1 or fingerprint(schema) != schema['fingerprint']:
        raise ValueError('archived schema fingerprint/version invalid')
    result = {}
    ids, names = set(), set()
    for group in schema['groups']:
        gid, name = group['id'], group['name']
        if (type(gid) is not int or not 0 <= gid <= 255 or gid in ids or
                not re.fullmatch(r'[a-z][a-z0-9_]*', name) or name in names):
            raise ValueError('invalid group mapping')
        ids.add(gid)
        names.add(name)
        if not group['enabled']:
            continue
        columns, fmt = [], '<'
        for f in group['fields']:
            if not f['enabled']:
                continue
            for labels in itertools.product(*(schema['axes'][axis] for axis in f['axes'])):
                columns.append('.'.join((f['name'], *labels)))
                fmt += FORMATS[f['type']]
        layout = struct.Struct(fmt)
        if not 0 < layout.size == group['payload_bytes'] <= MAX_PAYLOAD:
            raise ValueError('invalid payload layout')
        result[gid] = columns, layout
    return result


class WireFrame(NamedTuple):
    offset: int
    group_id: int
    sequence: int
    timestamp_us: int
    payload: bytes


class WireDecoder:
    def __init__(self):
        self.buf = bytearray()
        self.offset = 0
        self.errors = Counter()

    def feed(self, block, final=False):
        self.buf.extend(block)
        pos = 0
        while pos < len(self.buf):
            found = self.buf.find(MAGIC, pos)
            if found < 0:
                end = len(self.buf) - int(not final and self.buf[-1] == MAGIC[0])
                self.errors['noise_bytes'] += end - pos
                pos = end
                break
            self.errors['noise_bytes'] += found - pos
            pos = found
            if len(self.buf) - pos < HEADER.size:
                break
            _, version, gid, n, seq, stamp = HEADER.unpack_from(self.buf, pos)
            if version != 1 or not 0 < n <= MAX_PAYLOAD:
                self.errors['invalid_header'] += 1
                pos += 1
                continue
            end = pos + 20 + n
            if end > len(self.buf):
                if not final:
                    break
                self.errors['incomplete_frame'] += 1
                pos += 1
                continue
            crc, = struct.unpack_from('<H', self.buf, end - 2)
            if binascii.crc_hqx(self.buf[pos+2:end-2], 0xffff) != crc:
                self.errors['crc'] += 1
                pos += 1
                continue
            yield WireFrame(self.offset + pos, gid, seq, stamp, bytes(self.buf[pos+18:end-2]))
            pos = end
        if final:
            self.errors['trailing_bytes'] += len(self.buf) - pos
            pos = len(self.buf)
        del self.buf[:pos]
        self.offset += pos


class DecodedFrame(NamedTuple):
    group_id: int
    sequence: int
    timestamp_us: int
    fields: dict
    offset: int
    sequence_delta: Optional[int] = None


class SchemaDecoder:
    """Feed successive chunks in order and exhaust each returned iterator."""
    def __init__(self, schema):
        self.formats = layouts(schema)
        self.wire = WireDecoder()
        self.errors = self.wire.errors

    def decode(self, frame):
        fmt = self.formats.get(frame.group_id)
        if fmt is None or len(frame.payload) != fmt[1].size:
            self.errors['layout'] += 1
            return None
        columns, layout = fmt
        fields = dict(zip(columns, layout.unpack(frame.payload)))
        return DecodedFrame(frame.group_id, frame.sequence, frame.timestamp_us, fields, frame.offset)

    def feed(self, block, final=False):
        for frame in self.wire.feed(block, final):
            decoded = self.decode(frame)
            if decoded is not None:
                yield decoded
