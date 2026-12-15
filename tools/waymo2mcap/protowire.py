"""最小 protobuf 线格式编解码（只用标准库）。

系统 Python 3.14 无法加载 protobuf 运行时，这里按 wire format 手工实现：
- `Encoder` 用于写 foxglove schema 消息；
- `parse` 用于读 Waymo tfrecord 里的 proto（只取本项目需要的字段）。
"""

import struct


def _varint(value):
    if value < 0:
        value += 1 << 64  # int64/int32 负数按 64 位补码编码
    out = bytearray()
    while True:
        b = value & 0x7F
        value >>= 7
        if value:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


class Encoder:
    """累加编码一个 protobuf 消息。"""

    def __init__(self):
        self.buf = bytearray()

    def _tag(self, field, wire):
        self.buf += _varint((field << 3) | wire)

    def varint(self, field, value):
        self._tag(field, 0)
        self.buf += _varint(int(value))
        return self

    def double(self, field, value):
        self._tag(field, 1)
        self.buf += struct.pack("<d", value)
        return self

    def float32(self, field, value):
        self._tag(field, 5)
        self.buf += struct.pack("<f", value)
        return self

    def fixed32(self, field, value):
        self._tag(field, 5)
        self.buf += struct.pack("<I", value)
        return self

    def bytes_field(self, field, value):
        self._tag(field, 2)
        self.buf += _varint(len(value))
        self.buf += value
        return self

    def string(self, field, value):
        return self.bytes_field(field, value.encode("utf-8"))

    def message(self, field, sub):
        return self.bytes_field(field, bytes(sub))

    def __bytes__(self):
        return bytes(self.buf)


def _read_varint(buf, pos):
    result = 0
    shift = 0
    while True:
        b = buf[pos]
        pos += 1
        result |= (b & 0x7F) << shift
        if not b & 0x80:
            return result, pos
        shift += 7


def parse(buf):
    """把 protobuf 字节串解成 {字段号: [值, ...]}，wire type 1/5 保留原始字节。"""
    out = {}
    pos = 0
    end = len(buf)
    while pos < end:
        key, pos = _read_varint(buf, pos)
        field, wire = key >> 3, key & 0x07
        if wire == 0:
            value, pos = _read_varint(buf, pos)
        elif wire == 1:
            value = buf[pos:pos + 8]
            pos += 8
        elif wire == 2:
            length, pos = _read_varint(buf, pos)
            value = buf[pos:pos + length]
            pos += length
        elif wire == 5:
            value = buf[pos:pos + 4]
            pos += 4
        elif wire == 3:  # 已废弃的 group，跳过
            continue
        elif wire == 4:
            break
        else:
            raise ValueError(f"未知 wire type {wire}")
        out.setdefault(field, []).append(value)
    return out


def first(mapping, field, default=None):
    values = mapping.get(field)
    return values[0] if values else default


def dbl(mapping, field, default=0.0):
    """取单个 double 字段（wire type 1 返回 8 字节原始值）。"""
    value = first(mapping, field)
    if value is None:
        return default
    if isinstance(value, (bytes, bytearray)):
        return struct.unpack("<d", value)[0]
    return float(value)


def signed32(value):
    return value - (1 << 32) if value >= (1 << 31) else value
