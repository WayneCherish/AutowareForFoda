"""最小 MCAP 写入器（只用标准库，零第三方依赖）。

只实现本项目需要的能力：Schema / Channel / Message + 分块索引 + 摘要区，
便于 Foxglove 打开、拖动时间轴和随机 seek。CRC 字段留 0（规范允许 "不可用"），
但 chunk 的 uncompressed_crc 会真实计算。

规范参考：https://mcap.dev/spec
"""

import struct
import zlib

MAGIC = b"\x89MCAP0\r\n"

OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_CHUNK = 0x06
OP_MESSAGE_INDEX = 0x07
OP_CHUNK_INDEX = 0x08
OP_STATISTICS = 0x0B
OP_SUMMARY_OFFSET = 0x0E
OP_DATA_END = 0x0F


def _u16(v):
    return struct.pack("<H", v)


def _u32(v):
    return struct.pack("<I", v)


def _u64(v):
    return struct.pack("<Q", v)


def _str(s):
    raw = s.encode("utf-8")
    return _u32(len(raw)) + raw


def _bytes(b):
    return _u32(len(b)) + b


def _record(opcode, payload):
    return bytes([opcode]) + _u64(len(payload)) + payload


class McapWriter:
    def __init__(self, path, chunk_size=4 * 1024 * 1024, profile="", library="waymo2mcap"):
        self._file = open(path, "wb")
        self._file.write(MAGIC)
        self._chunk_size = chunk_size
        self._chunk = bytearray()
        self._chunk_messages = {}  # channel_id -> [(log_time, offset)]
        self._chunk_start_time = None
        self._chunk_end_time = None
        self._chunk_indexes = []
        self._schemas = {}  # id -> (name, encoding, data)
        self._channels = {}  # id -> (schema_id, topic, message_encoding)
        self._next_schema_id = 1
        self._next_channel_id = 1
        self._stats = {
            "messages": 0,
            "start": None,
            "end": None,
            "per_channel": {},
        }
        self._write(_record(OP_HEADER, _str(profile) + _str(library)))

    # ---- 注册 ----
    def add_schema(self, name, encoding, data):
        schema_id = self._next_schema_id
        self._next_schema_id += 1
        self._schemas[schema_id] = (name, encoding, data)
        self._write(self._schema_record(schema_id))
        return schema_id

    def add_channel(self, topic, schema_id, message_encoding, metadata=None):
        channel_id = self._next_channel_id
        self._next_channel_id += 1
        self._channels[channel_id] = (schema_id, topic, message_encoding)
        self._write(self._channel_record(channel_id, metadata))
        return channel_id

    # ---- 写消息 ----
    def write_message(self, channel_id, log_time_ns, data, sequence=0):
        payload = (
            _u16(channel_id)
            + _u32(sequence)
            + _u64(log_time_ns)
            + _u64(log_time_ns)
        )
        record = _record(OP_MESSAGE, payload + data)
        offset = len(self._chunk)
        self._chunk += record
        self._chunk_messages.setdefault(channel_id, []).append((log_time_ns, offset))
        if self._chunk_start_time is None or log_time_ns < self._chunk_start_time:
            self._chunk_start_time = log_time_ns
        if self._chunk_end_time is None or log_time_ns > self._chunk_end_time:
            self._chunk_end_time = log_time_ns
        stats = self._stats
        stats["messages"] += 1
        stats["per_channel"][channel_id] = stats["per_channel"].get(channel_id, 0) + 1
        if stats["start"] is None or log_time_ns < stats["start"]:
            stats["start"] = log_time_ns
        if stats["end"] is None or log_time_ns > stats["end"]:
            stats["end"] = log_time_ns
        if len(self._chunk) >= self._chunk_size:
            self._flush_chunk()

    # ---- 内部 ----
    def _write(self, data):
        self._file.write(data)

    def _schema_record(self, schema_id):
        name, encoding, data = self._schemas[schema_id]
        payload = _u16(schema_id) + _str(name) + _str(encoding) + _bytes(data)
        return _record(OP_SCHEMA, payload)

    def _channel_record(self, channel_id, metadata=None):
        schema_id, topic, message_encoding = self._channels[channel_id]
        metadata = metadata or {}
        meta = b"".join(_str(k) + _str(v) for k, v in metadata.items())
        payload = (
            _u16(channel_id)
            + _u16(schema_id)
            + _str(topic)
            + _str(message_encoding)
            + _bytes(meta)
        )
        return _record(OP_CHANNEL, payload)

    def _flush_chunk(self):
        if not self._chunk_messages:
            return
        records = bytes(self._chunk)
        start = self._chunk_start_time
        end = self._chunk_end_time
        payload = (
            _u64(start)
            + _u64(end)
            + _u64(len(records))
            + _u32(zlib.crc32(records) & 0xFFFFFFFF)
            + _str("")  # 不压缩
            + _u64(len(records))
            + records
        )
        chunk_start = self._file.tell()
        chunk_record = _record(OP_CHUNK, payload)
        self._write(chunk_record)

        message_index_offsets = {}
        message_index_length = 0
        for channel_id in sorted(self._chunk_messages):
            entries = self._chunk_messages[channel_id]
            body = b"".join(_u64(t) + _u64(o) for t, o in entries)
            index_record = _record(
                OP_MESSAGE_INDEX, _u16(channel_id) + _bytes(body)
            )
            message_index_offsets[channel_id] = self._file.tell()
            message_index_length += len(index_record)
            self._write(index_record)

        self._chunk_indexes.append(
            {
                "start": start,
                "end": end,
                "chunk_start": chunk_start,
                "chunk_length": len(chunk_record),
                "message_index_offsets": message_index_offsets,
                "message_index_length": message_index_length,
                "compressed_size": len(records),
                "uncompressed_size": len(records),
            }
        )
        self._chunk = bytearray()
        self._chunk_messages = {}
        self._chunk_start_time = None
        self._chunk_end_time = None

    def _statistics_record(self):
        stats = self._stats
        counts = b"".join(
            _u16(cid) + _u64(n) for cid, n in sorted(stats["per_channel"].items())
        )
        payload = (
            _u64(stats["messages"])
            + _u16(len(self._schemas))
            + _u32(len(self._channels))
            + _u32(0)  # attachment_count
            + _u32(0)  # metadata_count
            + _u32(len(self._chunk_indexes))
            + _u64(stats["start"] or 0)
            + _u64(stats["end"] or 0)
            + _bytes(counts)
        )
        return _record(OP_STATISTICS, payload)

    def _chunk_index_record(self, entry):
        # map<uint16, uint64>：键为 channel_id（u16），值是该通道 MessageIndex 记录的文件偏移
        offsets = b"".join(
            _u16(cid) + _u64(off) for cid, off in sorted(entry["message_index_offsets"].items())
        )
        payload = (
            _u64(entry["start"])
            + _u64(entry["end"])
            + _u64(entry["chunk_start"])
            + _u64(entry["chunk_length"])
            + _bytes(offsets)
            + _u64(entry["message_index_length"])
            + _str("")
            + _u64(entry["compressed_size"])
            + _u64(entry["uncompressed_size"])
        )
        return _record(OP_CHUNK_INDEX, payload)

    def close(self):
        if self._file is None:
            return
        self._flush_chunk()
        self._write(_record(OP_DATA_END, _u32(0)))

        summary_start = self._file.tell()
        groups = []
        start = self._file.tell()
        for schema_id in sorted(self._schemas):
            self._write(self._schema_record(schema_id))
        groups.append((OP_SCHEMA, start, self._file.tell() - start))

        start = self._file.tell()
        for channel_id in sorted(self._channels):
            self._write(self._channel_record(channel_id))
        groups.append((OP_CHANNEL, start, self._file.tell() - start))

        start = self._file.tell()
        self._write(self._statistics_record())
        groups.append((OP_STATISTICS, start, self._file.tell() - start))

        start = self._file.tell()
        for entry in self._chunk_indexes:
            self._write(self._chunk_index_record(entry))
        groups.append((OP_CHUNK_INDEX, start, self._file.tell() - start))

        summary_offset_start = self._file.tell()
        for opcode, group_start, group_length in groups:
            self._write(
                _record(
                    OP_SUMMARY_OFFSET,
                    bytes([opcode]) + _u64(group_start) + _u64(group_length),
                )
            )

        footer = _u64(summary_start) + _u64(summary_offset_start) + _u32(0)
        self._write(_record(OP_FOOTER, footer))
        self._write(MAGIC)
        self._file.close()
        self._file = None
