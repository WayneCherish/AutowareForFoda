/**
 * spatial-viz 传输协议（v1.0）。
 *
 * 文本消息：`{"protocol":"spatial-viz/1.0","type":...}`，用于握手、订阅、状态与错误。
 * 二进制消息：36 字节小端头 + UTF-8 JSON 元数据 + 连续 payload（点云 Float32 / 地图块）。
 *
 * ┌──────┬─────────────┬────────────────────────────────────────────┐
 * │offset│ size        │ field                                      │
 * ├──────┼─────────────┼────────────────────────────────────────────┤
 * │ 0    │ 4           │ magic = 0x41565A31 ("AVZ1")                │
 * │ 4    │ 1           │ major                                      │
 * │ 5    │ 1           │ minor                                      │
 * │ 6    │ 1           │ type (1 场景更新 / 2 地图块 / 3 状态)        │
 * │ 7    │ 1           │ flags                                      │
 * │ 8    │ 2           │ streamId                                   │
 * │ 10   │ 2           │ reserved                                   │
 * │ 12   │ 4           │ replayEpoch                                │
 * │ 16   │ 8           │ stampNs (int64)                            │
 * │ 24   │ 4           │ seq                                        │
 * │ 28   │ 4           │ metaLength                                 │
 * │ 32   │ 4           │ payloadLength                              │
 * └──────┴─────────────┴────────────────────────────────────────────┘
 */

export const PROTOCOL_VERSION = '1.0';
export const PROTOCOL_MAJOR = 1;
export const PROTOCOL_MINOR = 0;
export const MAGIC = 0x41565a31;
export const HEADER_BYTES = 36;

export const FrameType = {
  SceneUpdate: 1,
  MapChunk: 2,
  Status: 3,
} as const;
export type FrameTypeValue = (typeof FrameType)[keyof typeof FrameType];

export type TextMessageType = 'hello' | 'subscribe' | 'ack' | 'error' | 'status';

export interface TextMessage {
  protocol: string;
  type: TextMessageType;
  [key: string]: unknown;
}

/** 二进制帧头字段；meta 由上层定义，payload 为已编码数组。 */
export interface FrameInput {
  type: FrameTypeValue;
  streamId: number;
  replayEpoch: number;
  stampNs: bigint;
  seq: number;
  meta?: Record<string, unknown>;
  payload?: Uint8Array;
  flags?: number;
}

export interface DecodedFrame {
  major: number;
  minor: number;
  type: FrameTypeValue;
  flags: number;
  streamId: number;
  replayEpoch: number;
  stampNs: bigint;
  seq: number;
  meta: Record<string, unknown>;
  payload: Uint8Array;
}

export type ProtocolErrorCode =
  | 'bad_magic'
  | 'unsupported_version'
  | 'truncated'
  | 'bad_json'
  | 'invalid_message';

export class ProtocolError extends Error {
  constructor(public readonly code: ProtocolErrorCode, message: string) {
    super(message);
    this.name = 'ProtocolError';
  }
}

export function encodeFrame(frame: FrameInput): ArrayBuffer {
  const metaBytes = new TextEncoder().encode(JSON.stringify(frame.meta ?? {}));
  const payload = frame.payload ?? new Uint8Array(0);
  const buffer = new ArrayBuffer(HEADER_BYTES + metaBytes.length + payload.length);
  const view = new DataView(buffer);
  view.setUint32(0, MAGIC, true);
  view.setUint8(4, PROTOCOL_MAJOR);
  view.setUint8(5, PROTOCOL_MINOR);
  view.setUint8(6, frame.type);
  view.setUint8(7, frame.flags ?? 0);
  view.setUint16(8, frame.streamId, true);
  view.setUint16(10, 0, true);
  view.setUint32(12, frame.replayEpoch, true);
  view.setBigInt64(16, BigInt(frame.stampNs), true);
  view.setUint32(24, frame.seq, true);
  view.setUint32(28, metaBytes.length, true);
  view.setUint32(32, payload.length, true);
  new Uint8Array(buffer, HEADER_BYTES, metaBytes.length).set(metaBytes);
  new Uint8Array(buffer, HEADER_BYTES + metaBytes.length).set(payload);
  return buffer;
}

export function decodeFrame(input: ArrayBuffer | ArrayBufferView): DecodedFrame {
  const bytes = input instanceof ArrayBuffer
    ? new Uint8Array(input)
    : new Uint8Array(input.buffer, input.byteOffset, input.byteLength);
  if (bytes.byteLength < HEADER_BYTES) {
    throw new ProtocolError('truncated', `帧长度不足 ${HEADER_BYTES} 字节`);
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (view.getUint32(0, true) !== MAGIC) {
    throw new ProtocolError('bad_magic', 'magic 不匹配，可能不是 spatial-viz 帧');
  }
  const major = view.getUint8(4);
  if (major !== PROTOCOL_MAJOR) {
    throw new ProtocolError('unsupported_version', `不支持的协议主版本 ${major}`);
  }
  const metaLength = view.getUint32(28, true);
  const payloadLength = view.getUint32(32, true);
  const expected = HEADER_BYTES + metaLength + payloadLength;
  if (bytes.byteLength < expected) {
    throw new ProtocolError('truncated', `帧长度 ${bytes.byteLength} 小于声明 ${expected}`);
  }
  const metaText = new TextDecoder().decode(
    new Uint8Array(bytes.buffer, bytes.byteOffset + HEADER_BYTES, metaLength)
  );
  let meta: Record<string, unknown>;
  try {
    meta = metaText.length ? JSON.parse(metaText) : {};
  } catch {
    throw new ProtocolError('bad_json', '元数据 JSON 解析失败');
  }
  return {
    major,
    minor: view.getUint8(5),
    type: view.getUint8(6) as FrameTypeValue,
    flags: view.getUint8(7),
    streamId: view.getUint16(8, true),
    replayEpoch: view.getUint32(12, true),
    stampNs: view.getBigInt64(16, true),
    seq: view.getUint32(24, true),
    meta,
    payload: new Uint8Array(
      bytes.buffer, bytes.byteOffset + HEADER_BYTES + metaLength, payloadLength
    ),
  };
}

const TEXT_TYPES: readonly string[] = ['hello', 'subscribe', 'ack', 'error', 'status'];

/** 校验文本控制消息；返回消息对象，非法时抛 ProtocolError。 */
export function validateTextMessage(value: unknown): TextMessage {
  if (typeof value !== 'object' || value === null) {
    throw new ProtocolError('invalid_message', '消息必须是 JSON 对象');
  }
  const message = value as Record<string, unknown>;
  if (message.protocol !== `spatial-viz/${PROTOCOL_VERSION}`) {
    throw new ProtocolError(
      'invalid_message',
      `protocol 必须为 spatial-viz/${PROTOCOL_VERSION}`
    );
  }
  if (typeof message.type !== 'string' || !TEXT_TYPES.includes(message.type)) {
    throw new ProtocolError('invalid_message', `未知的文本消息类型 ${String(message.type)}`);
  }
  if (message.type === 'subscribe' && !Array.isArray(message.streams)) {
    throw new ProtocolError('invalid_message', 'subscribe 必须携带 streams 数组');
  }
  return message as TextMessage;
}
