import { describe, expect, it } from 'vitest';
import { readFileSync } from 'node:fs';
import {
  decodeFrame,
  encodeFrame,
  FrameType,
  HEADER_BYTES,
  ProtocolError,
  validateTextMessage,
} from './protocol';

const fixture = (name: string) =>
  JSON.parse(readFileSync(new URL(`../../protocol/fixtures/${name}`, import.meta.url), 'utf8'));

describe('二进制帧', () => {
  it('编码解码往返保持字段与 payload', () => {
    const payload = new Uint8Array([1, 2, 3, 4, 250]);
    const buffer = encodeFrame({
      type: FrameType.SceneUpdate,
      streamId: 7,
      replayEpoch: 3,
      stampNs: 1794900489368000000n,
      seq: 42,
      meta: { frameId: 'front_lidar', points: 2, encoding: 'xyzI-f32' },
      payload,
    });
    expect(buffer.byteLength).toBe(HEADER_BYTES + payload.length + JSON.stringify({
      frameId: 'front_lidar', points: 2, encoding: 'xyzI-f32',
    }).length);
    const frame = decodeFrame(buffer);
    expect(frame.type).toBe(FrameType.SceneUpdate);
    expect(frame.streamId).toBe(7);
    expect(frame.replayEpoch).toBe(3);
    expect(frame.stampNs).toBe(1794900489368000000n);
    expect(frame.seq).toBe(42);
    expect(frame.meta.frameId).toBe('front_lidar');
    expect([...frame.payload]).toEqual([1, 2, 3, 4, 250]);
  });

  it('拒绝错误 magic', () => {
    const buffer = encodeFrame({
      type: FrameType.Status, streamId: 0, replayEpoch: 0, stampNs: 0n, seq: 0,
    });
    new DataView(buffer).setUint32(0, 0, true);
    expect(() => decodeFrame(buffer)).toThrowError(ProtocolError);
    try {
      decodeFrame(buffer);
    } catch (err) {
      expect((err as ProtocolError).code).toBe('bad_magic');
    }
  });

  it('拒绝不兼容主版本', () => {
    const buffer = encodeFrame({
      type: FrameType.Status, streamId: 0, replayEpoch: 0, stampNs: 0n, seq: 0,
    });
    new DataView(buffer).setUint8(4, 2);
    try {
      decodeFrame(buffer);
      throw new Error('应当抛出异常');
    } catch (err) {
      expect((err as ProtocolError).code).toBe('unsupported_version');
    }
  });

  it('拒绝被截断的帧', () => {
    const buffer = encodeFrame({
      type: FrameType.MapChunk, streamId: 1, replayEpoch: 0, stampNs: 1n, seq: 1,
      meta: { chunk: 0 }, payload: new Uint8Array([9, 9, 9]),
    });
    try {
      decodeFrame(buffer.slice(0, buffer.byteLength - 2));
      throw new Error('应当抛出异常');
    } catch (err) {
      expect((err as ProtocolError).code).toBe('truncated');
    }
  });
});

describe('文本控制消息', () => {
  it('接受 hello / subscribe / ack / status 样例', () => {
    for (const name of ['hello.json', 'subscribe.json', 'ack.json', 'status.json']) {
      const message = validateTextMessage(fixture(name));
      expect(message.protocol).toBe('spatial-viz/1.0');
    }
  });

  it('拒绝缺协议版本或未知类型', () => {
    expect(() => validateTextMessage({ type: 'hello' })).toThrowError(ProtocolError);
    expect(() => validateTextMessage({ protocol: 'spatial-viz/1.0', type: 'unknown' }))
      .toThrowError(ProtocolError);
  });

  it('subscribe 必须携带 streams', () => {
    expect(() => validateTextMessage({ protocol: 'spatial-viz/1.0', type: 'subscribe' }))
      .toThrowError(ProtocolError);
  });
});
