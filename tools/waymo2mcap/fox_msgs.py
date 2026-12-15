"""把可视化需要的量编码成 foxglove.* protobuf 消息（字段号见 foxproto/foxglove/schemas.proto）。"""

from protowire import Encoder


def timestamp(ns):
    enc = Encoder()
    enc.varint(1, ns // 1_000_000_000)
    enc.varint(2, ns % 1_000_000_000)
    return enc


def _vector3(field, x, y, z):
    enc = Encoder()
    enc.double(1, x).double(2, y).double(3, z)
    return enc


def _quaternion(field, x, y, z, w):
    enc = Encoder()
    enc.double(1, x).double(2, y).double(3, z).double(4, w)
    return enc


def pose(position, quaternion):
    enc = Encoder()
    enc.message(1, _vector3(1, *position))
    enc.message(2, _quaternion(2, *quaternion))
    return enc


def _color(rgba):
    enc = Encoder()
    for index, value in enumerate(rgba, start=1):
        enc.float32(index, value)
    return enc


def point_cloud(ns, frame_id, points_bytes, point_stride=16):
    """XYZI float32 点云；points 已是传感器局部坐标，pose 留默认单位位姿。"""
    enc = Encoder()
    enc.message(1, timestamp(ns))
    enc.string(2, frame_id)
    enc.fixed32(4, point_stride)
    for name, offset in (("x", 0), ("y", 4), ("z", 8), ("intensity", 12)):
        field = Encoder()
        field.string(1, name)
        field.varint(2, offset)
        field.varint(3, 7)  # NumericType.FLOAT32
        enc.message(5, field)
    enc.bytes_field(6, points_bytes)
    return bytes(enc)


def compressed_image(ns, frame_id, jpeg):
    enc = Encoder()
    enc.message(1, timestamp(ns))
    enc.string(2, frame_id)
    enc.bytes_field(3, jpeg)
    enc.string(4, "jpeg")
    return bytes(enc)


def frame_transform(ns, parent, child, translation, rotation):
    enc = Encoder()
    enc.message(1, timestamp(ns))
    enc.string(2, parent)
    enc.string(3, child)
    enc.message(4, _vector3(4, *translation))
    enc.message(5, _quaternion(5, *rotation))
    return enc


def frame_transforms(transforms):
    enc = Encoder()
    for item in transforms:
        enc.message(1, item)
    return bytes(enc)


def pose_in_frame(ns, frame_id, position, quaternion):
    enc = Encoder()
    enc.message(1, timestamp(ns))
    enc.string(2, frame_id)
    enc.message(3, pose(position, quaternion))
    return bytes(enc)


def line_primitive(points, color, thickness=0.08, line_type=2, scale_invariant=False):
    """line_type: 0=LINE_STRIP, 1=LINE_LOOP, 2=LINE_LIST。"""
    enc = Encoder()
    enc.varint(1, line_type)
    enc.message(2, pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
    enc.double(3, thickness)
    if scale_invariant:
        enc.varint(4, 1)
    for point in points:
        enc.message(5, _vector3(5, *point))
    enc.message(6, _color(color))
    return enc


def text_primitive(position, text, color, font_size=0.6):
    enc = Encoder()
    enc.message(1, pose(position, (0.0, 0.0, 0.0, 1.0)))
    enc.varint(2, 1)  # billboard
    enc.double(3, font_size)
    enc.message(5, _color(color))
    enc.string(6, text)
    return enc


def scene_entity(frame_id, ns, entity_id, lines=(), texts=(), lifetime_ns=0):
    enc = Encoder()
    enc.message(1, timestamp(ns))
    enc.string(2, frame_id)
    enc.string(3, entity_id)
    if lifetime_ns:
        life = Encoder()
        life.varint(1, lifetime_ns // 1_000_000_000)
        life.varint(2, lifetime_ns % 1_000_000_000)
        enc.message(4, life)
    for line in lines:
        enc.message(11, line)
    for text in texts:
        enc.message(13, text)
    return enc


def scene_update(entities=(), deletions=()):
    enc = Encoder()
    for deletion in deletions:
        enc.message(1, deletion)
    for entity in entities:
        enc.message(2, entity)
    return bytes(enc)


def scene_deletion(ns, entity_id, delete_all=False):
    enc = Encoder()
    enc.message(1, timestamp(ns))
    enc.varint(2, 1 if delete_all else 0)
    if not delete_all:
        enc.string(3, entity_id)
    return enc
