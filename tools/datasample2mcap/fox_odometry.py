"""foxglove.Odometry 的 schema 描述符与消息编码。

已有的 foxproto/foxglove.desc 里没有 Odometry（只有 PoseInFrame），这里按官方字段号补一份
FileDescriptorProto 追加进同一个 FileDescriptorSet，顺便提供消息编码，便于用 Plot 画车速标量。
"""

import protowire as pw

import fox_msgs as fm

_TYPE_DOUBLE = 1
_TYPE_STRING = 9
_TYPE_MESSAGE = 11


def _field(name, number, type_, type_name=None, repeated=False):
    enc = pw.Encoder()
    enc.string(1, name)
    enc.varint(3, number)
    enc.varint(4, 3 if repeated else 1)
    enc.varint(5, type_)
    if type_name:
        enc.string(6, type_name)
    enc.string(10, name)
    return enc


def _message(name, fields):
    enc = pw.Encoder()
    enc.string(1, name)
    for field in fields:
        enc.message(2, field)
    return enc


def _odometry_file():
    twist = _message("Twist", [
        _field("linear", 1, _TYPE_MESSAGE, ".foxglove.Vector3"),
        _field("angular", 2, _TYPE_MESSAGE, ".foxglove.Vector3"),
    ])
    twist_with_covariance = _message("TwistWithCovariance", [
        _field("twist", 1, _TYPE_MESSAGE, ".foxglove.Twist"),
        _field("covariance", 2, _TYPE_DOUBLE, repeated=True),
    ])
    odometry = _message("Odometry", [
        _field("timestamp", 1, _TYPE_MESSAGE, ".google.protobuf.Timestamp"),
        _field("frame_id", 2, _TYPE_STRING),
        _field("pose", 3, _TYPE_MESSAGE, ".foxglove.Pose"),
        _field("twist", 4, _TYPE_MESSAGE, ".foxglove.TwistWithCovariance"),
    ])
    enc = pw.Encoder()
    enc.string(1, "foxglove/odometry.proto")
    enc.string(2, "foxglove")
    enc.string(3, "google/protobuf/timestamp.proto")
    enc.string(3, "foxglove/schemas.proto")
    enc.message(4, twist).message(4, twist_with_covariance).message(4, odometry)
    enc.string(12, "proto3")
    return enc


def descriptor_with_odometry(desc_path):
    """把 Odometry 定义追加到现有 FileDescriptorSet，一个描述符覆盖所有 schema。"""
    with open(desc_path, "rb") as handle:
        raw = handle.read()
    files = list(pw.parse(raw).get(1, []))
    files.append(bytes(_odometry_file()))
    enc = pw.Encoder()
    for blob in files:
        enc.bytes_field(1, blob)
    return bytes(enc)


def odometry(ns, frame_id, position, quaternion, linear_velocity):
    """pose 在 frame_id 下，twist.linear.x 承载车速标量（角速度留默认 0）。"""
    enc = pw.Encoder()
    enc.message(1, fm.timestamp(ns))
    enc.string(2, frame_id)
    enc.message(3, fm.pose(position, quaternion))
    linear = pw.Encoder()
    linear.double(1, linear_velocity).double(2, 0.0).double(3, 0.0)
    twist = pw.Encoder()
    twist.message(1, linear)
    with_covariance = pw.Encoder()
    with_covariance.message(1, twist)
    enc.message(4, with_covariance)
    return bytes(enc)
