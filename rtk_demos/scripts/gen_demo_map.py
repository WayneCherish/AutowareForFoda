#!/usr/bin/env python3
"""生成 RTK demo 地图：连续可跟踪的 3 km 主道 + 500 m 场内倒角矩形。

主道为三车道：两侧为右侧通行的单向车道，中间为双向超车道。
坐标采用局部 ENU，x 向东、y 向北；可通过参数整体平移到仿真地图坐标。
"""

import math
import sys

import yaml


class PathBuilder:
    """按航向连续生成直线、圆弧和平滑换道点列。"""

    def __init__(self, x, y, heading):
        self.x = x
        self.y = y
        self.heading = heading
        self.points = [(x, y)]

    def mark(self):
        return len(self.points) - 1

    def since(self, mark):
        return self.points[mark:]

    def straight(self, length, step=5.0):
        count = max(1, math.ceil(length / step))
        x0, y0, heading = self.x, self.y, self.heading
        for i in range(1, count + 1):
            distance = length * i / count
            self.points.append((
                x0 + distance * math.cos(heading),
                y0 + distance * math.sin(heading),
            ))
        self.x, self.y = self.points[-1]
        return length

    def arc(self, radius, angle_deg, step_deg=2.0):
        angle = math.radians(angle_deg)
        count = max(1, math.ceil(abs(angle_deg) / step_deg))
        x0, y0, heading = self.x, self.y, self.heading
        signed_radius = math.copysign(radius, angle)
        for i in range(1, count + 1):
            current = angle * i / count
            self.points.append((
                x0 + signed_radius * (
                    math.sin(heading + current) - math.sin(heading)
                ),
                y0 + signed_radius * (
                    -math.cos(heading + current) + math.cos(heading)
                ),
            ))
        self.x, self.y = self.points[-1]
        self.heading = heading + angle
        return radius * abs(angle)

    def lane_change(self, length, lateral_offset, step=0.5):
        """smoothstep 换道；lateral_offset 正值向行驶方向右侧。"""
        count = max(1, math.ceil(length / step))
        x0, y0, heading = self.x, self.y, self.heading
        for i in range(1, count + 1):
            t = i / count
            blend = t * t * (3.0 - 2.0 * t)
            distance = length * t
            lateral = lateral_offset * blend
            self.points.append((
                x0 + distance * math.cos(heading) + lateral * math.sin(heading),
                y0 + distance * math.sin(heading) - lateral * math.cos(heading),
            ))
        self.x, self.y = self.points[-1]
        return length


def path_length(points):
    return sum(
        math.hypot(b[0] - a[0], b[1] - a[1])
        for a, b in zip(points, points[1:])
    )


def offset_points(points, right_offset):
    """按局部切线横向偏移；正值为原行驶方向右侧。"""
    result = []
    for i, point in enumerate(points):
        previous = points[max(0, i - 1)]
        following = points[min(len(points) - 1, i + 1)]
        dx = following[0] - previous[0]
        dy = following[1] - previous[1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            raise ValueError("偏移点列包含重复点，无法计算切线")
        right_x = dy / length
        right_y = -dx / length
        result.append((
            point[0] + right_offset * right_x,
            point[1] + right_offset * right_y,
        ))
    return result


def make_segment(segment_id, points, speed, direction="forward"):
    return {
        "id": segment_id,
        "direction": direction,
        "speed_limit_mps": speed,
        "frame": "local",
        "points": [{"x": x, "y": y} for x, y in points],
    }


def generate_demo_map(
    output_path: str,
    offset_x: float = 0.0,
    offset_y: float = 0.0,
    tail_straight: float = None,
):
    """tail_straight 为直角弯后直道长度；None 表示保持主道总长 3000 m。"""
    segments = []

    # 停车位 (0,-8)，车头朝北；以 R5 圆弧连续转入中间车道。
    egress = PathBuilder(0.0, -8.0, math.pi / 2.0)
    mark = egress.mark()
    egress.straight(3.0)
    egress.arc(5.0, -90.0)
    segments.append(make_segment("egress_parking", egress.since(mark), 1.0))

    mark = egress.mark()
    egress.straight(30.0)
    segments.append(make_segment("center_stabilize", egress.since(mark), 1.5))

    mark = egress.mark()
    egress.lane_change(20.0, 3.0)
    segments.append(make_segment("merge_right", egress.since(mark), 1.5))

    # 出方向右侧行车道，五段合计严格为 3000 m。
    main = PathBuilder(egress.x, egress.y, egress.heading)
    main_sections = []

    def add_main(section_id, speed, mark):
        points = main.since(mark)
        main_sections.append({
            "id": section_id, "speed": speed, "points": points, "mark": mark
        })
        segments.append(make_segment(section_id, points, speed))

    mark = main.mark()
    main.straight(500.0)
    add_main("main_straight_1", 6.0, mark)

    mark = main.mark()
    main.arc(50.0, -90.0)
    add_main("main_curve", 1.5, mark)

    mark = main.mark()
    main.arc(80.0, 45.0)
    main.arc(80.0, -45.0)
    add_main("main_s_curve", 2.0, mark)

    # 90° 直角转弯用 R8 圆弧表达可行驶轨迹，并降低该段限速。
    mark = main.mark()
    main.arc(8.0, -90.0, step_deg=1.0)
    add_main("main_right_angle", 0.8, mark)

    used_length = sum(path_length(section["points"]) for section in main_sections)
    mark = main.mark()
    tail_length = 3000.0 - used_length if tail_straight is None else tail_straight
    main.straight(tail_length)
    add_main("main_straight_2", 6.0, mark)
    main_length = sum(path_length(section["points"]) for section in main_sections)
    expected_length = 3000.0 if tail_straight is None else used_length + tail_straight
    if not math.isclose(main_length, expected_length, abs_tol=1e-6):
        raise RuntimeError(f"主道长度错误: {main_length}")

    # 主道末端朝西，右转后朝北，到大门左侧闸机。
    gate = PathBuilder(main.x, main.y, main.heading)
    mark = gate.mark()
    gate.arc(8.0, -90.0)
    gate.straight(12.0)
    segments.append(make_segment("gate_entry", gate.since(mark), 1.0))
    left_gate = (gate.x, gate.y)

    # 从左闸机转入倒角矩形底边。倒角 c=10 m，高 50 m，
    # 宽度由周长反解，确保矩形路径本身（不含进出闸机）为 500 m。
    chamfer = 10.0
    yard_height = 50.0
    yard_width = (
        500.0 + (8.0 - 4.0 * math.sqrt(2.0)) * chamfer
    ) / 2.0 - yard_height

    yard = PathBuilder(gate.x, gate.y, gate.heading)
    mark = yard.mark()
    yard.arc(5.0, -90.0)
    segments.append(make_segment("yard_entry", yard.since(mark), 1.0))

    loop_start = (yard.x, yard.y)
    bottom_lead = 20.0
    x0 = loop_start[0] - chamfer - bottom_lead
    y0 = loop_start[1]
    yard_loop = [
        loop_start,
        (x0 + yard_width - chamfer, y0),
        (x0 + yard_width, y0 + chamfer),
        (x0 + yard_width, y0 + yard_height - chamfer),
        (x0 + yard_width - chamfer, y0 + yard_height),
        (x0 + chamfer, y0 + yard_height),
        (x0, y0 + yard_height - chamfer),
        (x0, y0 + chamfer),
        (x0 + chamfer, y0),
        loop_start,
    ]
    yard_loop_length = path_length(yard_loop)
    if not math.isclose(yard_loop_length, 500.0, abs_tol=1e-6):
        raise RuntimeError(f"场内矩形长度错误: {yard_loop_length}")
    segments.append(make_segment("yard_loop", yard_loop, 1.0))
    yard.points.append(loop_start)

    mark = yard.mark()
    yard.arc(5.0, -90.0)
    segments.append(make_segment("yard_to_exit", yard.since(mark), 1.0))
    right_gate = (yard.x, yard.y)

    # 右闸机出门后左转进入对向中间车道。末段直道采用等分采样，
    # 根据返程实际接点反解出门直线和圆弧，避免固定半径产生接点误差。
    main_center = offset_points(main.points, -3.0)
    main_return_right = offset_points(main.points, -6.0)
    final_straight = main_sections[-1]["points"]
    final_step = path_length(final_straight) / (len(final_straight) - 1)
    skip_count = 2
    join_x = main.x + skip_count * final_step
    join_y = main.y - 3.0  # 主道末端朝西，中间车道在出方向右侧车道南侧 3 m
    exit_radius = join_x - right_gate[0]
    exit_straight = right_gate[1] - exit_radius - join_y
    if exit_radius <= 0.0 or exit_straight <= 0.0:
        raise RuntimeError("出门接点几何无有效解")
    mark = yard.mark()
    yard.straight(exit_straight)
    yard.arc(exit_radius, 90.0)
    segments.append(make_segment("gate_exit", yard.since(mark), 1.0))

    # 返程先走中间车道 30 m，再用 20 m 向右汇入对向行车道。
    # 输入点已在出方向右侧车道，因此中心线/返程车道分别再向左偏移 3/6 m。
    final_mark = main_sections[-1]["mark"]
    return_center = list(reversed(main_center[final_mark:]))
    return_right = list(reversed(main_return_right[final_mark:]))
    return_center = return_center[skip_count:]
    return_right = return_right[skip_count:]
    join_error = math.hypot(
        yard.x - return_center[0][0], yard.y - return_center[0][1]
    )
    if join_error > 1e-6:
        raise RuntimeError(f"返程中间车道接点不连续: {join_error}")

    merge_points = []
    merge_count = 12  # 60 m：30 m 稳定 + 20 m 汇入 + 10 m 稳定
    for i in range(merge_count + 1):
        distance = i * 5.0
        t = min(1.0, max(0.0, (distance - 30.0) / 20.0))
        blend = t * t * (3.0 - 2.0 * t)
        center = return_center[i]
        right = return_right[i]
        merge_points.append((
            center[0] * (1.0 - blend) + right[0] * blend,
            center[1] * (1.0 - blend) + right[1] * blend,
        ))
    segments.append(make_segment("return_merge", merge_points, 2.0))
    segments.append(make_segment(
        "return_straight_2", return_right[merge_count:], 6.0
    ))

    # 沿来时道路的对向车道依次通过直角弯、S 弯、弯道和第一段直道。
    for section in reversed(main_sections[:-1]):
        begin = section["mark"]
        end = begin + len(section["points"])
        points = list(reversed(main_return_right[begin:end]))
        segments.append(make_segment(
            "return_" + section["id"][len("main_"):], points, section["speed"]
        ))

    # 从对向车道回到中间车道，再通过场外公路上方的小环线调到朝北，
    # 最后停在停车位南侧 3 m 的倒车准备点。
    arrival = PathBuilder(55.0, 3.0, math.pi)
    mark = arrival.mark()
    arrival.straight(20.0)
    arrival.lane_change(20.0, -3.0)
    arrival.straight(20.0)
    segments.append(make_segment("return_arrival", arrival.since(mark), 2.0))

    mark = arrival.mark()
    arrival.arc(5.0, 90.0)
    arrival.straight(8.0)
    arrival.arc(5.0, 90.0)
    arrival.arc(5.0, 90.0)
    arrival.straight(8.0)
    segments.append(make_segment("parking_turnaround", arrival.since(mark), 1.0))
    if math.hypot(arrival.x, arrival.y + 5.0) > 1e-6:
        raise RuntimeError("倒车准备点未回到 (0,-5)")

    # 路径行进方向朝南；reverse 标志使车头保持朝北、车辆向南倒退入位。
    reverse_points = [(arrival.x, arrival.y), (0.0, -8.0)]
    segments.append(make_segment(
        "reverse_parking", reverse_points, 0.5, direction="reverse"
    ))

    pois = [
        {
            "id": "parking_start",
            "type": "parking",
            "frame": "local",
            "segment_id": "egress_parking",
            "x": 0.0,
            "y": -8.0,
            "yaw_deg": 90.0,
            "note": "起点停车位（垂直主道，车头朝北）",
        },
        {
            "id": "gate_left_in",
            "type": "gate_wait",
            "frame": "local",
            "segment_id": "yard_entry",
            "x": left_gate[0],
            "y": left_gate[1],
            "gate_id": "left",
            "note": "场站大门左侧闸机（进入）",
        },
        {
            "id": "gate_right_out",
            "type": "gate_wait",
            "frame": "local",
            "segment_id": "gate_exit",
            "x": right_gate[0],
            "y": right_gate[1],
            "gate_id": "right",
            "note": "场站大门右侧闸机（出门）",
        },
        {
            "id": "parking_end",
            "type": "parking",
            "frame": "local",
            "segment_id": "reverse_parking",
            "x": 0.0,
            "y": -8.0,
            "yaw_deg": 90.0,
            "note": "终点停车位（车头朝北，倒车入位）",
        },
    ]

    ox, oy = offset_x, offset_y
    for poi in pois:
        poi["x"] += ox
        poi["y"] += oy
    for segment in segments:
        for point in segment["points"]:
            point["x"] += ox
            point["y"] += oy

    map_data = {
        "format_version": "1.0",
        "name": "rtk_demo_3km" if tail_straight is None else "rtk_demo_debug",
        "projection": {
            "type": "enu",
            "origin": {"latitude": 31.2304, "longitude": 121.4737, "altitude": 4.0},
        },
        "pois": pois,
        "segments": segments,
    }
    with open(output_path, "w", encoding="utf-8") as stream:
        yaml.dump(map_data, stream, allow_unicode=True, default_flow_style=False, sort_keys=False)

    total_length = sum(path_length([
        (point["x"], point["y"]) for point in segment["points"]
    ]) for segment in segments)
    print(f"Demo 地图已生成: {output_path}")
    print(f"  段数: {len(segments)}")
    print(f"  POI 数: {len(pois)}")
    print(f"  出方向主道: {main_length:.3f} m")
    print(f"  场内倒角矩形: {yard_loop_length:.3f} m")
    print(f"  全路线累计（段长求和）: {total_length:.3f} m")
    print(f"  坐标偏移: ({ox}, {oy})")


if __name__ == "__main__":
    output = sys.argv[1] if len(sys.argv) > 1 else "demo_waypoints.yaml"
    ox = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    oy = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    tail = float(sys.argv[4]) if len(sys.argv) > 4 else None
    generate_demo_map(output, ox, oy, tail)
