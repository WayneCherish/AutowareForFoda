#!/usr/bin/env python3
"""Analyze HiL comparison MCAP files.

The recorder stores protocol metadata in log_time, but log_time comes from
different sender clocks. publish_time is written by the host recorder and is the
reliable timebase for live pairing, rate, and duration analysis.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from mcap.reader import make_reader


@dataclass
class Sample:
    publish_time: int
    data: dict


def fnum(value) -> Optional[float]:
    try:
        if value is None:
            return None
        val = float(value)
        if math.isnan(val) or math.isinf(val):
            return None
        return val
    except Exception:
        return None


def unwrap(value):
    if value is None:
        return None
    if isinstance(value, dict) and "value" in value and len(value) <= 4:
        return unwrap(value["value"])
    return value


def topic_kind(topic: str) -> Optional[str]:
    if "/docker/vehicle_state" in topic:
        return "docker_state"
    if "/orin/vehicle_state" in topic:
        return "orin_state"
    if "/orin/control_cmd" in topic:
        return "orin_control"
    if "/orin/diag_snapshot" in topic:
        return "orin_diag"
    # Older recorder builds did not name type 13 explicitly.
    if "/orin/msg13" in topic:
        return "orin_diag"
    return None


def load_samples(filepath: Path) -> Tuple[Dict[str, List[Sample]], Dict[int, str], Tuple[int, int, int]]:
    samples: Dict[str, List[Sample]] = {}
    channels: Dict[int, str] = {}
    with filepath.open("rb") as f:
        reader = make_reader(f)
        summary = reader.get_summary()
        for schema, channel, message in reader.iter_messages():
            channels[channel.id] = channel.topic
            kind = topic_kind(channel.topic)
            if kind is None:
                continue
            try:
                data = json.loads(message.data.decode("utf-8"))
            except Exception:
                continue
            samples.setdefault(kind, []).append(Sample(int(message.publish_time), data))
    for vals in samples.values():
        vals.sort(key=lambda item: item.publish_time)
    if samples:
        all_times = [s.publish_time for vals in samples.values() for s in vals]
        start = min(all_times)
        end = max(all_times)
    elif summary and summary.statistics:
        start = int(summary.statistics.message_start_time or 0)
        end = int(summary.statistics.message_end_time or 0)
    else:
        start = end = 0
    count = sum(len(v) for v in samples.values())
    return samples, channels, (start, end, count)


def publish_seconds(value: int) -> float:
    """Normalize publish_time from MCAP.

    The recorder passes host wall-clock microseconds. Some mcap writer versions
    treat the constructor value as nanoseconds and scale it again, so observed
    values can be 1000x too large. Treat values that look like year-58949 timestamps
    as microseconds encoded as nanoseconds.
    """
    value = int(value)
    # 1e17 ns corresponds to about year 1973; real current wall-clock ns is ~1.8e18.
    if value >= 1_000_000_000_000_000_000:
        return value / 1e9
    if value >= 1_000_000_000_000:
        return value / 1e6
    return value / 1e9


def times(vals: Sequence[Sample]) -> List[float]:
    return [publish_seconds(s.publish_time) for s in vals]


def stats(values: Iterable[Optional[float]]) -> dict:
    vals = [float(v) for v in values if v is not None and math.isfinite(float(v))]
    if not vals:
        return {"count": 0}
    return {
        "count": len(vals),
        "min": min(vals),
        "max": max(vals),
        "mean": statistics.fmean(vals),
        "rms": math.sqrt(statistics.fmean(v * v for v in vals)),
        "range": max(vals) - min(vals),
    }


def fmt(v: Optional[float], width: int = 10, prec: int = 4) -> str:
    if v is None:
        return " " * width
    return f"{v:>{width}.{prec}f}"


def print_stat_row(name: str, s: dict, unit: str = "", prec: int = 4) -> None:
    if s.get("count", 0) == 0:
        print(f"  {name:<24} 无数据")
        return
    print(
        f"  {name:<24} min={fmt(s['min'], 12, prec)} max={fmt(s['max'], 12, prec)} "
        f"mean={fmt(s['mean'], 12, prec)} rms={fmt(s['rms'], 12, prec)} range={fmt(s['range'], 12, prec)} {unit}"
    )


def nearest_pair_time(publish_ns: int, candidates: List[Sample], timestamps: List[float], max_dt: float) -> Optional[Tuple[int, float]]:
    if not candidates:
        return None
    t = publish_seconds(publish_ns)
    idx = bisect.bisect_left(timestamps, t)
    best_idx = None
    best_dt = None
    for j in (idx - 1, idx, idx + 1):
        if 0 <= j < len(candidates):
            dt = abs(timestamps[j] - t)
            if best_dt is None or dt < best_dt:
                best_dt = dt
                best_idx = j
    if best_idx is None or best_dt > max_dt:
        return None
    return best_idx, best_dt


def collect_series(vals: Sequence[Sample], field: str, alt_fields: Sequence[str] = ()) -> List[Optional[float]]:
    out = []
    for sample in vals:
        value = fnum(unwrap(sample.data.get(field)))
        if value is None:
            for alt in alt_fields:
                value = fnum(unwrap(sample.data.get(alt)))
                if value is not None:
                    break
        out.append(value)
    return out


def path_length(vals: Sequence[Sample]) -> Tuple[Optional[float], Optional[float], Optional[float]]:
    xy = [(fnum(s.data.get("x")), fnum(s.data.get("y"))) for s in vals]
    xy = [(x, y) for x, y in xy if x is not None and y is not None]
    if len(xy) < 2:
        return None, None, None
    length = 0.0
    max_step = 0.0
    for (x0, y0), (x1, y1) in zip(xy, xy[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        length += d
        max_step = max(max_step, d)
    xs = [x for x, _ in xy]
    ys = [y for _, y in xy]
    bbox = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
    return length, max_step, bbox


def pair_metrics(left: List[Sample], right: List[Sample], max_dt: float) -> dict:
    right_ts = times(right)
    pairs = []
    for sample in left:
        hit = nearest_pair_time(sample.publish_time, right, right_ts, max_dt)
        if hit is not None:
            pairs.append((sample, right[hit[0]], hit[1]))
    return {"pairs": pairs, "dt": [p[2] for p in pairs]}


def metric_from_pairs(pairs: Sequence[Tuple[Sample, Sample, float]], field: str, alt_fields: Sequence[str] = ()) -> dict:
    diffs = []
    left_vals = []
    right_vals = []
    for left, right, _dt in pairs:
        lv = fnum(unwrap(left.data.get(field)))
        rv = fnum(unwrap(right.data.get(field)))
        if rv is None:
            for alt in alt_fields:
                rv = fnum(unwrap(right.data.get(alt)))
                if rv is not None:
                    break
        if lv is None or rv is None:
            continue
        left_vals.append(lv)
        right_vals.append(rv)
        diffs.append(lv - rv)
    if not diffs:
        return {"count": 0}
    abs_vals = [abs(v) for v in diffs]
    return {
        "count": len(diffs),
        "left_mean": statistics.fmean(left_vals),
        "right_mean": statistics.fmean(right_vals),
        "mean_signed": statistics.fmean(diffs),
        "mean_abs": statistics.fmean(abs_vals),
        "rms": math.sqrt(statistics.fmean(v * v for v in diffs)),
        "max_abs": max(abs_vals),
    }


def print_diff(name: str, metric: dict, unit: str = "", prec: int = 5) -> None:
    if metric.get("count", 0) == 0:
        print(f"  {name:<28} 无配对数据")
        return
    print(
        f"  {name:<28} n={metric['count']:>5} mean={fmt(metric['mean_signed'], 12, prec)} "
        f"abs_mean={fmt(metric['mean_abs'], 12, prec)} rms={fmt(metric['rms'], 12, prec)} "
        f"max_abs={fmt(metric['max_abs'], 12, prec)} {unit}"
    )


def print_control_diff(pairs: Sequence[Tuple[Sample, Sample, float]], field: str, unit: str = "") -> None:
    vals = []
    for _left, right, _dt in pairs:
        value = fnum(unwrap(right.data.get(field)))
        if value is not None:
            vals.append(value)
    if not vals:
        print(f"  {field:<28} 无数据")
        return
    print(
        f"  {field:<28} n={len(vals):>5} min={fmt(min(vals), 12)} max={fmt(max(vals), 12)} "
        f"mean={fmt(statistics.fmean(vals), 12)} range={fmt(max(vals) - min(vals), 12)} {unit}"
    )


def analyze(filepath: Path, max_dt: float, top_diag: int) -> int:
    samples, channels, summary = load_samples(filepath)
    docker = samples.get("docker_state", [])
    orin = samples.get("orin_state", [])
    control = samples.get("orin_control", [])
    diag = samples.get("orin_diag", [])

    print("=== HiL MCAP 对比分析 ===")
    print(f"文件: {filepath}")
    print(f"大小: {filepath.stat().st_size / 1024:.1f} KB")
    start_ns, end_ns, total = summary
    duration_s = max(0.0, publish_seconds(end_ns) - publish_seconds(start_ns))
    print(f"墙钟时长: {duration_s:.3f}s (基于 publish_time)")
    print(f"目标通道总数: {sum(len(v) for v in samples.values())}")
    print()

    print("=== 通道统计 ===")
    expected = {
        "docker_state": "/hil/compare/docker/vehicle_state",
        "orin_state": "/hil/compare/orin/vehicle_state",
        "orin_control": "/hil/compare/orin/control_cmd",
        "orin_diag": "/hil/compare/orin/diag_snapshot",
    }
    for kind, topic in expected.items():
        vals = samples.get(kind, [])
        ts = times(vals)
        rate = "无数据"
        if len(ts) >= 2 and ts[-1] > ts[0]:
            rate = f"{(len(vals) - 1) / (ts[-1] - ts[0]):.1f} Hz"
        status = "OK" if vals else "MISSING"
        first = f"{ts[0]:.6f}" if ts else "-"
        last = f"{ts[-1]:.6f}" if ts else "-"
        print(f"  {status:<8} {kind:<14} count={len(vals):>6} rate={rate:<10} first={first} last={last}")
    other_channels = sorted(set(channels.values()) - set(expected.values()))
    if other_channels:
        print("  其他通道:")
        for topic in other_channels:
            print(f"    {topic}")
    print()

    print("=== 单端数据范围 ===")
    for label, vals in (("Docker vehicle_state", docker), ("Orin vehicle_state", orin)):
        print(f"  {label}: {len(vals)} 条")
        print_stat_row("v", stats(collect_series(vals, "v")), "m/s")
        print_stat_row("s", stats(collect_series(vals, "s")), "m")
        print_stat_row("waypoint_index", stats(collect_series(vals, "waypoint_index")), "", 0)
        length, max_step, bbox = path_length(vals)
        if length is not None:
            print(f"  xy路径长度={length:.3f} m, bbox对角线={bbox:.3f} m, 最大相邻点距离={max_step:.3f} m")
        print()

    print("=== Orin 控制与诊断 ===")
    print(f"  control_cmd: {len(control)} 条")
    print_stat_row("accel", stats(collect_series(control, "accel")), "m/s^2")
    print_stat_row("steer", stats(collect_series(control, "steer")), "rad")
    gear = stats([fnum(unwrap(s.data.get("gear"))) for s in control])
    if gear.get("count", 0):
        print(f"  gear: min={gear['min']:.0f} max={gear['max']:.0f} mean={gear['mean']:.2f}")
    print(f"  diag_snapshot: {len(diag)} 条")
    if diag:
        lifecycle = {}
        map_ready = 0
        pose_ready = 0
        point_counts = []
        for sample in diag:
            name = str(sample.data.get("lifecycle_name", sample.data.get("lifecycle", "UNKNOWN")))
            lifecycle[name] = lifecycle.get(name, 0) + 1
            map_ready += bool(unwrap(sample.data.get("map_ready")))
            pose_ready += bool(unwrap(sample.data.get("pose_ready")))
            pc = fnum(unwrap(sample.data.get("local_point_count")))
            if pc is not None:
                point_counts.append(pc)
        print("  lifecycle: " + ", ".join(f"{k}={v}" for k, v in sorted(lifecycle.items())))
        print(f"  map_ready/pose_ready: {map_ready}/{len(diag)} / {pose_ready}/{len(diag)}")
        print_stat_row("lookahead_distance", stats(collect_series(diag, "lookahead_distance")), "m")
        print_stat_row("target_speed", stats(collect_series(diag, "target_speed")), "m/s")
        print_stat_row("target_curvature", stats(collect_series(diag, "target_curvature")), "1/m")
        print_stat_row("target_radius", stats(collect_series(diag, "target_radius")), "m")
        print_stat_row("steer_angle", stats(collect_series(diag, "steer_angle", ("steer",))), "rad")
        print_stat_row("local_point_count", stats(point_counts), "", 0)
    print()

    print("=== Docker vs Orin 配对差异 ===")
    if not docker or not orin:
        print("  缺少 Docker/Orin vehicle_state，无法做轨迹/定位/速度/方向盘对比")
        return 2
    pairing = pair_metrics(docker, orin, max_dt)
    pairs = pairing["pairs"]
    dts = pairing["dt"]
    print(f"  配对样本: {len(pairs)} (max_dt={max_dt:.3f}s)")
    if dts:
        print(f"  配对时间差: mean={statistics.fmean(dts)*1000:.1f}ms max={max(dts)*1000:.1f}ms")
    if not pairs:
        print("  没有找到可用配对，请检查两端的 publish_time 是否在同一主机录制")
        return 2

    print("  定位/轨迹:")
    print_diff("x", metric_from_pairs(pairs, "x"), "m")
    print_diff("y", metric_from_pairs(pairs, "y"), "m")
    print_diff("theta", metric_from_pairs(pairs, "theta"), "rad")
    print_diff("s", metric_from_pairs(pairs, "s"), "m")
    print_diff("waypoint_index", metric_from_pairs(pairs, "waypoint_index"), "", 0)
    print("  车速与转向:")
    print_diff("v", metric_from_pairs(pairs, "v"), "m/s")
    print_diff("delta", metric_from_pairs(pairs, "delta", ("steer",)), "rad")
    print("  Orin控制输出:")
    ctrl_pairs = pair_metrics(orin, control, max_dt)["pairs"]
    print(f"  Orin state/control 配对样本: {len(ctrl_pairs)}")
    print_control_diff(ctrl_pairs, "accel", "m/s^2")
    print_control_diff(ctrl_pairs, "steer", "rad")
    print()

    print("=== 结论提示 ===")
    issues = []
    if not docker:
        issues.append("缺少 Docker vehicle_state")
    if not orin:
        issues.append("缺少 Orin vehicle_state")
    if not control:
        issues.append("缺少 Orin control_cmd")
    if not diag:
        issues.append("缺少 Orin diag_snapshot")
    if duration_s < 5:
        issues.append("录制时间过短，建议至少 30s")
    if not issues:
        print("  数据链路完整，可用于轨迹、定位、速度和转向差异分析。")
    else:
        for issue in issues:
            print(f"  注意: {issue}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Analyze HiL MCAP comparison data")
    ap.add_argument("mcap_file", type=Path)
    ap.add_argument("--max-dt", type=float, default=0.25, help="Max host-time delta for Docker/Orin pairing, seconds")
    ap.add_argument("--top-diag", type=int, default=5, help="Reserved for future per-window diagnostics")
    args = ap.parse_args()
    if not args.mcap_file.exists():
        print(f"错误: 文件不存在 {args.mcap_file}", file=sys.stderr)
        return 2
    return analyze(args.mcap_file, args.max_dt, args.top_diag)


if __name__ == "__main__":
    raise SystemExit(main())
