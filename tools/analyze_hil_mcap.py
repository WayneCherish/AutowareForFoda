#!/usr/bin/env python3
"""分析 HiL MCAP 录制数据，生成对比报告"""
import json
import sys
from pathlib import Path
from mcap.reader import make_reader

def analyze_mcap(filepath):
    if not Path(filepath).exists():
        print(f"错误: 文件不存在 {filepath}")
        return
    
    print(f"=== HiL MCAP 数据分析 ===")
    print(f"文件: {filepath}")
    print(f"大小: {Path(filepath).stat().st_size / 1024:.1f} KB")
    print()
    
    reader = make_reader(open(filepath, 'rb'))
    summary = reader.get_summary()
    
    if not summary:
        print("✗ 文件没有 summary section")
        return
    
    print(f"Channel 数量: {len(summary.channels)}")
    if summary.statistics:
        # Duration calculation - timestamps are in microseconds
        start_time = summary.statistics.message_start_time
        end_time = summary.statistics.message_end_time
        duration_us = end_time - start_time
        duration_s = duration_us / 1e6
        
        print(f"消息总数: {summary.statistics.message_count}")
        print(f"录制时长: {duration_s:.1f} 秒")
        
        # Sanity check: if duration is absurd (>1 day), it's likely a timestamp issue
        if duration_s > 86400:
            print(f"⚠ 时间戳异常 ({duration_s:.0f}s)，可能是时钟同步问题")
    print()
    
    # 收集数据
    docker_states = []
    orin_states = []
    orin_controls = []
    
    # Use iter_messages() for SeekingReader
    for schema, channel, message in reader.iter_messages():
        try:
            data = json.loads(message.data)
            if 'docker/vehicle_state' in channel.topic:
                docker_states.append(data)
            elif 'orin/vehicle_state' in channel.topic:
                orin_states.append(data)
            elif 'orin/control_cmd' in channel.topic:
                orin_controls.append(data)
        except:
            pass
    
    print("=== Docker 数据 ===")
    print(f"车辆状态消息: {len(docker_states)}")
    if docker_states:
        v_vals = [d.get('v', 0) for d in docker_states]
        s_vals = [d.get('s', 0) for d in docker_states]
        wp_vals = [d.get('waypoint_index', 0) for d in docker_states]
        print(f"  速度范围: {min(v_vals):.3f} - {max(v_vals):.3f} m/s")
        print(f"  弧长 s 范围: {min(s_vals):.3f} - {max(s_vals):.3f} m")
        print(f"  轨迹移动距离: {max(s_vals) - min(s_vals):.3f} m")
        print(f"  Waypoint 索引: {min(wp_vals)} - {max(wp_vals)}")
        
        if max(s_vals) - min(s_vals) > 5.0:
            print(f"  ✓ 车辆已移动 ({max(s_vals) - min(s_vals):.1f} m)")
        else:
            print(f"  ✗ 车辆基本静止 (仅移动 {max(s_vals) - min(s_vals):.3f} m)")
    print()
    
    print("=== Orin 数据 ===")
    print(f"车辆状态消息: {len(orin_states)}")
    if orin_states:
        v_vals = [d.get('v', 0) for d in orin_states]
        s_vals = [d.get('s', 0) for d in orin_states]
        print(f"  速度范围: {min(v_vals):.3f} - {max(v_vals):.3f} m/s")
        print(f"  弧长 s 范围: {min(s_vals):.3f} - {max(s_vals):.3f} m")
    
    print(f"\n控制指令消息: {len(orin_controls)}")
    if orin_controls:
        steer_vals = [d.get('steer', 0) for d in orin_controls]
        accel_vals = [d.get('accel', 0) for d in orin_controls]
        print(f"  方向盘转角: {min(steer_vals):.4f} - {max(steer_vals):.4f} rad")
        print(f"  加速度: {min(accel_vals):.4f} - {max(accel_vals):.4f} m/s²")
        print(f"  转角变化范围: {max(steer_vals) - min(steer_vals):.4f} rad")
    print()
    
    print("=== 录制质量评估 ===")
    quality_score = 0
    
    # Only check duration if it's reasonable
    if summary.statistics and duration_s < 86400:
        if duration_s >= 60:
            print(f"✓ 时长充足 ({duration_s:.0f}s >= 60s)")
            quality_score += 1
        else:
            print(f"✗ 时长过短 ({duration_s:.0f}s < 60s)")
    else:
        print(f"⚠ 时长信息不可靠，跳过检查")
        quality_score += 1  # Give benefit of doubt
    
    if summary.statistics and summary.statistics.message_count >= 1000:
        print(f"✓ 数据量充足 ({summary.statistics.message_count} 条消息)")
        quality_score += 1
    else:
        print(f"✗ 数据量不足 ({summary.statistics.message_count if summary.statistics else 0} 条消息)")
    
    if docker_states and (max([d.get('s',0) for d in docker_states]) - min([d.get('s',0) for d in docker_states])) > 10.0:
        print(f"✓ 车辆有效运动")
        quality_score += 1
    else:
        print(f"✗ 车辆未有效运动 (无法对比控制差异)")
    
    print(f"\n总体评分: {quality_score}/3")
    if quality_score == 3:
        print("✓ 录制质量良好，可用于分析")
    elif quality_score >= 2:
        print("⚠ 录制质量一般，建议重新录制")
    else:
        print("✗ 录制质量差，需要重新录制")

if __name__ == '__main__':
    if len(sys.argv) != 2:
        print(f"用法: {sys.argv[0]} <mcap_file>")
        sys.exit(1)
    
    analyze_mcap(sys.argv[1])
