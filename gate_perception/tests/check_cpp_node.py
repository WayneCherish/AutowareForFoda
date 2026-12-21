#!/usr/bin/env python3
"""验证 C++ 节点的动态维度读取逻辑（静态检查，不编译）"""
import re

cpp_path = '/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/src/gate_detector_trt_node.cpp'

print(f"检查 C++ 节点: {cpp_path}")

with open(cpp_path, 'r') as f:
    content = f.read()

checks = {
    '动态读取 num_classes': r'num_classes_\s*=\s*rows\s*-\s*4',
    '动态读取 num_anchors': r'num_anchors_\s*=\s*cols',
    '动态分配输出缓冲': r'cudaMalloc\(&output_buf_,\s*output_elems_',
    'parse_class_name 函数': r'void\s+parse_class_name',
    'class_names 参数': r'declare_parameter.*class_names',
    '按 gate_id 分组状态机': r'gates_\[gate_id\]|gates_\.find\(gate_id\)',
}

print("\n关键改动验证:")
for name, pattern in checks.items():
    if re.search(pattern, content):
        print(f"  ✓ {name}")
    else:
        print(f"  ✗ {name} (未找到)")

# 检查是否还有硬编码的 6 或 8400
hardcoded = re.findall(r'\b6\s*\*\s*8400\b|\bcudaMalloc\(&output_buf_,\s*6\s*\*', content)
if hardcoded:
    print(f"\n✗ 警告: 发现硬编码的 6*8400: {hardcoded}")
else:
    print("\n✓ 无硬编码的类数/锚点数")

print("\n✓ C++ 节点静态检查完成")
