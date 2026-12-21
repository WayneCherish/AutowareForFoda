#!/usr/bin/env python3
"""验证 gate_detector_node.py 语法和依赖（不运行推理）"""
import ast
import sys

node_path = '/home/wayne/.cache/awtest/ws/autoware/src/local-rtk/gate_perception/scripts/gate_detector_node.py'

print(f"检查节点语法: {node_path}")

with open(node_path, 'r') as f:
    source = f.read()

# 1. 语法检查
try:
    ast.parse(source)
    print("✓ Python 语法正确")
except SyntaxError as e:
    print(f"✗ 语法错误: {e}")
    sys.exit(1)

# 2. 提取导入语句
tree = ast.parse(source)
imports = []
for node in ast.walk(tree):
    if isinstance(node, ast.Import):
        for alias in node.names:
            imports.append(alias.name)
    elif isinstance(node, ast.ImportFrom):
        if node.module:
            imports.append(node.module)

print(f"\n导入的模块 ({len(imports)}):")
for imp in sorted(set(imports)):
    print(f"  - {imp}")

# 3. 检查关键类/函数
print("\n关键定义:")
for node in ast.walk(tree):
    if isinstance(node, ast.ClassDef):
        print(f"  class {node.name}")
    elif isinstance(node, ast.FunctionDef) and not node.name.startswith('_'):
        print(f"  def {node.name}()")

print("\n✓ 节点结构验证完成")
