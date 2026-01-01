#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
海底地形生成脚本 - 为 uuv_simulator 项目生成起伏的海底地形
生成的 STL 文件可被 Gazebo 加载
"""

import numpy as np
import sys
import os

try:
    from stl import mesh
except ImportError:
    print("错误: 需要安装 numpy-stl 库")
    print("请运行: pip install numpy-stl")
    sys.exit(1)

# ==================== 环境参数配置 ====================
# 海底环境: 100m × 100m × 50m
# 水平范围: X=[0, 100], Y=[0, 100]
# 深度范围: Z=[0, -50]（水面到海底）
# 扫描区域: X=[10, 70], Y=[5, 85] (留出5米边界)

MAP_WIDTH = 100.0   # X 方向范围: [0, 100]
MAP_HEIGHT = 100.0  # Y 方向范围: [0, 100]
MAP_ORIGIN_X = 0.0
MAP_ORIGIN_Y = 0.0

# 海底基准深度（相对于世界坐标系 z=0 的水面）
# 第一层15m，第二层35m，海底基准设为45m，留出10m余量
SEAFLOOR_BASE_Z = -45.0

# 网格分辨率（米）- 影响 STL 文件大小和精度
MESH_RESOLUTION = 2.0  # 2米一个网格点，平衡精度和文件大小

# ==================== 高斯地形参数 ====================
# 调整地形特征，避开扫描路径
# 新扫描路径: X=[10, 70], Y=[5, 85]
# 5条扫描线: X=10, 25, 40, 55, 70
GAUSSIAN_FEATURES = [
    # (中心X, 中心Y, 高度, 坡度sigma)
    # 在扫描区域外放置较大的地形特征
    (5.0, 50.0,   5.0, 12.0),    # 海山 1: 左侧边界外
    (80.0, 45.0,  4.5, 11.0),    # 海山 2: 右侧边界外
    (40.0, 92.0, -3.0, 10.0),    # 海沟 1: 上方边界外
    (5.0, 5.0,    3.5, 8.0),     # 海山 3: 左下角
    (85.0, 85.0,  4.0, 9.0),     # 海山 4: 右上角
    (90.0, 10.0,  3.0, 8.0),     # 海山 5: 右下角
    
    # 在扫描区域内放置较小的起伏（避开第一条扫描线X=10）
    (35.0, 40.0,  1.5, 7.0),     # 小凸起 1: 第2-3条线之间
    (50.0, 60.0, -1.0, 6.0),     # 小凹陷 1: 第3-4条线之间
    (60.0, 20.0,  1.2, 6.5),     # 小凸起 2: 第4-5条线之间
]


def gaussian_2d(x, y, center_x, center_y, height, sigma):
    """计算二维高斯函数值"""
    dx = x - center_x
    dy = y - center_y
    distance_sq = dx * dx + dy * dy
    return height * np.exp(-distance_sq / (2.0 * sigma * sigma))


def compute_seafloor_height(x, y):
    """计算给定 (x, y) 位置的海底高度"""
    z = SEAFLOOR_BASE_Z
    
    # 叠加所有高斯特征
    for center_x, center_y, height, sigma in GAUSSIAN_FEATURES:
        z += gaussian_2d(x, y, center_x, center_y, height, sigma)
    
    return z


def generate_seafloor_mesh():
    """生成海底地形的三角网格"""
    print("开始生成海底地形网格...")
    
    # 生成网格点
    x_points = int(MAP_WIDTH / MESH_RESOLUTION) + 1
    y_points = int(MAP_HEIGHT / MESH_RESOLUTION) + 1
    
    print(f"  网格分辨率: {MESH_RESOLUTION}m")
    print(f"  网格尺寸: {x_points} x {y_points} = {x_points * y_points} 个顶点")
    
    # 创建网格坐标
    x = np.linspace(MAP_ORIGIN_X, MAP_ORIGIN_X + MAP_WIDTH, x_points)
    y = np.linspace(MAP_ORIGIN_Y, MAP_ORIGIN_Y + MAP_HEIGHT, y_points)
    X, Y = np.meshgrid(x, y)
    
    # 计算每个网格点的高度
    print("  计算高度值...")
    Z = np.zeros_like(X)
    for i in range(x_points):
        for j in range(y_points):
            Z[j, i] = compute_seafloor_height(X[j, i], Y[j, i])
    
    print(f"  高度范围: [{np.min(Z):.2f}, {np.max(Z):.2f}] 米")
    
    # 生成三角形面片
    print("  生成三角形面片...")
    num_triangles = 2 * (x_points - 1) * (y_points - 1)
    seafloor_mesh = mesh.Mesh(np.zeros(num_triangles, dtype=mesh.Mesh.dtype))
    
    triangle_index = 0
    for i in range(x_points - 1):
        for j in range(y_points - 1):
            # 当前网格单元的四个顶点
            v0 = [X[j, i],     Y[j, i],     Z[j, i]]
            v1 = [X[j, i+1],   Y[j, i+1],   Z[j, i+1]]
            v2 = [X[j+1, i],   Y[j+1, i],   Z[j+1, i]]
            v3 = [X[j+1, i+1], Y[j+1, i+1], Z[j+1, i+1]]
            
            # 第一个三角形: v0-v1-v2
            seafloor_mesh.vectors[triangle_index] = [v0, v1, v2]
            triangle_index += 1
            
            # 第二个三角形: v1-v3-v2
            seafloor_mesh.vectors[triangle_index] = [v1, v3, v2]
            triangle_index += 1
    
    print(f"  生成了 {num_triangles} 个三角形")
    
    return seafloor_mesh


def save_stl(mesh_obj, output_path):
    """保存网格为 STL 文件"""
    print(f"\n保存 STL 文件到: {output_path}")
    mesh_obj.save(output_path)
    
    # 计算文件大小
    file_size = os.path.getsize(output_path)
    print(f"  文件大小: {file_size / 1024:.2f} KB")
    print("✓ STL 文件生成成功！")


def print_summary():
    """打印配置摘要"""
    print("=" * 60)
    print("海底地形生成配置摘要 - uuv_simulator")
    print("=" * 60)
    print(f"环境尺寸: 100m × 100m × 50m")
    print(f"地图范围: X=[{MAP_ORIGIN_X}, {MAP_ORIGIN_X + MAP_WIDTH}], "
          f"Y=[{MAP_ORIGIN_Y}, {MAP_ORIGIN_Y + MAP_HEIGHT}]")
    print(f"深度范围: Z=[0, -50] 米")
    print(f"基准深度: {SEAFLOOR_BASE_Z} 米")
    print(f"网格分辨率: {MESH_RESOLUTION} 米")
    print(f"\n扫描区域参考: X=[10, 70], Y=[5, 85]")
    print(f"扫描线位置: X=10, 25, 40, 55, 70 (5条线)")
    print(f"第一层深度: 15m, 第二层深度: 35m")
    print(f"\n高斯地形特征 ({len(GAUSSIAN_FEATURES)} 个):")
    for i, (cx, cy, h, sigma) in enumerate(GAUSSIAN_FEATURES, 1):
        feature_type = "海山" if h > 0 else "海沟"
        in_scan_area = (10 <= cx <= 70) and (5 <= cy <= 85)
        location = "扫描区域内" if in_scan_area else "扫描区域外"
        print(f"  {i}. {feature_type}: 中心({cx}, {cy}), "
              f"高度{h:+.1f}m, 坡度σ={sigma} [{location}]")
    print("=" * 60 + "\n")


if __name__ == "__main__":
    # 打印配置信息
    print_summary()
    
    # 确定输出路径
    script_dir = os.path.dirname(os.path.abspath(__file__))
    package_root = os.path.dirname(script_dir)
    output_dir = os.path.join(package_root, "models", "seafloor")
    
    # 创建输出目录
    os.makedirs(output_dir, exist_ok=True)
    
    output_file = os.path.join(output_dir, "custom_seafloor.stl")
    
    # 生成网格
    seafloor_mesh = generate_seafloor_mesh()
    
    # 保存文件
    save_stl(seafloor_mesh, output_file)
    
    print("\n" + "=" * 60)
    print("下一步操作:")
    print("=" * 60)
    print("1. 运行: python3 generate_seafloor.py")
    print("2. 检查生成的 STL 文件: models/seafloor/custom_seafloor.stl")
    print("3. 启动仿真: roslaunch uuv_simulator dual_layer_with_obstacles.launch")
    print("=" * 60)
