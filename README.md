# UUV 仿真系统

基于多波束前视声呐的 UUV 环境感知和概率栅格建图研究

## 项目简介

本项目实现了一个完整的水下无人航行器（UUV）仿真系统，包括：

- 🌊 完整的 UUV 水下仿真环境（Gazebo）
- 📡 多波束前视声呐系统（4800条射线，120m探测距离）
- 🗺️ 实时 3D 环境建图（OctoMap 概率栅格）
- 🛤️ 双层割草机覆盖路径规划
- 🚧 基于人工势场法（APF）的局部避障
- 🎮 PID 解耦控制系统
- 🏔️ 海底地形和障碍物环境

## 系统架构

```
轨迹生成器 → APF局部规划器 → 跟踪控制器 → UUV仿真器
                    ↑                              ↓
              声呐传感器 ← ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ┘
                    ↓
              建图节点 → RViz可视化
```

## 技术创新

1. **斜下潜过渡轨迹设计**：解决垂直下潜导致的俯仰角过大问题
2. **APF与PID融合策略**：深度控制权分离，避免控制冲突
3. **海底过滤策略**：下潜时智能忽略海底，避免误判
4. **速度保障机制**：确保升降舵效果，解决过渡段上浮问题

## 快速开始

### 依赖安装

```bash
sudo apt-get update
sudo apt-get install \
  ros-noetic-gazebo-ros \
  ros-noetic-gazebo-plugins \
  ros-noetic-octomap \
  ros-noetic-octomap-msgs \
  ros-noetic-octomap-ros \
  ros-noetic-pcl-ros \
  ros-noetic-pcl-conversions
```

### 编译

```bash
cd ~/ros_ws
catkin_make
source devel/setup.bash
```

### 运行

```bash
# 终端1：启动仿真（包括APF避障）
roslaunch uuv_simulator dual_layer_with_apf.launch

# 终端2：启动建图
roslaunch uuv_simulator mapping.launch

# 终端3：启动可视化
roslaunch uuv_simulator uuv_rviz.launch
```

## 性能指标

| 指标 | 数值 |
|------|------|
| 深度控制精度 | ±0.5m |
| 航向控制精度 | ±5° |
| 路径跟踪误差 | <3m |
| 避障成功率 | >95% |
| CPU占用 | 20-30% |

## 文档

- [项目完整文档](项目完整文档.md)
- [第三章撰写指南](给Gemini的第三章Prompt模板.md)

## 项目结构

```
uuv_simulator/
├── src/                    # 源代码
├── urdf/                   # 机器人模型
├── config/                 # 配置文件
├── launch/                 # 启动文件
├── worlds/                 # Gazebo世界
└── models/                 # 3D模型
```

## 许可证

MIT License

## 作者

UUV仿真项目组

## 致谢

感谢所有为本项目做出贡献的开发者。
