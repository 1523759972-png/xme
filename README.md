# 四足爬行机器人仿真系统 (Quadruped Robot Simulation)

## 项目概述
本项目为四足爬行机器人的MATLAB仿真系统，包含运动学模型、步态规划、动力学仿真和可视化。

## 项目要求
- ✅ 建立4足机器人运动学模型（每足≥3个自由度）
- ✅ 完成步态仿真：抬起→空中移动→着地→地面移动
- ✅ 研究机器人步态并实现至少一种步态
- ✅ 负载分析：各关节力/扭矩输出
- ✅ 可视化动画展示

## 目录结构
```
xme/
├── README.md
├── main.m                          # 主程序入口
├── kinematics/
│   ├── QuadrupedRobot.m           # 四足机器人类定义
│   ├── forward_kinematics.m       # 正向运动学
│   └── inverse_kinematics.m       # 逆向运动学
├── gait/
│   ├── gait_planner.m             # 步态规划器
│   ├── trotting_gait.m            # 对角线步态
│   └── trajectory_generator.m     # 轨迹生成器
├── dynamics/
│   ├── dynamics_solver.m          # 动力学求解器
│   └── load_analysis.m            # 负载分析
├── visualization/
│   ├── animate_robot.m            # 动画函数
│   └── plot_joint_forces.m        # 力/扭矩绘图
└── configs/
    └── robot_parameters.m         # 机器人参数配置
```

## 快速开始
1. 运行 `main.m` 启动仿真
2. 选择步态类型（对角线步态、横向步态等）
3. 查看动画和力/扭矩分析结果

## 功能特性
- 3+ DOF足部设计
- 多种步态支持
- 实时动力学计算
- 负载承载能力分析
- 关节力矩输出
- 实时3D可视化
