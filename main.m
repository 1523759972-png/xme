clear; clc; close all;

% ================================================================
% 四足爬行机器人仿真系统 (Quadruped Robot Simulation System)
% ================================================================
% 功能：
% 1. 建立四足机器人运动学模型 (每足3个自由度)
% 2. 步态规划与轨迹生成
% 3. 动力学计算与负载分析
% 4. 实时3D动画显示
% 5. 关节力/扭矩分析
%
% 作者: 机器人仿真系统
% 日期: 2026
% ================================================================

fprintf('\n');
fprintf('='*80);
fprintf('\n');
fprintf('      四足爬行机器人仿真系统启动\n');
fprintf('      Quadruped Robot Simulation System\n');
fprintf('\n');
fprintf('='*80);
fprintf('\n\n');

% === 第一步：加载机器人参数 ===
fprintf('步骤 1: 加载机器人参数...\n');
params = robot_parameters();

% === 第二步：创建机器人对象 ===
fprintf('步骤 2: 初始化机器人模型...\n');
robot = QuadrupedRobot(params);
robot.display_info();

% === 第三步：选择步态类型 ===
fprintf('步骤 3: 选择步态类型\n');
fprintf('  [1] 对角线步态 (Trotting) - 推荐\n');
fprintf('  [2] 行走步态 (Walking)\n');
fprintf('  [3] 跳跃步态 (Gallop)\n');

% 默认选择对角线步态
gait_choice = 1;

switch gait_choice
    case 1
        gait_type = 'trotting';
        fprintf('选择: 对角线步态 (Trotting)\n\n');
    case 2
        gait_type = 'walking';
        fprintf('选择: 行走步态 (Walking)\n\n');
    case 3
        gait_type = 'gallop';
        fprintf('选择: 跳跃步态 (Gallop)\n\n');
    otherwise
        gait_type = 'trotting';
end

% === 第四步：生成轨迹 ===
fprintf('步骤 4: 生成步态轨迹 (3个周期)...\n');
num_cycles = 3;
[joint_angles, foot_trajectories, time_vector] = ...
    trajectory_generator(robot, gait_type, num_cycles);
fprintf('  轨迹点数: %d\n', length(time_vector));
fprintf('  仿真时间: %.2f 秒\n\n', time_vector(end));

% === 第五步：动力学与负载分析 ===
fprintf('步骤 5: 计算动力学和负载分析...\n');
[joint_forces, joint_torques, stress] = ...
    load_analysis(robot, joint_angles, foot_trajectories, time_vector);
fprintf('  关节力计算完成\n');
fprintf('  关节扭矩计算完成\n');
fprintf('  轴承应力计算完成\n\n');

% === 第六步：输出分析结果 ===
fprintf('步骤 6: 分析结果统计\n');
fprintf('\n--- 关节扭矩统计 ---\n');
legs = {'FL', 'FR', 'RL', 'RR'};
for i = 1:4
    leg = legs{i};
    max_torque = max(max(abs(joint_torques.(leg))));
    mean_torque = mean(mean(abs(joint_torques.(leg))));
    fprintf('%s: 最大扭矩 = %.2f Nm, 平均扭矩 = %.2f Nm\n', ...
        leg, max_torque, mean_torque);
end

fprintf('\n--- 关节力统计 ---\n');
for i = 1:4
    leg = legs{i};
    max_force = max(max(joint_forces.(leg)));
    mean_force = mean(mean(joint_forces.(leg)));
    fprintf('%s: 最大力 = %.2f N, 平均力 = %.2f N\n', ...
        leg, max_force, mean_force);
end

fprintf('\n');

% === 第七步：绘制分析图表 ===
fprintf('步骤 7: 绘制分析图表...\n');
plot_joint_forces(joint_forces, joint_torques, time_vector);
fprintf('  关节力/扭矩图表已生成\n\n');

% === 第八步：运行动画 ===
fprintf('步骤 8: 启动3D机器人动画...\n');
fprintf('  窗口关闭后继续\n\n');
animate_robot(robot, joint_angles, foot_trajectories, time_vector, false);

% === 完成 ===
fprintf('='*80);
fprintf('\n');
fprintf('仿真完成！\n');
fprintf('\n');
fprintf('关键数据说明：\n');
fprintf('  - 关节力: 各关节承受的轴向力 (N)\n');
fprintf('  - 关节扭矩: 各关节需要输出的转矩 (Nm)\n');
fprintf('  - 足端轨迹: 足在空间中的运动路径\n');
fprintf('\n');
fprintf('='*80);
fprintf('\n\n');

% === 可选：保存数据 ===
fprintf('是否保存仿真数据? (y/n): ');
save_data = input('', 's');

if strcmpi(save_data, 'y')
    save('quadruped_simulation_data.mat', 'joint_angles', 'joint_forces', ...
        'joint_torques', 'foot_trajectories', 'time_vector', 'params');
    fprintf('数据已保存为: quadruped_simulation_data.mat\n');
end

fprintf('\n程序执行完毕！\n\n');
