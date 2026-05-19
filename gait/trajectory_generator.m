function [joint_angles, foot_trajectories, time_vector] = trajectory_generator(robot, gait_type, num_cycles)
% 轨迹生成器：生成足端轨迹和关节角度
% 输入：
%   robot: QuadrupedRobot对象
%   gait_type: 步态类型 ('trotting', 'walking', 'gallop')
%   num_cycles: 仿真周期数
% 输出：
%   joint_angles: 各腿的关节角度
%   foot_trajectories: 足端轨迹
%   time_vector: 时间向量

params = robot.params;
gait_cycle = params.gait_cycle;
dt = 0.01;  % 时间步长
time_vector = 0:dt:(num_cycles * gait_cycle);
num_steps = length(time_vector);

% 初始化
legs = {'FL', 'FR', 'RL', 'RR'};
joint_angles = struct();
foot_trajectories = struct();

for i = 1:4
    leg = legs{i};
    joint_angles.(leg) = zeros(num_steps, 3);
    foot_trajectories.(leg) = zeros(num_steps, 3);
end

% === 步态规划 ===
swing_duration = gait_cycle * 0.3;  % 摆动相时间
stance_duration = gait_cycle * 0.7; % 支撑相时间

swing_height = params.step_height;
step_length = params.step_length;
base_height = 0.2;  % 足的基准高度

% 对角线步态配置 (Trotting)
if strcmp(gait_type, 'trotting')
    leg_phase = struct('FL', 0.0, 'FR', 0.5, 'RL', 0.5, 'RR', 0.0);
elseif strcmp(gait_type, 'walking')
    % 行走步态
    leg_phase = struct('FL', 0.0, 'FR', 0.25, 'RL', 0.75, 'RR', 0.5);
elseif strcmp(gait_type, 'gallop')
    % 跳跃步态
    leg_phase = struct('FL', 0.0, 'FR', 0.1, 'RL', 0.5, 'RR', 0.6);
else
    leg_phase = struct('FL', 0.0, 'FR', 0.5, 'RL', 0.5, 'RR', 0.0);
end

% === 轨迹生成 ===
for t_idx = 1:num_steps
    t = time_vector(t_idx);
    cycle_time = mod(t, gait_cycle);
    phase = cycle_time / gait_cycle;
    
    for leg_idx = 1:4
        leg = legs{leg_idx};
        leg_phase_offset = leg_phase.(leg);
        
        % 计算每条腿的相位
        leg_relative_phase = mod(phase - leg_phase_offset, 1.0);
        
        % 确定摆动/支撑相
        if leg_relative_phase < 0.3  % 摆动相
            % 足端做三维轨迹：前进 + 抬起 + 下落
            s = leg_relative_phase / 0.3;  % 摆动相进度 [0, 1]
            
            % 前后位置：从后到前
            x = -step_length/2 + step_length * s;
            
            % 竖直位置：抬起高度
            z = swing_height * sin(pi * s);
            
            % 左右位置
            y = 0;
            
        else  % 支撑相
            % 足端保持在地面上进行推进
            s = (leg_relative_phase - 0.3) / 0.7;  % 支撑相进度 [0, 1]
            
            % 前后位置：从前向后
            x = step_length/2 - step_length * s;
            
            % 竖直位置：保持在基准高度
            z = 0;
            
            % 左右位置
            y = 0;
        end
        
        % 足端目标位置
        target_pos = [x, y, z];
        foot_trajectories.(leg)(t_idx, :) = target_pos;
        
        % 逆运动学求解关节角度
        try
            [theta1, theta2, theta3] = robot.inverse_kinematics(leg, target_pos + params.foot_pos.(leg));
            joint_angles.(leg)(t_idx, :) = [theta1, theta2, theta3];
        catch
            % 如果IK失败，保持上一步的角度
            if t_idx > 1
                joint_angles.(leg)(t_idx, :) = joint_angles.(leg)(t_idx-1, :);
            else
                joint_angles.(leg)(t_idx, :) = [0, -pi/4, pi/4];
            end
        end
    end
end

end
