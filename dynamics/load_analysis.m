function [joint_forces, joint_torques, stress] = load_analysis(robot, joint_angles, foot_trajectories, time_vector)
% 负载分析：计算关节力、扭矩和应力
% 输入：
%   robot: QuadrupedRobot对象
%   joint_angles: 关节角度
%   foot_trajectories: 足端轨迹
%   time_vector: 时间向量
% 输出：
%   joint_forces: 关节力 (N)
%   joint_torques: 关节扭矩 (Nm)
%   stress: 轴承应力 (MPa)

params = robot.params;
num_steps = length(time_vector);
legs = {'FL', 'FR', 'RL', 'RR'};

% 初始化
joint_forces = struct();
joint_torques = struct();

for i = 1:4
    leg = legs{i};
    joint_forces.(leg) = zeros(num_steps, 3);
    joint_torques.(leg) = zeros(num_steps, 3);
end

% === 质量分布 ===
body_mass = params.body_mass;
payload_mass = params.payload_mass;
total_mass = body_mass + payload_mass;
mass_per_leg = (total_mass / 4);  % 假设均匀分布

gravity = params.gravity;
l1 = params.leg_l1;
l2 = params.leg_l2;
l3 = params.leg_l3;

% === 计算支撑腿数量和负载分布 ===
for t_idx = 1:num_steps
    % 统计支撑相腿数
    stance_legs = 0;
    
    for leg_idx = 1:4
        leg = legs{leg_idx};
        z_pos = foot_trajectories.(leg)(t_idx, 3);
        
        % 如果足接地 (z = 0 或接近0)
        if abs(z_pos) < 0.01
            stance_legs = stance_legs + 1;
        end
    end
    
    if stance_legs == 0
        stance_legs = 1;  % 至少一条腿支撑
    end
    
    % === 计算每条腿的支撑力 ===
    for leg_idx = 1:4
        leg = legs{leg_idx};
        z_pos = foot_trajectories.(leg)(t_idx, 3);
        
        % 判断是否为支撑相
        if abs(z_pos) < 0.01  % 接地
            % 承载身体和负载的重量
            vertical_force = (total_mass / stance_legs) * gravity;
        else
            vertical_force = 0;  % 摆动相无支撑力
        end
        
        % 计算关节力（竖直方向为主）
        theta1 = joint_angles.(leg)(t_idx, 1);
        theta2 = joint_angles.(leg)(t_idx, 2);
        theta3 = joint_angles.(leg)(t_idx, 3);
        
        % 足端竖直力
        F_z = vertical_force;
        F_x = 0.1 * vertical_force * sin(theta1);  % 前后分量
        F_y = 0;  % 侧向分量
        
        % 关节力 (沿链式传递)
        joint_forces.(leg)(t_idx, 1) = sqrt(F_x^2 + F_z^2);  % 髋关节
        joint_forces.(leg)(t_idx, 2) = F_z * cos(theta2);     % 膝关节
        joint_forces.(leg)(t_idx, 3) = F_z;                    % 踝关节
        
        % === 计算关节扭矩 ===
        % 力矩 = 力 × 力臂
        % 髋关节扭矩
        torque1 = F_z * l2 * cos(theta2) + F_z * l3 * cos(theta2 + theta3);
        
        % 膝关节扭矩
        torque2 = F_z * l3 * cos(theta3);
        
        % 踝关节扭矩
        torque3 = F_z * 0.05;  % 小力臂
        
        joint_torques.(leg)(t_idx, :) = [torque1, torque2, torque3];
    end
end

% === 计算轴承应力 ===
% 假设轴承直径为10mm，计算接触应力
bearing_diameter = 0.01;  % 10mm
bearing_width = 0.008;    % 8mm
bearing_area = pi * bearing_diameter * bearing_width;

stress = struct();
for i = 1:4
    leg = legs{i};
    % 应力 = 力 / 面积 (Pa -> MPa)
    stress.(leg) = joint_forces.(leg) / bearing_area * 1e-6;
end

end
