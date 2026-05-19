function params = robot_parameters()
% 四足机器人参数配置
% Robot Parameters Configuration for Quadruped Robot

% === 机器人主体参数 ===
params.body_length = 0.4;      % 身体长度 (m)
params.body_width = 0.2;       % 身体宽度 (m)
params.body_height = 0.1;      % 身体高度 (m)
params.body_mass = 5.0;        % 身体质量 (kg)

% === 足部参数 (每足3个DOF) ===
params.leg_l1 = 0.15;          % 第一段长度 (m)
params.leg_l2 = 0.15;          % 第二段长度 (m)
params.leg_l3 = 0.10;          % 第三段长度 (m)
params.leg_mass = 0.5;         % 每条腿的质量 (kg)

% === 足位置 (相对于身体中心) ===
% FL: Front-Left, FR: Front-Right, RL: Rear-Left, RR: Rear-Right
params.foot_pos = struct();
params.foot_pos.FL = [-params.body_length/2,  params.body_width/2,  0];
params.foot_pos.FR = [-params.body_length/2, -params.body_width/2,  0];
params.foot_pos.RL = [ params.body_length/2,  params.body_width/2,  0];
params.foot_pos.RR = [ params.body_length/2, -params.body_width/2,  0];

% === 步态参数 ===
params.gait_cycle = 1.0;       % 步态周期 (s)
params.step_length = 0.15;     % 步长 (m)
params.step_height = 0.05;     % 抬脚高度 (m)
params.walking_speed = 0.15;   % 行走速度 (m/s)

% === 负载参数 ===
params.payload_mass = 2.0;     % 负载质量 (kg)
params.payload_position = [0, 0, 0.05];  % 负载位置 (相对身体中心)

% === 动力学参数 ===
params.gravity = 9.81;         % 重力加速度 (m/s^2)
params.joint_friction = 0.05;  % 关节摩擦系数
params.max_joint_torque = 10;  % 最大关节扭矩 (Nm)

end
