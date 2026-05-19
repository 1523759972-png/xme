function animate_robot(robot, joint_angles, foot_trajectories, time_vector, save_video)
% 动画显示四足机器人运动
% 输入：
%   robot: QuadrupedRobot对象
%   joint_angles: 关节角度
%   foot_trajectories: 足端轨迹
%   time_vector: 时间向量
%   save_video: 是否保存视频

if nargin < 5
    save_video = false;
end

params = robot.params;
legs = {'FL', 'FR', 'RL', 'RR'};
colors = [1 0 0; 0 1 0; 0 0 1; 1 1 0];  % 红、绿、蓝、黄

% 创建图形
fig = figure('Position', [100, 100, 1200, 600]);

% 3D视图
ax1 = subplot(1, 2, 1);
hold on;
grid on;
axis equal;
xlim([-0.3, 0.3]);
ylim([-0.3, 0.3]);
zlim([-0.3, 0.3]);
xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
title('四足机器人运动仿真 (3D视图)');
view(45, 30);

% 侧视图
ax2 = subplot(1, 2, 2);
hold on;
grid on;
axis equal;
xlim([-0.3, 0.3]);
ylim([-0.3, 0.3]);
xlabel('X (m)');
ylabel('Z (m)');
title('侧视图 (X-Z平面)');

% 初始化图形对象
leg_lines = struct();
foot_points = struct();
body_line = [];

for i = 1:4
    leg = legs{i};
    leg_lines.(leg) = plot3(ax1, [], [], [], 'Color', colors(i, :), 'LineWidth', 2);
    foot_points.(leg) = scatter3(ax1, 0, 0, 0, 100, colors(i, :), 'filled');
end

% 身体中心
body_point = scatter3(ax1, 0, 0, 0.1, 200, [0.5 0.5 0.5], 'filled');

% 视频保存器
if save_video
    writerObj = VideoWriter('quadruped_robot_animation.avi');
    writerObj.FrameRate = 10;
    open(writerObj);
end

% === 动画循环 ===
for t_idx = 1:min(length(time_vector), 300)  % 限制帧数以提高速度
    t = time_vector(t_idx);
    
    % 清空旧的线
    for i = 1:4
        leg = legs{i};
        delete(leg_lines.(leg));
        delete(foot_points.(leg));
    end
    delete(body_line);
    
    % === 绘制机器人 ===
    body_center = [0, 0, 0.1];
    
    for i = 1:4
        leg = legs{i};
        theta1 = joint_angles.(leg)(t_idx, 1);
        theta2 = joint_angles.(leg)(t_idx, 2);
        theta3 = joint_angles.(leg)(t_idx, 3);
        
        l1 = params.leg_l1;
        l2 = params.leg_l2;
        l3 = params.leg_l3;
        
        % 计算关节位置
        % 髋关节位置
        hip_pos = params.foot_pos.(leg) + body_center;
        
        % 膝关节位置
        knee_pos = hip_pos + [l1*cos(theta1), 0, -l1*sin(theta1)];
        
        % 踝关节位置  
        ankle_pos = knee_pos + [l2*cos(theta1+theta2), 0, -l2*sin(theta1+theta2)];
        
        % 足端位置
        foot_pos = ankle_pos + [l3*cos(theta1+theta2+theta3), 0, -l3*sin(theta1+theta2+theta3)];
        
        % 绘制腿部
        x_coords = [hip_pos(1), knee_pos(1), ankle_pos(1), foot_pos(1)];
        y_coords = [hip_pos(2), knee_pos(2), ankle_pos(2), foot_pos(2)];
        z_coords = [hip_pos(3), knee_pos(3), ankle_pos(3), foot_pos(3)];
        
        leg_lines.(leg) = plot3(ax1, x_coords, y_coords, z_coords, ...
            'Color', colors(i, :), 'LineWidth', 3, 'Marker', 'o', 'MarkerSize', 5);
        
        % 足端点
        foot_points.(leg) = scatter3(ax1, foot_pos(1), foot_pos(2), foot_pos(3), ...
            100, colors(i, :), 'filled');
    end
    
    % 身体
    body_line = scatter3(ax1, body_center(1), body_center(2), body_center(3), ...
        200, [0.5 0.5 0.5], 'filled');
    
    % 更新侧视图
    cla(ax2);
    hold(ax2, 'on');
    grid(ax2, 'on');
    axis(ax2, 'equal');
    xlim(ax2, [-0.3, 0.3]);
    ylim(ax2, [-0.3, 0.3]);
    
    for i = 1:4
        leg = legs{i};
        theta1 = joint_angles.(leg)(t_idx, 1);
        theta2 = joint_angles.(leg)(t_idx, 2);
        theta3 = joint_angles.(leg)(t_idx, 3);
        
        hip_x = params.foot_pos.(leg)(1);
        knee_x = hip_x + params.leg_l1*cos(theta1);
        ankle_x = knee_x + params.leg_l2*cos(theta1+theta2);
        foot_x = ankle_x + params.leg_l3*cos(theta1+theta2+theta3);
        
        hip_z = 0.1;
        knee_z = hip_z - params.leg_l1*sin(theta1);
        ankle_z = knee_z - params.leg_l2*sin(theta1+theta2);
        foot_z = ankle_z - params.leg_l3*sin(theta1+theta2+theta3);
        
        plot(ax2, [hip_x, knee_x, ankle_x, foot_x], [hip_z, knee_z, ankle_z, foot_z], ...
            'Color', colors(i, :), 'LineWidth', 2.5);
    end
    
    title(ax1, sprintf('四足机器人运动仿真 - 时间: %.2f s', t));
    
    drawnow;
    
    if save_video
        frame = getframe(fig);
        writeVideo(writerObj, frame);
    end
end

if save_video
    close(writerObj);
    fprintf('视频已保存: quadruped_robot_animation.avi\n');
end

end
