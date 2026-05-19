function plot_joint_forces(joint_forces, joint_torques, time_vector)
% 绘制关节力和扭矩分析图
% 输入：
%   joint_forces: 关节力
%   joint_torques: 关节扭矩
%   time_vector: 时间向量

legs = {'FL', 'FR', 'RL', 'RR'};
joint_names = {'髋关节 (Hip)', '膝关节 (Knee)', '踝关节 (Ankle)'};

fig = figure('Position', [100, 100, 1200, 800]);

% === 绘制关节力 ===
for leg_idx = 1:4
    leg = legs{leg_idx};
    
    for joint_idx = 1:3
        subplot(4, 3, (leg_idx-1)*3 + joint_idx);
        
        forces = joint_forces.(leg)(:, joint_idx);
        plot(time_vector, forces, 'LineWidth', 1.5);
        grid on;
        xlabel('时间 (s)');
        ylabel('力 (N)');
        title(sprintf('%s - %s', leg, joint_names{joint_idx}));
    end
end

fig2 = figure('Position', [100, 100, 1200, 800]);

% === 绘制关节扭矩 ===
for leg_idx = 1:4
    leg = legs{leg_idx};
    
    for joint_idx = 1:3
        subplot(4, 3, (leg_idx-1)*3 + joint_idx);
        
        torques = joint_torques.(leg)(:, joint_idx);
        plot(time_vector, torques, 'LineWidth', 1.5, 'Color', 'red');
        grid on;
        xlabel('时间 (s)');
        ylabel('扭矩 (Nm)');
        title(sprintf('%s - %s', leg, joint_names{joint_idx}));
    end
end

end
