classdef QuadrupedRobot
    % 四足机器人类定义
    
    properties
        params              % 机器人参数
        foot_positions      % 足端位置
        joint_angles        % 关节角度
        joint_velocities    % 关节速度
        joint_torques       % 关节扭矩
    end
    
    methods
        function obj = QuadrupedRobot(params)
            % 构造函数
            obj.params = params;
            obj.foot_positions = struct();
            obj.joint_angles = struct();
            obj.joint_velocities = struct();
            obj.joint_torques = struct();
        end
        
        function foot_pos = forward_kinematics(obj, leg_name, theta1, theta2, theta3)
            % 正向运动学：根据关节角度计算足端位置
            % theta1: 髋关节角 (rad)
            % theta2: 膝关节角 (rad)
            % theta3: 踝关节角 (rad)
            
            l1 = obj.params.leg_l1;
            l2 = obj.params.leg_l2;
            l3 = obj.params.leg_l3;
            
            % 正向运动学计算
            x = l1*cos(theta1) + l2*cos(theta1+theta2) + l3*cos(theta1+theta2+theta3);
            y = l1*sin(theta1) + l2*sin(theta1+theta2) + l3*sin(theta1+theta2+theta3);
            z = 0;  % 2D运动
            
            foot_pos = [x, y, z];
        end
        
        function [theta1, theta2, theta3] = inverse_kinematics(obj, leg_name, target_pos)
            % 逆向运动学：根据目标位置计算关节角度
            
            x = target_pos(1);
            y = target_pos(2);
            
            l1 = obj.params.leg_l1;
            l2 = obj.params.leg_l2;
            l3 = obj.params.leg_l3;
            
            % 使用数值方法求解逆运动学
            options = optimoptions('fmincon', 'Display', 'off');
            initial_guess = [0, -pi/4, pi/4];
            
            fun = @(theta) norm(obj.forward_kinematics(leg_name, theta(1), theta(2), theta(3)) - [x, y, 0]);
            
            [angles, ~] = fmincon(fun, initial_guess, [], [], [], [], [-pi, -pi, -pi], [pi, pi, pi], [], options);
            
            theta1 = angles(1);
            theta2 = angles(2);
            theta3 = angles(3);
        end
        
        function J = compute_jacobian(obj, leg_name, theta1, theta2, theta3)
            % 计算雅可比矩阵
            
            l1 = obj.params.leg_l1;
            l2 = obj.params.leg_l2;
            l3 = obj.params.leg_l3;
            
            dh = 1e-6;
            
            % 数值微分计算雅可比矩阵
            J = zeros(2, 3);
            
            pos0 = obj.forward_kinematics(leg_name, theta1, theta2, theta3);
            
            for i = 1:3
                theta_plus = [theta1, theta2, theta3];
                theta_plus(i) = theta_plus(i) + dh;
                pos_plus = obj.forward_kinematics(leg_name, theta_plus(1), theta_plus(2), theta_plus(3));
                J(:, i) = (pos_plus(1:2) - pos0(1:2)) / dh;
            end
        end
        
        function display_info(obj)
            % 显示机器人信息
            fprintf('\n=== 四足爬行机器人信息 ===\n');
            fprintf('身体质量: %.2f kg\n', obj.params.body_mass);
            fprintf('负载质量: %.2f kg\n', obj.params.payload_mass);
            fprintf('总质量: %.2f kg\n', obj.params.body_mass + obj.params.payload_mass);
            fprintf('腿长: L1=%.2f, L2=%.2f, L3=%.2f (m)\n', ...
                obj.params.leg_l1, obj.params.leg_l2, obj.params.leg_l3);
            fprintf('最大步长: %.2f m\n', obj.params.step_length);
            fprintf('========================\n\n');
        end
    end
end
