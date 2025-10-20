function [power1_history, power2_history, power3_history, total_power_history, time_to_reach,time,speed] = mechanical_arm2(params)
    % mechanical_arm2 函数使用了更复杂的动力学模型（M, C, G）
    % params结构如前所述 (1x28)
    
    % 提取参数
    if length(params) ~= 28
        error('输入参数的长度必须为28。');
    end

    % 提取质量参数
    m1 = params(1); 
    m2 = params(2); 
    m3 = params(3);

    % 固定连杆长度
    L1 = 0.24; 
    L2 = 0.214; 
    L3 = 0.324;  

    % 初始角速度（根据您的需求，这里设为0）
    initial_dq1 = 0; 
    initial_dq2 = 0; 
    initial_dq3 = 0; 

    % 提取阻尼系数
    damping1 = params(7); 
    damping2 = params(8); 
    damping3 = params(9); 

    % 提取目标角度（度）
    target_angle1_deg = params(10); 
    target_angle2_deg = params(11); 
    target_angle3_deg = params(12);

    % 提取最大总功率
    max_total_power = params(16);

    % 提取PID参数
    Kp1 = params(17); Ki1 = params(18); Kd1 = params(19);
    Kp2 = params(20); Ki2 = params(21); Kd2 = params(22);
    Kp3 = params(23); Ki3 = params(24); Kd3 = params(25);

    g = 9.81;
    radius = 0.2; % 目标范围半径(m)
    time_to_reach = NaN; 
    reached_target = false;

    % 将角度从度数转化为弧度
    target_angle1 = deg2rad(target_angle1_deg);
    target_angle2 = deg2rad(target_angle2_deg);
    target_angle3 = deg2rad(target_angle3_deg);

    theta1 = deg2rad(0); % 初始角度1（度转弧度）
    theta2 = deg2rad(0); % 初始角度2（度转弧度）
    theta3 = deg2rad(0); % 初始角度3（度转弧度）

    t_final = 5; % (秒)
    dt = 0.002;   % (秒)
    t = 0:dt:t_final;

    % 初始化状态量数组
    theta1_all = zeros(size(t));
    theta2_all = zeros(size(t));
    theta3_all = zeros(size(t));
    omega1 = zeros(size(t)); 
    omega2 = zeros(size(t)); 
    omega3 = zeros(size(t));

    theta1_all(1) = theta1;
    theta2_all(1) = theta2;
    theta3_all(1) = theta3;

    % 初始化其他记录变量
    power1_history = zeros(size(t));
    power2_history = zeros(size(t));
    power3_history = zeros(size(t));
    total_power_history = zeros(size(t)); 
    error1_sum = 0; 
    error2_sum = 0; 
    error3_sum = 0;
    error1_prev = 0; 
    error2_prev = 0; 
    error3_prev = 0;

    % 为三个关节点的轨迹预留存储（关节1点、关节2点、末端点）
    x1 = zeros(size(t)); 
    y1 = zeros(size(t));
    x2 = zeros(size(t)); 
    y2 = zeros(size(t));
    x3 = zeros(size(t)); 
    y3 = zeros(size(t));

    % --- 新增部分：初始化用于存储末端执行器速度的数组 ---
    end_effector_velocity_x = zeros(size(t));
    end_effector_velocity_y = zeros(size(t));
    end_effector_speed = zeros(size(t));
    % --- 新增部分结束 ---

    % 目标末端位置
    x0 = 0; y0 = 0;
    x1_target = x0 + L1 * cos(target_angle1);
    y1_target = y0 + L1 * sin(target_angle1);
    x2_target = x1_target + L2 * cos(target_angle1 + target_angle2);
    y2_target = y1_target + L2 * sin(target_angle1 + target_angle2);
    x3_target = x2_target + L3 * cos(target_angle1 + target_angle2 + target_angle3);
    y3_target = y2_target + L3 * sin(target_angle1 + target_angle2 + target_angle3);

    % 阻尼矩阵
    D = diag([damping1, damping2, damping3]);
    omega1(1) = initial_dq1;
    omega2(1) = initial_dq2;
    omega3(1) = initial_dq3;

    % 初始关节位置
    x1(1) = L1 * cos(theta1_all(1));
    y1(1) = L1 * sin(theta1_all(1));

    x2(1) = x1(1) + L2 * cos(theta1_all(1) + theta2_all(1));
    y2(1) = y1(1) + L2 * sin(theta1_all(1) + theta2_all(1));

    x3(1) = x2(1) + L3 * cos(theta1_all(1) + theta2_all(1) + theta3_all(1));
    y3(1) = y2(1) + L3 * sin(theta1_all(1) + theta2_all(1) + theta3_all(1));

    % --- 新增部分：计算并存储末端执行器的初始速度 ---
    % 计算雅可比矩阵
    J = computeJacobian([theta1_all(1); theta2_all(1); theta3_all(1)], L1, L2, L3);
    
    % 计算末端执行器的速度
    v = J * [omega1(1); omega2(1); omega3(1)];
    end_effector_velocity_x(1) = v(1);
    end_effector_velocity_y(1) = v(2);
    end_effector_speed(1) = norm(v);
    % --- 新增部分结束 ---

    % 仿真循环
    for i = 2:length(t)
        % 当前关节角度和角速度
        q = [theta1_all(i-1); theta2_all(i-1); theta3_all(i-1)];
        dq = [omega1(i-1); omega2(i-1); omega3(i-1)];

        % PID误差计算
        error1 = target_angle1 - q(1);
        error2 = target_angle2 - q(2);
        error3 = target_angle3 - q(3);

        error1_sum = error1_sum + error1 * dt;
        error2_sum = error2_sum + error2 * dt;
        error3_sum = error3_sum + error3 * dt;

        error1_diff = (error1 - error1_prev) / dt;
        error2_diff = (error2 - error2_prev) / dt;
        error3_diff = (error3 - error3_prev) / dt;

        error1_prev = error1;
        error2_prev = error2;
        error3_prev = error3;

        % PID控制输出（未限制扭矩）
        torque1_unlimited = Kp1 * error1 + Ki1 * error1_sum + Kd1 * error1_diff;
        torque2_unlimited = Kp2 * error2 + Ki2 * error2_sum + Kd2 * error2_diff;
        torque3_unlimited = Kp3 * error3 + Ki3 * error3_sum + Kd3 * error3_diff;

        % 防止除以零
        omega1_nonzero = dq(1); 
        if omega1_nonzero == 0
            omega1_nonzero = 0.001; 
        end
        omega2_nonzero = dq(2); 
        if omega2_nonzero == 0
            omega2_nonzero = 0.001; 
        end
        omega3_nonzero = dq(3); 
        if omega3_nonzero == 0
            omega3_nonzero = 0.001; 
        end

        % 未受限功率
        power1_unlimited = torque1_unlimited * omega1_nonzero;
        power2_unlimited = torque2_unlimited * omega2_nonzero;
        power3_unlimited = torque3_unlimited * omega3_nonzero;

        % 最大功率限制
        total_power = abs(power1_unlimited) + abs(power2_unlimited) + abs(power3_unlimited);
        if total_power > max_total_power
            scale_factor = max_total_power / total_power;
            power1_unlimited = power1_unlimited * scale_factor;
            power2_unlimited = power2_unlimited * scale_factor;
            power3_unlimited = power3_unlimited * scale_factor;
        end

        % 限制功率
        power1_limited = max(min(power1_unlimited, max_total_power), -max_total_power);
        power2_limited = max(min(power2_unlimited, max_total_power), -max_total_power);
        power3_limited = max(min(power3_unlimited, max_total_power), -max_total_power);

        % 根据功率得到最终扭矩
        tau_control = [power1_limited / omega1_nonzero; 
                       power2_limited / omega2_nonzero; 
                       power3_limited / omega3_nonzero];

        % 存储实际功率
        power1_history(i) = tau_control(1) * dq(1);
        power2_history(i) = tau_control(2) * dq(2);
        power3_history(i) = tau_control(3) * dq(3);
        total_power_history(i) = abs(power1_history(i)) + abs(power2_history(i)) + abs(power3_history(i));

        % 使用复杂动力学模型计算 M(q), C(q,dq), G(q)
        [Mq, Cq, Gq] = computeDynamics(m1, m2, m3, L1, L2, L3, g, q, dq);

        % 计算关节加速度 ddq
        % M(q)*ddq = tau_control - C(q,dq)*dq - G(q) - D*dq
        ddq = Mq \ (tau_control - Cq * dq - Gq - D * dq);

        % 更新角速度和角度
        dq_new = dq + ddq * dt;
        q_new = q + dq * dt;

        omega1(i) = dq_new(1);
        omega2(i) = dq_new(2);
        omega3(i) = dq_new(3);
        theta1_all(i) = q_new(1);
        theta2_all(i) = q_new(2);
        theta3_all(i) = q_new(3);

        % 更新三个关节点的位置
        x1(i) = L1 * cos(theta1_all(i));
        y1(i) = L1 * sin(theta1_all(i));

        x2(i) = x1(i) + L2 * cos(theta1_all(i) + theta2_all(i));
        y2(i) = y1(i) + L2 * sin(theta1_all(i) + theta2_all(i));

        x3(i) = x2(i) + L3 * cos(theta1_all(i) + theta2_all(i) + theta3_all(i));
        y3(i) = y2(i) + L3 * sin(theta1_all(i) + theta2_all(i) + theta3_all(i));

        % --- 新增部分：计算并存储末端执行器的速度 ---
        % 计算雅可比矩阵
        J = computeJacobian(q_new, L1, L2, L3);
        
        % 计算末端执行器的速度
        v = J * dq_new;
        end_effector_velocity_x(i) = v(1);
        end_effector_velocity_y(i) = v(2);
        end_effector_speed(i) = norm(v);
        % --- 新增部分结束 ---

        % 判断是否到达目标
        distance = sqrt((x3(i) - x3_target)^2 + (y3(i) - y3_target)^2);
        if ~reached_target && distance <= radius
            reached_target = true;
            time_to_reach = t(i);
            break; % 退出循环
        end
    end

    % 确定绘图的终止索引
    if reached_target
        plot_end = i; % 到达目标时的索引
    else
        plot_end = length(t); % 未到达目标时，绘制全部数据
    end

    % 仿真结束后绘制三个关节点以及末端执行器运动轨迹
    figure(3); % 指定图形窗口编号
    hold on;

    % 绘制实际轨迹，只绘制有效数据范围
    plot(x1(1:plot_end), y1(1:plot_end), 'r-', 'LineWidth', 2, 'DisplayName', 'Joint 1 Trajectory');
    plot(x2(1:plot_end), y2(1:plot_end), 'g-', 'LineWidth', 2, 'DisplayName', 'Joint 2 Trajectory');
    plot(x3(1:plot_end), y3(1:plot_end), 'b-', 'LineWidth', 2, 'DisplayName', 'End Effector Trajectory');

    % 绘制目标位置的关节点
    plot(x1_target, y1_target, 'r*', 'MarkerSize', 10, 'DisplayName', 'Target Joint 1');
    plot(x2_target, y2_target, 'g*', 'MarkerSize', 10, 'DisplayName', 'Target Joint 2');
    plot(x3_target, y3_target, 'b*', 'MarkerSize', 10, 'DisplayName', 'Target End Effector');

    % 绘制目标连杆（使用虚线）
    plot([x0, x1_target], [y0, y1_target], 'r--', 'LineWidth', 1, 'HandleVisibility', 'off');
    plot([x1_target, x2_target], [y1_target, y2_target], 'g--', 'LineWidth', 1, 'HandleVisibility', 'off');
    plot([x2_target, x3_target], [y2_target, y3_target], 'b--', 'LineWidth', 1, 'HandleVisibility', 'off');

    % 标记目标末端执行器位置
    plot(x3_target, y3_target, 'ro', 'MarkerFaceColor', 'r', 'DisplayName', 'Target Position');

    % 设置图形属性
    xlabel('X position (m)');
    ylabel('Y position (m)');
    title('Trajectory of Each Joint and the End Effector');
    grid on;
    legend('show');
    axis equal; % 保持坐标轴比例一致
    hold off;
    drawnow;

    % --- 新增部分：绘制末端执行器速度变化图 ---
    figure;
    hold on;

    % 绘制速度大小
    plot(t(1:plot_end), end_effector_speed(1:plot_end), 'k-', 'LineWidth', 2, 'DisplayName', 'Speed');
    time=t(1:plot_end);
    speed=end_effector_speed(1:plot_end);
    % 设置图形属性
    xlabel('时间 (秒)');
    ylabel('速度 (m/s)');
    title('末端执行器速度变化图');
    legend('show');
    grid on;
    hold off;
    drawnow;
    % -------------------------------------------

    if ~isnan(time_to_reach)
        fprintf('末端执行机构在 %.3f 秒时到达目标范围。\n', time_to_reach);
    else
        fprintf('在最大模拟时间内末端执行机构未能到达目标范围。\n');
    end
end

% --- 新增部分：辅助函数，计算雅可比矩阵 ---
function J = computeJacobian(q, L1, L2, L3)
    theta1 = q(1);
    theta2 = q(2);
    theta3 = q(3);
    
    J11 = -L1*sin(theta1) - L2*sin(theta1 + theta2) - L3*sin(theta1 + theta2 + theta3);
    J12 = -L2*sin(theta1 + theta2) - L3*sin(theta1 + theta2 + theta3);
    J13 = -L3*sin(theta1 + theta2 + theta3);
    
    J21 = L1*cos(theta1) + L2*cos(theta1 + theta2) + L3*cos(theta1 + theta2 + theta3);
    J22 = L2*cos(theta1 + theta2) + L3*cos(theta1 + theta2 + theta3);
    J23 = L3*cos(theta1 + theta2 + theta3);
    
    J = [J11, J12, J13;
         J21, J22, J23];
end
% --- 新增部分结束 ---
