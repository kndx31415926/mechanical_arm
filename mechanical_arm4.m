function [power1_history, power2_history, power3_history, total_power_history, time_to_reach,time,speed] = mechanical_arm4(params)
    % mechanical_arm4 机械臂仿真函数
    %
    % 输入参数:
    % params - 包含所有参数的向量 (1x28)
    %          [m1, m2, m3, L1, L2, L3, damping1, damping2, damping3, ...
    %           target_angle1_deg, target_angle2_deg, target_angle3_deg, ...
    %           initial_angle1_deg, initial_angle2_deg, initial_angle3_deg, ...
    %           max_total_power, ...
    %           Kp1, Ki1, Kd1, ...  % 轴1的PID参数
    %           Kp2, Ki2, Kd2, ...  % 轴2的PID参数
    %           Kp3, Ki3, Kd3, ...  % 轴3的PID参数
    %           weight1, weight2, weight3]
    %
    % 输出参数:
    % power1_history, power2_history, power3_history, total_power_history - 各轴功率历史
    % time_to_reach - 末端执行机构到达目标范围所需的时间 (秒)
    %                 如果在最大模拟时间内未达到目标，则返回 NaN

    % 加载训练好的神经网络
    load('trained_model.mat');  % 确保 'trained_model.mat' 中包含 trainedNet, muX, sigmaX, muY, sigmaY

    if length(params) ~= 28
        error('输入参数的长度必须为28。');
    end

    % 提取参数
    m1 = params(1); 
    m2 = params(2); 
    m3 = params(3);
    L1 = 0.24; 
    L2 = 0.214; 
    L3 = 0.324; 
    
    % 初始角速度
    initial_dq1 = 0; 
    initial_dq2 = 0; 
    initial_dq3 = 0; 
    
    % 阻尼系数
    damping1 = params(7); 
    damping2 = params(8); 
    damping3 = params(9); 
    
    % 目标角度（度）
    target_angle1_deg = params(10); 
    target_angle2_deg = params(11); 
    target_angle3_deg = params(12);
    
    % 初始角度（度）
    initial_angle1_deg = 0;
    initial_angle2_deg = 0;
    initial_angle3_deg = 0;
    
    % 最大总功率
    max_total_power =  params(16);
    
    % PID参数
    Kp1 = params(17); 
    Ki1 = params(18); 
    Kd1 = params(19);
    
    Kp2 = params(20); 
    Ki2 = params(21); 
    Kd2 = params(22);
    
    Kp3 = params(23); 
    Ki3 = params(24); 
    Kd3 = params(25);
    
    % 原本由params(26:28)提取的weight在此不再使用，这里会由神经网络预测
    % weight1 = params(26); 
    % weight2 = params(27); 
    % weight3 = params(28); 

    g = 9.81;
    radius = 0.2; 
    time_to_reach = NaN; 
    reached_target = false;

    % 将角度从度转弧度
    target_angle1 = deg2rad(target_angle1_deg);
    target_angle2 = deg2rad(target_angle2_deg);
    target_angle3 = deg2rad(target_angle3_deg);

    initial_angle1 = deg2rad(initial_angle1_deg);
    initial_angle2 = deg2rad(initial_angle2_deg);
    initial_angle3 = deg2rad(initial_angle3_deg);

    t_final = 3;
    dt = 0.002;
    t = 0:dt:t_final;

    q = [initial_angle1; initial_angle2; initial_angle3];
    dq = [initial_dq1; initial_dq2; initial_dq3];

    torque = [0;0;0];

    error1_sum = 0; 
    error2_sum = 0; 
    error3_sum = 0;
    error1_prev = 0; 
    error2_prev = 0; 
    error3_prev = 0;

    x3 = zeros(size(t)); 
    y3 = zeros(size(t)); 

    q_history = zeros(3, length(t));
    q_history(:,1) = q;

    x0 = 0; y0 = 0;
    x1_target = x0 + L1 * cos(target_angle1);
    y1_target = y0 + L1 * sin(target_angle1);
    x2_target = x1_target + L2 * cos(target_angle1 + target_angle2);
    y2_target = y1_target + L2 * sin(target_angle1 + target_angle2);
    x3_target = x2_target + L3 * cos(target_angle1 + target_angle2 + target_angle3);
    y3_target = y2_target + L3 * sin(target_angle1 + target_angle2 + target_angle3);

    power1_history = zeros(size(t));
    power2_history = zeros(size(t));
    power3_history = zeros(size(t));
    total_power_history = zeros(size(t));

    % --- 新增部分：初始化用于记录关节1和关节2位置的数组 ---
    x1_plot = zeros(size(t));
    y1_plot = zeros(size(t));
    x2_plot = zeros(size(t));
    y2_plot = zeros(size(t));
    % --- 新增部分结束 ---

    % 初始化关节位置
    x1_plot(1) = x0 + L1 * cos(q(1));
    y1_plot(1) = y0 + L1 * sin(q(1));
    x2_plot(1) = x1_plot(1) + L2 * cos(q(1) + q(2));
    y2_plot(1) = y1_plot(1) + L2 * sin(q(1) + q(2));
    x3(1) = x2_plot(1) + L3 * cos(q(1) + q(2) + q(3));
    y3(1) = y2_plot(1) + L3 * sin(q(1) + q(2) + q(3));
    % -------------------------------------------

    % --- 新增部分：初始化用于存储末端执行器速度的数组 ---
    end_effector_velocity_x = zeros(size(t));
    end_effector_velocity_y = zeros(size(t));
    end_effector_speed = zeros(size(t));
    % --- 新增部分结束 ---

    for i = 2:length(t)
        theta1_curr = q(1);
        theta2_curr = q(2);
        theta3_curr = q(3);

        % PID误差计算
        error1 = target_angle1 - theta1_curr;
        error2 = target_angle2 - theta2_curr;
        error3 = target_angle3 - theta3_curr;

        error1_sum = error1_sum + error1 * dt;
        error2_sum = error2_sum + error2 * dt;
        error3_sum = error3_sum + error3 * dt;

        error1_diff = (error1 - error1_prev) / dt;
        error2_diff = (error2 - error2_prev) / dt;
        error3_diff = (error3 - error3_prev) / dt;

        error1_prev = error1;
        error2_prev = error2;
        error3_prev = error3;

        tau_pid = [Kp1*error1 + Ki1*error1_sum + Kd1*error1_diff;
                   Kp2*error2 + Ki2*error2_sum + Kd2*error2_diff;
                   Kp3*error3 + Ki3*error3_sum + Kd3*error3_diff];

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

        power_unlimited = [tau_pid(1)*omega1_nonzero;
                           tau_pid(2)*omega2_nonzero;
                           tau_pid(3)*omega3_nonzero];

        total_power = sum(abs(power_unlimited));

        % 使用神经网络预测权重
        % 构建输入向量
        input = [params(1:3), dq', params(7:12), theta1_curr, theta2_curr, theta3_curr, params(16:25)];

        % 对输入进行标准化
        current_input_normalized = (input - muX) ./ sigmaX;
        current_input_normalized = current_input_normalized(:)';  % 确保是行向量

        % 使用训练好的神经网络进行预测
        predicted_output_normalized = predict(trainedNet, current_input_normalized);

        % 反标准化输出
        predicted_output = predicted_output_normalized .* sigmaY + muY;

        % 获取预测的权重
        weight1 = predicted_output(1);
        weight2 = predicted_output(2);
        weight3 = predicted_output(3);

        max_power1 = weight1 * max_total_power;
        max_power2 = weight2 * max_total_power;
        max_power3 = weight3 * max_total_power;

        power_limited = [max(min(power_unlimited(1), max_power1), -max_power1);
                         max(min(power_unlimited(2), max_power2), -max_power2);
                         max(min(power_unlimited(3), max_power3), -max_power3)];

        tau_control = [power_limited(1)/omega1_nonzero;
                       power_limited(2)/omega2_nonzero;
                       power_limited(3)/omega3_nonzero];

        power1_history(i) = tau_control(1)*dq(1);
        power2_history(i) = tau_control(2)*dq(2);
        power3_history(i) = tau_control(3)*dq(3);
        total_power_history(i) = abs(power1_history(i)) + abs(power2_history(i)) + abs(power3_history(i));

        [Mq, Cq, Gq] = computeDynamics(m1,m2,m3,L1,L2,L3,g,q,dq);

        D = diag([damping1, damping2, damping3]);

        ddq = Mq \ (tau_control - Cq*dq - Gq - D*dq);

        dq = dq + ddq * dt;
        q = q + dq * dt;

        q_history(:,i) = q;

        % 计算关节位置
        x1 = x0 + L1*cos(q(1));
        y1 = y0 + L1*sin(q(1));
        x2 = x1 + L2*cos(q(1)+q(2));
        y2 = y1 + L2*sin(q(1)+q(2));
        x3(i) = x2 + L3*cos(q(1)+q(2)+q(3));
        y3(i) = y2 + L3*sin(q(1)+q(2)+q(3));

        % 记录关节位置
        x1_plot(i) = x1;
        y1_plot(i) = y1;
        x2_plot(i) = x2;
        y2_plot(i) = y2;

        % --- 新增部分：计算并存储末端执行器的速度 ---
        % 计算雅可比矩阵
        J = computeJacobian(q, L1, L2, L3);
        
        % 计算末端执行器的速度
        v = J * dq;
        end_effector_velocity_x(i) = v(1);
        end_effector_velocity_y(i) = v(2);
        end_effector_speed(i) = norm(v);
        % --- 新增部分结束 ---

        % 检查是否到达目标
        distance = sqrt((x3(i) - x3_target)^2 + (y3(i) - y3_target)^2);
        if distance <= radius && ~reached_target
            time_to_reach = t(i);
            reached_target = true;
            break;
        end
    end

    % --- 新增部分：确定绘图的终止索引 ---
    if reached_target
        plot_end = i; % 到达目标时的索引
    else
        plot_end = length(t); % 未到达目标时，绘制全部数据
    end
    % ---------------------------------------------

    % --- 原有部分：绘制轨迹 ---
    figure;
    hold on;

    % 绘制关节1的轨迹
    plot(x1_plot(1:plot_end), y1_plot(1:plot_end), 'r-', 'LineWidth', 2, 'DisplayName', 'Joint 1 Trajectory');

    % 绘制关节2的轨迹
    plot(x2_plot(1:plot_end), y2_plot(1:plot_end), 'g-', 'LineWidth', 2, 'DisplayName', 'Joint 2 Trajectory');

    % 绘制末端执行器的轨迹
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
    title('NN Joint');
    grid on;
    legend('show');
    axis equal; % 保持坐标轴比例一致
    hold off;
    drawnow;
    % -------------------------------------------

    % --- 新增部分：绘制末端执行器速度变化图 ---
    figure;
    hold on;

    % 绘制速度大小
    plot(t(1:plot_end), end_effector_speed(1:plot_end), 'k-', 'LineWidth', 2, 'DisplayName', 'Speed');
    time=t(1:plot_end);
    speed= end_effector_speed(1:plot_end);
    % 设置图形属性
    xlabel('时间 (秒)');
    ylabel('速度 (m/s)');
    title('末端执行器NN速度变化图');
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
