function [x_optimal, time_to_reach] = optimizemechanicalarm(params, num_trials)
    % optimizemechanicalarm 使用多次随机初始化的梯度下降法优化机械臂的权重参数，并计算对应的时间
    %
    % 输入:
    %   params      - 包含完整输入向量的参数，28个元素
    %                 [m1, m2, m3, L1, L2, L3, damping1, damping2, damping3, ...
    %                  target_angle1_deg, target_angle2_deg, target_angle3_deg, ...
    %                  initial_angle1_deg, initial_angle2_deg, initial_angle3_deg, ...
    %                  max_total_power, ...
    %                  Kp1, Ki1, Kd1, ...  % 轴1的PID参数
    %                  Kp2, Ki2, Kd2, ...  % 轴2的PID参数
    %                  Kp3, Ki3, Kd3, ...  % 轴3的PID参数
    %                  weight1, weight2, weight3]
    %   num_trials  - 随机初始化的试验次数（可选，默认值为10）
    %
    % 输出:
    %   x_optimal     - 优化后的三个权重变量 [weight1, weight2, weight3]
    %   time_to_reach - 优化后对应的机械臂运行时间

    % 默认试验次数为10
    if nargin < 2
        num_trials = 10;
    end

    % 前25个参数为固定参数
    fixed_params = params(1:25);      % 前25个参数为固定参数

    % 初始化最佳结果
    best_time = Inf;
    best_x = zeros(1,3);

    % 多次随机初始化的梯度下降优化
    for trial = 1:num_trials
        
        % 随机初始化权重变量，确保非负并归一化
        initial_x = rand(1,3);
        initial_x = initial_x / sum(initial_x);
        
        % 运行梯度下降优化
        [current_x, current_time] = gradientDescentOptimization(fixed_params, initial_x);
        
        % 检查是否为最佳结果
        if current_time < best_time
            best_time = current_time;
            best_x = current_x;
        end
    end

    % 返回最佳优化结果
    x_optimal = best_x;
    time_to_reach = best_time;

end

function [x_optimal, time_to_reach] = gradientDescentOptimization(fixed_params, initial_x)
    % gradientDescentOptimization 执行单次梯度下降优化
    %
    % 输入:
    %   fixed_params - 前25个固定参数
    %   initial_x    - 初始权重变量 [weight1, weight2, weight3]
    %
    % 输出:
    %   x_optimal     - 优化后的三个权重变量 [weight1, weight2, weight3]
    %   time_to_reach - 优化后对应的机械臂运行时间

    % 梯度下降参数
    learning_rate = 0.01;              % 学习率
    num_iterations = 500;              % 最大迭代次数
    tolerance = 1e-7;                  % 收敛阈值

    % 初始化变量
    x_variable = initial_x;

    % 梯度下降循环
    for iter = 1:num_iterations
        % 构建完整参数向量
        full_params = [fixed_params, x_variable];

        % 计算目标函数值 (time_to_reach)
        loss = MechanicAlarm(full_params);

        % 计算梯度
        grad = computeGradient(@(x) MechanicAlarm([fixed_params, x]), x_variable);

        % 打印调试信息（可选，注释掉以减少输出）
        % fprintf('Iteration %d, Loss: %.6f, Gradient: [%f, %f, %f]\n', ...
        %         iter, loss, grad(1), grad(2), grad(3));

        % 更新变量
        x_variable = x_variable - learning_rate * grad;

        % 保证权重非负
        x_variable = max(x_variable, 0);

        % 归一化权重，使其总和为1
        if sum(x_variable) ~= 0
            x_variable = x_variable / sum(x_variable);
        end

        % 判断是否收敛
        if norm(grad) < tolerance
            % fprintf('收敛于第 %d 次迭代。\n', iter);
            break;
        end
    end

    % 优化完成后的变量
    x_optimal = x_variable;

    % 使用优化后的完整参数重新计算目标值和时间
    full_params = [fixed_params, x_optimal];
    time_to_reach = MechanicAlarm(full_params);  % 最优目标函数值 (time_to_reach)
end

function grad = computeGradient(obj_func, x)
    % computeGradient 数值求导计算梯度
    %
    % 输入:
    %   obj_func - 目标函数句柄，接受一个向量输入并返回标量输出
    %   x        - 当前变量向量
    %
    % 输出:
    %   grad     - 变量的梯度向量

    epsilon = 1e-2; % 调整为适合黑箱的步长
    grad = zeros(size(x));
    for i = 1:length(x)
        x_plus = x;
        x_minus = x;
        x_plus(i) = x_plus(i) + epsilon;
        x_minus(i) = x_minus(i) - epsilon;
        f_plus = obj_func(x_plus);
        f_minus = obj_func(x_minus);
        grad(i) = (f_plus - f_minus) / (2 * epsilon);
    end
end
