function params_matrix = RandomNumberGeneration(n)
    % RandomNumberGeneration 随机生成多个符合特定约束的参数向量
    %
    % 输入:
    %   n - 要生成的参数向量数量（正整数）
    %
    % 输出:
    %   params_matrix - m x 28 的参数矩阵

    rng('shuffle'); 

    weights = [0.35, 0.35, 0.3]; % weight1, weight2, weight3

    % 下限和上限
    lb = [0.162, 0.184, 1, ...          % m1, m2, m3
          0, 0, 0, ...          % initial_dq1, initial_dq2, initial_dq3
          1, 1, 1, ...          % damping1, damping2, damping3
          20, 20, 20, ...       % target_angle1_deg, target_angle2_deg, target_angle3_deg
          0, 0, 0, ...          % initial_angle1_deg, initial_angle2_deg, initial_angle3_deg
          20, ...                % max_total_power
          50, 0.2, 0.1, ...     % Kp1, Ki1, Kd1
          50, 0.2, 0.1, ...     % Kp2, Ki2, Kd2
          50, 0.2, 0.1, ...     % Kp3, Ki3, Kd3
          0, 0, 0];             % weight1, weight2, weight3

    ub = [0.162, 0.184, 2, ...          % m1, m2, m3
          1, 1, 1, ...          % initial_dq1, initial_dq2, initial_dq3
          2, 2, 2, ...          % damping1, damping2, damping3
          30, 30, 60, ...       % target_angle1_deg, target_angle2_deg, target_angle3_deg
          30, 30, 60, ...       % initial_angle1_deg, initial_angle2_deg, initial_angle3_deg
          200, ...               % max_total_power
          55, 0.5, 0.2, ...     % Kp1, Ki1, Kd1
          55, 0.5, 0.2, ...     % Kp2, Ki2, Kd2
          55, 0.5, 0.2, ...     % Kp3, Ki3, Kd3
          1, 1, 1];             % weight1, weight2, weight3

    % 使用拉丁超立方采样生成样本，生成更多以补偿可能的无效数据
    lhs_samples = lhsdesign(ceil(n * 1.5), length(lb));

    % 缩放样本到指定范围
    randomized_params = lhs_samples .* (ub - lb) + lb;

    % 修正样本到指定范围
    randomized_params = min(max(randomized_params, lb), ub);

    % 创建参数矩阵
    params_matrix = [
        randomized_params(:, 1:3), ...    % m1, m2, m3
        randomized_params(:, 4:6), ...    % initial_dq1, initial_dq2, initial_dq3
        randomized_params(:, 7:9), ...    % damping1, damping2, damping3
        randomized_params(:, 10:12), ...  % target_angle1_deg, target_angle2_deg, target_angle3_deg
        randomized_params(:, 13:15), ...  % initial_angle1_deg, initial_angle2_deg, initial_angle3_deg
        randomized_params(:, 16), ...     % max_total_power
        randomized_params(:, 17:19), ...  % Kp1, Ki1, Kd1
        randomized_params(:, 20:22), ...  % Kp2, Ki2, Kd2
        randomized_params(:, 23:25), ...  % Kp3, Ki3, Kd3
        repmat(weights, size(randomized_params, 1), 1) ...  % weight1, weight2, weight3
    ];

    % 验证生成的参数是否有效(基本范围检查)
    valid_rows = validateParams(params_matrix, lb, ub);

    % 新增约束：target_angleX_deg > initial_angleX_deg
    % target_angleX在10-12列, initial_angleX在13-15列
    valid_rows = valid_rows & (params_matrix(:,10) > params_matrix(:,13)) ...
                           & (params_matrix(:,11) > params_matrix(:,14)) ...
                           & (params_matrix(:,12) > params_matrix(:,15));

    params_matrix = params_matrix(valid_rows, :);

    % 确保返回的行数为 n
    if size(params_matrix, 1) < n
        remaining = n - size(params_matrix, 1);
        additional_params = RandomNumberGeneration(remaining); % 注意函数名与定义保持一致
        params_matrix = [params_matrix; additional_params];
    elseif size(params_matrix, 1) > n
        params_matrix = params_matrix(1:n, :);
    end
end

function valid_rows = validateParams(params_matrix, lb, ub)
    % validateParams 使用给定的下限和上限对参数进行验证
    valid_rows = true(size(params_matrix, 1), 1);
    for i = 1:size(params_matrix, 2)
        valid_rows = valid_rows & (params_matrix(:, i) >= lb(i) & params_matrix(:, i) <= ub(i));
    end
end

function params_struct = paramsMatrixToStruct(params_matrix)
    % paramsMatrixToStruct 将参数矩阵转换为结构体数组
    n = size(params_matrix, 1);
    params_struct(n) = struct(); % 预分配结构体数组
    for i = 1:n
        params_struct(i).m = params_matrix(i, 1:3);
        params_struct(i).L = params_matrix(i, 4:6);
        params_struct(i).damping = params_matrix(i, 7:9);
        params_struct(i).target_angles = params_matrix(i, 10:12);
        params_struct(i).initial_angles = params_matrix(i, 13:15);
        params_struct(i).max_total_power = params_matrix(i, 16);
        params_struct(i).PID1 = params_matrix(i, 17:19);
        params_struct(i).PID2 = params_matrix(i, 20:22);
        params_struct(i).PID3 = params_matrix(i, 23:25);
        params_struct(i).weights = params_matrix(i, 26:28);  % 权重参数
    end
end

