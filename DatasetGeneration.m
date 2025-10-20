function DatasetGeneration(params)
    % 优化机械臂参数并将结果追加到文本文件和保存到 MAT 文件中

    % 调用优化函数获取最优参数和达到时间
    [x_optimal, time_to_reach] = optimizemechanicalarm(params);

    % 检查优化结果是否有效
    if isempty(x_optimal) || isempty(time_to_reach) || isnan(time_to_reach)
        warning('无法到达。');
        return;
    end

    % 构建新的参数向量，去除原参数的最后三个元素并添加优化结果
    new_params = [params(1:end-3), x_optimal, time_to_reach];

    % 定义输出文件的完整路径
    base_filename = 'MechanicalArmParams';
    output_mat = fullfile('C:', 'Users', 'kndx9', 'Desktop', [base_filename, '.mat']);

    % 将新的参数向量保存到 MAT 文件中
    save_vector_to_mat(new_params, output_mat);

end

function save_vector_to_mat(vector, filename)
    % 将向量追加到指定的 MAT 文件中

    if isfile(filename)
        % 如果 MAT 文件存在，加载现有数据
        data = load(filename);
        if isfield(data, 'params_matrix')
            params_matrix = data.params_matrix;
        else
            params_matrix = [];
        end
    else
        % 如果 MAT 文件不存在，初始化空矩阵
        params_matrix = [];
    end

    % 将新的向量作为一行追加到矩阵中
    params_matrix = [params_matrix; vector];

    % 保存更新后的矩阵到 MAT 文件中，使用 -v7.3
    save(filename, 'params_matrix', '-v7.3');
end
