function predictMissingValues()
    % predict_all_vectors.m
    % 对 MechanicalArmParams 中所有向量的前25维进行预测，并保存预测结果到新的文件

    % 加载训练好的模型和标准化参数
    load('trained_model.mat');  % 加载训练好的模型和标准化参数
    load('C:\Users\kndx9\OneDrive\Desktop\MechanicalArmParams.mat');  % 加载原始数据

    % 获取数据集中的所有输入向量（params_matrix）
    X_all = params_matrix(:, 1:25);  % 提取前25个特征作为输入
    num_samples = size(X_all, 1);  % 数据集的样本数

    % 对所有数据进行标准化
    X_all_normalized = (X_all - muX) ./ sigmaX;  % 标准化

    % 使用训练好的网络进行批量预测
    % 传递标准化后的数据：确保输入是 [N, 25] 的格式
    predicted_output_normalized = predict(trainedNet, X_all_normalized);  % 输入的格式是 [N, 25]

    % 反标准化预测结果
    predicted_output = predicted_output_normalized .* sigmaY + muY;

    % 将预测结果放到原始数据的后面
    params_matrix_back = [params_matrix, predicted_output];  % 将预测结果与原始数据合并

    % 保存预测结果到新的文件
    save('C:\Users\kndx9\Desktop\MechanicalArmParamsBack.mat', 'params_matrix_back');
end
