function train_model()

% 加载数据
load('C:\Users\kndx9\Desktop\MechanicalArmParams.mat');  % 数据路径

% 数据变量名为 params_matrix
X = params_matrix(:, 1:25);  % 输入数据（前25列）
y = params_matrix(:, 26:29);  % 输出数据（后4列）

% 数据标准化
[X, muX, sigmaX] = zscore(X);  % 对输入进行标准化
[y, muY, sigmaY] = zscore(y);  % 对输出进行标准化

% 修复标准化的潜在问题（避免标准差为0）
sigmaX(sigmaX < 1e-6) = 1e-6;
sigmaY(sigmaY < 1e-6) = 1e-6;

% 数据集划分
num_samples = size(X, 1);
rng(42);  % 设置随机种子
shuffled_indices = randperm(num_samples);

% 数据集比例
train_ratio = 0.7;
val_ratio = 0.15;

% 计算每部分数据的样本数
num_train = round(train_ratio * num_samples);
num_val = round(val_ratio * num_samples);

% 划分数据
train_indices = shuffled_indices(1:num_train);
val_indices = shuffled_indices(num_train+1:num_train+num_val);
test_indices = shuffled_indices(num_train+num_val+1:end);

X_train = X(train_indices, :);
y_train = y(train_indices, :);

X_val = X(val_indices, :);
y_val = y(val_indices, :);

X_test = X(test_indices, :);
y_test = y(test_indices, :);

% 定义网络结构
layers = [
    featureInputLayer(25, 'Normalization', 'none')  % 输入层
    fullyConnectedLayer(64)                        % 第一隐藏层
    reluLayer                                      % ReLU 激活函数
    fullyConnectedLayer(128)                       % 第二隐藏层
    reluLayer                                      % ReLU 激活函数
    fullyConnectedLayer(4)                         % 输出层（与目标值维度一致）
    regressionLayer                                % 回归层
];

% 定义训练选项
options = trainingOptions('adam', ...              % Adam优化器
    'MaxEpochs', 200, ...                          % 最大训练轮次
    'InitialLearnRate', 0.0001, ...                 % 初始学习率
    'ValidationData', {X_val, y_val}, ...          % 验证集
    'ValidationFrequency', 30, ...                 % 每30步验证一次
    'MiniBatchSize', 16, ...                       % 批量大小
    'Plots', 'training-progress', ...              % 显示训练进度
    'Verbose', true);                              % 显示详细训练信息

% 训练网络
trainedNet = trainNetwork(X_train, y_train, layers, options);

% 在测试集上评估
y_test_pred = predict(trainedNet, X_test);

% 反标准化测试集预测结果
y_test_pred = bsxfun(@times, y_test_pred, sigmaY) + muY;  % 反标准化预测数据
y_test = bsxfun(@times, y_test, sigmaY) + muY;            % 反标准化真实数据

% 计算均方误差（MSE）
mse_test = mean((y_test_pred - y_test).^2);
disp(['Test MSE: ', num2str(mse_test)]);

% 保存训练好的模型和标准化参数
save('trained_model.mat', 'trainedNet', 'muX', 'sigmaX', 'muY', 'sigmaY');
disp('Model and normalization parameters saved.');
end
