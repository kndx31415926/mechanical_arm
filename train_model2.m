function train_model2()


% 加载数据集
load('C:\Users\kndx9\OneDrive\Desktop\MechanicalArmParams.mat');  % 更新路径

% 数据变量名为 params_matrix
X = params_matrix(:, 1:25);  % 输入数据（前22个特征）
y = params_matrix(:, 26:29);  % 输出数据（后4个值）

% 数据标准化
[X, muX, sigmaX] = zscore(X);  % 对输入进行标准化
[y, muY, sigmaY] = zscore(y);  % 对输出进行标准化

% 划分训练集、验证集和测试集（60%训练，30%验证，10%测试）
cv = cvpartition(size(X, 1), 'HoldOut', 0.3);  % 30%的验证集
X_train = X(training(cv), :);
y_train = y(training(cv), :);
X_temp = X(test(cv), :);  % 剩余部分，用于进一步划分
y_temp = y(test(cv), :);

% 进一步划分为验证集和测试集（50%验证，50%测试）
cv_temp = cvpartition(size(X_temp, 1), 'HoldOut', 0.5);
X_val = X_temp(training(cv_temp), :);
y_val = y_temp(training(cv_temp), :);
X_test = X_temp(test(cv_temp), :);
y_test = y_temp(test(cv_temp), :);

% 创建神经网络
hiddenLayerSize = [64, 128, 64];  % 隐藏层神经元数
net = feedforwardnet(hiddenLayerSize);  % 使用前馈神经网络

% 配置神经网络
net.trainFcn = 'trainlm';  % 使用Levenberg-Marquardt训练函数
net.performFcn = 'mse';  % 使用均方误差作为损失函数

% 训练神经网络
[net, tr] = train(net, X_train', y_train');  % 转置数据以适应网络输入格式

% 在验证集上进行预测，调参
y_val_pred = net(X_val');  % 验证集预测结果

% 反标准化验证集预测结果
y_val_pred = bsxfun(@times, y_val_pred', sigmaY) + muY;  % 反标准化预测数据
y_val = bsxfun(@times, y_val, sigmaY) + muY;  % 反标准化真实数据

% 计算验证集均方误差（MSE）
mse_val = mean((y_val_pred - y_val).^2);
disp(['Validation MSE: ', num2str(mse_val)]);

% 在测试集上进行最终评估
y_test_pred = net(X_test');  % 测试集预测结果

% 反标准化测试集预测结果
y_test_pred = bsxfun(@times, y_test_pred', sigmaY) + muY;  % 反标准化预测数据
y_test = bsxfun(@times, y_test, sigmaY) + muY;  % 反标准化真实数据

% 计算测试集均方误差（MSE）
mse_test = mean((y_test_pred - y_test).^2);
disp(['Test MSE: ', num2str(mse_test)]);

% 保存训练好的模型和标准化参数
save('trained_model.mat', 'net', 'muX', 'sigmaX', 'muY', 'sigmaY');
disp('Model and normalization parameters saved.');