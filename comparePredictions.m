function comparePredictions(n)
    load('trained_model.mat'); 
    load('C:\Users\kndx9\Desktop\MechanicalArmParams.mat'); 

    input = params_matrix(n, 1:25);  % 选择第n行的输入数据
    input1 = params_matrix(n, 1:28);
    augmented_input = [input, 0.3, 0.6, 0.1];  % 增加额外的权重参数

    % 增加额外的输入参数
    [power1_history_augmented, power2_history_augmented, power3_history_augmented, total_power_history_augmented, reachtime,time,speed] = mechanical_arm2(input1);  

    % 对输入进行标准化
    current_input_normalized = (input - muX) ./ sigmaX;

    % 确保输入是一个行向量
    current_input_normalized = current_input_normalized(:)';  % 将列向量转换为行向量

    % 使用训练好的神经网络进行预测
    predicted_output_normalized = predict(trainedNet, current_input_normalized);  

    % 反标准化输出
    predicted_output = predicted_output_normalized .* sigmaY + muY;

    % 构建新的输入数据（包括预测结果）
    NN_input = [input, predicted_output]; 

    % 进行机械臂模拟
    [power1_history_NN, power2_history_NN, power3_history_NN, total_power_history_NN, NNreachtime,time_NN,speed_NN] = mechanical_arm4(NN_input(1:28));  

    timesaved = (reachtime - NNreachtime) / reachtime;

    % 去除零值部分
    [power1_history_augmented, t_augmented] = removeZeroParts(power1_history_augmented);
    [power2_history_augmented, ~] = removeZeroParts(power2_history_augmented);
    [power3_history_augmented, ~] = removeZeroParts(power3_history_augmented);
    [total_power_history_augmented, ~] = removeZeroParts(total_power_history_augmented);

    [power1_history_NN, t_NN] = removeZeroParts(power1_history_NN);
    [power2_history_NN, ~] = removeZeroParts(power2_history_NN);
    [power3_history_NN, ~] = removeZeroParts(power3_history_NN);
    [total_power_history_NN, ~] = removeZeroParts(total_power_history_NN);

    % 绘制图形
    figure;
    subplot(4,1,1);
    plot(t_augmented, power1_history_augmented, 'b-', 'LineWidth', 2); 
    hold on;
    plot(t_NN, power1_history_NN, 'g--', 'LineWidth', 2); 
    title('第1轴功率对比');
    xlabel('时间 (秒)');
    ylabel('功率 (瓦特)');
    legend('Augmented Input', 'NN Predicted Input');
    grid on;

    subplot(4,1,2);
    plot(t_augmented, power2_history_augmented, 'b-', 'LineWidth', 2);
    hold on;
    plot(t_NN, power2_history_NN, 'g--', 'LineWidth', 2); 
    title('第2轴功率对比');
    xlabel('时间 (秒)');
    ylabel('功率 (瓦特)');
    legend('Augmented Input', 'NN Predicted Input');
    grid on;

    subplot(4,1,3);
    plot(t_augmented, power3_history_augmented, 'b-', 'LineWidth', 2); 
    hold on;
    plot(t_NN, power3_history_NN, 'g--', 'LineWidth', 2); 
    title('第3轴功率对比');
    xlabel('时间 (秒)');
    ylabel('功率 (瓦特)');
    legend('Augmented Input', 'NN Predicted Input');
    grid on;

    subplot(4,1,4);
    plot(t_augmented, total_power_history_augmented, 'b-', 'LineWidth', 2); 
    hold on;
    plot(t_NN, total_power_history_NN, 'g--', 'LineWidth', 2); 
    title('总功率对比');
    xlabel('时间 (秒)');
    ylabel('功率 (瓦特)');
    legend('Augmented Input', 'NN Predicted Input');
    grid on;

    disp(['timesaved: ', sprintf('%.1f', timesaved * 100), '%']);

     figure;        % 创建一个新的图形窗口
     hold on;       % 保持当前图形，允许在同一图上绘制多条曲线

     % 绘制第一条速度曲线
     plot(time,speed, 'r-', 'LineWidth', 2, 'DisplayName', '按需求进行等比例功率分配的末端速度');

     % 绘制第二条速度曲线
     plot(time_NN,speed_NN, 'g--', 'LineWidth', 2, 'DisplayName', 'MLP神经网络进行功率分配优化后的末端速度');

     hold off;      % 释放图形

     % 设置图例、标签和标题
     legend('show');  
     xlabel('时间 (秒)');
     ylabel('速度 (m/s)');
     title('末端执行器速度对比');
     grid on;        % 添加网格


end

% 辅助函数：去除零值部分
function [clean_data, clean_time] = removeZeroParts(data)
    % 找出非零值的索引
    non_zero_idx = find(data ~= 0);

    % 清洗后的数据
    clean_data = data(non_zero_idx);

    % 动态生成时间向量，假设时间步长为 0.1
    clean_time = (non_zero_idx - 1) * 0.1;
end

