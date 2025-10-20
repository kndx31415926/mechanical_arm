function Test(n)
    % 加载数据文件
    load('C:\Users\kndx9\Desktop\MechanicalArmParams.mat'); 

    input0 = params_matrix(n, 1:2);  % 选择第n行的输入数据
    input1 = params_matrix(n, 4:28);
    m3_values = 0.1:0.1:4; % 设定 m3 的变化范围，步长为 0.1
    
    % 初始化参数长度和存储变量
    params_length = 28;
    params_all = zeros(length(m3_values), params_length); % 预分配内存
    timesaved = zeros(1, length(m3_values)); 
    speedslower = zeros(1, length(m3_values)); 

    for i = 1:length(m3_values)
        m3 = m3_values(i);
        params = [input0, m3, input1];
        params_all(i, :) = params; % 逐行存储
        [timesaved(i), speedslower(i)] = comparePrediction(params);
    end

    % 保存所有结果
    save('results.mat', 'params_all', 'timesaved', 'speedslower');

    % 绘制图像
    figure;
    plot(m3_values, timesaved, '-o', 'LineWidth', 2, 'Color', 'g', 'DisplayName', 'Timesaved'); % 绿色加粗
    hold on;
    plot(m3_values, speedslower, '-x', 'LineWidth', 2, 'Color', 'r', 'DisplayName', 'Speedslower'); % 红色加粗
    hold off;

    % 添加标题、坐标轴标签和图例
    title('Timesaved and Speedslower vs. m3');
    xlabel('m3 values (步长)');
    ylabel('Values');
    legend('Location', 'best'); % 图例放置在最佳位置
    grid on;

    % 显示完成信息
    disp('所有计算已完成，并保存到 results.mat');
    disp('结果图已绘制完成');
end
