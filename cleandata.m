function cleandata()
    % cleandata - 删除包含 NaN 或 0 的行，并保存清理后的数据
    % 输入:
    %   filePath - 数据文件的路径（.mat 文件）
    
    % 加载数据

    filePath='C:\Users\kndx9\Desktop\MechanicalArmParams.mat';

    load(filePath, 'params_matrix');
    
    % 删除包含 NaN 或 0 的行
    cleaned_data = params_matrix(~any(isnan(params_matrix) | params_matrix == 0, 2), :);
    
    % 保存清理后的数据
    save(filePath, 'cleaned_data');
    
    % 更新变量名（如果你希望保存为相同的变量名）
    params_matrix = cleaned_data;
    save(filePath, 'params_matrix');
    disp('Data cleaned and saved successfully.');
end
