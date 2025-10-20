function CqFunction()
% generateCqFunction - 自动生成Cq_function.m函数的脚本函数
% 此函数使用符号数学工具箱：
% 1. 定义3关节机械臂的 M(q) 矩阵
% 2. 根据 Christoffel 符号求出 C(q,dq)
% 3. 使用 matlabFunction 将 C(q,dq) 导出为 Cq_function.m 文件，以供后续数值调用。
%
% 运行本函数后，将在当前工作目录下生成 Cq_function.m。
%
% 注意：Symbolic Math Toolbox必须已经安装并可用。

    % 清空环境（可选）
    clear; clc; close all;

    % 定义符号变量
    syms q1 q2 q3 dq1 dq2 dq3 m1 m2 m3 L1 L2 L3 g real

    % 定义中间量
    c2 = cos(q2);
    c3 = cos(q3);
    c23 = cos(q2+q3);

    I1 = m1*L1^2/3;
    I2 = m2*L2^2/3;
    I3 = m3*L3^2/3;

    % 定义M(q)
    M11 = I1 + I2 + I3 ...
        + m1*(L1/2)^2 ...
        + m2*(L1^2 + (L2/2)^2 + 2*L1*(L2/2)*c2) ...
        + m3*(L1^2 + L2^2 + (L3/2)^2 + 2*L1*L2*c2 + 2*L1*(L3/2)*c23 + 2*L2*(L3/2)*c3);

    M22 = I2 + I3 + m2*(L2/2)^2 + m3*(L2^2 + (L3/2)^2 + 2*L2*(L3/2)*c3);
    M33 = I3 + m3*(L3/2)^2;

    M12 = I2 + I3 ...
        + m2*((L2/2)^2 + L1*(L2/2)*c2) ...
        + m3*(L2^2 + (L3/2)^2 + L1*L2*c2 + L1*(L3/2)*c23 + L2*(L3/2)*c3);

    M13 = I3 + m3*((L3/2)^2 + L1*(L3/2)*c23 + L2*(L3/2)*c3);
    M23 = I3 + m3*((L3/2)^2 + L2*(L3/2)*c3);

    Mq = [M11, M12, M13;
          M12, M22, M23;
          M13, M23, M33];

    % 根据 Christoffel 符号推导C(q,dq)
    Cq = sym(zeros(3,3));
    qVars = [q1; q2; q3]; 
    dqVars = [dq1; dq2; dq3];

    for i = 1:3
        for j = 1:3
            Cij = 0;
            for k = 1:3
                Gamma_ijk = 0.5*(diff(Mq(i,j), qVars(k)) + diff(Mq(i,k), qVars(j)) - diff(Mq(j,k), qVars(i)));
                Cij = Cij + Gamma_ijk*dqVars(k);
            end
            Cq(i,j) = simplify(Cij);
        end
    end

    Cq_simplified = simplify(Cq);

    % 使用 matlabFunction 生成可调用的数值函数 Cq_function.m
    matlabFunction(Cq_simplified, 'Vars', {m1,m2,m3,L1,L2,L3,g,q1,q2,q3,dq1,dq2,dq3}, 'File', 'Cq_function');

    disp('Cq_function.m 已成功生成！');
    disp('你现在可以在你的computeDynamics函数中调用Cq_function来获取C矩阵。');
end
