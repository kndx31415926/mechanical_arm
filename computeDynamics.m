function [Mq, Cq, Gq] = computeDynamics(m1, m2, m3, L1, L2, L3, g, q, dq)
% computeDynamics
% 3-DoF 平面机械臂动力学：M(q), C(q,dq), G(q)
% - 采用细长均匀杆假设：Ii = m_i * L_i^2 / 3
% - C(q,dq) 通过对 M(q) 的数值中心差分构造（Christoffel 符号）
% - 对 M(q) 做对称化与小正则，减轻“奇异/缩放不良”问题
%
% 输入:
%   m1..m3    : 各连杆质量 [kg]
%   L1..L3    : 各连杆长度 [m]
%   g         : 重力加速度 [m/s^2] —— 请用 9.81
%   q=[q1;q2;q3], dq=[dq1;dq2;dq3] : 关节角与角速度 [rad], [rad/s]
%
% 输出:
%   Mq  : 惯性矩阵 3x3 (对称正定，数值正则)
%   Cq  : 科氏/离心矩阵 3x3（线性于 dq，满足 Mdot-2C 的能量性质到数值精度）
%   Gq  : 重力向量 3x1

    %-------------------------------
    % 1) 基于当前 q 构造 M(q)
    %-------------------------------
    Mq = local_M_of_q(q);

    % 数值对称化（避免舍入破坏对称性）
    Mq = 0.5 * (Mq + Mq.');

    % 轻度正则：若条件数很差或 rcond 为 NaN/Inf，给一点对角线
    r = rcond(Mq);
    if isnan(r) || isinf(r) || r < 1e-12
        eps_reg = 1e-9 + 1e-6 * norm(Mq, 'fro');
        Mq = Mq + eps_reg * eye(3);
    end

    %-------------------------------
    % 2) 数值构造 C(q,dq)
    %    使用中心差分近似 ∂M/∂q_i，再按 Christoffel 公式拼 C
    %-------------------------------
    [dM_dq1, dM_dq2, dM_dq3] = local_dM_dqi(q);

    Cq = zeros(3,3);
    dM = {dM_dq1, dM_dq2, dM_dq3};
    % C_ij = sum_k c_ijk * dq_k
    % c_ijk = 0.5*( ∂M_ij/∂q_k + ∂M_ik/∂q_j - ∂M_jk/∂q_i )
    for i = 1:3
        for j = 1:3
            s = 0.0;
            for k = 1:3
                c_ijk = 0.5 * ( dM{k}(i,j) + dM{j}(i,k) - dM{i}(j,k) );
                s = s + c_ijk * dq(k);
            end
            Cq(i,j) = s;
        end
    end

    %-------------------------------
    % 3) G(q) 重力项（与你原实现一致）
    %   注意：以下表达假设角度是相对量且方向约定与原代码一致
    %-------------------------------
    q1 = q(1); q2 = q(2); q3 = q(3);
    q2_ = q1 + q2; 
    q3_ = q1 + q2 + q3;

    G1 = m1*g*(L1/2)*cos(q1) ...
       + m2*g*( L1*cos(q1) + (L2/2)*cos(q2_) ) ...
       + m3*g*( L1*cos(q1) + L2*cos(q2_) + (L3/2)*cos(q3_) );

    G2 = m2*g*((L2/2)*cos(q2_)) + m3*g*( L2*cos(q2_) + (L3/2)*cos(q3_) );
    G3 = m3*g*((L3/2)*cos(q3_));
    Gq = [G1; G2; G3];

    % ========= 嵌套函数：M(q) 与其数值导数 =========
    function M = local_M_of_q(q_now)
        q1 = q_now(1); q2 = q_now(2); q3 = q_now(3);
        c2  = cos(q2);
        c3  = cos(q3);
        c23 = cos(q2 + q3);

        I1 = m1*L1^2/3;
        I2 = m2*L2^2/3;
        I3 = m3*L3^2/3;

        % --- 惯性矩阵各元素（与你现有形式一致）---
        M11 = I1 + I2 + I3 ...
            + m1*(L1/2)^2 ...
            + m2*( L1^2 + (L2/2)^2 + 2*L1*(L2/2)*c2 ) ...
            + m3*( L1^2 + L2^2 + (L3/2)^2 + 2*L1*L2*c2 + 2*L1*(L3/2)*c23 + 2*L2*(L3/2)*c3 );

        M22 = I2 + I3 ...
            + m2*(L2/2)^2 ...
            + m3*( L2^2 + (L3/2)^2 + 2*L2*(L3/2)*c3 );

        M33 = I3 + m3*(L3/2)^2;

        M12 = I2 + I3 ...
            + m2*( (L2/2)^2 + L1*(L2/2)*c2 ) ...
            + m3*( L2^2 + (L3/2)^2 + L1*L2*c2 + L1*(L3/2)*c23 + L2*(L3/2)*c3 );

        M13 = I3 + m3*( (L3/2)^2 + L1*(L3/2)*c23 + L2*(L3/2)*c3 );
        M23 = I3 + m3*( (L3/2)^2 + L2*(L3/2)*c3 );

        M = [ M11, M12, M13;
              M12, M22, M23;
              M13, M23, M33 ];

        % 对称化（数值稳健）
        M = 0.5 * (M + M.');
    end

    function [dM1, dM2, dM3] = local_dM_dqi(q_now)
        % 数值中心差分 ∂M/∂q_i
        dM1 = zeros(3); dM2 = zeros(3); dM3 = zeros(3);
        h = @(qi) max(1e-7, sqrt(eps) * (1 + abs(qi)));   % 自适应步长
        for idx = 1:3
            dqv = zeros(3,1);
            dqv(idx) = h(q_now(idx));
            Mp = local_M_of_q(q_now + dqv);
            Mm = local_M_of_q(q_now - dqv);
            dM = (Mp - Mm) / (2 * dqv(idx));
            switch idx
                case 1, dM1 = dM;
                case 2, dM2 = dM;
                case 3, dM3 = dM;
            end
        end
    end
end
