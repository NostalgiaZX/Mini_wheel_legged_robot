%% 相似串联腿控制

clear; clc; tic;
robot_switch_options = [
  "银翼杀手", "national_silver"; "黑武士", "national_black";
  "省赛平衡英雄", "league_hero"; "金色飞贼", "national_gold";
  "平衡版","balanced_version"
];
is_debug_mode = false;
% true - 展示拟合图像等详细信息 
is_reset_mode = false;
% true - clear cache record and rebuild

%% LQR调参

% 状态向量 
% x =[x_b, dot_x_b, phi, dot_phi, theta_l_L, dot_theta_l_L, theta_l_R, dot_theta_l_R, theta_b, dot_theta_b]

% 控制向量 
% u = [ T_w_L, T_w_R, T_l_L, T_l_R ]

% 参考 : 2023年参数
% diag([ 1.5e3, 100, 3e3, 1, 3e4, 1, 3e4, 1, 1e5, 1 ]);
% diag([ 200, 200, 5, 5 ]);

% 金色飞贼 
LQR_param.national_gold.Q = diag([1 / (0.05) ^ 2, 1 / (0.04) ^ 2, ... 
                                    1 / (0.015) ^ 2, 1 / (0.10) ^ 2, ... 
                                    1 / (0.005) ^ 2, 1 / (0.10) ^ 2, ... 
                                    1 / (0.005) ^ 2, 1 / (0.10) ^ 2, ... 
                                    1 / (0.003) ^ 2, 1 / (0.025) ^ 2]);
LQR_param.national_gold.R = diag([ 1 / (0.1) ^ 2, 1 / (0.1) ^ 2, 1 / (0.4) ^ 2, 1 / (0.4) ^ 2 ]); 
% 黑武士
LQR_param.national_black = LQR_param.national_gold; % 两辆车参数完全相同
% 平衡版(目前仅用于50mm)
LQR_param.balanced_version.Q = diag([1 / (0.05) ^ 2, 1 / (0.045) ^ 2, ... 
    1 / (0.015) ^ 2, 1 / (0.10) ^ 2, ... 
    1 / (0.0045) ^ 2, 1 / (0.10) ^ 2, ...
    1 / (0.0045) ^ 2, 1 / (0.10) ^ 2, ...
    1 / (0.0035) ^ 2, 1 / (0.03) ^ 2]);
LQR_param.balanced_version.R = diag([ 1 / (0.15) ^ 2, 1 / (0.15) ^ 2, 1 / (0.4) ^ 2, 1 / (0.4) ^ 2 ]);  
% 银翼杀手 （待调整）
LQR_param.national_silver.Q = diag([1 / (0.05) ^ 2, 1 / (0.04) ^ 2, ... 
                                    1 / (0.015) ^ 2, 1 / (0.10) ^ 2, ... 
                                    1 / (0.010) ^ 2, 1 / (0.10) ^ 2, ... 
                                    1 / (0.010) ^ 2, 1 / (0.10) ^ 2, ... 
                                    1 / (0.003) ^ 2, 1 / (0.025) ^ 2]);
LQR_param.national_silver.R = diag([ 1 / (0.1) ^ 2, 1 / (0.1) ^ 2, 1 / (0.4) ^ 2, 1 / (0.4) ^ 2 ]);

% 2025省赛 相似连杆 平衡英雄 （已废弃）
LQR_param.league_hero.Q = diag([1 / (0.12) ^ 2, 1 / (0.15) ^ 2, ... 
                                1 / (0.12) ^ 2, 1 / (0.20) ^ 2, ... 
                                1 / (0.030) ^ 2, 1 / (0.8) ^ 2, ... 
                                1 / (0.030) ^ 2, 1 / (0.8) ^ 2, ... 
                                1 / (0.01) ^ 2, 1 / (0.25) ^ 2]);
LQR_param.league_hero.R = diag([ 1 / (0.18) ^ 2, 1 / (0.18) ^ 2, 1 / (1.4) ^ 2, 1 / (1.4) ^ 2 ]);

%% 计算各车LQR并保存
for robot_idx = 1:length(robot_switch_options)
    robot_switch = robot_switch_options(robot_idx, 2);
    disp(robot_switch + "...");

    run("preparation.mlx");

    run(path_mechanicalParam);

    LQR_param.Q = LQR_param.(robot_switch).Q;
    LQR_param.R = LQR_param.(robot_switch).R;

    % 在不同的腿长处计算状态反馈矩阵 
    K_fit.l_i = 0.12 : 0.025 : 0.45;

    for i = 1:14
        for j = 1:14
            K_fit.K(:,:,(i-1)*14+j) = lqr(ss.A(K_fit.l_i(i), K_fit.l_i(j)), ...
                ss.B(K_fit.l_i(i), K_fit.l_i(j)), LQR_param.Q, LQR_param.R);
        end 
    end

    % 准备函数拟合数据 
    K_fit.xo = kron(0.12 : 0.025 : 0.45, ones(1, 14));
    K_fit.yo = repmat(0.12 : 0.025 : 0.45, 1, 14);

    c.fitted_K = cell(4, 10);

    % 对每个元素进行函数拟合
    for i = 1:4
        for j = 1:10
            c.fitted_K{i,j} = fit([K_fit.xo; K_fit.yo]', reshape(K_fit.K(i,j,:), 1, [])', "poly22");
        end
    end

    if is_debug_mode
        % 作图检验拟合准确度
        for i = 1:4
            figure;
            for j = 1 : 10 
                subplot(3, 4, j);
                plot(c.fitted_K{i, j}, [K_fit.xo; K_fit.yo]', reshape(K_fit.K(i,j,:), 1, [])');
                title("i = " + num2str(i) + ", j = " + num2str(j));
            end 
        end 
    end

    % 将对每个元素的拟合组合为矩阵多项式的系数 
    c.K.K00 = zeros(4, 10);
    c.K.K10 = zeros(4, 10);
    c.K.K01 = zeros(4, 10);
    c.K.K20 = zeros(4, 10);
    c.K.K11 = zeros(4, 10);
    c.K.K02 = zeros(4, 10);
    for i = 1:4
        for j = 1:10
            c.K.K00(i,j) = c.fitted_K{i,j}.p00;
            c.K.K10(i, j) = c.fitted_K{i, j}.p10;
            c.K.K01(i, j) = c.fitted_K{i, j}.p01;
            c.K.K20(i, j) = c.fitted_K{i, j}.p20;
            c.K.K11(i, j) = c.fitted_K{i, j}.p11;
            c.K.K02(i, j) = c.fitted_K{i, j}.p02;
        end 
    end

    % 导出.h文件
    run("save_lqr_result.m");
end

if is_reset_mode 
    run("generate_robot_switch.m");
end

disp("DONE!");
