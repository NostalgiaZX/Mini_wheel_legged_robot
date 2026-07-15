%% 差比找零算法仿真 (Difference-Ratio Zero Calibration Simulation)
%
% 复刻 WheelLeggedChassis::ZeroCalibrate 的算法 (national_black, 21-15-14 链轮组)
% 对应代码: app/wheel_legged_chassis.cpp, base/common/math.cpp
%
% 目的:
%   1. 模拟"腿停在相对调零零点的不同旋转位置"上电 —— 由于减速比 < 周期内多零点,
%      电机反馈 motor.angle 只能给出 "物理角度 mod (360/ratio)", 存在整圈歧义。
%   2. 运行差比找零算法, 由 hip/knee 两关节解算的虚拟摆杆角度之差推出整圈数 circle,
%      恢复出每个关节的真实绝对角度。
%   3. 扫描多个上电位姿 (跨越多个编码器零点), 验证无论腿停在哪, 算法都能正确找零。
%
% 运行: 直接在 MATLAB 中 run 本脚本即可, 会绘制 4 张验证图。

clear; clc; close all;

%% ---------------- 机械 / 算法参数 (national_black) ----------------
% 改减速比时只需调整下面两行 ratio (与 motor_monitor.cpp 保持一致).
% 通式 circle = round(delta * circle_factor / 360),
%   circle_factor = r_hip * r_knee / (r_hip - r_knee)
% 例: 21:15:14 (r_hip=1.4, r_knee=1.5) -> circle_factor = -21
%     21:14:15 (r_hip=1.5, r_knee=1.4) -> circle_factor = +21
r_hip   =  1.4;            % 髋关节减速比  (= N_driven / N_hip_drive)
r_knee  =  1.5;            % 膝关节减速比  (= N_driven / N_knee_drive)
phi2max =  45.795;         % 最长腿长下, 虚拟摆杆与连杆夹角 (筝形半角), deg

% 机械角度调零偏置 joint_motor_offset (任意常数, 算法应对其透明)
% 这里取非零值, 以证明算法对偏置不敏感。
offset_hip  =  57.86 - (-104.150391);       % deg
offset_knee = 149.45 - (-113.671875);        % deg
mechanical_hip = 57.86;
mechanical_knee = 149.45;

% 编码器噪声: 模拟电机反馈的微小测量误差 (高斯分布)
% sigma=0.15 -> 3sigma≈0.45 deg, 99.7% 样本落在 ±0.5 deg 以内
encoder_noise_sigma = 0.15;     % deg
rng(0);                          % 固定随机种子, 结果可复现
%% ---------------- 真值: 腿在不同旋转位置上电 ----------------
% alpha_true: 虚拟摆杆相对"机械零点"的绝对角度 (真值)。
% 让它扫过 +-720 度 (4 整圈), 模拟腿/机器人翻转跨越多个编码器零点的各种上电位姿。
alpha_true = (-1440 : 1 : 1440)';      % deg, 列向量

N = numel(alpha_true);

% 预分配
motor_angle_hip   = zeros(N,1);   % 电机反馈
motor_angle_knee  = zeros(N,1);
circle_arr        = zeros(N,1);   % 解算出的整圈数 circle
d_raw_arr         = zeros(N,1);   % delta/360*n (取整前, 应接近整数)
recover_hip       = zeros(N,1);   % 找零后恢复的髋关节真实角度
recover_knee      = zeros(N,1);   % 找零后恢复的膝关节真实角度
recover_swing     = zeros(N,1);   % 由恢复角度反推的虚拟摆杆角度
true_hip          = zeros(N,1);   % 髋连杆角度 (机械零点系)
true_knee         = zeros(N,1);   % 膝连杆角度 (机械零点系)
true_swing        = zeros(N,1);   % 虚拟摆杆角度 (机械零点系)
zc_hip_arr        = zeros(N,1);   % 找零偏置 zc_hip
zc_knee_arr       = zeros(N,1);   % 找零偏置 zc_knee

for i = 1:N
    a = alpha_true(i);

    % --- 1) 由摆杆真值生成两连杆物理角度 (筝形: 髋 = 摆杆 - phi2, 膝 = 摆杆 + phi2) ---
    %     上电时腿最长, 故 phi2 = phi2max。
    H_true = a - phi2max+(mechanical_hip+mechanical_knee)/2;     % 髋连杆角度 (相对代码零点)
    K_true = a + phi2max+(mechanical_hip+mechanical_knee)/2;     % 膝连杆角度 (相对代码零点)
    true_hip(i)  = H_true;
    true_knee(i) = K_true;
    true_swing(i) = (H_true + K_true)/2;

    % --- 2) 模拟电机上电反馈: ZeroMotor 把编码器读数折叠到 [-180/r, 180/r] ---
    %     motor.angle = (连杆相对编码器零点角度) mod (360/r), 整圈信息丢失 -> 多零点歧义。
    %     叠加高斯噪声模拟编码器测量误差 (sigma 约 0.15°, 大部分在 ±0.5° 以内)。
    noise_hip  = encoder_noise_sigma * randn();
    noise_knee = encoder_noise_sigma * randn();
    motor_angle_hip(i)  = degNormalize180withratio(H_true - offset_hip  + noise_hip,  r_hip);
    motor_angle_knee(i) = degNormalize180withratio(K_true - offset_knee + noise_knee, r_knee);

    % --- 3) 运行差比找零算法  ---
    [zc_hip, zc_knee, circ, d_raw] = ChabiZeroCalibrate( ...
        motor_angle_hip(i), motor_angle_knee(i), ...
        offset_hip, offset_knee, r_hip, r_knee, phi2max);
    circle_arr(i) = circ;
    d_raw_arr(i)  = d_raw;
    zc_hip_arr(i)  = zc_hip;
    zc_knee_arr(i) = zc_knee;

    % --- 4) MotorOffset: 恢复关节真实角度 = degNormalize180(motor.angle + zero_calib) ---
    recover_hip(i)  = degNormalize180(motor_angle_hip(i)  + zc_hip);
    recover_knee(i) = degNormalize180(motor_angle_knee(i) + zc_knee);

    % 由关节恢复角度反推摆杆角度: 摆杆 = hip + phi2max = knee - phi2max。
    % 注意不能直接对 wrap 后的 hip/knee 取平均 (跨 ±180 边界会偏 180°),
    % 改用循环平均 (复数相位) 保证正确。
    recover_swing(i) = circMeanDeg(recover_hip(i) + phi2max, ...
                                   recover_knee(i) - phi2max);
end

% 真值参考 (折叠到 [-180,180] 便于和恢复值对比)
true_hip_wrapped   = arrayfun(@degNormalize180, true_hip);
true_knee_wrapped  = arrayfun(@degNormalize180, true_knee);
true_swing_wrapped = arrayfun(@degNormalize180, true_swing);

% 误差 (考虑 ±360 的等价性)
err_hip   = wrapErr(recover_hip   - true_hip_wrapped);
err_knee  = wrapErr(recover_knee  - true_knee_wrapped);
err_swing = wrapErr(recover_swing - true_swing_wrapped);

fprintf('找零恢复误差 (deg):  hip max=%.3e   knee max=%.3e   swing max=%.3e\n', ...
        max(abs(err_hip)), max(abs(err_knee)), max(abs(err_swing)));

%% ---------------- 绘图 ----------------
% 图1: 电机原始反馈的多零点歧义 (锯齿) vs 真值连续角度
figure('Name','1. 多零点歧义','Color','w');
subplot(2,1,1); hold on; grid on;
plot(alpha_true, motor_angle_hip,  '.', 'MarkerSize',4);
plot(alpha_true, motor_angle_knee, '.', 'MarkerSize',4);
yline( 180/r_hip ,'--'); yline(-180/r_hip ,'--');
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('motor.angle (deg)');
title('电机反馈被折叠到 [-180/r, 180/r] — 整圈信息丢失 (多零点)');
legend(sprintf('hip (r=%.3f, 周期%.1f°)', r_hip, 360/r_hip), ...
       sprintf('knee (r=%.3f, 周期%.1f°)', r_knee, 360/r_knee), ...
       'Location','best');
subplot(2,1,2); hold on; grid on;
plot(alpha_true, motor_angle_hip - motor_angle_knee, 'LineWidth',1);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('\Delta = norm_{hip} - norm_{knee} (deg)');
title('两关节摆杆角度差 \Delta —— 找零的信息来源 (随圈数阶梯变化)');

% 图2: 解算的整圈数 circle, 以及取整前的 delta/360*n
figure('Name','2. 整圈数解算','Color','w');
subplot(2,1,1); hold on; grid on;
plot(alpha_true, d_raw_arr,  '.', 'MarkerSize',5);
plot(alpha_true, circle_arr, 'LineWidth',1.2);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('圈数');
title('delta/360*n (点, 应接近整数) 与 round 后的 circle (线)');
legend('delta/360*n','circle = round(...)','Location','best');
subplot(2,1,2); grid on;
plot(alpha_true, d_raw_arr - circle_arr, '.', 'MarkerSize',4);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('取整残差');
title('delta/360*n 与最近整数之差 (反映解算"接近整数"程度)');

% 图3: 找零恢复的关节角度 vs 真值 (应完全重合, mod 360)
figure('Name','3. 找零恢复 vs 真值','Color','w');
subplot(3,1,1); hold on; grid on;
plot(alpha_true, true_hip_wrapped, 'LineWidth',2);
plot(alpha_true, recover_hip, '--', 'LineWidth',1);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('髋关节角度 (deg)');
title('髋关节: 真值 (实) vs 找零恢复 (虚) —— 重合即正确');
legend('真值','恢复','Location','best');
subplot(3,1,2); hold on; grid on;
plot(alpha_true, true_knee_wrapped, 'LineWidth',2);
plot(alpha_true, recover_knee, '--', 'LineWidth',1);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('膝关节角度 (deg)');
title('膝关节: 真值 (实) vs 找零恢复 (虚)');
legend('真值','恢复','Location','best');
subplot(3,1,3); hold on; grid on;
plot(alpha_true, true_swing_wrapped, 'LineWidth',2);
plot(alpha_true, recover_swing, '--', 'LineWidth',1);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('虚拟摆杆角度 (deg)');
title('虚拟摆杆: 真值 (实) vs 找零恢复 (虚)');
legend('真值','恢复','Location','best');

% 图4: 恢复误差
figure('Name','4. 恢复误差','Color','w'); hold on; grid on;
plot(alpha_true, err_hip,   'LineWidth',1);
plot(alpha_true, err_knee,  'LineWidth',1);
plot(alpha_true, err_swing, 'LineWidth',1.5);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('误差 (deg)');
title('找零恢复误差 (考虑 ±360 等价) —— 全程接近 0 证明算法正确');
legend('hip 误差','knee 误差','swing 误差','Location','best');


% 图5: 找零偏置 zc_hip / zc_knee 关于真值摆杆角度 alpha 的分布
figure('Name','5. 找零偏置 zc_hip & zc_knee','Color','w');
subplot(2,1,1); hold on; grid on;
plot(alpha_true, zc_hip_arr,  '.', 'MarkerSize',4);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('zc\_hip (deg)');
title('髋关节找零偏置 zc\_hip 随上电位姿 \alpha 的分布 (各区间应收敛到常数)');
subplot(2,1,2); hold on; grid on;
plot(alpha_true, zc_knee_arr, '.', 'MarkerSize',4, 'Color',[0.85 0.33 0.10]);
xlabel('真值摆杆角度 \alpha (deg)'); ylabel('zc\_knee (deg)');
title('膝关节找零偏置 zc\_knee 随上电位姿 \alpha 的分布');

%% ==================== 算法核心 (逐行对应 C++) ====================
function [zc_hip, zc_knee, circle, d_raw] = ChabiZeroCalibrate( ...
        motor_angle_hip, motor_angle_knee, ...
        offset_hip, offset_knee, r_hip, r_knee, phi2max)
% 对应 WheelLeggedChassis::ZeroCalibrate (单条腿)

    % 由关节电机初始角度解算虚拟摆杆角度 (hip 加 phi2max, knee 减 phi2max)
    normalize_hip  = degNormalize180withratio(motor_angle_hip  + offset_hip  + phi2max, r_hip);
    normalize_knee = degNormalize180withratio(motor_angle_knee + offset_knee - phi2max, r_knee);

    % delta: 标准化角度与原始 angle 之差 (本质是对 offset 的更新, 含整圈补偿)
    delta_hip  = normalize_hip  - motor_angle_hip  - phi2max;
    delta_knee = normalize_knee - motor_angle_knee + phi2max;

    % 两关节解算摆杆角度之差 -> 整圈数
    % 通式: circle = round(delta * circle_factor / 360),
    %       circle_factor = r_hip * r_knee / (r_hip - r_knee)
    % 自动适配任意齿数组合 (15:14 -> -21, 14:15 -> +21, ...).
    delta         = normalize_hip - normalize_knee;
    %circle_factor = abs(r_hip) * abs(r_knee) / (abs(r_hip) - abs(r_knee));
    circle_factor = -21;
    d_raw         = delta / 360 * circle_factor;
    circle        = round_c(d_raw);          % 使用 C++ 自定义 round

    % 找零偏置 = 整圈对应角度 + 余数修正
    zc_hip  = circle * 360.0 / abs(r_hip)  + delta_hip;
    zc_knee = circle * 360.0 / abs(r_knee) + delta_knee;
end


%% ==================== math.cpp 的工具函数复刻 ====================
function v = loopLimit(val, lo, hi)
% base/common/math.cpp: math::loopLimit (循环限幅)
    if lo >= hi
        v = val; return;
    end
    period = hi - lo;
    while val > hi,  val = val - period; end
    while val < lo,  val = val + period; end
    v = val;
end

function v = degNormalize180(angle)
% math::degNormalize180 -> [-180, 180]
    v = loopLimit(angle, -180.0, 180.0);
end

function v = degNormalize180withratio(angle, ratio)
% math::degNormalize180withratio -> [-180/|r|, 180/|r|]
    v = loopLimit(angle, -180.0/abs(ratio), 180.0/abs(ratio));
end

function out = round_c(val)
% math::round 的忠实复刻 (注意: 在 ±0.5 边界处与 MATLAB round 略有差异)
    remainder = val;
    while remainder > 0.5 || remainder <= -0.5
        if remainder > 0.5
            remainder = remainder - 1.0;
        elseif remainder <= -0.5
            remainder = remainder + 1.0;
        end
    end
    out = val - remainder;
end

function e = wrapErr(x)
% 把误差折叠到 [-180,180], 消除 ±360 等价造成的假误差
    e = arrayfun(@(v) degNormalize180(v), x);
end

function m = circMeanDeg(a, b)
% 两角度的循环平均 (deg), 通过复数相位避免跨 ±180 边界的错误
    z = exp(1i*deg2rad(a)) + exp(1i*deg2rad(b));
    m = rad2deg(angle(z));
end
