%% 广义动量观测器仿真 (单腿, 悬空无重力) —— 给关节力, 看观测器跟随外力
%  Generalized Momentum Observer (De Luca & Mattone) - 纯 MATLAB 定步长仿真
%
%  场景: 机器人悬空 (无重力, 无地面接触)。
%    - 电机在虚拟腿上施加"关节力" tau_app (PD 保持腿在设定位置, 防止悬空飞走);
%    - 另外注入"外部力/扭矩" tau_ext (阶跃 + 正弦) 作为待观测扰动;
%    - 观测器只用 q, q̇ 估计 tau_ext, 看它能否跟随真值。
%
%  两个验证点:
%    (1) 跟随: F_ext / T_ext 估计能跟上注入的真值 (幅值/相位);
%    (2) 不串扰: 电机施加的关节力 tau_app 不会被误报成外部力 (无重力下尤其清晰)。
%
%  模型 (悬空无重力 -> 重力项=0):
%    M = diag(m_I, J(l)),  m_I = m_w + m_l/4 (径向平动),
%    J(l) = I_leg(l)[查表] + m_w*l^2 (摆动转动惯量)。
%  参数: national_gold ; 惯量表: param/national_gold_legInertia.csv
clear; clc; close all;

%% 1. 参数 (national_gold) —— 悬空无重力
%   数据源: calc/param/national_gold_mechanicalParam.m
prm.g   = 0;          % ★ 无重力 (悬空场景)
prm.m_l = 1.571;      % 单腿组件质量 (kg)
prm.m_w = 0.32;       % 轮质量 (kg)
prm.m_b = 19;         % 机身质量 (kg) —— 单腿动量观测器暂未用到, 仅记录
prm.m_I = prm.m_w + prm.m_l/4;   % 惯量等效质量 (径向平动)
prm.m_g = prm.m_w + prm.m_l/2;   % 重力等效质量 (g=0 时不起作用)

%% 2. legInertia 查找表 (腿组件绕髋, 不含轮; l:m, I:kg·m^2)
tbl.l = [0.1101 0.13381 0.15293 0.17181 0.19221 ...
         0.20625 0.22877 0.24212 0.26191 0.27832 ...
         0.29763 0.31338 0.33156 0.34357 0.35509 ...
         0.36745 0.37224 0.38567 0.39981 0.40764];
tbl.I = [0.027317199 0.029527232 0.031621590 0.033965160 0.036803419 ...
         0.038942184 0.042687877 0.045091267 0.048907036 0.052298870 ...
         0.056555695 0.060237649 0.064726836 0.067830069 0.070914361 ...
         0.074333024 0.075689048 0.079586518 0.083841374 0.086261914];

%% 3. 观测器增益 (带宽, rad/s) - 对应固件 k_o_F / k_o_Th
obs.k_o_F  = 50;
obs.k_o_Th = 50;

%% 4. 仿真设置 (1kHz)
Ts = 1e-3;  T_end = 8;  N = round(T_end/Ts);
t  = (0:N-1)'*Ts;

% 悬空: 电机主动甩腿跟随轨迹 (制造大 l̈ / θ̈, 暴露惯性项)。
%   轨迹在主循环内用 traj_l(t)/traj_th(t) 计算 (见循环内)。
%   此场景下 -F_app 会明显偏离外力真值, 而观测器估计仍贴合真值。

% ---- 待观测的外部扰动真值 ----
% 径向: 1~3s 加 30N 阶跃; 4.5s 后叠加 1Hz 正弦 (看动态跟随)
Fext_true = zeros(N,1);
Fext_true(t>=1 & t<3) = 30;
Fext_true(t>=4.5)     = 20*sin(2*pi*1.0*(t(t>=4.5)-4.5));
% 摆动: 2~3.5s 加 2N·m 阶跃; 5.5s 后叠加 0.8Hz 正弦
Text_true = zeros(N,1);
Text_true(t>=2 & t<3.5) = 2.0;
Text_true(t>=5.5)       = 1.2*sin(2*pi*0.8*(t(t>=5.5)-5.5));

% 电机"关节力" PD 增益 (虚拟空间轨迹跟随)
Kp_l = 2500; Kd_l = 60;
Kp_th = 100; Kd_th = 5;

% 甩腿参考轨迹 (匿名函数, 便于同时用于初值)
traj_l  = @(tt) 0.20 + 0.06*sin(2*pi*1.5*tt);   % 1.5Hz 大幅径向运动
traj_th = @(tt) 0.5 *sin(2*pi*1.2*tt);          % 1.2Hz 摆动

%% 5. 状态与观测器初始化 (从轨迹 t=0 处起步, 避免初始跳变)
l = traj_l(0); ldot = 0; th = traj_th(0); thdot = 0;   % plant 真实状态
integ_F = 0; integ_Th = 0; obs_init = false;           % 观测器积分状态

log.Fhat = zeros(N,1); log.That = zeros(N,1);
log.Fapp = zeros(N,1); log.Tapp = zeros(N,1);
log.l    = zeros(N,1); log.th   = zeros(N,1);

%% 6. 主循环
for k = 1:N
  % 甩腿参考轨迹 (当前时刻)
  l_set  = traj_l(t(k));
  th_set = traj_th(t(k));

  % 摆动通道变惯量 J(l) 及斜率
  J  = leg_inertia(tbl, l) + prm.m_w*l^2;
  dl = 1e-4;
  Jp = (leg_inertia(tbl, l+dl) - leg_inertia(tbl, l-dl))/(2*dl) + 2*prm.m_w*l;

  % ---- 电机施加的关节力 (虚拟空间 PD 保位; 无重力所以无重力前馈) ----
  Fapp = Kp_l *(l_set  - l ) - Kd_l *ldot;
  Tapp = Kp_th*(th_set - th) - Kd_th*thdot;

  % ---- 广义动量观测器 (与固件 UpdateMomentumObserver 逐行一致) ----
  p_F  = prm.m_I * ldot;
  p_Th = J       * thdot;
  if ~obs_init
    integ_F = p_F; integ_Th = p_Th; obs_init = true;
    Fhat = 0; That = 0;
  else
    r_F  = obs.k_o_F  * (p_F  - integ_F);
    r_Th = obs.k_o_Th * (p_Th - integ_Th);
    % 无重力: (CᵀQ̇ - G) 只剩离心项, 重力项=0
    cg_F  = 0.5*Jp*thdot^2 - prm.m_g*prm.g*cos(th);   % g=0 -> = 0.5*Jp*thdot^2
    cg_Th = prm.m_g*prm.g*l*sin(th);                  % g=0 -> = 0
    integ_F  = integ_F  + (Fapp + cg_F  + r_F )*Ts;
    integ_Th = integ_Th + (Tapp + cg_Th + r_Th)*Ts;
    Fhat = r_F;  That = r_Th;
  end

  % ---- 真实被控对象 (Euler-Lagrange, 前向欧拉; 含外部扰动真值) ----
  lddot  = (0.5*Jp*thdot^2 - prm.m_g*prm.g*cos(th) + Fapp + Fext_true(k)) / prm.m_I;
  thddot = (-Jp*ldot*thdot + prm.m_g*prm.g*l*sin(th) + Tapp + Text_true(k)) / J;
  ldot = ldot + lddot*Ts;  l  = l  + ldot *Ts;
  thdot= thdot+ thddot*Ts; th = th + thdot*Ts;

  log.Fhat(k)=Fhat; log.That(k)=That;
  log.Fapp(k)=Fapp; log.Tapp(k)=Tapp;
  log.l(k)=l;       log.th(k)=th;
end

%% 7. 绘图
figure('Name','动量观测器 (悬空无重力)','Color','w','Position',[100 80 920 720]);

subplot(3,1,1);
plot(t, Fext_true,'k--','LineWidth',1.6); hold on;
plot(t, log.Fhat, 'r','LineWidth',1.2);
plot(t, -log.Fapp,'Color',[.6 .6 .6],'LineWidth',1.0); grid on;
legend('F_{ext} 真值','F_{ext} 观测器估计','-F_{app} (电机力取反)','Location','best');
ylabel('径向力 (N)');
title('甩腿跟随轨迹 — 观测器估计 vs 电机力取反(-F_{app})');

subplot(3,1,2);
plot(t, Text_true,'k--','LineWidth',1.6); hold on;
plot(t, log.That, 'r','LineWidth',1.2);
plot(t, -log.Tapp,'Color',[.6 .6 .6],'LineWidth',1.0); grid on;
legend('T_{ext} 真值','T_{ext} 观测器估计','-T_{app} (电机力取反)','Location','best');
ylabel('摆动扭矩 (N·m)');

subplot(3,1,3);
plot(t, log.l,'b', t, log.th,'m'); grid on;
legend('l (m)','\theta (rad)','Location','best');
ylabel('腿长/角'); xlabel('t (s)');

%% 8. 误差指标: 观测器 vs "电机力取反(-F_app)" 的 RMS 误差
%    甩腿运动下 -F_app 因含惯性项 m_I·l̈ 而偏离真值, 观测器则剔除惯性仍准。
rms = @(x) sqrt(mean(x.^2));
eF_obs  = rms(log.Fhat  - Fext_true);
eF_naive= rms(-log.Fapp - Fext_true);
eT_obs  = rms(log.That  - Text_true);
eT_naive= rms(-log.Tapp - Text_true);
fprintf('--- 径向力 F_ext 估计 RMS 误差 ---\n');
fprintf('  观测器      : %.3f N\n', eF_obs);
fprintf('  -F_app 取反 : %.3f N   (甩腿时明显偏大, 因含惯性项)\n', eF_naive);
fprintf('--- 摆动扭矩 T_ext 估计 RMS 误差 ---\n');
fprintf('  观测器      : %.3f N·m\n', eT_obs);
fprintf('  -T_app 取反 : %.3f N·m\n', eT_naive);

%% ---- 局部函数: legInertia 线性插值 (端点钳位) ----
function I = leg_inertia(tbl, l)
  if l <= tbl.l(1)
    I = tbl.I(1);
  elseif l >= tbl.l(end)
    I = tbl.I(end);
  else
    I = interp1(tbl.l, tbl.I, l, 'linear');
  end
end
