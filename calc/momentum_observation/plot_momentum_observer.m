function plot_momentum_observer(out)
%% plot_momentum_observer  绘制 momentum_observer_model 的仿真结果
%  用法:
%    out = sim('momentum_observer_model');
%    plot_momentum_observer(out)
%  或直接 plot_momentum_observer(ans) (sim 的返回值)
%
%  simout 6 路信号顺序: [Fext_true; Fhat; Text_true; That; l; theta]

  % 取出数据 (兼容 timeseries / SimulationOutput)
  ts = out.simout;
  t  = ts.Time;
  d  = ts.Data;              % 可能是 Nx6, 6xN, 或 6x1xN (向量信号的常见形状)
  d  = squeeze(d);           % 压掉单维 -> 6xN 或 Nx6
  N  = numel(t);
  if size(d,1) == 6 && size(d,2) == N
    d = d.';                 % 6xN -> Nx6
  elseif size(d,2) ~= 6 && size(d,1) == 6
    d = d.';
  end

  Fext = d(:,1); Fhat = d(:,2);
  Text = d(:,3); That = d(:,4);
  l    = d(:,5); th   = d(:,6);

  figure('Name','动量观测器 (悬空无重力) Simulink 结果','Color','w',...
         'Position',[100 80 920 720]);

  subplot(3,1,1);
  plot(t, Fext,'k--','LineWidth',1.4); hold on;
  plot(t, Fhat,'r','LineWidth',1.0); grid on;
  legend('F_{ext} 真值','F_{ext} 估计','Location','best');
  ylabel('径向力 (N)'); title('悬空无重力 — 观测器跟随外力');

  subplot(3,1,2);
  plot(t, Text,'k--','LineWidth',1.4); hold on;
  plot(t, That,'r','LineWidth',1.0); grid on;
  legend('T_{ext} 真值','T_{ext} 估计','Location','best');
  ylabel('摆动扭矩 (N·m)');

  subplot(3,1,3);
  plot(t, l,'b', t, th,'m'); grid on;
  legend('l (m)','\theta (rad)','Location','best');
  ylabel('腿长/角'); xlabel('t (s)');

  % 误差指标
  iF = (t>=1.5 & t<2.8);  eF = mean(Fhat(iF)) - 30;
  iT = (t>=2.3 & t<3.3);  eT = mean(That(iT)) - 2.0;
  fprintf('径向力阶跃平台估计误差: %.3f N   (%.1f%%)\n', eF, eF/30*100);
  fprintf('摆动扭矩阶跃平台估计误差: %.3f N·m (%.1f%%)\n', eT, eT/2.0*100);
  fprintf('无外力段(0~1s)估计残余: F=%.3f N, T=%.3f N·m (应≈0)\n', ...
          mean(Fhat(t<1)), mean(That(t<1)));
end
