# 轮腿机器人腿部动力学建模与广义动量观测器设计

## 项目背景

轮腿机器人在起身过程中，腿部需要伸展并推动机身抬升。此时若腿部受到外界阻塞力（如卡在飞坡坑），电机会持续输出扭矩却无法完成动作。要让机器人感知并主动应对这种情况，就需要**实时估计腿部受到的外界干扰力**，一旦观测到异常的切向力矩 $T_{ext}$ 或径向力 $F_{ext}$，控制器即可据此判断阻塞、调整起身策略（如回退、换向、增大或卸载扭矩）。

相比在关节处加装力/力矩传感器的方案，广义动量观测器有两点关键优势：

- **无需力传感器**：仅依赖已有的关节编码器与已知的电机输出力，即可估计外界干扰力，省去额外传感器的成本与风险。
- **计算量小、便于部署在嵌入式平台**：观测器每个控制周期只需若干次小规模矩阵-向量运算，且**不需要对速度求导得到加速度**，避免了差分放大噪声。

**后续展望**：本文只对**腿部**建模、观测腿部所受外力。下一步可对**机身**建立动力学模型，将观测对象从“腿部撞击力”拓展到“机身撞击力”，从而直接感知外界对机身本体的碰撞力。

---

## 0. 前提假设与广义坐标选定

把轮腿机器人腿部简化成一根可伸缩杆，下端始终接触地面，杆与地面法线也就是竖直方向的夹角为 $\theta \in [-\pi, \pi]$，杆的瞬时长度为 $l$，总质量为 $m$，且假设**沿杆均匀分布**，同时有这根杆的转动惯量对于腿长的函数 $J(l)$（可以通过 solidworks 采样拟合得到）。

由于本文仅提供一种**简单的**估计外界力的方式，故只选取两维广义坐标：

$$
q = \begin{bmatrix} \theta \\ l \end{bmatrix}, \qquad
\dot q = \begin{bmatrix} \dot\theta \\ \dot l \end{bmatrix}
$$

实际问题中还需要考虑轮子的转动也是一个自由度，故不应该只有两维坐标，以及把轮子同时建模进来产生的惯量矩阵的耦合项，实际工况的轮子打滑或者**空转**问题，不过二维坐标对于目前的使用来说已经足够。

由于轮腿 lqr 建模当中把腿部简化成虚拟连杆，并且作 vmc 映射到电机输出扭矩，所以我们可以认为电机输出给腿部的力**已知**。

未知的是外部未知干扰力，分解为切向力矩 $T_{ext}$ 与径向力 $F_{ext}$，是本文希望通过广义动量观测器估计的对象。

---

## 1. 运动学：轮子参考系中的质心位置与速度

假设轮子系为惯性系，取竖直重力方向为 $y$ 轴正方向，杆在竖直面内摆动。由于质量均匀分布，质心位于杆上距铰接点 $l/2$ 处：

$$
x_c = \frac{l}{2}\sin\theta, \qquad y_c = \frac{l}{2}\cos\theta
$$

对时间求导：

$$
\dot x_c = \frac{l}{2}\cos\theta\,\dot\theta + \frac{1}{2}\sin\theta\,\dot l
$$

$$
\dot y_c = -\frac{l}{2}\sin\theta\,\dot\theta + \frac{1}{2}\cos\theta\,\dot l
$$

质心速度平方（交叉项相消）：

$$
\dot x_c^2 + \dot y_c^2 = \frac{l^2}{4}\dot\theta^2 + \frac{1}{4}\dot l^2
$$

> 把轮子坐标系当作惯性系有两个原因：
> 一是**把原点取在铰接点**后，轮子作用在腿上的铰接反力恰好作用于原点，其作用点与 $q$ 无关（$\partial\rho/\partial q=0$），故对 $\theta,l$ 的广义力贡献为零；
> 二是当基座（轮子系）产生加速度时，其惯性力本身进入 $\tau_{ext}$，可被观测器一并当作外扰估计出来。

---

## 2. 惯量矩阵 $M(q)$

总动能 = 质心平动动能 + 绕质心转动动能：

$$
T = \frac{1}{2} m \left(\dot x_c^2 + \dot y_c^2\right) + \frac{1}{2} J(l) \dot\theta^2
$$

代入 $\dot x_c^2+\dot y_c^2 = \frac{l^2}{4}\dot\theta^2+\frac14\dot l^2$：

$$
T = \frac{1}{2} m \left(\frac{l^2}{4}\dot\theta^2 + \frac{1}{4}\dot l^2\right) + \frac{1}{2}J(l)\dot\theta^2
= \left(\frac{m l^2}{8} + \frac{J(l)}{2}\right)\dot\theta^2 + \frac{m}{8}\dot l^2
$$

由于总动能可以写成关于 $q$ 的标准二次型 $T = \frac12 \dot q^T M(q) \dot q$，其中 $M$ 为惯量矩阵，可以得到：

$$
M(q) = \begin{bmatrix} \dfrac{m l^2}{4} + J(l) & 0 \\[6pt] 0 & \dfrac{m}{4} \end{bmatrix}
$$

---

## 3. 科氏力矩阵 $C(q,\dot q)$

采用 $Christoffel$ 符号法：

$$
C_{kj} = \sum_{i=1}^{2} \frac{1}{2}\left(\frac{\partial M_{kj}}{\partial q_i} + \frac{\partial M_{ki}}{\partial q_j} - \frac{\partial M_{ij}}{\partial q_k}\right)\dot q_i
$$

其中 $q_1=\theta,\ q_2=l$。$M(q)$ 只是 $l$ 的函数，非零偏导数只有：

$$
\frac{\partial M_{11}}{\partial l} = \frac{ml}{2} + J'(l)
$$

逐项计算：

$$
C_{11} = \frac12 \left(\frac{ml}{2}+J'(l)\right)\,\dot l
$$

$$
C_{12} = \frac12 \left(\frac{ml}{2}+J'(l)\right)\,\dot\theta
$$

$$
C_{21} = -\frac12 \left(\frac{ml}{2}+J'(l)\right)\,\dot\theta
$$

$$
C_{22} = 0
$$

$$
C(q,\dot q) = \begin{bmatrix} \dfrac12 \left(\frac{ml}{2}+J'(l)\right)\, \dot l & \dfrac12 \left(\frac{ml}{2}+J'(l)\right)\, \dot\theta \\[6pt] -\dfrac12 \left(\frac{ml}{2}+J'(l)\right)\, \dot\theta & 0 \end{bmatrix}
$$

**验证**：标准性质 $\dot M - 2C$ 应为反对称矩阵。

$$
\dot M_{11} = \left(\frac{ml}{2}+J'(l)\right)\dot l,\quad 2C_{11}=\left(\frac{ml}{2}+J'(l)\right)\dot l \ \Rightarrow\ (\dot M-2C)_{11}=0
$$

$$
(\dot M - 2C)_{12} = -\left(\frac{ml}{2}+J'(l)\right)\dot\theta, \qquad (\dot M-2C)_{21} = \left(\frac{ml}{2}+J'(l)\right)\dot\theta
$$

同时也有性质 $\dot M = C + C^T$ 成立。

---

## 4. 重力向量 $G(q)$

质心高度 $y_c = \frac{l}{2}\cos\theta$，重力势能：

$$
V(q) = m g\, y_c = \frac{mgl}{2}\cos\theta
$$

重力广义力向量：

$$
G(q) = \frac{\partial V}{\partial q} =
\begin{bmatrix} \dfrac{\partial V}{\partial \theta} \\[6pt] \dfrac{\partial V}{\partial l} \end{bmatrix}
= \begin{bmatrix} -\dfrac{mgl}{2}\sin\theta \\[6pt] \dfrac{mg}{2}\cos\theta \end{bmatrix}
$$

---

## 5. 动力学建模

由 Lagrange 方程的标准机械臂/欠驱动系统形式：

$$
M(q)\ddot q + C(q,\dot q)\dot q + G(q) = \tau_{motor} + \tau_{ext}
$$

其中：

$$
\tau_{motor} = \begin{bmatrix} T_{motor} \\ F_{motor} \end{bmatrix}\qquad
\tau_{ext} = \begin{bmatrix} T_{ext} \\ F_{ext} \end{bmatrix}
$$

展开为标量方程：

$$
\left(\frac{ml^2}{4}+J(l)\right)\ddot\theta + \left(\frac{ml}{2}+J'(l)\right)\,\dot l\dot\theta - \frac{mgl}{2}\sin\theta = T_{motor}+T_{ext}
$$

$$
\frac{m}{4}\ddot l - \frac12\left(\frac{ml}{2}+J'(l)\right)\dot\theta^2 + \frac{mg}{2}\cos\theta = F_{motor}+F_{ext}
$$

---

## 6. 广义动量观测器设计

### 6.1 广义动量

广义动量定义：

$$
p = M(q)\dot q = \begin{bmatrix} \left(\tfrac{ml^2}{4}+J(l)\right)\dot\theta \\[4pt] \tfrac{m}{4}\dot l \end{bmatrix}
$$

对时间求导，并代入动力学方程 $M\ddot q = \tau_{motor}+\tau_{ext} - C\dot q - G$：

$$
\dot p = \dot M\dot q + M\ddot q = \dot M \dot q + \tau_{motor}+\tau_{ext} - C\dot q - G
$$

代入 $\dot M = C + C^T$：

$$
\dot M \dot q - C\dot q = (C+C^T)\dot q - C\dot q = C^T \dot q
$$

于是得到**不含 $\ddot q$ 的一阶动量方程**：

$$
\dot p = \tau_{motor} + \tau_{ext} + C^T(q,\dot q)\dot q - G(q)
$$

### 6.2 观测器构造

由于 $\dot p$ 仍旧包含着对速度求导的部分，而这部分是我们在工程中需要去避免的部分，因为对编码器角速度求差分会以很大程度放大噪声，故我们的思路是通过构建一个对外力有负反馈的状态变量来设计观测器，与 $Luenberger$ 观测器类似。

定义辅助量：

$$
\beta(q,\dot q) \triangleq C^T(q,\dot q)\dot q - G(q)
$$

构造观测器残差 $r(t) \in \mathbb{R}^2$（$r(t) = \begin{bmatrix} r_{\theta}(t) \\[4pt] r_{l}(t) \end{bmatrix}$，分别为 $T_{ext}$、$F_{ext}$ 的观测），令

$$
\dot r = K_I(\tau_{ext}-r) = K_I(\dot p - \tau_{motor}-\beta - r)
$$

对上式积分可得

$$
r(t) = K_I\left[\, p(t) - p(0) - \int_0^t \big(\tau_{motor}(s) + \beta(q,\dot q) + r(s)\big)\,ds\, \right]
$$

其中 $K_I = \text{diag}(k_\theta, k_l)$ 为正定矩阵，其中的 $k_\theta$ 和 $k_l$ 为可调的一阶滤波增益。由于 $p(t)$ 可以由 $M(q)\dot q$ 得到，$\tau_{motor}$ 以及 $\beta(q,\dot q)$ 都是已知量，故上式的递推只依靠 $q,\dot q$，不需要测量加速度。

我们在设计 $\dot r = K_I(\tau_{ext}-r)$ 的时候就使 $r$ 成为对外力 $\tau_{ext}=[T_{ext};F_{ext}]$ 的一阶低通滤波估计，故方便证明后续的李雅普诺夫稳定性。

---

## 7. 稳定性与收敛性

### 7.1 外力为阶跃输入

定义估计误差：

$$
e(t) = \tau_{ext}(t) - r(t) = \begin{bmatrix} T_{ext}-r_\theta \\ F_{ext}-r_l \end{bmatrix}
$$

由 6.2 节结果 $\dot r = K_I(\tau_{ext}-r) = K_I e$，误差动态为：

$$
\dot e = \dot\tau_{ext} - \dot r = \dot\tau_{ext} - K_I e
$$

**由于外力为阶跃输入，即导数为 0**，则有

$$
\dot e = -K_I e
$$

取李雅普诺夫能量函数：

$$
V(e) = \frac12 e^T e = \frac12(T_{ext}-r_\theta)^2+\frac12(F_{ext}-r_l)^2 \quad (正定,\ \forall e\neq0)
$$

对时间求导：

$$
\dot V = e^T \dot e = -e^T K_I e = -k_\theta (T_{ext}-r_\theta)^2 - k_l(F_{ext}-r_l)^2
$$

故有：

$$
\dot V < 0, \quad \forall e \neq 0 \text{ 时成立}
$$

故 $r(t) \to \tau_{ext}$ **具有全局渐进稳定性**，收敛速率由增益 $k_\theta,k_l$ 决定。

### 7.2 外力为任意输入

对于

$$
\dot r = K_I(\tau_{ext}-r)
$$

方程求 $Laplace$ 变换可以得到（假设 $r$ 取零初始条件，即在工程实现上先赋值为 0）

$$
sR(s) = K_I(T_{ext}(s)-R(s))
$$

化简可得

$$
(sI+K_I)R(s) = K_I T_{ext}(s)
$$

$$
R(s) = (sI+K_I)^{-1} K_I T_{ext}(s)
$$

可以看出 $R$ 即为 $T_{ext}$ 的一阶低通滤波，极点分别为 $-k_\theta, -k_l$，故可得斜坡输入、加速度输入、不同频率信号输入的响应。
