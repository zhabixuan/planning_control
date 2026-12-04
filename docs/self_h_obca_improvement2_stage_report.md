# Self H-OBCA 改进二阶段报告

## 1. 阶段结论

本阶段在 `planning/self_h_obca` 实现了**保留换挡事件的分段时域初值与同引导恢复**。Hybrid A* 给出粗路径和挡位顺序。后端先对每个挡位段求解固定时间网格上的纵向 jerk 二次规划，再以生成的状态和控制作为整车 OBCA 非线性优化的初值。最终优化显式约束换挡节点零速、挡位段速度符号和给定起终状态。首次硬求解或在线验收失败时，优化器可在同一条粗路径上延长时域、重采样，再做一次硬求解。

在已有改进一和改进三的集成配置下，TPCAP2022 官方集在每例 15 s 内的严格交付由 **17/20 提高到 19/20**，原有 17 例全部保留，新增 Case 19 和 Case 20。默认入口重新运行三轮，每轮均为 **19/20**，57 条输出轨迹全部通过独立整车扫掠。**阶段目标达成。** 换挡、到位和执行时间达到专项要求。合并扰动后的多折返通过率保持 **6/7**，纵向 jerk RMS 上升，专项收益部分达成。[改进方案](self_h_obca_unstructured_parking_innovation.md) · [改进二配对实验](self_h_obca_improvement2_tpcap2022_results.md) · [集成版专项验收](self_h_obca_integrated_acceptance_tpcap2022.md)

## 2. 为什么进行改进

### 2.1 窄位换挡需要明确的停车事件

在狭窄泊位里，车辆往往需要先向一侧退出，再反向调整航向，最后完成入位。正反向移动转换的位置决定了下一段可用的纵向距离、转向空间和车角净空。若某次反向调整只有几厘米，整个动作可能只在粗路径上留下很少的采样点。这样的短段仍有几何作用，尤其在车头或车尾贴近障碍时。

Hybrid A* 输出的位置和航向描述车辆可沿什么路线移动，`PlanResult.directions` 还给出了各条采样边的运动方向。连续轨迹还需要回答何时制动到零速、何时以另一挡起步、速度与加速度怎样安排。一个适合后端的初值需要在有限距离内同时给出这些时间信息。[Hybrid A* 运动基元采样与挡位标签](../planning/self_h_obca/hybrid_a_star/src/hybrid_a_star.cpp#L210)

### 2.2 原下采样容易丢掉折返点

原 `BuildWarmStart` 根据相邻位姿在中间航向上的投影估计有符号弧长，再用弧长和名义采样时间估计速度。它在原始采样上把正反向交界的速度初值设为零，随后以固定步幅抽点。默认步幅为 3，短路径会调整步幅。转角初值主要取保留节点之后第一条原始边的曲率，加速度按相邻保留节点的速度差估算。[原初值实现](../planning/self_h_obca/trajectory_smooth/src/warm_start.cpp)

例如，原始采样点 4 是停车换挡点，固定步幅依次保留点 0、3、6、9。点 4 的零速初值不会进入 NLP。点 3 到点 6 之间若跨过折返，单个控制区间就要同时解释换挡前后的位移和航向变化。窄位后端还要满足整车 OBCA、运动限值和硬终点条件，几何、速度与时间初值之间的缺陷会增加求解器修正初值的负担。旧后端允许区间速度自由取正或负，也可能形成与粗路径不同的额外换向。

### 2.3 改进的切入点

粗路径已经给出可供后端尝试的机动顺序，本次首先调整**时间化和换挡边界**。先沿给定几何为各挡位段构造能起步、行驶和停车的速度初值，再让整车 NLP 在障碍和动力学约束下联合调整各节点位姿、控制和区间时长。

这一选择尤其适合固定目标位姿的泊车任务。把终点位置和航向保持为硬约束，可以直接按任务的到位阈值比较不同初值策略。若首条粗路径空间余量过小，固定挡位序列也可能压缩后端可行域，这一风险通过窄位扰动组和独立回放单独观察。[改进二目标与验证设计](self_h_obca_unstructured_parking_innovation.md)

## 3. 改进目标与验收口径

| 验收项 | 判定标准 |
| --- | --- |
| 换挡保留 | 每个真实换挡映射到显式优化节点，NLP 将节点速度固定为零，独立回放中的绝对速度 ≤0.02 m/s。 |
| 硬终点与严格交付 | 每例 15 s 内交付满足整车连续扫掠、车辆运动限值和到位要求的轨迹。后轴位置误差 ≤0.10 m、包角误差 ≤0.05 rad、终速绝对值 ≤0.10 m/s。 |
| 多折返收敛 | 固定粗引导和整车避障模型，多折返困难组的严格通过率比原降采样提高至少 10 个百分点。基线通过率超过 90% 时，要求通过率至少持平，且共同通过案例的后端迭代中位数下降至少 20%。 |
| 执行质量 | 共同通过案例的泊车执行时间中位数增幅 ≤5%，纵向 jerk RMS 中位数力争下降至少 10%。 |
| 官方阶段目标 | 官方 20 例严格交付至少 19 例，保留原有 17 例并交付 Case 19、20。 |

端到端耗时包括地图载入和处理、粗搜、时间初值 QP、NLP、重求解和在线验收。泊车执行时间是规划轨迹的各区间时长之和，作为单独的质量指标。独立复核从任务初态传播每个区间的原转角和加速度，按原始多边形检查整车扫掠。检查发现碰撞或无法认证时，对应轨迹都计为未通过。[原定验收标准](self_h_obca_unstructured_parking_innovation.md) · [独立几何复核实现](../examples/audit_self_h_obca_mesh.py)

## 4. 如何改进

~~~text
Hybrid A* 的首条粗路径及入边挡位
    → 清理零长重复点，按真实换挡分段并累计局部弧长
    → 估计各段时长，生成梯形进度参考
    → 固定试算网格，逐段求解 jerk QP
    → 按进度恢复位姿、速度、转角和区间加速度初值
    → IPOPT 约束换挡零速和起终点状态，联合优化整车可行轨迹
    → 按原控制命令在线扫掠，必要时在冲突区间插点
    → 本次求解或验收失败时，在同一粗路径上重新时间化
    → 在共享截止前完成硬求解和在线验收，试验另做独立回放
~~~

### 4.1 按入边挡位分段，保留真实短段

`directions[k]` 表示从上一点驶入第 $k$ 点的方向。设相邻有效边的挡位从前进变为倒车，折返点是**新方向边的起点**。程序将该位姿同时作为前段终点和后段起点。长度不超过 $10^{-10}$ m 且航向变化可忽略的重复边直接跳过，重复点上的方向标签不参与确认换挡。发生同位置的显著航向跳变、标签长度有误，或标签与弦向投影方向不符时，分段初值构造失败。兼容无标签的调用方时，使用边位移在中间航向上的投影推断方向。[挡位段提取](../planning/self_h_obca/trajectory_smooth/src/segmented_warm_start.cpp#L16)

对每个有效段设 $\sigma=+1$ 表示前进，$\sigma=-1$ 表示倒车。每段从 $s=0$ 开始累计非负局部弧长，段长记为 $L$。设一条边的弦长为 $\ell$，展开后的航向差为 $\Delta\theta$，圆弧长度估计为

$$
\Delta s=
\begin{cases}
\ell,& |\Delta\theta|\text{ 很小},\\[2mm]
\ell\,\dfrac{\Delta\theta/2}{\sin(\Delta\theta/2)},&\text{其他情况}.
\end{cases}
$$

连续展开航向可以使跨过 $-\pi$ 和 $\pi$ 的姿态仍以小角度差计算。用非负弧长描述两种挡位后，纵向速度问题可以共用一套约束。把结果交给车辆模型时，再通过 $v=\sigma\dot s$ 和 $a=\sigma\ddot s$ 恢复符号。原始首末速度由任务传入，内部换挡边界的纵向速度为零。[弧长恢复和端点速度](../planning/self_h_obca/trajectory_smooth/src/segmented_warm_start.cpp#L90)

### 4.2 估计运动时长，并构造梯形进度参考

对一段长度 $L$，令 $V$ 为该挡速度上限，$A$ 为最大加减速度绝对值，$w_0,w_f$ 为段首尾速度大小。先按限加速度模型估计能达到的峰值速度 $w_p$。当峰值达到挡位上限时，剩余距离用匀速段补齐。

$$
\begin{aligned}
w_p &= \min\left(V,\sqrt{A L+(w_0^2+w_f^2)/2}\right),\\
L_c &= \max\left(0,L-\frac{2w_p^2-w_0^2-w_f^2}{2A}\right),\\
T_{\mathrm{kin}} &= \frac{2w_p-w_0-w_f}{A} + \frac{L_c}{w_p}.
\end{aligned}
$$

该式从对称加减速度下的速度平方与距离关系得到。jerk 初值以 $1.25T_{\mathrm{kin}}$ 设置试算时长，梯形消融用 $1.10T_{\mathrm{kin}}$。节点数同时考虑名义步长和参考几何的采样密度。每个有位移的挡位段至少安排两个控制区间，给起停段留下一个内部速度节点。默认名义步长 0.6 s，最小步长 0.04 s。多挡位首次尝试采用较紧凑的网格。单挡位任务与重新时间化使用接近原粗路径降采样密度的节点数，并为每个区间预留更接近名义步长的时间。[时长估计和节点数规则](../planning/self_h_obca/trajectory_smooth/src/segmented_warm_start.cpp#L83) · [默认优化参数](../planning/self_h_obca/trajectory_smooth/include/planning_control/self_h_obca/trajectory_optimizer.hpp#L18)

确定试算时长 $T$ 后，按 $h=T/N$ 对段内的 $N$ 个控制区间均匀取样。时刻 $t_k$ 的速度下界由零速和从两端反推的最低速度取最大值。上界由挡位速度上限和两端反推的最大可达速度取最小值。实现对速度平台高度做二分，把平台速度夹在节点的上下界内，并用梯形积分计算总距离。达到段长 $L$ 后得到一条低成本的速度与进度参考 $s_k^{\mathrm{ref}}$。若距离超出该固定网格能覆盖的范围，或后续 jerk QP 求解失败，将时长乘 **1.15** 再试。单段最多试算四次，各次共享调用方给出的截止时间。[梯形速度包络与二分](../planning/self_h_obca/trajectory_smooth/src/temporal_profile.cpp#L156) · [长度检查与时长试算](../planning/self_h_obca/trajectory_smooth/src/segmented_warm_start.cpp#L90)

### 4.3 在固定时间网格上求解分段 jerk QP

对每个挡位段，QP 的节点变量为 $(s_k,w_k,b_k)$，分别表示局部行驶距离、沿行驶方向的速度大小和加速度。每个区间令 jerk 为常数。若步长为 $h$，区间 jerk 为 $j_k$，则积分关系为

$$
\begin{aligned}
b_{k+1}&=b_k+h j_k,\\
w_{k+1}&=w_k+h b_k+\tfrac12h^2j_k,\\
s_{k+1}&=s_k+h w_k+\tfrac12h^2b_k+\tfrac16h^3 j_k .
\end{aligned}
$$

实际装配消去 $j_k$，得到两条线性等式

$$
w_{k+1}=w_k+\frac{h}{2}(b_k+b_{k+1}),\qquad
s_{k+1}=s_k+h w_k+\frac{h^2}{6}(2b_k+b_{k+1}).
$$

节点约束为 $0\leq s_k\leq L$、$0\leq w_k\leq V$、$|b_k|\leq A$，两端的距离和速度固定。段端加速度可在限值范围内优化。目标函数为

$$
J =
0.2\sum_{k=0}^{N}(s_k-s_k^{\mathrm{ref}})^2
+ 0.02\sum_{k=0}^{N} b_k^2
+ \sum_{k=0}^{N-1}\left(\frac{b_{k+1}-b_k}{h}\right)^2 .
$$

固定 $h$ 后，约束是线性的，代价是凸二次型。实现复用已有 IPOPT 依赖来解这个 QP，并提供常量约束雅可比和目标 Hessian。QP 迭代上限为 60，`tol` 为 $10^{-7}$，使用共享墙钟截止。代码中的 jerk 平方项为软代价，位移、速度和加速度则有明确上下界。[QP 建模和求解配置](../planning/self_h_obca/trajectory_smooth/src/temporal_profile.cpp)

只约束节点速度，仍可能漏掉区间内速度二次函数的极值。实现利用该函数的三个 Bernstein 系数，它们分别为 $w_k$、$w_k+h b_k/2$ 和 $w_{k+1}$。把三个系数都限在 $[0,V]$，即可用凸组合给出区间速度的充分界。求解后还计算加速度为零的内部时刻，并复查该处的速度极值。这个做法在保留凸 QP 的同时约束了区间速度，贴近可行性边界的短段可能需要因此延长时域。[区间速度仿射约束和极值复查](../planning/self_h_obca/trajectory_smooth/src/temporal_profile.cpp#L18)

### 4.4 把纵向进度转换成整车状态与控制初值

用 QP 节点的 $s_k$ 定位原粗路径上的弧长区间。通过原基元的有符号弧长和曲率恢复后轴位置、航向。原运动基元的解析重建能复现相邻采样点时，优先使用这段圆弧。对调用方提供的采样边，若圆弧重建无法复现端点，可以改用该边上的位姿插值作为**初值**。中间候选位姿检查整车矩形净空。若候选发生接触，程序尝试较近的原采样点，否则采用另一端的原采样点。最终几何可行性由整车 OBCA 和连续验收判断。[参考位姿恢复与车身检查](../planning/self_h_obca/trajectory_smooth/src/segmented_warm_start.cpp#L48)

对于跨过多个原采样点的 QP 区间，用起终航向差与有符号弧长给出平均转向初值

$$
\kappa_k=\frac{\theta_{k+1}-\theta_k}{\sigma(s_{k+1}-s_k)},\qquad
\delta_k=\operatorname{atan}(l_w\,\kappa_k).
$$

其中 $l_w$ 是轴距。计算得到的转角夹在车辆限值内。例如倒车段内的行驶进度增加 0.50 m，航向增加 0.10 rad，有符号弧长为 $-0.50$ m，曲率为 $-0.20$ m⁻¹。轴距 2.80 m 时，转角初值约为 $-0.51$ rad。方向符号使同一次航向变化在前进和倒车时对应正确的转向。

速度以 $v_k=\sigma w_k$ 交给后端。后端在一个控制区间内保持加速度，所以初值取 $a_k=(v_{k+1}-v_k)/h$，恰好复现两个速度节点。在 QP 中，$b(t)$ 在区间内线性变化。若 $h=0.5$ s、$w_k=0.4$ m/s、$b_k=0.2$ m/s²、$b_{k+1}=0.4$ m/s²，QP 给出 $w_{k+1}=0.55$ m/s、区间行驶距离约 0.2333 m。用常值加速度 0.3 m/s² 同样可以得到末速 0.55 m/s，区间行驶距离为 0.2375 m。初值仍可能有约 4.2 mm 的位移缺陷。这样的时间插值差异以及多圆弧汇成一个控制区间所产生的几何误差，由后端动力学等式进一步消除。[控制初值装配](../planning/self_h_obca/trajectory_smooth/src/segmented_warm_start.cpp#L136) · [整车优化动力学](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L543)

### 4.5 在 NLP 内硬约束挡位和零速，允许优化器移动折返点

每个控制区间带一个挡位标签。若节点的前后区间标签不同，速度变量的上下界都设为零。同一挡位段的内部节点使用相应速度符号界，前进为 $0\leq v\leq V_{\mathrm{fwd}}$，倒车为 $-V_{\mathrm{rev}}\leq v\leq0$。起终节点的 $x,y,\theta,v$ 固定为任务给定状态。换挡处的 $x,y,\theta$ 仍作为优化变量，可以在几何与动力学允许范围内移动。[NLP 节点速度界与硬起终状态](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L199)

后端沿用改进三的自行车模型和保持控制的精确区间推进。区间速度满足 $v(t)=v_k+a_k(t-t_k)$，所以两端的速度符号界也覆盖整个区间。同一方向的两个端点若都符合符号约束，区间内部速度的线性组合仍符合该符号。换挡节点的零速约束由此与两侧运动方向相容。非均匀时间种子使用各区间时长变量，全局等步长种子可以共用步长。时长通常在名义值上下 20% 的范围内优化，并受最小步长限制。相邻转角命令的差分沿用改进三的口径，通常除以前一区间时长，首个命令除以第一区间时长。[时间变量与转角速率](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L184) · [区间时长与局部网格](../planning/self_h_obca/trajectory_smooth/src/mesh_refinement.cpp)

累加整车约束继续负责筛选、激活和复查障碍对。若在线扫掠触发局部加点，新增子区间继承原区间挡位。程序按更新后的挡位标签重新定位换挡节点索引，使零速约束随网格变化保留。输出记录可用 `switch_knots` 对照实际回放速度。[局部插点时的挡位继承和换挡索引](../planning/self_h_obca/trajectory_smooth/src/mesh_refinement.cpp) · [输出与诊断字段](../planning/self_h_obca/trajectory_smooth/include/planning_control/self_h_obca/trajectory_optimizer.hpp#L78)

### 4.6 在同一引导上重新时间化

默认硬换挡模式把优化器可用墙钟时间的前 **2/3** 分给首次尝试。首次结果未通过时，仍有预算则在同一粗路径上重新计算分段初值，采用更接近原路径采样密度的节点数并延长时域。若紧凑网格的短区间使转向、停稳或局部避障修改空间不足，重新时间化可以给求解器更大的调整余地。已用的 QP、装配、求解和验收时间都计入 15 s 总预算。恢复结果也要完成硬求解与连续扫掠验收。[时域恢复与预算分配](../planning/self_h_obca/trajectory_smooth/src/trajectory_optimizer.cpp#L106)

默认 `ParkingPlanner` 此外保留原有的更密引导重采样机制。优化失败、已经进入避障求解且仍有剩余预算时，可将同一粗路径的降采样步幅减 1 后重试。前者是优化器内的时间化恢复，后者是规划入口的重采样重试。两者可从逐轮日志区分，均保留首条粗路径和它的挡位顺序。最小侵入松弛本阶段留作方案中的可选恢复方向。[规划入口的重采样重试](../planning/self_h_obca/include/planning_control/self_h_obca/parking_planner.hpp) · [OBCA 最小侵入式的论文依据](../paper/轨迹优化/H-OBCA/Optimization-Based_Collision_Avoidance.pdf)

## 5. 为什么选择这些设计

### 5.1 用纵向 QP 把时间化从整车非线性求解中拆出来

TDR-OBCA §III-A 先将 Hybrid A* 路径按挡位切开，再在各段上优化纵向行驶距离及其时间导数。DL-IAPS/PJSO §III-B 给出了常 jerk 下的三次位置曲线及离散积分关系，并在换挡处要求完全停车。沿一条给定粗路径时间化时，段长、挡位和端点速度都是已知量。把这些量固定后，可以先用只有线性约束的凸 QP 解决「这段路如何起步、推进和停车」，再把具体的转弯形状、障碍距离和停车位姿交给整车 NLP。这样的位置与速度初值来自同一进度函数，便于减少原先独立估计位姿、速度和控制时出现的动力学缺陷。[TDR-OBCA §III-A](../paper/轨迹优化/TDR-OBCA/TDR-OBCA_A_Reliable_Planner_for_Autonomous_Driving_in_Free-Space_Environment.pdf) · [DL-IAPS/PJSO §III-B](../paper/轨迹优化/Autonomous%20Driving%20Trajectory%20Optimization%20With%0ADual-Loop%20Iterative%20Anchoring%20Path%20Smoothing%20and%0APiecewise-Jerk%20Speed%20Optimization.pdf)

### 5.2 用梯形参考判断时长，并保留低成本对照

TPCKC §IV-A 在分挡位后生成梯形速度曲线并按时间采样。这给出一个以位移和加减速度限值为依据的时间化方案。当前实现用梯形曲线提供 QP 的进度参考，还用它检测给定时间网格是否连限加速度的距离要求都无法达到。对短泊车段，过短时长会出现加速和制动来不及完成的问题。时间留得过长又会增加轨迹执行时长或网格规模。先做便宜的距离可行性检查，再对必要的段延长时域，能把补救集中到具体段。保留纯梯形消融，可以对照同样的分段思想在加入 jerk 平方代价前后的交付结果。[TPCKC §IV-A](../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf)

### 5.3 把换挡从初值建议变成优化器的可行性要求

换挡点若只在初值上设零速，求解器仍可改变速度符号或在区间中越过零点。当前做法把挡位事件映射到实际节点并设为硬界，将「先停稳再换向」表达成可直接核验的约束。允许折返点在空间与时间上移动，给后端留出了避开墙角、调整转角和满足终点硬约束的空间。TDR-OBCA §III-C 对终点使用软代价，本项目按任务给定的目标泊车位姿和速度固定终端状态，并用统一的到位阈值单独报告本地 TDR-OBCA 的结果。[TDR-OBCA §III-C](../paper/轨迹优化/TDR-OBCA/TDR-OBCA_A_Reliable_Planner_for_Autonomous_Driving_in_Free-Space_Environment.pdf) · [硬换挡实现](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L199)

### 5.4 用整车与区间验收处理初值无法证明的几何问题

纵向 QP 按参考弧长推进，处理的是段内进度和纵向限值。车角扫掠还取决于转角、航向变化和障碍几何。前端优先重建原运动基元并复查车身候选位姿，后端保留整车矩形 OBCA、节点间控制回放和局部精化，最终按照实际交付的控制命令验证整段运动。Case 9 说明检查口径会改变结论。节点位姿线性插值重建曾在该例检出重叠，原控制命令回放的整车扫掠三轮均通过。正式执行约定采用原控制命令连续回放，严格交付率按这个口径统计。[在线扫掠](../planning/self_h_obca/src/replay.cpp) · [三轮独立回放](../output/self_h_obca_improvement2_tpcap2022/strict_retest/independent_replay.csv)

### 5.5 首先重试时间化，保留可解释的失败边界

对同一条路径改变时域和节点数，可以检验失败是否来自时间过紧或离散网格不合适，也避免把另一条路线的收益混入改进二。Case 19 在重新时间化后恢复交付，说明这一机制对部分困难例有效。起点前移 10 cm 的 Case 19 仍超时，说明在固定挡位顺序下，恢复的收益依赖引导和障碍余量。不同引导或不同换挡顺序适合在下一阶段单独对照。[Case 19 与扰动组记录](self_h_obca_improvement2_tpcap2022_results.md)

## 6. 改进结果

### 6.1 实验配置与消融

官方组为 TPCAP2022 初赛 20 例。比赛车轴距 2.80 m、宽 1.942 m、前悬 0.960 m、后悬 0.929 m。前进和倒车速限均为 2.5 m/s，加速度限值为 ±1.0 m/s²，转角限值为 ±0.75 rad，转角命令速率限值为 ±0.50 rad/s。端到端预算为 15 s。Self H-OBCA 的四种配置采用同一 Hybrid A* 首条粗路径，保留累加整车避障约束、局部网格精化和独立扫掠口径。压力组将 Case 8、19、20 的起点沿原航向各平移 ±0.10 m，保持原场景和停车目标。多折返组在官方与扰动样本中筛选粗路径实际至少换挡两次的任务。[基准设置和原始数据](self_h_obca_improvement2_tpcap2022_results.md#tpcap2022-配对结果)

| 消融方法 | 官方集严格交付 | 6 个扰动例 | 合并多折返组 |
| --- | ---: | ---: | ---: |
| 原降采样 | 17/20 | 5/6 | 6/7 |
| 分段梯形初值 | 16/20 | 5/6 | 3/7 |
| 分段 jerk QP 初值 | 16/20 | 4/6 | 4/7 |
| 分段 jerk QP、硬换挡和重新时间化 | **19/20** | **5/6** | **6/7** |
| 本地 TDR-OBCA，同一粗路径和连续验收 | 0/20 | 0/6 | 0/7 |

本地 TDR-OBCA 在预算内原生交付 17/20，其中 9/20 的原生末节点满足统一到位阈值。在相同连续控制回放口径下，17 条原生轨迹的终点位置误差中位数为 1.037 m。表中的结果对应仓库实现及上述测试约定。[TDR-OBCA 原生末节点与连续回放对照](self_h_obca_improvement2_tpcap2022_results.md#tpcap2022-配对结果)

完整模式相对仅 jerk QP 模式同时加入了硬挡位约束和重新时间化恢复。该比较支持完整方案的实测收益，二者各自贡献还需要独立开关的消融。原降采样与完整模式共同通过的官方 17 例中，每条初值的最大位置缺陷取中位数，从 **0.246 m 降至 0.00674 m**。最大航向缺陷的中位数从 **0.0818 rad 降至 0.000808 rad**。这些是后端用自身动力学检查初值时得到的缺陷，表明两组在初始状态和控制的动力学一致性上有较大差异。[初值缺陷口径及实测](self_h_obca_improvement2_tpcap2022_results.md#逐项验收)

### 6.2 官方交付及重点案例

- **Case 19** 在固定粗引导上的两次换挡全部保留，重新时间化后于 **4.073 s** 严格交付，执行时长 **108.00 s**。独立回放的两个换挡节点速度最大约为 $7.50\times10^{-16}$ m/s。[Case 19 轨迹](../output/self_h_obca_improvement2_tpcap2022/trajectories/official/run0/Case19_0_0_gear_hard.csv)
- **Case 20** 在首次分段时间网格上于 **0.311 s** 严格交付，执行时长 **19.86 s**，换挡处回放速度约为 $1.26\times10^{-13}$ m/s。[Case 20 轨迹](../output/self_h_obca_improvement2_tpcap2022/trajectories/official/run0/Case20_0_0_gear_hard.csv)
- **Case 7** 在默认规划入口三轮均停在粗路径搜索阶段，未生成可送入时间化的引导。三轮 60 次尝试无超时。57 条交付轨迹全部通过独立连续扫掠。按每例三轮取中位数再跨 20 例计算，端到端耗时中位数为 **111.24 ms**，P95 为 **4,271.04 ms**，统计包含 Case 7。[三轮复测逐例结果](../output/self_h_obca_improvement2_tpcap2022/strict_retest/per_case.csv) · [20 例粗路径与优化轨迹图册](../output/pdf/self_h_obca_tpcap2022_strict_retest.pdf)

### 6.3 专项验收判定

| 验收项 | 结果与判定 |
| --- | --- |
| 换挡和到位 | **达标。** 官方 19 条交付映射 22 次换挡。含扰动的 24 条交付共映射 27 次，回放换挡速度最大 **1.18×10⁻⁸ m/s**。回放最大终点误差为 **1.82×10⁻⁶ m、7.35×10⁻⁸ rad、1.18×10⁻⁸ m/s**。 |
| 多折返收敛 | **官方子集达标，合并组未达标。** 官方多折返组 **5/6 → 6/6**，增加 16.7 个百分点。合并扰动后 **6/7 → 6/7**。合并组基线为 85.7%，适用通过率门槛。共同通过的 5 例，后端 IPOPT 总迭代中位数 **111 → 80**，下降 27.9%。 |
| 执行时间 | **达标。** 官方共同通过的 17 例，从 **31.20 降至 19.20 s**，下降 38.5%。 |
| 纵向 jerk | **改善目标未达成。** 官方共同通过例的 jerk RMS 中位数从 **0.091 升至 0.443 m/s³**。 |
| 官方阶段交付 | **达标。** 15 s 内严格交付由 **17/20 → 19/20**，保留原有 17 例，新增 Case 19、20。 |

jerk RMS 用同一时间口径比较。对逐区间保持的加速度命令，以 0.10 s 为间隔重采样，计算相邻采样加速度差除以时间间隔，再取均方根。表中的数值是共同通过案例各条轨迹的 jerk RMS 的中位数。[专项口径、逐例状态和逐轮 IPOPT 数据](self_h_obca_improvement2_tpcap2022_results.md#逐项验收)

## 7. 尚存问题与阶段判断

1. **多折返收益对起点变化仍敏感。** 合并组中，官方 Case 19 由失败转为通过，同一场景起点前移 10 cm 的任务由通过转为超时。该扰动的粗路径预定三次换挡，原降采样解实际换向七次，硬换挡策略仅允许沿预定次序优化。固定挡位次序能控制交付的换挡行为，也会减少求解器可采用的机动方式。仅凭这一例还无法确定超时主要由档位序列、转向过渡或局部几何约束引起。[扰动任务记录](self_h_obca_improvement2_tpcap2022_results.md)
2. **QP 平滑的是初值，最终纵向命令仍可能变化较急。** 后端沿用原有时间、控制量和控制变化代价，并对加速度采用区间常值。它可以采用更短的执行时间或重新分配制动和起步。结果中执行时间明显下降，同时 jerk RMS 上升。本次实验尚未单独量化目标权重、紧凑时域和硬换挡约束各自对 jerk 的影响。
3. **转向执行器的过渡仍依赖后端。** 当前初值用弧长和航向差生成转角，纵向 QP 主要处理速度、加速度和进度。曲率急变处由后端转角命令速率约束调节。针对短时转向跳变，按转角对弧长的变化率限制纵向速度，以及增设显式转向停顿，仍属于可研究的方案。
4. **单条引导和时域恢复都有覆盖边界。** Case 7 无粗路径，时间初值无法启动。Case 19 官方例虽然交付，执行仍需 108.00 s。额外求解与重新采样消耗同一预算，困难任务仍可能超时。评估时应同时保留单例极值和共同样本的中位数。
5. **扰动样本量限制结论范围。** 合并多折返组只有 7 例，一个案例约占 14.3 个百分点。现有结果适用于这组固定场景的配对判断。固定挡位模式在更大分布上的通过率、尾延迟和执行质量仍需更多配对样本。

本阶段将改进二记录为 **「阶段目标达成，专项收益部分达成」**。当前集成版可以作为改进四的对照，保留官方三轮 **19/20**、Case 7 搜索失败、Case 19 扰动超时以及 jerk RMS 上升的记录，便于评估备用引导对搜索覆盖和困难例交付的贡献。[集成验收与复测数据](self_h_obca_integrated_acceptance_tpcap2022.md)

## 8. 代码与复现

实现完成时 Release 配置的 CTest 共 **8/8** 项通过。改进二专用测试覆盖分段常 jerk 的积分等式、重复点后的 **0.05 m** 真实反向短段、两个零速换挡点、非零任务端点速度，以及硬求解后的回放与换挡索引保留。[改进二专用测试](../tests/self_h_obca_improvement2_tests.cpp)

~~~sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --target self_h_obca_benchmark self_h_obca_improvement2_tests -j
ctest --test-dir build -R self_h_obca_improvement2_tests --output-on-failure

PYTHONDONTWRITEBYTECODE=1 python3 examples/run_self_h_obca_gear_validation.py \
  --output output/self_h_obca_improvement2_tpcap2022_reproduced

PYTHONDONTWRITEBYTECODE=1 python3 examples/run_self_h_obca_validation.py \
  --group adaptive_planner --budget 15 --repeat 3 \
  --tpcap-competition-limits --export-every-run \
  --output output/self_h_obca_improvement2_tpcap2022_reproduced/strict_retest

PYTHONDONTWRITEBYTECODE=1 python3 examples/report_self_h_obca_strict.py \
  output/self_h_obca_improvement2_tpcap2022_reproduced/strict_retest \
  --pdf output/pdf/self_h_obca_improvement2_strict_reproduced.pdf
~~~

[默认配置与代码入口](../planning/self_h_obca/README.md#gear-preserving-temporal-warm-start) · [配对消融逐例原始记录](../output/self_h_obca_improvement2_tpcap2022/attempts.csv) · [配对消融 IPOPT 逐轮记录](../output/self_h_obca_improvement2_tpcap2022/rounds.csv) · [官方三轮独立回放](../output/self_h_obca_improvement2_tpcap2022/strict_retest/independent_replay.csv)
