# 非结构化自动泊车中的 H-OBCA 改进与验证方案

**建议优先实现整车 OBCA 关键约束累加，再改进换挡段时间初值和连续扫掠约束，最后加入由后端反馈触发的多条引导。** 四项改进保留 `planning/self_h_obca` 的 Hybrid A* → IPOPT 轨迹优化框架，分别针对障碍物数量增加、狭窄车位多次换挡、节点间车角侵入和首条粗路径选错通道。连续扫掠验收应在开发起点接入所有实验，第三项的算法增量是把发现的问题送回优化器并修复。

## 1. 应用范围与现有实现

研究对象是低速单车在非结构化空间中的**入位**。地图提供静态多边形或半空间障碍、起点和目标后轴中心位姿，允许前进、倒车、停车换挡。覆盖路缘、墙、立柱、斜停邻车、窄巷和不规则泊位，支持平行、垂直和斜列等终端姿态，地图无需提供车道参考线。凹障碍按原边界顺序分解成凸片，物理边界若确实禁止越过则按墙体或整车包容约束处理。地图搜索窗口仍用于限制搜索位置。行人、运动邻车、定位和跟踪误差另有输入条件，本方案的几何结论针对给定地图、车辆模型和约定的控制轨迹。[场景与矩形裁剪](../planning/self_h_obca/src/scene.cpp#L47) · [TPCAP 原文 §IV–V](../tpcap2022/Online_Competition_of_Trajectory_Planning_for_Automated_Parking_Benchmarks_Achievements_Learned_Lessons_and_Future_Perspectives.pdf)

| 现状 | 对非结构化泊车的影响 |
| --- | --- |
| `ParkingPlanner::plan` 执行一次搜索和一次优化。Hybrid A* 用二维障碍距离策略，Reeds–Shepp 候选按长度顺序检查并返回第一个可行连接。`best` 的键只有离散位置与航向，边代价还用到来向和上一次转角。 [规划入口](../planning/self_h_obca/include/planning_control/h_obca/parking_planner.hpp#L23) · [搜索实现](../planning/self_h_obca/hybrid_a_star/src/hybrid_a_star.cpp#L187) | 离障碍更远或具有更好换挡位置的粗路径可能被合并或排在首次返回之后。后端一次局部求解难以切换绕行侧。 |
| `BuildWarmStart` 用投影弧长估算速度，在原始折返点令初值速度为零，随后按固定步幅下采样。NLP 硬固定起终状态，使用全程共享步长，未硬绑定换挡节点和档位符号。 [初值实现](../planning/self_h_obca/trajectory_smooth/src/warm_start.cpp#L28) · [NLP 构造](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L158) | 降采样可能跨过短换挡段。极窄车位需要若干短距离调整，初值动力学残差和最终到位会同时受影响。 |
| 障碍约束按每个区间起点 × 所有凸障碍生成，单块含 `m+4` 个几何对偶变量和四行约束，`m` 为凸片边数。CDC 模式用中点 RK2，TCST 模式用 Euler。硬模式回查所有节点，另有最小侵入软模式。当前已有二维解析固定姿态对偶初值。 [障碍块](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L219) · [对偶初值](../planning/self_h_obca/trajectory_smooth/src/dual_certificate.cpp#L12) · [输出验收](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L458) | 远处障碍也扩大 NLP。一组有效的节点分离证书仍可能伴随节点间车角扫过障碍。软模式的原生成功仅表示获得了软问题结果。 |

CDC 2018 的核心是先粗搜再以完整车身 OBCA 优化。TCST 2021 给出凸集间距离、符号距离与最小侵入的光滑重写。下文把完整矩形与凸障碍的分离块作为共同基础。仓库中 `planning/h_obca` 和 `planning/self_h_obca` 当前逐文件相同，根 CMake 编译前者，两个目录的公开符号同名。开发时应冻结当前源码作为基线，再通过独立构建目标或独立 benchmark 可执行文件接入改进版。`parking_benchmark baseline` 当前对应 `planning/self` 路线，不能作为这份 H-OBCA 的直接换名入口。[CDC 2018 §II–III](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/H-OBCA/Autonomous_Parking_Using_Optimization-Based_Collision_Avoidance.pdf) · [TCST 2021 §IV–V](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/H-OBCA/Optimization-Based_Collision_Avoidance.pdf) · [根构建](../CMakeLists.txt#L13) · [现有 benchmark 入口](../examples/parking_benchmark.cpp#L500)

本仓库有一批历史 CDC 2018 配置在 TPCAP20 上原生通过 19/20，其中 17/19 条输出由相邻位姿线性插值细采样检出节点间重叠，全部尝试耗时 P95 为 12.492 s。该批只运行一次，采用历史车辆与求解配置，几何诊断也依赖重建方式。它说明应检查节点之间的运动，并为尾延迟提供诊断线索。正式基线需以第 4 节的方法重新测量。[历史复测](../output/tpcap2022_hobca_paper_aligned/comparison.md)

## 2. 改进点，按优先级

### 1）累加关键时刻与凸障碍对，保留整车 OBCA

**目标。** 减少位置较远的障碍对优化变量和求解尾延迟的影响，同时覆盖尖角、细杆、墙边和整车矩形的边—边交叉。主要受益于 TPCAP Case 4–6、20 和地图包含大量旁侧障碍的停车场。

**方法。** 对轨迹时刻 $k$ 和凸片编号 $j$ 使用键 $(k,j)$。激活时直接复用原 `addObstacle` 的完整约束。对 $O_j=\{o:A_j o\le b_j\}$ 与车体坐标系矩形 $B=\{b:Gb\le g\}$，采用现有分离式

$$
(A_jp_k-b_j)^\top\lambda_{kj}-g^\top\mu_{kj}\ge d_\star,\qquad
G^\top\mu_{kj}+R(\theta_k)^\top A_j^\top\lambda_{kj}=0.
$$

$\lambda,\mu\ge0$。距离模式用 $\|A_j^\top\lambda\|_2\le1$，符号距离模式用等式。$d_\star$ 含预先规定的净空及分离数值余量，采用与全量对照相同的口径。CDC 或 TCST 的其他状态、控制与代价设置在首轮消融中保持一致。[OBCA §IV-A](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/H-OBCA/Optimization-Based_Collision_Avoidance.pdf) · [当前 `addObstacle`](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L355)

1. 用当前粗路径为参考建第一批键。有限凸片用包围盒空间索引查可能接近者，墙半空间等无界凸片直接保留，或独立证明与可达包络分离。急转、换挡和泊位口先加入附近障碍。可证剔除依靠位姿变化界。若本轮硬信赖域满足 $\|p-p^0\|\le r_p$、$|\theta-\theta^0|\le r_\theta$，车身任一点相对参考最多移动 $\eta=r_p+2r_B\sin(\min(r_\theta,\pi)/2)$，其中 $r_B$ 是后轴中心至最远车角距离。参考整车到该凸片的距离可靠下界大于 $d_\star+\eta$ 时，该键在此信赖域内冗余。越出或扩大信赖域时重算。该判据只需要距离下界，因而包围盒已能证明分离时直接跳过精确距离计算。
2. 对少量激活键构造稀疏 NLP，求解后用原始障碍几何独立核查全图节点。有限多边形用完整矩形交叠及边段距离，无界凸片用半空间裁剪与距离界。将实际违反或近阈值且可能在下一轮违反的键追加，并沿累计行驶时间或弧长传播到邻近节点。用时间窗或弧长窗可适应第三项的非均匀网格。已有变量按键继承，新增键按当前位置调用 `SignedDistance` 初始化，旧证书在位姿变化大或明显失效时重算。IPOPT 内部分离乘子与 OBCA 几何对偶变量采用各自的键映射。
3. 若约束反复在相邻时刻迁移、活跃占比过高或稀疏子问题停滞，按剩余预算扩大局部障碍集或回退到全量 OBCA。固定网格与候选内的激活键只增不减。重建网格时按稳定区间标识和相对位置映射，并重新检查。单纯由局部距离估计省略的键都经过后验检查。约束集增长只保证检查过的键会被纳入，非凸子问题的收敛和全局最优仍需实测。高频碰撞密集到接近全量时，多轮重建可能更慢，直接保留全量解作为测速对照。

**验证。** 在固定引导、时间网格、运动模型、目标函数和验收器下比较全量 OBCA、只做一次固定距离筛选、累计整车 OBCA。在相同几何上做只检查双向 V2P 的诊断消融。记录每轮活跃键比例、对偶变量数、非零元数、装配时间、IPOPT 时间和回退次数。可人工构造车身横向细杆穿越且双方顶点均在对方之外的测试，检查整车键的触发。

#### 参考论文与理由

- 借鉴发现冲突后累加约束，并向邻近时刻传播。论文的 Case 14 出现细针状障碍与车体边交叉、双方均无顶点侵入的情形。本方案以整车和凸障碍片作为激活单位，保留累加带来的规模收益，同时覆盖这种泊车几何。 [TPCKC · §II、§IV 算法 1–2、§V-E](../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf)
- 沿用整车矩形与凸障碍之间的距离对偶式。窄车位里车角、墙边和尖角都会限制机动空间，完整几何约束可以表达这些接触关系，并复用现有 `addObstacle` 与解析对偶初值。 [Optimization-Based Collision Avoidance · §IV-A](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/H-OBCA/Optimization-Based_Collision_Avoidance.pdf)
- 借鉴用参考轨迹和信赖域减少待处理约束的思路。在目标泊位附近，决定可行性的通常是少数近处障碍。本方案以矩形最大位移界证明远处障碍在信赖域内冗余，激活对的分离方向继续由 OBCA 求解。 [PSRO · §3.1–3.2](../tpcap2022/second/High-performance%20Trajectory%20Optimization%20for%20Automated%20Parking%20via%20Half-space%20Constraining%20Theory%20%281%29.pdf)
- 借鉴随参考轨迹和信赖域变化更新障碍候选。狭窄泊车时车身会反复前后移动，某一轮远离车尾的障碍下一轮可能限制车头，扩大信赖域或重建网格时需要重新筛选。 [Anytime PSRO · §III-C/D](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/An_Anytime_Trajectory_Optimizer_for_Accurately_Parking_an_Autonomous_Vehicle_in_Tiny_Spaces.pdf)
- 将迭代走廊作为压缩约束规模的对照。走廊随参考轨迹变化，窄口和斜停邻车周围的走廊可能限制可用机动空间。由此检验只对关键障碍对施加整车约束时，能否在提速的同时维持窄位通过率。 [LIOM · §III–IV](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Optimization-Based_Trajectory_Planning_for_Autonomous_Parking_With_Irregularly_Placed_Obstacles_A_Lightweight_Iterative_Framework.pdf)
- 借鉴利用参考轨迹识别局部相关障碍的思路。复杂泊车地图里，约束集中在不同转弯和入位时刻，因此可随时间只激活局部障碍，并用原始几何独立复核。 [Safe Travel Corridors · §III–IV](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/STC/Maneuver_Planning_for_Automatic_Parking_with_Safe_Travel_Corridors_A_Numerical_Optimal_Control_Approach.pdf)

#### 验收目标

- **约束规模。** 在 TPCAP Case 4–6 和冗余障碍压力组，固定引导、网格和时间模型。对每个场景，用外循环中单轮最大活跃障碍对数除以全量对数。各场景比例的中位数应 **≤40%**。发生全量回退时，该轮按全量计入。
- **规划耗时与通过率。** 相对同配置的全量 OBCA，冗余障碍组的端到端耗时 **P95 降低至少 30%**，同一截止时间内的严格通过率至少持平。耗时计入筛选、NLP 重建、重求解和在线验收。普通场景中，相对 A0，共同通过案例的端到端中位耗时增幅 **≤10%**。
- **薄壁反例。** 预设的细杆或薄墙与车身边交叉、两侧均无顶点侵入的测试，应全部检出冲突，并触发对应整车障碍对的检查或激活。与本地 TPCKC 比较这些反例的检出及修复结果，并报告共同通过案例耗时。

### 2）保留换挡事件的时域初值与分段恢复

**目标。** 对于车位宽度略大于车宽、须前后反复纠姿的场景，给 IPOPT 一条已经具备合理停车点、速度、前后挡顺序和转向节奏的初值，提高硬终端问题的收敛率。主要关注 TPCAP Case 7–8、19 和窄位扰动集。

**方法。**

1. 根据 `PlanResult.directions` 提取每次换挡和短行驶段，按路径点关联的入段/出段约定识别折返点，预先处理重复点和零长段，保留真实短段。用各段的非负局部行驶距离 $s_i$ 参数化参考曲线，档位 $\sigma_i\in\{-1,+1\}$，车速为 $v=\sigma_i\dot s_i$，加速度为 $a=\sigma_i\ddot s_i$。折返边界要求 $v=0$，并保留原始起终速度参数。分段插值采用同一航向分支，先验证车体几何，准备回退到原运动基元。
2. 对每段先依据距离、该挡速度上限、加速度上限和进出端速度估计时间，再在固定试算时间格上解凸分段 jerk QP。优化 $s_i,\dot s_i,\ddot s_i$ 和分段常值 jerk，以积分等式连接。若子步长为 $h$、常值 jerk 为 $j$，则下一节点为 $s^+=s+hw+h^2b/2+h^3j/6$、$w^+=w+hb+h^2j/2$、$b^+=b+hj$，其中 $w=\dot s_i$、$b=\ddot s_i$。QP 约束非负段内速度、加减速界、起终距离和速度，代价可用 jerk 平方与进度参考偏差。生成初值后检查段内二次速度的极值，必要时在固定的段内时刻对纵向速度 $w(t)$ 另加上下界，或缩短子步。初值曲率由粗路径基元或经检查的连续插值获得，映射为转角。转角连续的参考段可用 $|d\delta/ds|\,\dot s\le\dot\delta_{\max}$ 给节点速度封顶。解析连接的转角跳变需留出时间给后端转向，如在允许静止转向时插入零速转向停顿，其时长依赖转角变化和现场执行器约束。在硬件禁止静止转向的配置下，让后端在前后行驶段平滑过渡，或换用另一条引导。
3. 将每个折返点映射到明确的优化节点。初值位置与航向来自该段参考，速度与加速度来自 QP，并用原 IPOPT 模型粗测动力学残差。低成本消融先只替换初值，并把挡位符号换算纳入曲率计算，即有向曲率为 $\kappa= (d\theta/ds_i)/\sigma_i$。完整版本在后端给每段添加速度符号界、折返点零速和起终状态硬约束，求解中允许折返点位姿和时间移动。先可用共享步长加分段节点数对齐，第三项接入后使用分段时长与局部步长。允许在起终任务要求确实为停车时选用 $v_f=0$。该阶段暂沿用命令节点的转角速率口径。
4. 当 QP 时长过短时增加该段时长或节点，再试硬模型。若单段因参考几何或挡位过渡本身不可行，应在预算内换用另一候选。局部恢复阶段如需使用 TCST 最小侵入式的松弛，仅给活动几何块附加非负侵入量，作为后续硬优化初值。成功仍要求消除松弛并完成硬终端、动力学和全程独立验收。错误的换挡次序应由第四项切换候选。按同一换挡序列盲目增加迭代预算可能放大耗时。

**验证。** 固定粗路径与后端几何，比较当前降采样、分段梯形、分段 jerk QP、分段 jerk QP 加硬换挡约束。另记松弛恢复的额外收益与耗时。记录真实折返点保留数、初始缺陷、各段时长、NLP 迭代和硬终端通过率。把 TDR-OBCA 的终端误差和同一到位阈值下的通过率单独列出。舒适性报告最大和 RMS 纵向 jerk、最大转角节点差分速率和泊车执行时间，保留换挡次数。

#### 参考论文与理由

- 借鉴按档位分段构造时间初值。在极窄泊位，向前调整与倒车入位之间的真实停车点值得保留。本方案在 NLP 中明确约束换挡零速和目标位姿，并沿用项目已有的解析几何对偶初值。原文的求解器失败率来自其专用起点实验。原文用负变量表达安全距离，仍要求车障正分离。 [TDR-OBCA · §III-A/B/C、§IV](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TDR-OBCA/TDR-OBCA_A_Reliable_Planner_for_Autonomous_Driving_in_Free-Space_Environment.pdf)
- 借鉴对每段前进或倒车分别优化纵向 jerk、速度和加速度。短换挡段常需要在较少的行驶距离内完成起停，分段 QP 可生成满足这些边界的初值，并直接检查段内速度极值。 [DL-IAPS/PJSO · §III-B](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Autonomous%20Driving%20Trajectory%20Optimization%20With%0ADual-Loop%20Iterative%20Anchoring%20Path%20Smoothing%20and%0APiecewise-Jerk%20Speed%20Optimization.pdf)
- 借鉴梯形分段速度与按时间重采样。将它作为轻量初值对照，可判断保留折返点是否已足以改善收敛，以及额外的 jerk QP 是否值得。 [TPCKC · §IV-A](../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf)
- 借鉴车式机器人的正反向运动与时间联合表达。泊车折返包含方向变化和零速事件，因此以有符号车速和段边界描述档位，并区分粗路径曲率与时间化后的控制量。 [Kinodynamic Trajectory Optimization and Control for Car-like Robots · §II–III](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TEB/Kinodynamic_trajectory_optimization_and_control_for_car-like_robots.pdf)
- 借鉴最小侵入式松弛作为局部恢复初值。窄位中，粗路径降采样或时域投影可能产生暂时的车身侵入，软问题可给后续硬求解提供起点。最终轨迹仍需满足整车分离和严格到位。 [Optimization-Based Collision Avoidance · §IV-B](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/H-OBCA/Optimization-Based_Collision_Avoidance.pdf)

#### 验收目标

- **换挡及到位。** 选中引导上的每个真实换挡点均须映射到优化节点，NLP 在换挡节点约束零速。独立回放中换挡速度绝对值应 **≤0.02 m/s**。终点通过全局统一验收，后轴位置误差 **≤0.10 m**、包角误差 **≤0.05 rad**、终端速度绝对值 **≤0.10 m/s**。带松弛的恢复结果须完成硬求解和验收后才计为成功。
- **收敛收益。** 在固定引导和整车避障模型的多折返困难组，相对当前 A0 的降采样初值，等预算内硬终端通过率提高 **至少 10 个百分点**。若基线通过率已超过 90%，则要求通过率至少持平，且共同通过案例的后端迭代中位数下降 **至少 20%**。另在同一到位口径下报告 TDR-OBCA 的结果。
- **执行质量。** 在共同通过案例上，泊车执行时间中位数增幅 **≤5%**，纵向 jerk 的 RMS 中位数力争下降 **至少 10%**。两组采用同一时间重采样和 jerk 计算口径。

### 3）用连续车身扫掠证据触发局部网格精化

**目标。** 发现并修复“优化节点均无碰撞，节点之间车角侵入”的轨迹。在柱角、细墙、窄口转弯处细化，空旷通道维持粗网格。先把统一的离线验收接到 A0 和所有对照，再接入在线验收与加点反馈，量化查出问题和修好问题各自的贡献。

**方法。**

1. **统一运动语义。** 改进版优先使用区间内恒定转角命令 $\delta_k$、恒定纵向加速度 $a_k$ 的自行车精确流。设 $h_k$ 为区间长度，$s(\tau)=v_k\tau+a_k\tau^2/2$，$\kappa_k=\tan(\delta_k)/L$，$z=\kappa_k s(\tau)$，则 $\theta(\tau)=\theta_k+z$，$p(\tau)=p_k+s(\tau)\operatorname{sinc}(z/2)e(\theta_k+z/2)$，其中 $e(\theta)=(\cos\theta,\sin\theta)$，$\operatorname{sinc}(x)=\sin(x)/x$ 且 $\operatorname{sinc}(0)=1$。位置过渡在直行处采用稳定展开并核对一、二阶导数。$v(\tau)=v_k+a_k\tau$。将同一过渡用于改进版动力学等式和输出重建。从初态连续传播完整控制序列，并检验传播结果与离散节点的一致性及最终到位。原生 CDC/RK2 和 TCST/Euler 配置仍按其离散模型统计残差，并额外做连续回放。节点差分转角速率为控制命令指标。若需要连续执行器转角速率保证，需把实际转角加入状态，使用有界 $\dot\delta$ 和带误差界的积分，再复用下方的扫掠判据。
2. **构造整车包络判据。** 对子区间 $I=[a,b]$ 以中点 $m$ 的车身位置计算障碍距离可靠下界 $\underline d_m$。车身任一点相对中点足迹的位移不超过

   $$
   B_I=(1+r_B|\kappa_k|)\max\left\{\int_a^m |v(t)|dt,\int_m^b |v(t)|dt\right\}.
   $$

   该式将后轴平移弧长和车角旋转位移相加。若区间中有零速点，分段计算 $|v|$ 积分。对静态障碍，所有时刻的距离均至少为 $\underline d_m-B_I$。其大于验收净空及数值余量时可确认整个子区间通过。例如取 $r_B=3.89$ m、$|\kappa_k|=0.2$ m$^{-1}$、中点至任一端的弧长上界为 0.04 m，则 $B_I=0.07112$ m。中点可靠净空 0.10 m 可给出至少 0.02888 m 的区间净空下界。用膨胀包围盒先排除远处有限凸片，无界墙体继续独立检查。若浮点误差界未建立、距离过小或递归预算耗尽，结果为“未认证”。中点或端点一旦接触或侵入，直接记录区间、障碍和最差时刻。严格认证需对距离下界和运动上界使用经验证的数值误差余量或外向舍入。几何保证只覆盖这条名义运动、地图和车身模型。
3. **把未通过区间送回后端。** 对真实碰撞或重复未认证的区间，优先在冲突时刻添加状态节点并把该凸片对应的完整 OBCA 块激活，局部两侧也可加活动键。新增初值用解析流拆分旧区间，保持时间与控制一致，并重新核查换挡边界。局部网格设定最小步长、节点增长上限和重求解上限。稀疏局部步长版本用 $T=\sum h_k$，以物理时间对代价进行积分，差分速率用约定的节点间实际时间。固定网格对照使用同一代价口径，避免细化改变权重。若后续优化失败或超时，可以返回此前已完成所有验收的同场景候选。尚无合格输出时返回相应失败原因。

**验证。** 使用同一搜索和相同控制模型，比较固定粗网格、固定细网格、粗网格加只诊断的验证器、粗网格加局部精化。报告粗轨迹节点通过但扫掠失败数量、最终验收率、首个证据时刻、修复比例、区间细分数量和时间。在两端整车无碰撞的解析转弯上布置短墙或柱角，使扫过的车角在中间侵入，额外测试零速附近和无界墙。量化最小净空余量对窄位成功率的影响。

#### 参考论文与理由

- 以节点分离和中点 RK2 作为基线。非结构化泊车中，后轴移动很小也可能伴随前角较大的扫掠，因此增加和实际控制重建一致的区间验收。 [Autonomous Parking Using Optimization-Based Collision Avoidance · §III、式 (7)](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/H-OBCA/Autonomous_Parking_Using_Optimization-Based_Collision_Avoidance.pdf)
- 借鉴用扫掠碰撞定位需要修正的局部区间。对柱角、尖墙和窄口转弯，本方案把冲突时刻和凸障碍编号送回 IPOPT，局部增加状态节点和完整 OBCA 约束。 [B-Spline With Incremental Path Flattening · §III-C、§IV](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Safe_and_Efficient_Trajectory_Optimization_for_Autonomous_Vehicles_Using_B-Spline_With_Incremental_Path_Flattening.pdf)
- 借鉴将相邻节点的时间间隔纳入稀疏优化。靠近车位口时可缩小时间步长，空旷通道仍保留较大步长。目标积分和控制差分都按实际经过的时间计算。 [Timed-Elastic-Bands · §II](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TEB/Timed-Elastic-Bands_for_time-optimal_point-to-point_nonlinear_model_predictive_control.pdf)
- 该研究指出配置点均满足避障约束时，区间内部仍可能违约。它支持为每个运动区间设置独立验收判据，并用均匀细网格作为局部精化的对照。 [A Guaranteed Collision-Free Trajectory Planning Method for Autonomous Parking](https://doi.org/10.1049/itr2.12028)
- 借鉴以扫掠运动的保守包络给出区间安全证据。低速泊车可用后轴累计位移和车角旋转界，构建原始矩形到静态障碍的整个区间净空下界。 [A Differentiable Signed Distance Representation for Continuous Collision Avoidance](https://arxiv.org/abs/2302.09704)
- 该预印本用扫掠余量收缩区间走廊并检查优化迭代。它提供连续几何的近邻方法。本方案沿现有 IPOPT 结构，仅在扫掠检查未通过的局部区间回填 OBCA 块。 [Dynamics-Aware Adaptive Corridors for Certified Nonholonomic Motion Planning](https://arxiv.org/abs/2610.05796)

#### 验收目标

- **连续几何验收。** 声称通过的轨迹，在共同验收器和独立复核中均应为 **0 条整车扫掠碰撞**。预设的节点间漏检反例全部应判定为碰撞或未认证，任何未认证轨迹均不计作通过。
- **局部精化收益。** 固定搜索、运动模型和净空，采用同一个区间验收器与均匀细网格比较。在局部冲突压力组，两者在同一预算内的严格通过率至少持平，且在共同通过案例上，最终优化节点数中位数减少 **至少 30%**。
- **修复验证。** 单列“粗网格加只诊断”与“粗网格加局部精化”的结果，逐例记录查出的冲突、修复后通过的案例、未认证与回退次数，并比较首次合格交付耗时。仅新增碰撞诊断的案例不能计入修复数。

### 4）保留通道与换挡差异，由后端故障触发补搜

**目标。** 在歪停邻车、场地立柱、入口狭窄或多个绕行通道并存时，首条通过碰撞采样的几何路径可能紧贴障碍或带有难以时间化的换挡段。以同一规划预算保留少量可区分的备选，优先提升难例的首次合格交付率。

**方法。**

1. 修改 `Grid`/`best` 的标签，至少在泊位入口附近区分到达挡位及离散转角档，也可为同格保留有限个不同标签。按需对窄口与折返区启用短运动基元或更细航向格。现有二维距离队列继续提供覆盖，辅助队列用 Reeds–Shepp 距离、瓶颈净空或前方可用转向空间来排序。当前障碍膨胀的二维策略可以作为工程引导，完整性和次优界须另外证明。候选车体几何采用矩形裁剪并在窄口使用第三项的扫掠验证思路检查连续运动基元。[搜索状态、代价和裁剪](../planning/self_h_obca/hybrid_a_star/src/hybrid_a_star.cpp#L84)
2. 对同一次搜索保存多个通过几何检查的 Reeds–Shepp 连接，并从目标附近以有限深度反向生成入位段。反向树接入时将拼接段按执行方向重算档位、转角与过渡代价。用折返顺序、折返点位置格、所过窄口和从代表性障碍哪一侧通过对候选去重。该签名只用于区分可优化初值。优先比较近似执行时间、换挡次数、窄口净空和 QP 时域初值可行性。首条候选验收后即可交付，并在仍有预算时尝试优化已有合格结果。
3. 前端达到扩展上限时，在剩余预算内加密终端入口或启动反向入位段。后端初值难以满足速度与换挡边界时，优先尝试换挡序列不同的候选。连续几何精化长期卡在同一障碍时，降低同一绕行侧候选的优先级。使用共享墙钟截止、候选上限（初值建议 3 条，开发集内标定）和相同后端预算，比较候选策略。候选全失败时返回可归因的失败状态。

**验证。** 先固定后端比较原单候选、改进标签但单候选、最多三条按几何代价排序、以及带后端反馈的候选。至少报告粗搜通过率、展开节点、不同候选种类和数量、两类候选谁首次通过、首次合格耗时、外层失败原因。普通泊位上测量额外开销，窄口和多通道上测量由第二条或第三条路线挽救的数量。

#### 参考论文与理由

- 借鉴将二维全局引导用于 Hybrid A* 的扩展排序。障碍分布不规则时，粗层引导可先提示可通行区域，再由整车运动基元验证转弯和倒车。 [Guided Hybrid A* · §II-C](../paper/%E6%B7%B7%E5%90%88A/A_Guided_Hybrid_A-Based_Path_Planning_Method_for_Autonomous_Driving.pdf)
- 借鉴主启发式与辅助队列并用。距离较短的路径可能经过狭窄入口，用净空和目标附近的机动空间辅助排序，可以让后端更早试到容易时间化的候选。 [Multi-Heuristic Hybrid A* · §3](../paper/%E6%B7%B7%E5%90%88A/Search-Based_Path_Planning_Algorithm_for_Autonomous_Parking_Multi-Heuristic_Hybrid_A.pdf)
- 借鉴从目标反向搜索并用 Reeds–Shepp 连接。极窄车位允许的末端接近方式有限，先构造短入位段，可以为正向搜索提供可验证的接续对象。 [Research on Automatic Parking Path Planning Based on Bidirectional Hybrid A-Star · §II-B/C](../paper/%E6%B7%B7%E5%90%88A/Research_on_Automatic_Parking_Path_Planning_Based_on_Bidirectional_Hybrid_A-Star_Algorithm.pdf)
- 借鉴 Voronoi 势场和偏斜邻车的场景设置。邻车的车角会把较宽通道变成斜向瓶颈，可用其净空给候选排序。末端仍采用泊车任务给定的目标位姿。 [Adjacent Vehicle Deviation 场景的双向 Hybrid A* · §2–3](../paper/%E6%B7%B7%E5%90%88A/An_Efficient_Bidirectional_Search_Hybrid_A_Method_for_Parking_Path_Planning_in_Adjacent_Vehicle_Deviation_Scenarios_to_Enhance_Passenger_Comfort.pdf)
- 借鉴分别保留不同绕行通道的候选。车辆靠近目标后，绕同一侧的轨迹还可能因换挡位置不同而产生不同的优化结果，所以候选标识也记录换挡布局。 [Integrated Online Trajectory Planning and Optimization in Distinctive Topologies · §3–4](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TEB/Integrated%20online%20trajectory%20planning%20and%20optimization%20in%20distinctive%0Atopologies.pdf)
- 借鉴识别窄通道并在瓶颈附近分段搜索。对狭窄泊位入口，可只在局部提高航向和运动基元分辨率，以控制整体扩展数。 [Trajectory Planning for Autonomous Valet Parking in Narrow Environments · §III-A/B](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Trajectory_Planning_for_Autonomous_Valet_Parking_.pdf)
- 借鉴广义 Voronoi 图提供通道提示。不规则障碍形成多个绕行分支时，这些提示有助于少量候选覆盖不同通道，最终接续仍由泊车运动和整车几何检查决定。 [A Lightweight Optimal Trajectory Planning for Smart Summon · §III-B/C](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/A_Lightweight_Optimal_Trajectory_Planning_for_Smart_Summon_in_Highly_Complex_and_Irregular_Parking_Lot_Scenarios.pdf)
- 采用 Case 9–12 检验绕行通道的选择，并用 Case 7、19 检验狭窄泊位或掉头后入位。两类场景可分别衡量根据冲突位置补搜和根据换挡初值失败补搜的收益。 [TPCAP 竞赛论文 · §IV](../tpcap2022/Online_Competition_of_Trajectory_Planning_for_Automated_Parking_Benchmarks_Achievements_Learned_Lessons_and_Future_Perspectives.pdf)

#### 验收目标

- **难例通过率。** 在预先定义的窄位或多通道压力组，固定同一后端、搜索标签和墙钟预算。相对只返回一条引导的版本，带备选和后端反馈的版本的严格通过率应提高 **至少 10 个百分点**。
- **普通场景开销。** 在普通泊位的共同通过案例中，首次合格交付耗时中位数增幅 **≤10%**。另与有备选但按几何代价排序的版本比较，逐例记录补搜原因、首次通过的候选序号及额外耗时。
- **TPCAP 粗搜覆盖。** 初赛 20 例中至少 **19/20** 能在预设搜索预算内生成通过前端整车几何检查的引导，挑战 **20/20**。Case 7 和 19 分别记录前端搜索、时间化、后端求解和扫掠中首先未通过的阶段。粗搜达标与整系统严格交付分别计数。

## 3. 改进后算法的工作流程

```text
统一坐标与原始障碍几何
  → Hybrid A* 返回首条引导，按预算保留不同的备选
  → 换挡分段、构造时域初值
  → 激活整车 OBCA 关键对，求解带硬终端的轨迹
  → 独立检查几何、动力学、换挡与到位
       缺少关键约束 → 累加障碍对后重求解
       节点间冲突   → 局部细化并激活冲突对
       初值或通道失效 → 恢复一次或切换引导，遵守总预算
       验收通过     → 交付并保存，剩余预算允许时改善质量
```

关键对累加决定**约束哪些障碍**，局部网格精化决定**在哪些时刻加约束**。前者在固定网格上也可单独验证，后者在全量约束模式下也可单独验证。分段初值改善同一路径的时域可行性，多候选负责切换路径或换挡序列。四项通过明确接口衔接，便于查明收益来自哪一层。两项建议作为研究主线的贡献是完整 OBCA 约束生成及区间证据反馈。换挡时间化和候选补救分别提供收敛与难例覆盖增益。

## 4. 对照设计与预注册目标

### 4.1 与哪些算法比较

| 对照 | 配置和比较重点 |
| --- | --- |
| **A0，当前 `self_h_obca`** | 冻结本次逐文件一致的源码。原生组记录 CDC 2018 与 TCST 2021 硬距离模式，保留原参数供复现。主因果对照用统一车身、限值、输入和验收器下的 CDC 结构，以 A0 为锚逐项添加功能。TCST 最小侵入提供恢复消融，它的原生 `success` 不能直接计为通过。 [H-OBCA 模式](../planning/self_h_obca/README.md) |
| **全量 OBCA 与均匀细网格** | 同一初值、同一运动模型、同一换挡/时间目标和验收口径。用于分别检验稀疏约束和局部精化。改动力学时增加“精确流 + 全量 + 固定网格”一组，隔离积分模型变化的影响。为稀疏化还保留静态距离筛选对照。 |
| **TPCKC，本仓库复现** | 用公开复现的 V2P 与累加策略比较约束规模、后端和总耗时、细杆边交叉。用全部 20 例和论文的 18 例子集分别报表。原文 18 例排除了 7、19，在 Table II 的比较中为 94% 成功，0.611 s 平均 CPU，依赖论文硬件、初始化及计时范围。这些值可复现定位，作为外部文献结果引用。 [原文 §V-B/E](../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf) · [TPCKC 代码说明](../planning/tpckc/README.md) |
| **TDR-OBCA，本仓库复现** | 原生固定步长和软终点，统一验收独立检查到位、时间、换挡与舒适性。若可共用初值，另做同引导的消融以区分时间化与终端处理。 [TDR-OBCA 代码说明](../planning/tdr_obca/README.md) |
| **LIOM，本仓库走廊基线** | 走廊方法对照，重点看不规则和极窄泊位的通过率与大量远处障碍时的延迟。通过 `planning/self` 的 LIOM 基准入口运行，并记录具体模式。PSRO 可在有可运行且可验收的实现时作为补充对照。 [LIOM 原文](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Optimization-Based_Trajectory_Planning_for_Autonomous_Parking_With_Irregularly_Placed_Obstacles_A_Lightweight_Iterative_Framework.pdf) · [基准入口](../examples/parking_benchmark.cpp#L500) |
| **相同后端的前端对照** | 原 Hybrid A* 单引导作为主要对照，叠加“多标签 + 单引导”“有备选 + 无反馈”“有备选 + 有反馈”。相同扩展/时间预算，区分改搜索和多次尝试的收益。 |

旧实验有可复用的 OBCA benchmark 适配器示例。接入时使 H-OBCA、改进版、TPCKC 和 TDR 都导出相同字段（状态、时间、控制、档位和失败阶段）。外部方法先跑自身推荐设置，再跑共同车辆、边界及硬任务规格的可兼容版本。保留外部方法原生积分与代价，统一外部验收指标，控制架构不同引起的差异单独列明。OBCA 消融采用相同 IPOPT 版本、线性求解器、容差和线程设置。 [历史 OBCA 适配器](../output/parking_benchmark_four_baselines_115/obca_benchmark.cpp) · [历史四基线记录](../output/tpcap2022_four_baselines/comparison.md)

### 4.2 测试场景与统一验收

- **主集为 TPCAP2022 初赛全部 20 例。** 逐例报告，重点观察 Case 4–6 冗余障碍，7–8 极窄泊位，9–12 多通道和窄口，13–15 尖角与大坐标，16–18 非凸边界，19 掉头和冗余顶点，20 紧凑地下场景。保留原顶点顺序，对 $10^9$ 量级坐标先统一局部平移，再做凸分解、搜索和优化。对起/终航向各自加减 $2\pi$ 做等价输入回归。TPCAP 历史排名使用其合法性、虚拟跟踪和评分规则，本方案的验收率和规划耗时以项目定义计量。 [本地数据](../datasets/TPCAP2022/README.md) · [TPCAP 原文 §IV–V](../tpcap2022/Online_Competition_of_Trajectory_Planning_for_Automated_Parking_Benchmarks_Achievements_Learned_Lessons_and_Future_Perspectives.pdf) · [官方初赛样例](https://tpcap.github.io/benchmarks/)
- **回归集为仓库 `ParkingBenchmarkCases` 的 115 例。** 记录新增与失去通过资格的场景。加上事先固定种子的独立压力集，建议至少 500 个可行例，按极窄间隙、2 次以上换挡、绕行侧选择、尖角薄壁、侧向不规则障碍和远端障碍数量分组。随机可行例可先生成符合车辆与档位限制的连续参考，再将障碍放在指定余量之外，作为可行见证。另设明确封死或起终冲突的负例，报告错误交付数。压力集和调参集按原几何族与种子隔离。 [115 例历史说明](../output/parking_benchmark_four_baselines_115/comparison.md)
- **静态碰撞与到位。** 统一用后轴参考、完整矩形车体和原始多边形，接触视为冲突。官方 20 例采用演示车几何（轴距 2.8 m、宽 1.942 m、前/后悬 0.96/0.929 m），对齐组建议采用项目默认前进速度上限 2.5 m/s、加速度绝对值上限 0.4 m/s²、转角绝对值上限 0.7 rad、转角命令速率上限 0.5 rad/s，并取 H-OBCA 默认倒车速度上限 1.0 m/s。冻结配置后记录各方法可映射的约束与兼容差异。主试验采用零名义膨胀加经验证的数值余量，正净空（如 0.02、0.05 m）另做灵敏度测试。末端验收建议为后轴位置误差 ≤0.10 m、包角误差 ≤0.05 rad、速度绝对值 ≤0.10 m/s。具备硬终端的方案同时报告求解与连续回放的实际误差。换挡处使用统一的低速事件阈值，例如 0.02 m/s，并报告仍在滑行的事件。 [数据几何](../datasets/TPCAP2022/README.md) · [项目车辆默认值](../include/planning_control/types.hpp#L43) · [历史到位口径](../output/tpcap2022_hobca_paper_aligned/comparison.md)
- **几何与动力学回放。** 收齐每种方法所声明的连续位姿恢复或轨迹/控制插值约定，核查严格递增的时间戳和端点一致性。验收器通过细分及保守运动界判定整车连续净空。对原生仅给离散状态与控制的结果，保留原生节点统计，并用统一声明的连续车辆回放检查实际相容性。能输出控制者从共同初态连续传播。其余轨迹按统一跟踪器与同等条件回放，附实际终点、参考偏差、命令及跟踪极值。记录原生离散残差，区分跟踪失败与规划几何失败。主严格成功定义为给定预算内交付了通过预先指定共同回放口径的轨迹，且几何、到位、速度与控制限值通过。无控制重建依据或扫掠未认证则单列，计入未通过。另列原生输出与共同参考几何的结果，供诊断。

### 4.3 衡量指标与量化目标

以下是**待验证的研究目标**。以一台固定 CPU 的 Release 单线程实验为首轮口径，先测冻结基线、确定压力集和切换规则，再锁定参数运行。若原版和改进版均接近满成功，以困难子集、相同截止时间下的交付率及配对速度判断收益。

| 项目 | 预注册目标 | 对照与判定 |
| --- | --- | --- |
| 全系统严格交付率 | TPCAP20 在 **5 s** 内至少 **18/20**，冲刺 19/20。115 例回归在相同预算下至少 **110/115**，且同时报告 0.5、1、2 s 的交付数。 | 相对 A0 提高 5 s 交付率。在 20 例上力争比本地 TPCKC 与 TDR 的统一验收通过数高，115 例对 LIOM 力争通过数持平或提高。公布每个方法失去和获得的案例，若绝对目标达到但同条件对照更好，仍报告该差距。 |

各项改进的单独验收目标见第 2 节。上述全系统目标在四项集成后测量。

#### 比赛配置下的阶段验收

在当前已启用改进一和改进三的 Self H-OBCA 上，依次接入改进二和改进四。沿用 TPCAP 比赛车身与运动限值、每例 **15 s 端到端预算**和改进三的连续整车扫掠验收。在官方 20 例上，目标是将严格通过并输出轨迹的场景从 **17/20 提升到至少 19/20**。要求现有 17 例全部继续通过，且 **Case 19 和 Case 20** 均在预算内满足到位与运动限值，交付的轨迹通过在线扫掠验收和独立复核。按第 4.2 节统一判定，节点间碰撞或扫掠未认证的结果计为未通过。[17/20 基线与复测配置](self_h_obca_improvement3_tpcap2022_results.md#默认规划入口的逐例复测)

先固定现有粗路径，比较接入改进二前后 Case 19 和 Case 20 的结果。再固定后端配置，比较接入改进四前后的严格交付、首次合格耗时及候选切换原因。最终按同样配置复测全部 20 例，逐例记录保留与新增的通过场景。

**交付率与耗时。** 对截止预算 $B$，报告 $S(B)=\#\{\text{在 }B\text{ 内首次完成严格验收}\}/\#\{\text{全部有效任务}\}$。计时从任务输入到首次可交付输出，包含地图处理、碰撞结构、搜索、对偶和时域初值、NLP、所有重求解和在线验收，磁盘写出及独立离线复核另计。端到端同时报告首次合格与最终输出时点。P50、P95 和最大值分别在全部尝试的实际耗时和共同验收通过的配对样本上给出，超时单列，不用迅速失败解释速度优势。若从截止成功曲线无法估计全样本首次合格 P95，报告该分位在预算内未达到。

**统计与质量。** TPCAP20 首先展示通过计数和逐例配对胜负，必要时给精确配对检验。压力集用按原场景族重采样的配对区间估计。性能重复运行时保持顺序与线程配置可复现，按场景聚合重复计时。统一计算轨迹执行时间 $\sum h_k$、行驶长度 $\int |v|dt$、换挡数、最小净空下界、终端误差、加速度/jerk 和转角差分速率。对原生代价权重不同的求解器使用这些物理量。零检出只描述已跑样本，另外公布样本量以及认证失败、碰撞失败、求解失败、超时的分项计数。

**实现顺序。** 先冻结 A0 并接入共同验证与故障日志。随后在固定网格上验证第 1 项，接入第 2 项测量初值残差，再用相同控制模型比较第 3 项的局部加点与固定细网格。最后接入第 4 项，在全系统中分别关闭一项做消融。用统一单调墙钟控制前端扩展、IPOPT 中途终止和验证递归，超时与回退共同占用每任务预算。当前交付为方案，性能数字需实测。

## 5. 三个目录的逐篇文献核读记录

三个目录共 33 个 PDF 文件。CDC 2018 论文在 H-OBCA 与 TPCAP third 下各有一份，计为同一篇，合计 32 篇。`tpcap2022` 的两个 TXT 是论文文本资料，ZIP 是 H-OBCA 代码包。下表列出逐篇定位及与本方案的关系。

| 本地论文 | 阅读定位及对方案的影响 |
| --- | --- |
| [A Lightweight Optimal Trajectory Planning for Smart Summon in Highly Complex and Irregular Parking Lot Scenarios](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/A_Lightweight_Optimal_Trajectory_Planning_for_Smart_Summon_in_Highly_Complex_and_Irregular_Parking_Lot_Scenarios.pdf) | §III-B/C 用 GVG 与改进自适应 A* 生成稀疏引导，再用隧道缩小连续优化规模。借鉴通道提示，保留入位所需的整车与换挡验证（第 4 项）。 |
| [An Anytime Trajectory Optimizer for Accurately Parking an Autonomous Vehicle in Tiny Spaces](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/An_Anytime_Trajectory_Optimizer_for_Accurately_Parking_an_Autonomous_Vehicle_in_Tiny_Spaces.pdf) | §III-C/D 用信赖域剔除约束并保留轨迹池，随计算预算继续改善。用于第 1 项筛选和第 3、4 项合格候选保留。 |
| [Autonomous Driving Trajectory Optimization With Dual-Loop Iterative Anchoring Path Smoothing and Piecewise-Jerk Speed Optimization](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Autonomous%20Driving%20Trajectory%20Optimization%20With%0ADual-Loop%20Iterative%20Anchoring%20Path%20Smoothing%20and%0APiecewise-Jerk%20Speed%20Optimization.pdf) | §III-A 使用精确车体碰撞检查反馈局部路径修改，§III-B 分前后段构造 jerk 速度优化。用于第 2 项初值和第 3 项验证反馈。 |
| [Chance-Constrained Trajectory Optimization for Automatic Parking Based on Conservative Approximation](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Chance-Constrained_Trajectory_Optimization_for_Automatic_Parking_Based_on_Conservative_Approximation.pdf) | §II-C、§III 以保守连续近似处理机会约束。可指导将来有误差分布时的风险指标，本期采用确定性地图和单独的净空灵敏度实验。 |
| [DSMPC-DCBF: A Hierarchical Parking Trajectory Optimization Method Based on MPC](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/DSMPC-DCBF_A_Hierarchical_Parking_Trajectory_Optimization_Method_Based_on_MPC.pdf) | §III–IV 使用带松弛的离散时间控制屏障函数与分层 MPC。提示规划输出可配执行层安全检查，本文实验单独记录跟踪回放。 |
| [Efficient Optimization-Based Trajectory Planning for Unmanned Systems in Confined Environments](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Efficient_Optimization-Based_Trajectory_Planning_for_Unmanned_Systems_in_Confined_Environments.pdf) | §IV–VI 分别构造凸集间分离和集合包容，并比较不同表示规模。支持第 1 项精确几何选择，也支持区分物理场地边界与搜索窗口。 |
| [Fuzzy Goal Programming Algorithm for Multi-Objective Trajectory Optimal Parking of Autonomous Vehicles](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Fuzzy_Goal_Programming_Algorithm_for_Multi-Objective_Trajectory_Optimal_Parking_of_Autonomous_Vehicles.pdf) | §III–IV 用模糊目标规划权衡泊车时间、长度与舒适。用于实验物理指标，避免把不同权重下的原生目标值当作共同尺度。 |
| [Gradient-Based Trajectory Optimization with Parallelized Differentiable Traffic Simulation](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Gradient-Based_Trajectory_Optimization_with_Parallelized_Differentiable_Traffic_Simulation.pdf) | §III–IV 以 IDM 微分仿真和批处理优化交通轨迹。可借鉴压力集批量回放的工程组织，单车泊车模型仍采用自行车模型。 |
| [Autonomous Parking Using Optimization-Based Collision Avoidance](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/H-OBCA/Autonomous_Parking_Using_Optimization-Based_Collision_Avoidance.pdf) | §II–III、式 (7) 给出完整车身分离和 Hybrid A* 到局部 NLP 的实现主线，用于定义 A0 与第 1–3 项。 |
| [Optimization-Based Collision Avoidance](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/H-OBCA/Optimization-Based_Collision_Avoidance.pdf) | §IV-A/B 的完整凸集距离和最小侵入式，支撑第 1 项整车键、第 2 项可行性恢复与第 3 项局部回填。 |
| [Mixed-Integer and Conditional Trajectory Planning for an Autonomous Mining Truck in Loading Dumping Scenarios A Global Optimization Approach](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Mixed-Integer_and_Conditional_Trajectory_Planning_for_an_Autonomous_Mining_Truck_in_Loading_Dumping_Scenarios_A_Global_Optimization_Approach.pdf) | §III–IV 的条件式换挡和粗到细轨迹处理，支持第 2、4 项先确定挡位事件再做局部连续优化。全局矿卡混合整数模型与乘用车场景的规格不同。 |
| [Multiple-Vehicle Cooperative Autonomous Parking Trajectory Planning Using Connected Fifth Degree Polynomials and Genetic Algorithm Optimization](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Multiple-Vehicle_Cooperative_Autonomous_Parking_Trajectory_Planning_Using_Connected_Fifth_Degree_Polynomials_and_Genetic_Algorithm_Optimization.pdf) | §II–III 以连接五次多项式与遗传算法解决多车协同。用于核查分段连接的平滑指标，本方案保持单车问题和可复现的局部求解。 |
| [Optimization-Based Motion Planning for Autonomous Parking Considering Dynamic Obstacle A Hierarchical Framework](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Optimization-Based_Motion_Planning_for_Autonomous_Parking_Considering_Dynamic_Obstacle_A_Hierarchical_Framework.pdf) | §3–4 用 SHA* 和全局 OCP 处理静态环境，在线 NMPC 处理动态物体。借鉴前后端及执行检查接口，第 4 项保留对静态窄位的候选改进。 |
| [Optimization-Based Trajectory Planning for Autonomous Parking With Irregularly Placed Obstacles A Lightweight Iterative Framework](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Optimization-Based_Trajectory_Planning_for_Autonomous_Parking_With_Irregularly_Placed_Obstacles_A_Lightweight_Iterative_Framework.pdf) | §III–IV 用轻量走廊和迭代罚函数求解，给出参考走廊可能挤压可行域的动机。用于第 1 项几何取舍和实验对照。 |
| [Maneuver Planning for Automatic Parking with Safe Travel Corridors A Numerical Optimal Control Approach](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/STC/Maneuver_Planning_for_Automatic_Parking_with_Safe_Travel_Corridors_A_Numerical_Optimal_Control_Approach.pdf) | §III–IV 借助车体等效构造、小规模安全走廊和数值最优控制。用于第 1 项约束复杂度与保守性对照。 |
| [Safe and Efficient Trajectory Optimization for Autonomous Vehicles Using B-Spline With Incremental Path Flattening](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Safe_and_Efficient_Trajectory_Optimization_for_Autonomous_Vehicles_Using_B-Spline_With_Incremental_Path_Flattening.pdf) | §III-C、§IV 使用车身扫掠估计定位风险点，再在附近修正平滑形状。用于第 3 项按冲突区间加点。 |
| [TDR-OBCA A Reliable Planner for Autonomous Driving in Free-Space Environment](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TDR-OBCA/TDR-OBCA_A_Reliable_Planner_for_Autonomous_Driving_in_Free-Space_Environment.pdf) | §III-A/B/C 分别给出分段时间初值、对偶初值和带软终端重构，是第 2 项的核心先例与外部对照。 |
| [Elastic bands connecting path planning and control](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TEB/Elastic_bands_connecting_path_planning_and_control.pdf) | 框架和 bubbles 部分展示从全局参考到可变形局部路径的接口。用于第 4 项搜索与后端反馈的分工。 |
| [Integrated online trajectory planning and optimization in distinctive topologies](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TEB/Integrated%20online%20trajectory%20planning%20and%20optimization%20in%20distinctive%0Atopologies.pdf) | §3–4 根据 Voronoi 或采样发现不同同伦或同调类别并分别优化，用于第 4 项候选差异和去重。 |
| [Kinodynamic trajectory optimization and control for car-like robots](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TEB/Kinodynamic_trajectory_optimization_and_control_for_car-like_robots.pdf) | §II–III 将车式约束、正反向运动与时间联合表达，并给出泊车实验。用于第 2 项挡位时间化与第 3 项运动接口。 |
| [Timed-Elastic-Bands for time-optimal point-to-point nonlinear model predictive control](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/TEB/Timed-Elastic-Bands_for_time-optimal_point-to-point_nonlinear_model_predictive_control.pdf) | §II 将局部时间间隔加入稀疏优化，用于第 3 项把局部步长与执行时间、控制差分关联。 |
| [Trajectory Optimization and Robust Tracking Control for Off-Road Autonomous Vehicle](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Trajectory_Optimization_and_Robust_Tracking_Control_for_Off-Road_Autonomous_Vehicle.pdf) | §III–V 将非道路轨迹和鲁棒跟踪结合。启发区分地图内规划几何、连续回放、闭环误差，地形模型不进入本期假设。 |
| [Trajectory Planning For Car-like Robots Through Curve Parametrization And Genetic Algorithm Optimization With Applications To Autonomous Parking](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Trajectory_Planning_For_Car-like_Robots_Through_Curve_Parametrization_And_Genetic_Algorithm_Optimization_With_Applications_To_Autonomous_Parking.pdf) | 第 IV–V 节在平行泊车场景使用参数化曲线和遗传算法，支持比较平滑性和几何轨迹，但其设定为近泊位平行泊车，本文还覆盖多折返及全图障碍。 |
| [Trajectory Planning for Autonomous Valet Parking in Narrow Environments With Enhanced Hybrid A* Search and Nonlinear Optimization](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Trajectory_Planning_for_Autonomous_Valet_Parking_.pdf) | §III-A/B 用二维引导、走廊宽度和窄口切分指导增强 Hybrid A* 与 OCP，用于第 4 项的局部细分触发。 |
| [Vertical Parking Trajectory Planning With the Combination of Numerical Optimization Method and Gradient Lifting Decision Tree](../paper/%E8%BD%A8%E8%BF%B9%E4%BC%98%E5%8C%96/Vertical_Parking_Trajectory_Planning_With_the_Combination_of_Numerical_Optimization_Method_and_Gradient_Lifting_Decision_Tree.pdf) | §II–V 用两阶段优化生成数据并后验检查，再通过梯度提升树处理垂直泊车。借鉴到位及后验验证；泛化实验覆盖多姿态和无模板场地。 |
| [A Guided Hybrid A*-Based Path Planning Method for Autonomous Driving](../paper/%E6%B7%B7%E5%90%88A/A_Guided_Hybrid_A-Based_Path_Planning_Method_for_Autonomous_Driving.pdf) | §II-C 将 Pruned A* 路线用于 Hybrid A* 引导，可作为第 4 项辅助启发式。 |
| [An Efficient Bidirectional Search Hybrid A* Method for Parking Path Planning in Adjacent Vehicle Deviation Scenarios to Enhance Passenger Comfort](../paper/%E6%B7%B7%E5%90%88A/An_Efficient_Bidirectional_Search_Hybrid_A_Method_for_Parking_Path_Planning_in_Adjacent_Vehicle_Deviation_Scenarios_to_Enhance_Passenger_Comfort.pdf) | §2–3 用邻车偏位建模、车门空间与双向搜索，借鉴不规则邻车与 Voronoi 势场。第 4 项保持给定终点。 |
| [Research on Automatic Parking Path Planning Based on Bidirectional Hybrid A-Star Algorithm](../paper/%E6%B7%B7%E5%90%88A/Research_on_Automatic_Parking_Path_Planning_Based_on_Bidirectional_Hybrid_A-Star_Algorithm.pdf) | §II-B/C 从起终两端搜索、用 RS 连接，结合代价重设计，用于第 4 项短反向入位。 |
| [Search-Based Path Planning Algorithm for Autonomous Parking: Multi-Heuristic Hybrid A*](../paper/%E6%B7%B7%E5%90%88A/Search-Based_Path_Planning_Algorithm_for_Autonomous_Parking_Multi-Heuristic_Hybrid_A.pdf) | §3 组合主启发式与辅助优先队列，用于第 4 项的多线索搜索。离散假设与证明边界见该文。 |
| [Online Competition of Trajectory Planning for Automated Parking Benchmarks Achievements Learned Lessons and Future Perspectives](../tpcap2022/Online_Competition_of_Trajectory_Planning_for_Automated_Parking_Benchmarks_Achievements_Learned_Lessons_and_Future_Perspectives.pdf) | §IV–V 给出 20 例初赛场景、绝对与相对几何难度以及合法性/跟踪评分。用于分组、选难例与对齐数据。 |
| [Fast Optimization-Based Trajectory Planning With Cumulative Key Constraints for Automated Parking in Unstructured Environments](../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf) | §II、§IV 算法 1–2、§V-E 分别给出 V2P、关键约束累加与 Case 14 几何失败，直接支撑第 1 项。§IV-A 支撑第 2 项梯形初始化消融。 |
| [基于半空间约束理论的自动泊车高性能轨迹优化方法（PSRO）](../tpcap2022/second/High-performance%20Trajectory%20Optimization%20for%20Automated%20Parking%20via%20Half-space%20Constraining%20Theory%20%281%29.pdf) | §3.1–3.2、§4.2–4.3 用参考轨迹、信任域和半空间降维。影响第 1 项可证明冗余筛选，并提供近邻对照思路。 |
| [Autonomous Parking Using Optimization-Based Collision Avoidance（TPCAP third 副本）](../tpcap2022/third/Autonomous_Parking_Using_Optimization-Based_Collision_Avoidance.pdf) | 与上表 CDC 2018 条目为同一篇论文的另一副本。§III-C 对应 TPCAP third 所附 H-OBCA 代码路线。 |
