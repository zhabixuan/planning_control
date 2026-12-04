# Self H-OBCA 改进一阶段报告

## 1. 阶段结论

本阶段在 `planning/self_h_obca` 落地了**按轨迹节点累加关键障碍对，并对每个激活对保留完整车身 OBCA 约束**。在 TPCAP2022 默认比赛配置下，Case 4–6 的峰值活跃对比例中位数为 **1.39%**，主压力组的端到端耗时 P95 相对全量 OBCA 下降 **95.8%**，四个薄壁反例全部检出、激活约束并修复。压力组严格通过率仍低于全量 OBCA，主组 **20/24 → 16/24**，扩展组 **10/12 → 8/12**。本阶段已完成算法落地和专项验证，**默认比赛配置尚未通过改进一的整体验收**。[改进方案](self_h_obca_unstructured_parking_innovation.md) · [比赛配置验收](self_h_obca_improvement1_competition_acceptance.md)

## 2. 为什么要进行这个改进

Self H-OBCA 先用 Hybrid A* 生成包含前进、倒车和转向动作的粗路径，再用 IPOPT 求解带车辆动力学、硬终端状态和障碍分离约束的非线性规划。优化器以完整矩形表示车身，使用后轴中心作为位姿参考。全量版本在每个控制区间起点为场景中的每个凸障碍片建立一个 OBCA 分离块。轨迹有 $N$ 个控制区间、场景有 $M$ 个凸障碍片时，便有 $NM$ 个障碍对。对有 $m_j$ 个面的障碍片 $j$，每个硬约束块增加 $m_j+4$ 个几何对偶变量和四行约束。凹障碍分解成多个凸片后，开销还会随凸片数上升。[全量和累加装配入口](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L99) · [障碍分离块](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L424)

泊车中的避障约束具有时空局部性。车辆沿通道行驶、转向入位和在车位内纠姿时，限制可行域的往往是不同的墙、邻车或立柱。外围障碍在大部分节点始终离车身很远，全量装配仍会让这些障碍参与对偶初值计算、导数组装和 IPOPT 线性系统求解。这会增加实时预算的消耗，使耗时受地图中无关障碍数量影响。TPCAP Case 4–6 和冗余障碍压力组适合检验这种开销。[压力组构造与实验设置](self_h_obca_improvement1_tpcap2022_results.md#实验设置)

泊车位入口还要求识别车身边与薄壁、细杆或尖角的交叉。双向顶点侵入检查会漏掉双方所有顶点互不包含的边—边交叉。例如在车体坐标系中，矩形车体为 $[-0.929,3.760]\times[-0.971,0.971]$ m，一根细杆为 $[1.495,1.505]\times[-1.350,1.350]$ m。两者均无顶点进入对方，但实际相交面积约为 $0.010\times1.942$ m²。因此本阶段压缩的是**节点与凸障碍片的配对数量**，每个入选对仍使用整车几何表达。[TPCKC 论文 §V-E 的细针案例](../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf)

## 3. 改进目标与验收口径

| 验收项 | 原定门槛 |
| --- | --- |
| 约束规模 | TPCAP Case 4–6 和冗余障碍压力组的单场景峰值活跃对比例中位数 ≤40%。全量回退按 100% 计 |
| 压力组规划耗时 | 相对同配置的全量 OBCA，端到端 P95 至少下降 30% |
| 压力组严格通过率 | 在相同共享截止时间内，至少与全量 OBCA 持平 |
| 普通场景耗时 | 相对 A0，共同严格通过案例的端到端中位耗时增幅 ≤10% |
| 薄壁反例 | 对预设的边—边交叉全部检出并触发相应整车障碍对，报告与本地 TPCKC 的检出、修复和共同通过耗时 |

**原生通过**要求 NLP 和独立节点复查通过并输出轨迹。**严格通过**还要求在总截止时间内，从共同初态连续传播控制，满足整车扫掠、到位与车辆限值。位姿插值的节点间重叠检查另行记录，用于诊断导出轨迹的区间几何。端到端耗时包括场景载入、搜索、筛选、初值计算、装配、全部求解轮次和在线验收。[原始验收定义](self_h_obca_unstructured_parking_innovation.md#验收目标) · [比赛配置逐例判据](self_h_obca_tpcap2022_default15.md#判定与图册)

## 4. 如何改进

### 4.1 在原优化模型上按键装配完整车身约束

各硬约束模式共用原有动力学、起终点状态约束、控制边界、转角速率限制和代价。主要对照采用 CDC 2018 的中点 RK2 离散模型与全程共享步长，默认名义步长为 0.6 s，允许上下浮动 20%。首次求解沿用原粗路径的时域初值和下采样步幅 3。优化器把障碍约束的索引定义为 $(k,j)$，其中 $k$ 是优化节点，$j$ 是场景中稳定编号的凸障碍片。OBCA 块装配在区间起点，固定终点单独做几何校验。[优化器配置](../planning/self_h_obca/trajectory_smooth/include/planning_control/self_h_obca/trajectory_optimizer.hpp#L17) · [动力学与约束装配](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L162)

设车体坐标系下的矩形为 $B=\{b:Gb\le g\}$，凸障碍为 $O_j=\{o:A_jo\le b_j\}$，$p_k$ 和 $\theta_k$ 分别为后轴位置和航向。每个激活键继续使用同一个完整 OBCA 分离块。

$$
(A_jp_k-b_j)^\top\lambda_{kj}-g^\top\mu_{kj}\ge d_\star,\qquad
G^\top\mu_{kj}+R(\theta_k)^\top A_j^\top\lambda_{kj}=0,\qquad
\lambda_{kj},\mu_{kj}\ge 0 .
$$

$\lambda_{kj}$ 对应障碍片的面，$\mu_{kj}$ 对应车体的四条边。符号距离模式要求 $\lVert A_j^\top\lambda_{kj}\rVert_2=1$，距离模式采用 $\lVert A_j^\top\lambda_{kj}\rVert_2\le1$。两条法向平衡标量式、一条范数约束和一条分离约束合计四行。当前硬分离下限为 $d_\star=\max(10\epsilon,d_{\min})$。默认 $\epsilon=10^{-6}$、名义净空 $d_{\min}=0$，所以默认分离下限为 **10 µm**，用于防止求解器容差吞掉严格分离。独立节点复核允许 $2\epsilon$ 的数值容差。[OBCA §IV-A](../paper/轨迹优化/H-OBCA/Optimization-Based_Collision_Avoidance.pdf) · [分离块实现](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L459) · [节点通过条件](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L109)

实现保留三种配对配置。`Full` 装配全部对。`FixedDistance` 仅按初始参考轨迹筛选一次，求解后仍复查全图节点。`Cumulative` 可以依据稀疏解的全图节点复查补加约束，现为默认硬模式。最小侵入软模式装配全量，因为每个障碍对的松弛量都参与代价，筛掉一个障碍会删掉相应的代价项。[模式定义](../planning/self_h_obca/trajectory_smooth/include/planning_control/self_h_obca/trajectory_optimizer.hpp#L15) · [全量与稀疏分支](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L104)

### 4.2 用信赖域确定首轮候选，按实际间隙选种子

首轮以粗路径下采样后的位姿为参考，为自由中间节点设置硬信赖域。平面位置每轴允许变化 ±1.0 m，航向允许变化 ±0.30 rad。设相应参数为 $r_{xy}$、$r_\theta$，后轴中心到最远车角的距离为 $r_B$。对车身任一点，平移带来的最大位移为 $\sqrt{2}r_{xy}$，绕后轴转动带来的位移至多为对应半径上的弦长。将两者相加得到

$$
\eta=\sqrt{2}r_{xy}+2r_B\sin\left(\frac{\min(r_\theta,\pi)}{2}\right).
$$

TPCAP 车身的 $r_B$ 约为 3.883 m，代入当前参数得到 $\eta\approx2.575$ m。若参考矩形与凸片的距离下界超过 $d_\star+\eta$，则该凸片在当前信赖域内仍能保持所需分离。实现为索引查询额外保留 $2\epsilon$ 数值余量。有限多边形采用轴对齐包围盒索引，先用包围盒之间的距离取得下界，足以证明分离时可跳过精确距离计算。[信赖域上下界](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L174) · [位移界与筛选](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L12) · [包围盒索引](../planning/self_h_obca/src/geometry.cpp#L86)

对无法用位移界排除的候选，再按参考矩形的实际间隙选首轮种子。普通节点在 $d_\star$ 之外使用 **0.35 m** 初始筛选距离。邻域航向变化较大、邻点速度符号提示换挡或接近终点时，筛选距离扩大为 **0.70 m**。未记录有限多边形边界、以半空间直接给定的障碍始终单独访问，并加入种子。位移界外的剔除有几何依据，位移界内的实际间隙门限用于缩小首轮问题。求解后的独立全图复查覆盖由后一个门限暂时省略的障碍对。[首轮种子选择](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L21) · [半空间查询](../planning/self_h_obca/src/geometry.cpp#L136)

### 4.3 用独立整车几何复查、补充与传播约束

每轮稀疏 NLP 得到满足当前模型容差的候选后，检查器根据候选后轴位姿重建完整矩形，在场景中查询该节点最小车障距离。检查器先用障碍物半空间逐面裁剪车体，裁剪结果非空时视为接触或重叠，硬模式间隙记为零。对相离的有限多边形，计算双向顶点到边段的最小距离。对半空间或无显式多边形边界的凸集，结合半空间距离与可用交点计算。这个复核直接使用几何，适用于顶点包含、边—边交叉和未激活障碍。终点也在逐节点复核范围内。[矩形裁剪与距离](../planning/self_h_obca/src/geometry.cpp#L23) · [全图节点复核](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L53)

当全图节点间隙不满足硬通过条件时，从 $d_\star+0.04$ m 范围内的近邻中找出尚未激活的键，并把同一障碍片沿当前轨迹时间向前后各传播 **0.75 s**。在一次固定网格外循环内，旧键保留，重复键由集合去重。下一轮以候选轨迹作为参考，并重新检查附近障碍。全图节点已经通过时，结束外循环并返回原生轨迹。传播使用实际时间戳，在默认 0.48–0.72 s 的共享步长范围内通常可以覆盖两侧相邻节点。[时间传播](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L79) · [外循环判定](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L136)

### 4.4 分开继承车辆状态、几何证书和 IPOPT 乘子

继续下一轮稀疏求解时，上一轮车辆状态、控制和共享步长作为物理初值。已存在的障碍对按 $(k,j)$ 取回自己的几何证书 $\lambda,\mu$，在对应位姿匹配、保存值通过有限性等检查时复用。IPOPT 的变量上下界乘子与约束行乘子按稳定键另行保存，物理变量的乘子单独记录。新增键和未通过复用检查的键使用已有的固定姿态 `SignedDistance` 解析证书，并采用新块的求解器乘子初值。[热启动结构](../planning/self_h_obca/trajectory_smooth/src/obca_internal.hpp#L10) · [逐键保存](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L378) · [复用与重建](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L424)

稀疏结构重建后，变量列和约束行编号会随新增键插入而变化。稳定键保证历史数据仍对应同一节点、同一凸片。几何证书表达车身和障碍的分离方向，IPOPT 乘子提供求解器上一轮的迭代信息，各自具有独立含义。车辆位姿变化后，重新计算解析证书可以给新姿态提供更相容的分离方向。[固定姿态解析证书](../planning/self_h_obca/trajectory_smooth/src/dual_certificate.cpp#L12)

### 4.5 在同一截止时间内释放信赖域或回退全量

稀疏求解在信赖域内失败时，程序可释放信赖域，保留已激活的键，从原始初值重新筛选并重求解。候选存在但复核失败时，继续稀疏迭代需要同时满足三项条件。存在新增键，已求解的稀疏轮数低于默认上限 **4**，新增后的活跃集小于全量的 **70%**。无法继续推进时回退到全量装配，并从原始初值开始。全量结果同样需要通过节点几何复查。外循环、装配、IPOPT 回调和复核共用同一个绝对截止时间，恢复和全量求解均只使用剩余预算。[释放与回退](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L176) · [IPOPT 截止控制](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp#L560)

```text
Hybrid A* 粗路径和原时域初值
    → 信赖域和首轮障碍种子
    → 对活跃的 (节点, 凸障碍片) 装配完整 OBCA
    → IPOPT 求解并独立复查整车节点
        节点复查通过 → 原生输出
        节点复查失败且仍可推进 → 累加、时间传播、继承初值，再求解
        信赖域内求解失败 → 释放信赖域，保留已有键，再求解
        稀疏求解停滞或达到回退条件 → 全量求解与节点复查
    → 试验中对原生输出做独立连续控制回放
```

### 4.6 完善常规规划入口和默认比赛配置

为了恢复原生输出覆盖率，还做了两项工程调整。第一，Hybrid A* 在边界采样碰撞检查前加入保守包围盒预筛，跳过确定与车辆包围盒分离的有限障碍，继续用原有边界判据检查其余候选。这降低了 Case 19 的搜索开销，原先成功的 18 条粗路径逐点一致。队列仍使用带障碍的二维反向 Dijkstra 启发，查不到有限值时回退到欧氏距离，Reeds–Shepp 继续负责解析连接。[搜索预筛](../planning/self_h_obca/hybrid_a_star/src/hybrid_a_star.cpp#L118) · [搜索启发式](../planning/self_h_obca/hybrid_a_star/src/hybrid_a_star.cpp#L314) · [覆盖率恢复复测](self_h_obca_tpcap2022_recovery.md)

第二，对进入求解器后仍无法原生通过的硬累加任务，常规 `ParkingPlanner` 可在同一截止时间内将同一粗路径的降采样步幅减 1，再试一次。5 秒主配置中，Case 13 用步幅 3 的求解失败后，步幅 2 的重试三轮均输出轨迹。该恢复逻辑位于规划器层。比赛配置专项验收中，默认规划器没有触发更密采样重试，配对比较使用固定的初始网格。[规划入口与重试条件](../planning/self_h_obca/include/planning_control/self_h_obca/parking_planner.hpp#L20) · [Case 13 记录](self_h_obca_tpcap2022_recovery.md) · [比赛验收的网格核对](self_h_obca_improvement1_competition_acceptance.md#约束规模)

当前无参数的 `ParkingPlanner{}`、`HybridAStar{}` 和 `TrajectoryOptimizer{}` 采用 TPCAP 演示车身和仓库的比赛运动限值。轴距 2.80 m、宽 1.942 m、前悬 0.960 m、后悬 0.929 m。前进和倒车速度上限均为 2.5 m/s，加速度绝对值上限为 1.0 m/s²，转角绝对值上限为 0.75 rad，转角速率绝对值上限为 0.50 rad/s，共享规划预算为 15 s。比赛评测通过无参数构造的规划器运行。[默认入口配置与复测](self_h_obca_tpcap2022_default15.md)

## 5. 为什么选择这些设计

### 5.1 借鉴 TPCKC 的累加机制，沿用 OBCA 的整车表达

TPCKC 的启发是先求较小的子问题，发现冲突后增加约束，并向附近时刻传播。若只补一个时刻，重新优化后车身可能在相邻时刻靠得更近，产生额外重求解。向两侧传播可以同时约束同一障碍附近的一小段运动。TPCKC 在 Case 14 中也讨论了双向顶点侵入漏掉细针与车身边交叉的情况。本实现把累加单位设为整个凸障碍片和完整车身的配对，并用 OBCA 对偶式表达分离，既可减小每轮 NLP，也可处理整车边界与凸障碍边界的交叉。[TPCKC §IV 与 §V-E](../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf) · [OBCA §IV-A](../paper/轨迹优化/H-OBCA/Optimization-Based_Collision_Avoidance.pdf)

### 5.2 先用保守距离界降低装配开销，再用后验复查控制遗漏风险

PSRO 用参考轨迹和信赖域压缩避障约束，Anytime PSRO 讨论了随参考轨迹或信赖范围变化更新候选。本实现将位姿信赖域转换成最远车角位移界，远障碍可先用包围盒距离这一低成本下界剔除。0.35 m 和 0.70 m 门限用于决定首轮求解规模。优化后的车身可能偏离参考轨迹，因此每次得到候选后都要用原始凸片重新复查全部节点。释放信赖域后，原来的位移界不再适用，程序回到原始初值，按无信赖域的规则重新筛选并复查候选。[PSRO §3.2](../tpcap2022/second/High-performance%20Trajectory%20Optimization%20for%20Automated%20Parking%20via%20Half-space%20Constraining%20Theory%20%281%29.pdf) · [Anytime PSRO §III-C/D](../paper/轨迹优化/An_Anytime_Trajectory_Optimizer_for_Accurately_Parking_an_Autonomous_Vehicle_in_Tiny_Spaces.pdf)

### 5.3 复用上一轮解并限制重求解次数

相邻两轮通常共享大部分物理变量和活跃几何。在对应关系仍有效时继承旧解，额外开销主要来自新块和局部迭代。对新障碍对重算解析证书，可以让它从当前参考位姿出发建立分离方向。信赖域有助于约束搜索范围，也可能限制可行修正。遇到这种情况，先释放位置和航向的额外边界，再视预算回退全量。4 轮与 70% 是工程取值，用于控制反复装配、重建和重求解的额外耗时。集合只增保证了已发现的键会继续纳入约束，局部非线性求解的收敛性与最终轨迹质量仍依赖初值和场景。[热启动及回退实现](../planning/self_h_obca/trajectory_smooth/src/cumulative_obstacles.cpp#L178)

### 5.4 保留全量、固定筛选和连续回放三类证据

全量对照衡量缩小障碍对规模带来的收益。固定筛选对照检验补加和传播是否有额外价值。冻结 A0 用于普通场景的端到端开销对比。它们尽可能共享引导、初始节点、车辆模型、代价和预算。原生节点分离的意义由独立连续控制回放进一步检验。回放按每个区间内的常值转角和加速度传播整车位姿，并检查控制限值、末端到位和区间扫掠。节点位姿插值则按导出的离散位姿恢复区间几何。两种重建产生的车角路径可能不同，因此分别报告。[全量与稀疏验收设计](self_h_obca_improvement1_competition_acceptance.md#配置与复现) · [连续控制回放](../planning/self_h_obca/src/replay.cpp#L121) · [位姿插值检查](../examples/report_self_h_obca_cases.py#L93)

## 6. 改进结果

### 6.1 实验配置与样本

主集为官方 TPCAP2022 初赛 **20 例**。评测把任务平移至以起点为原点的局部坐标，再保留顶点边界顺序做凸分解，用以减小 $10^9$ m 量级的绝对坐标对几何和动力学计算的数值影响。专项测试包括 **24 个主压力布局、12 个扩展布局和 4 个薄壁反例**。两组压力测试以 Case 4–6 和三个开放场地任务为基场景，主要改变外围障碍数及布置。薄壁试验给改进版和本地 TPCKC 注入同一条含边—边冲突位姿的粗路径。[TPCAP2022 数据说明](../datasets/TPCAP2022/README.md) · [压力布局及对照设置](self_h_obca_improvement1_tpcap2022_results.md#实验设置)

默认比赛配置专项共执行 **510 次尝试**。每个方法、每个任务重复三次，组内轮换方法顺序，使用 Release 和单线程 IPOPT。每个场景先取三次端到端耗时的中位数，再按场景计算线性插值 P95。某一场景在三轮中均在截止前通过统一回放，才计入严格通过。[配对验收协议与原始记录](self_h_obca_improvement1_competition_acceptance.md#配置与复现)

### 6.2 默认比赛配置专项结果

| 验收项 | 门槛 | 实测 | 判定 |
| --- | --- | --- | --- |
| 峰值活跃对比例中位数 | ≤40% | Case 4–6 为 **1.39%**，主压力组 **0.36%**，扩展组 **0.40%** | 达标 |
| 主压力组端到端 P95 | 相对全量下降 ≥30% | **1,684.23 → 70.17 ms**，下降 **95.8%** | 达标 |
| 扩展压力组端到端 P95 | 相对全量下降 ≥30% | **1,726.28 → 70.12 ms**，下降 **95.9%** | 达标 |
| 压力组严格通过率 | 相对全量至少持平 | 主组 **20/24 → 16/24**，扩展组 **10/12 → 8/12** | **未达标** |
| 普通场景共同通过耗时 | 中位数增幅 ≤10% | Case 17 **575.97 → 17.22 ms**，共同通过仅 1 例 | 样本内达标 |
| 薄壁反例 | 全部检出并触发整车对 | **4/4** 检出、激活并修复，本地 TPCKC 在相同注入引导下严格通过 **0/4** | 达标 |

把压力组耗时比较限制到双方都严格通过的场景后，主组 P95 仍由 **1,648.98 ms** 降至 **70.69 ms**，扩展组由 **1,390.81 ms** 降至 **70.23 ms**。耗时收益也出现在可交付的配对样本中。单次固定筛选在这两组分别达到与全量相同的严格通过数 **20/24、10/12**，P95 分别为 **35.50、34.24 ms**。该观察对应以外围冗余障碍为主的布局。早期 5 秒官方集的对照中，固定筛选原生输出 **5/20**，累加版为 **17/20**。两组结果表明，补加约束的收益依赖场景和配置。[比赛压力组配对对照](self_h_obca_improvement1_competition_acceptance.md#规划耗时与严格通过率) · [早期官方集逐例对照](self_h_obca_improvement1_tpcap2022_results.md#官方-20-例逐例结果)

Case 06 展示了约束规模怎样传导到求解开销。在比赛配置的第一次重复实验中，全量有 **2,015 对**，累加版从首个 NLP 的 **9 对**增至第二个 NLP 的 **45 对**。峰值几何对偶变量由全量的 **15,860** 降至 **360**，Jacobian 非零元由 **73,513** 降至 **3,633**，Hessian 非零元由 **44,002** 降至 **2,302**。该次全量装配与 IPOPT 分别耗时约 **20.60 ms、586.99 ms**，累加版两次合计约 **0.87 ms、50.93 ms**。这一例在障碍对数、导数规模和求解耗时三个层面显示了对应的变化。[含 Case 06 的逐轮明细](../output/self_h_obca_improvement1_acceptance_competition15/official/rounds.csv)

薄壁试验在同一预设交叉位姿上，双向顶点侵入检测为 **0/4**，完整矩形检测为 **4/4**。四种布局共 12 次注入运行，均在首轮激活对应整车对。累加版严格修复 4/4，本地 TPCKC 严格修复 0/4，因此注入组没有共同通过的样本。正常引导组两法共同严格通过 **4 例**，端到端耗时中位数分别为 **14.97 ms** 和 **42.04 ms**。[薄壁反例逐例结果](self_h_obca_improvement1_competition_acceptance.md#薄壁反例)

### 6.3 官方 20 例覆盖率与历史主配置

| 项目 | 当前默认比赛配置独立复跑 |
| --- | ---: |
| 找到粗路径 | **19/20** |
| 原生通过并输出优化轨迹 | **19/20** |
| 原生通过、末端到位且节点间位姿插值未检出重叠 | **6/20** |
| 已输出轨迹中经位姿插值检出节点间重叠 | **13/19** |
| 连续控制回放严格通过 | **5/20** |
| 全部案例端到端耗时中位数 / P95 | **58.86 ms / 2,641.77 ms** |

比赛配置专项配对组中，冻结 A0 与改进版在官方集上分别严格通过 **3/20 与 5/20**。默认入口独立复跑的 20 例首轮轨迹和此前显式传入比赛配置的轨迹逐字节一致。Case 07 到达 **100,000 次节点扩展上限**，是唯一未找到粗路径的案例。原生覆盖率 **19/20** 体现了工程调整后的完整流水线表现。固定引导下的压力组对照度量约束累加本身的收益。[默认入口逐例报告与图册](self_h_obca_tpcap2022_default15.md) · [基线配对](self_h_obca_improvement1_competition_acceptance.md)

早期 5 秒主配置的倒车速度上限为 1.0 m/s，加速度绝对值上限为 0.4 m/s²，转角绝对值上限为 0.70 rad。在该配置下，两组压力试验相对全量的严格通过数分别同为 **20/24 和 10/12**，P95 分别下降 **96.3% 和 96.2%**，各项门槛在当时的样本内达到。该结果对应早期受控配置。当前阶段的验收结论采用已接入默认入口的比赛限值数据。[5 秒主配置验收](self_h_obca_improvement1_tpcap2022_results.md)

## 7. 仍存在的问题

1. **压力组严格通过率下降。** 默认比赛配置下，两组失去严格通过资格的 **6 个布局**全部由 Case 05 派生。对应 **18 次**累加规划均原生输出并通过节点检查，连续控制回放均检出碰撞。测试中，稀疏后端和全量后端都能找到节点可行解，所得局部结果的连续净空不同。因而需要同时报告超过 95% 的压力组 P95 降幅和严格通过数下降。[压力组失分与耗时](self_h_obca_improvement1_competition_acceptance.md#规划耗时与严格通过率)
2. **比赛限值改变了可选轨迹和搜索引导。** 在 Case 05 官方布局的同预算对照中，保持原粗路径并仅把后端转角上限从 0.70 rad 增至 0.75 rad，节点最小净空从约 **213 mm** 降到 **0.01 mm**，轨迹执行时间从 **23.04 s** 缩到 **16.99 s**，连续回放由通过变为检出碰撞。Case 06 仅放宽前端转角上限就改变了粗路径，位姿插值新增检出重叠，连续控制回放仍通过。这表明限值变化可从搜索和优化两个入口改变最终轨迹，也说明两种重建判据需要各自报告。[Case 05–06 的 32 组同预算对照](../output/self_h_obca_tpcap2022_retest15/analysis/case05_06_limit_ablation.csv)
3. **已具备连续扫掠诊断，求解器仍需区间碰撞反馈。** 当前补约束回路使用节点复查结果。改进三需要把连续回放检出的冲突区间、时刻和障碍对反馈到后端，在局部加点并激活完整 OBCA 块，再重求解和验收。下一轮可用六个 Case 05 失分布局作为直接回归目标，在固定比赛限值、引导和截止时间下比较仅诊断与加入局部精化的版本，报告恢复通过数、首次合格耗时及压力组 P95。[改进三的区间反馈与修复验收](self_h_obca_unstructured_parking_innovation.md#3用连续车身扫掠证据触发局部网格精化)
4. **常规场景开销和难例覆盖仍需扩充证据。** 普通场景耗时结论只有 Case 17 一个共同严格通过的样本。主、扩展压力组共享六个基场景族，主要检验远端障碍规模。密集近障碍、窄口和多次换挡场景仍需更广的独立回归。Case 07 尚未产生能进入后端的引导，后续搜索与备选引导策略有对应的验证任务。官方比赛配置的 **5/20 严格通过**也仍与总体目标有差距，集成后的系统需要按预设的 5 秒交付标准与 115 例回归协议重新测量。[整体测试范围与预注册目标](self_h_obca_unstructured_parking_innovation.md#43-衡量指标与量化目标)

## 8. 复现与原始记录

比赛配置主压力组可用下列命令复跑，结果写到新目录。完整验收报告还列出了官方组、扩展组和薄壁组的命令与原始数据。

```sh
cmake -S . -B build/self_h_obca_validation -DCMAKE_BUILD_TYPE=Release
cmake --build build/self_h_obca_validation -j 5
ctest --test-dir build/self_h_obca_validation --output-on-failure
python3 examples/run_self_h_obca_validation.py \
  --binary build/self_h_obca_validation/self_h_obca_benchmark \
  --group stress --acceptance --cpu 2 --budget 15 \
  --tpcap-competition-limits --repeat 3 --trajectories \
  --output output/self_h_obca_improvement1_acceptance_reproduce/stress
```

- 方案目标、历史主配置和现行验收。[研究方案](self_h_obca_unstructured_parking_innovation.md) · [5 秒主配置验收](self_h_obca_improvement1_tpcap2022_results.md) · [15 秒比赛配置完整验收及复现](self_h_obca_improvement1_competition_acceptance.md)
- 默认入口逐案轨迹、判定和计时。[20 例详细结果](self_h_obca_tpcap2022_default15.md) · [逐例 CSV](../output/self_h_obca_tpcap2022_default15/analysis/per_case.csv) · [15 秒轨迹图册](../output/pdf/self_h_obca_tpcap2022_default15_trajectories.pdf)
- 搜索加速、重采样恢复与单因素诊断。[覆盖率恢复报告](self_h_obca_tpcap2022_recovery.md) · [Case 05–06 限值对照](../output/self_h_obca_tpcap2022_retest15/analysis/case05_06_limit_ablation.csv)
- 源码入口和回归用例。本阶段回归覆盖半空间、有限多边形、远端障碍筛选、薄壁交叉、求解截止时间、软模式松弛和默认比赛车身。[实现说明](../planning/self_h_obca/README.md) · [改进一测试](../tests/self_h_obca_improvement1_tests.cpp)
