# 面向非结构化自动泊车的 `planning/self` 创新改进与实验方案

## 0. 结论先行

**不建议把当前方法整体替换成 H-OBCA。** 建议继续以 `planning/self` 中已经实现的“Hybrid A* 粗路径 + 双圆走廊 + 迭代轨迹优化”（下文简称 LIOM 基线）为主体，引入精确矩形几何、优化感知多初值、自适应离散和可行性优先求解，形成一个可暂命名为 **GAAR-LIOM（Geometry-Aware Adaptive-Refinement LIOM，几何感知自适应精化轻量迭代优化）** 的方法。

理由如下：

1. 当前代码在原论文 115 个场景上已经达到粗规划 115/115、优化器有输出 115/115、严格收敛 114/115，说明主体框架有效，不应轻易推倒重来。
2. 在 TPCAP2022 20 个更困难场景中，粗规划仅成功 5/20、优化严格收敛仅 3/20。其中 15 个直接报“起点或终点碰撞”，另有 2 个因“双圆膨胀地图中的走廊种子碰撞”失败。这不是 LIOM 整体思想失效，而是其**双圆几何近似和硬失败式走廊构造在狭窄、异形障碍物附近过于保守**。
3. H-OBCA 的精确多边形分离约束值得借鉴，但完整替换会引入大量对偶变量、增加非线性问题规模并强化对初值的依赖；TPCAP 论文中的 H-OBCA 也存在失败案例。因此，更合理的创新不是“换算法名称”，而是让 LIOM 在需要时才启用精确几何约束。
4. 下面四项改进都直接对应现有代码的具体失效点，可以逐项消融、量化收益，能够形成比“复现另一个算法”更清晰的硕士论文贡献链。

> 说明：本文提出的是研究方案和预期指标，不把尚未实验验证的设想写成已经成立的结论。“创新性”仍需在最终定稿前做一次面向最新文献的查新；当前可以确认的是，下面方案不是简单照搬单篇论文，而是围绕 LIOM 在 TPCAP 上的特定失效机理进行的组合设计。

---

## 1. 已有方法与失效机理

### 1.1 `planning/self` 当前实现

当前流程为：

```text
占据栅格与车辆参数
        ↓
单次 Hybrid A*（Reeds–Shepp + 二维栅格启发式）
        ↓
固定 50 段均匀时间离散的初始轨迹
        ↓
前、后双圆中心的轴对齐安全走廊
        ↓
固定大罚因子（1e9）的箱约束 NLP
        ↓
最多 10 次“重建走廊—优化”迭代
```

与论文一致的关键实现证据包括：

- Hybrid A* 默认使用双圆碰撞模型，也已经保留矩形碰撞检测开关：`hybrid_a_star.hpp` 的 `use_two_disc_collision=true`，以及 `hybrid_a_star.cpp` 中的双圆/矩形分支。
- 优化器固定使用 50 个有限元、罚因子 `1e9`、不可行度阈值 `1e-6` 和最多 10 次外循环。
- 动力学误差、双圆几何一致性误差和终端航向误差被合并成一个平方罚函数，而不是分别作为硬约束或分别调节权重。
- 如果任一双圆走廊种子落入膨胀障碍物，`buildCorridors()` 立即抛出异常，整次优化终止。
- 每个网格点只检查离散时刻，没有独立的相邻节点间连续扫掠体碰撞证明。

### 1.2 当前实测结果

| 数据集 | 粗规划成功 | 优化器有输出 | 严格收敛（不可行度 `<1e-6`） | 主要失败原因 |
|---|---:|---:|---:|---|
| LIOM 原论文 115 场景 | 115/115 | 115/115 | 114/115 | 1 个走廊种子失败 |
| TPCAP2022 20 场景 | 5/20 | 5/20 | 3/20 | 15 个起/终点双圆碰撞；2 个走廊种子失败 |

这组结果说明，当前最需要解决的不是“把 IPOPT 换掉”，而是以下四个结构性问题：

1. **几何表示前后不一致且过于保守。** 车辆真实外形接近矩形，但搜索和走廊都以双圆覆盖。狭窄泊车位中，双圆覆盖的多余区域会把本来可行的起终状态和通道判为碰撞。
2. **粗路径只有一个，并且只按搜索代价选择。** 路径能无碰撞不代表适合后端优化；贴障、换挡多、曲率突变或无法生成走廊的路径会让后端陷入局部最优或直接失败。
3. **固定 50 段均匀离散与场景难度无关。** 开阔直线段浪费节点，障碍物拐角、换挡点、曲率峰值附近节点又可能不足，而且节点安全不能推出节点间扫掠安全。
4. **固定超大罚因子把不同来源的残差混在一起。** 这容易导致病态缩放；某一残差下降时，其他安全或动力学残差可能仍不合格，而且算法没有维护“当前最佳严格可行解”。

---

## 2. 建议的四项改进

## 改进一：由“双圆—矩形差异”触发的混合几何约束与走廊恢复

### 核心思想

保留 LIOM 的轻量双圆走廊，但不再让双圆近似决定所有位置的可行性：

1. Hybrid A* 的起终点和运动基元使用**车辆精确矩形**做最终碰撞判定；双圆只用于快速预筛。
2. 对优化轨迹的每个节点计算精确矩形间隙、双圆间隙以及二者的保守性差值。
3. 普通开阔节点继续使用原来的双圆轴对齐箱走廊；只有以下“关键节点”切换为矩形—障碍物的局部精确约束：
   - 双圆判碰但矩形不碰；
   - 矩形最小间隙小于阈值；
   - 位于起点、终点、换挡点或高曲率段；
   - 原 `buildCorridors()` 无法生成有效走廊。
4. 精确约束可优先采用基于参考轨迹确定分离方向的半空间/超平面约束；当局部几何复杂时，再采用 OBCA/H-OBCA 的凸集分离约束。这样只在少量关键节点引入额外变量或约束。
5. 原来的“走廊种子失败即终止”改为恢复流程：

```text
双圆走廊失败
    ├─ 精确矩形也碰撞 → 局部修复参考路径或换用下一候选路径
    └─ 精确矩形无碰撞 → 将该节点标记为关键节点，启用精确局部约束继续求解
```

可以定义关键性评分

\[
s_k = w_1 I_{\mathrm{disc\ false\ positive}}
    + \frac{w_2}{d^{\mathrm{rect}}_k+\varepsilon}
    + w_3|\kappa_k|+w_4I_{\mathrm{cusp}}+w_5I_{\mathrm{corridor\ fail}},
\]

当 `s_k` 超过阈值时，节点进入精确几何集合。该评分使“何时使用昂贵约束”成为明确、可消融的算法模块，而不是人工指定。

### 为什么有价值

- 它直接针对 TPCAP 中 15/20 个起终状态双圆误判和 2/20 个走廊种子失败，是最可能带来成功率跃升的改进。
- 相比整段轨迹都使用 H-OBCA，它只在几何近似真正造成问题的位置付出计算成本，保留 LIOM 的轻量性。
- 相比 PSRO/半空间方法对整条参考轨迹固定同一类安全子空间，本方法的触发依据是 **LIOM 双圆近似与真实矩形之间的可测差异**，研究问题更加聚焦。
- 矩形碰撞函数已经存在于 `planning/self`，因此第一阶段实现成本较低。

### 参考论文与借鉴边界

- [Optimization-Based Trajectory Planning for Autonomous Parking With Irregularly Placed Obstacles: A Lightweight Iterative Framework](../paper/轨迹优化/Optimization-Based_Trajectory_Planning_for_Autonomous_Parking_With_Irregularly_Placed_Obstacles_A_Lightweight_Iterative_Framework.pdf)：保留双圆走廊和迭代优化主体；原文也承认双圆覆盖会浪费自由空间。
- [Autonomous Parking Using Optimization-Based Collision Avoidance（H-OBCA）](../paper/轨迹优化/H-OBCA/Autonomous_Parking_Using_Optimization-Based_Collision_Avoidance.pdf) 与 [Optimization-Based Collision Avoidance（OBCA）](../paper/轨迹优化/H-OBCA/Optimization-Based_Collision_Avoidance.pdf)：借鉴精确凸集分离表达，但不照搬全时域的大规模对偶约束。
- [High-performance Trajectory Optimization for Automated Parking via Half-space Constraining Theory](../tpcap2022/second/High-performance%20Trajectory%20Optimization%20for%20Automated%20Parking%20via%20Half-space%20Constraining%20Theory%20%281%29.pdf)：借鉴参考轨迹诱导的半空间约束和信赖域筛选；其结果表明半空间约束可以明显减少计算量，但也可能限制解空间。
- [Efficient Optimization-Based Trajectory Planning for Unmanned Systems in Confined Environments](../paper/轨迹优化/Efficient_Optimization-Based_Trajectory_Planning_for_Unmanned_Systems_in_Confined_Environments.pdf)：借鉴超平面分离和几何初始化，以减少 OBCA 类辅助变量。
- [Fast Optimization-Based Trajectory Planning With Cumulative Key Constraints for Automated Parking in Unstructured Environments](../tpcap2022/first/Fast_Optimization-Based_Trajectory_Planning_With_Cumulative_Key_Constraints_for_Automated_Parking_in_Unstructured_Environments.pdf)：借鉴“只逐步加入发生冲突的关键约束”，但需避免其仅检查车辆顶点可能漏掉细长障碍物穿入车辆边界的问题。

### 建议定位

这是整篇论文最强、最贴近现有失败证据的**主创新点一**。

---

## 改进二：面向后端可优化性的多候选 Hybrid A* 初值

### 核心思想

当前 Hybrid A* 找到第一条可达路径后就停止。建议让前端输出不同同伦、换挡模式或绕障方向的 `K` 条候选路径，并按“后端优化难度”而不是单纯路径长度排序。

候选生成可组合：

- 双向 Hybrid A*：从狭窄终点和起点同时搜索，减轻终点附近扩展困难；
- 多启发式搜索：保留二维障碍物启发式和 Reeds–Shepp 启发式，并增加矩形间隙、换挡次数、曲率变化等启发信息；
- 在节点闭集或解析扩展处保留若干代价不同且拓扑不同的终端解，而不是只返回第一条；
- 对每条候选路径快速生成一次走廊或几何关键性评分。

候选排序可写为

\[
J_{\mathrm{seed}} = \alpha_1 L+\alpha_2N_{\mathrm{cusp}}
+\alpha_3\sum|\Delta\delta|+\alpha_4N_{\mathrm{critical}}
+\alpha_5N_{\mathrm{corridor\ fail}}+\alpha_6\psi_{\mathrm{init}},
\]

其中最后三项显式反映后端优化难度。按该指标依次优化候选；在给定总时间预算内，一旦得到严格可行解即可输出，剩余时间用于改进代价。

### 为什么有价值

- 非结构化停车场的障碍物摆放不规则，同一起终状态往往存在多个绕行方向；最短粗路径未必最容易平滑或最安全。
- PSRO、H-OBCA、LIOM 和 TPCAP 优胜方法都不同程度依赖参考轨迹，说明初值质量是共有瓶颈。
- 本改进与普通“多启发式 Hybrid A* 加速搜索”不同：评价目标是**预测后端是否能生成安全走廊并收敛**，因此搜索与优化形成真正耦合。

### 参考论文与借鉴边界

- [Search-Based Path Planning Algorithm for Autonomous Parking: Multi-Heuristic Hybrid A*](../paper/混合A/Search-Based_Path_Planning_Algorithm_for_Autonomous_Parking_Multi-Heuristic_Hybrid_A.pdf)：借鉴多启发式和分级碰撞检测；其验证场景有限，不能直接作为最终方案。
- [Research on Automatic Parking Path Planning Based on Bidirectional Hybrid A-Star Algorithm](../paper/混合A/Research_on_Automatic_Parking_Path_Planning_Based_on_Bidirectional_Hybrid_A-Star_Algorithm.pdf) 与 [An Efficient Bidirectional Search Hybrid A* Method…](../paper/混合A/An_Efficient_Bidirectional_Search_Hybrid_A_Method_for_Parking_Path_Planning_in_Adjacent_Vehicle_Deviation_Scenarios_to_Enhance_Passenger_Comfort.pdf)：借鉴双向搜索和终点侧引导，但不采用其对固定车位类型的假设。
- [A Guided Hybrid A* Based Path Planning Method for Autonomous Driving](../paper/混合A/A_Guided_Hybrid_A-Based_Path_Planning_Method_for_Autonomous_Driving.pdf)：借鉴引导路径缩小搜索区域的思想。
- [A Lightweight Optimal Trajectory Planning for Smart Summon in Highly Complex and Irregular Parking Lot Scenarios](../paper/轨迹优化/A_Lightweight_Optimal_Trajectory_Planning_for_Smart_Summon_in_Highly_Complex_and_Irregular_Parking_Lot_Scenarios.pdf)：借鉴不规则停车场中的骨架/引导搜索和安全通道完整性思想。
- [TDR-OBCA: A Reliable Planner for Autonomous Driving in Free-Space Environment](../paper/轨迹优化/TDR-OBCA/TDR-OBCA_A_Reliable_Planner_for_Autonomous_Driving_in_Free-Space_Environment.pdf)：其时间和对偶热启动结果说明高质量初值能显著提高 OBCA 类问题的可靠性。

### 建议定位

如果实验能证明“相同求解器、相同时间预算下，优化感知排序明显优于最短路径排序”，可作为**主创新点二**；否则把它作为支撑改进。

---

## 改进三：事件驱动的自适应时间网格与连续扫掠碰撞精化

### 核心思想

用自适应节点代替固定 50 段均匀离散：

1. 初始节点数仍可保持 51，便于和基线公平比较，但按弧长、换挡点和障碍物间隙进行非均匀分配。
2. 在换挡点、高曲率点、低间隙点、障碍物顶点切换位置和动力学残差大的区间加密；开阔直线段允许合并节点。
3. 每次 NLP 求解后，使用独立于优化约束的**精确矩形扫掠验证器**检查相邻节点间的连续运动。第一版可采用足够密集的自适应插值；后续可改成保守扫掠体或 B 样条连续包络。
4. 如果区间内部发生碰撞、曲率超限或动力学残差过大，在最坏时刻插入节点，并只为该局部区间增加精确几何约束，然后热启动再求解。
5. 若连续若干轮某区间裕度充足且残差很小，可合并节点，控制问题规模。

该循环可写成：

```text
当前轨迹 → 连续扫掠验证
    ├─ 全部安全且残差合格 → 保存严格可行解
    └─ 存在最坏区间 → 插入节点/加入局部约束 → 热启动重求解
```

### 为什么有价值

- 仅保证 51 个离散姿态安全，不能保证车辆矩形在两个姿态之间旋转、倒车时不扫到障碍物；这在窄车位和障碍物尖角处尤其危险。
- 自适应网格把算力集中到真正困难的位置，比简单把 `N_FE` 从 50 提高到 100 更有解释性和效率潜力。
- 该改进能把“离散优化成功”与“可执行轨迹安全”区分开，是面向真实自动泊车的重要价值点。

### 参考论文与借鉴边界

- [Safe and Efficient Trajectory Optimization for Autonomous Vehicles Using B-Spline With Incremental Path Flattening](../paper/轨迹优化/Safe_and_Efficient_Trajectory_Optimization_for_Autonomous_Vehicles_Using_B-Spline_With_Incremental_Path_Flattening.pdf)：借鉴连续扫掠体碰撞点和增量精化；不要求把现有 LIOM 整体改写成 B 样条。
- TPCAP 竞赛总结与优胜论文：小离散间隔可改善狭窄场景，但固定减小步长会增加耗时，因此采用事件驱动加密更合适。
- [Timed Elastic Bands for Time-Optimal Point-to-Point Nonlinear Model Predictive Control](../paper/轨迹优化/TEB/Timed-Elastic-Bands_for_time-optimal_point-to-point_nonlinear_model_predictive_control.pdf) 与 [Kinodynamic Trajectory Optimization and Control for Car-Like Robots](../paper/轨迹优化/TEB/Kinodynamic_trajectory_optimization_and_control_for_car-like_robots.pdf)：借鉴时间间隔参与优化和局部轨迹带思想；考虑到软约束可能产生安全违约，最终仍用严格独立验证器验收。
- [Maneuver Planning for Automatic Parking with Safe Travel Corridors](../paper/轨迹优化/STC/Maneuver_Planning_for_Automatic_Parking_with_Safe_Travel_Corridors_A_Numerical_Optimal_Control_Approach.pdf)：其步长与成功率/耗时之间的权衡支持自适应而非固定离散。

### 建议定位

如果能够证明基线在节点间存在漏碰，而本方法在不显著增加中位耗时的情况下消除漏碰，可作为**主创新点三**；否则作为安全增强模块。

---

## 改进四：残差平衡的逐步罚函数与“可行解档案”式 anytime 求解

### 核心思想

把当前单一不可行度拆分为：

\[
\psi = (\psi_{\mathrm{dyn}},\psi_{\mathrm{disc/geom}},
\psi_{\mathrm{terminal}},\psi_{\mathrm{exact}},\psi_{\mathrm{swept}}).
\]

不再从第一轮起固定使用 `1e9`，而是：

1. 对各类残差进行无量纲化，设置不同初始罚因子；
2. 哪类残差下降不足，就只提高该类的罚因子；
3. 几何关键节点集发生变化时限制每轮轨迹偏离量，形成简单信赖域，避免走廊和轨迹来回跳变；
4. 每轮都通过独立验证器检查并保存“当前最佳严格可行解”；新一轮若发散、超时或变差，回退到档案解；
5. 在总时限内采用“先可行、后提质”：先满足碰撞、动力学和终端条件，再优化时间和舒适度。

### 为什么有价值

- 固定超大罚因子可能造成目标函数尺度悬殊和数值病态；LIOM 原文也指出罚因子过大会影响求解条件。
- 自动泊车的首要目标是安全可行，而不是在没有可行解时继续降低舒适性代价。
- 对竞赛或在线系统，任何时刻能返回经过严格验证的最好解，比“最后一轮才判断成功”更可靠。

### 参考论文与借鉴边界

- LIOM 原论文：保留罚函数迭代框架，同时修复固定罚因子与合并残差的问题。
- [An Anytime Trajectory Optimizer for Accurately Parking an Autonomous Vehicle in Tiny Spaces](../paper/轨迹优化/An_Anytime_Trajectory_Optimizer_for_Accurately_Parking_an_Autonomous_Vehicle_in_Tiny_Spaces.pdf)：借鉴 anytime 的可行解持续改进思想；本方案仍以 LIOM 的箱约束和混合局部几何为主体，不复制其完整 PSRO 约束系统。
- TDR-OBCA：借鉴原变量与几何辅助变量的热启动。
- TPCAP 第一名方法：借鉴累计加入关键约束、避免一次构造全部碰撞约束。

### 建议定位

这是提高稳定性和在线可用性的**支撑创新**。除非消融实验显示其对成功率和尾部耗时有独立、显著贡献，否则不宜单独宣称为最核心理论创新。

---

## 3. 改进后算法的完整流程

```text
输入：非结构化静态停车场占据栅格、车辆矩形、起终状态、时间预算
  │
  ├─ 1. 矩形终检 + 双圆快速筛选的多启发式/双向 Hybrid A*
  │       └─ 生成 K 条拓扑或换挡模式不同的候选路径
  │
  ├─ 2. 优化难度预评估
  │       ├─ 最小矩形间隙
  │       ├─ 换挡/曲率/转角变化
  │       ├─ 双圆假阳性节点数
  │       └─ 初始走廊失败数与初始残差
  │
  ├─ 3. 选择最优候选，构造事件驱动非均匀网格
  │
  ├─ 4. 混合约束 LIOM 外循环
  │       ├─ 普通节点：原双圆箱走廊
  │       ├─ 关键节点：矩形半空间/精确分离约束
  │       ├─ 残差平衡更新罚因子和信赖域
  │       └─ 保存当前最佳严格可行解
  │
  ├─ 5. 连续矩形扫掠验证
  │       ├─ 通过：在剩余时间内继续改善时间/舒适度
  │       └─ 不通过：在最坏区间插点并累计局部约束，返回步骤 4
  │
  ├─ 6. 当前候选超时/失败时切换下一候选
  │
  └─ 输出：独立验证通过的最优可行轨迹；若失败，输出明确失败类型
```

建议开发顺序不是同时实现四项，而是：

1. 先把搜索碰撞检测切换为“矩形终检”，并实现走廊失败回退；
2. 再实现关键节点的半空间约束；
3. 加入多候选初值和排序；
4. 最后加入自适应插点、连续验证与残差平衡。

这样每一步都能单独跑 TPCAP，避免无法判断是哪一项改动带来收益。

---

## 4. 对比算法、消融实验与公平性

### 4.1 必须比较的算法

| 类别 | 方法 | 比较目的 |
|---|---|---|
| 自身基线 | 当前 `planning/self` LIOM | 证明改进不是更换问题或数据造成 |
| 精确几何基线 | H-OBCA | 比较成功率、变量规模和计算时间，证明按需精确约束的价值 |
| 高性能半空间基线 | PSRO/半空间约束方法 | 比较参考轨迹依赖、速度和解质量 |
| TPCAP 强基线 | 累计关键约束 TPCKC | 与非结构化自动泊车竞赛强方法比较成功率和尾部耗时 |
| 搜索基线 | 原 Hybrid A*、多启发式或双向 Hybrid A* | 分离前端搜索收益和后端优化收益 |

如果时间不足以复现所有外部方法，优先级为：**当前 LIOM > H-OBCA > TPCKC 或 PSRO 二选一 > 其他方法**。外部算法应尽量使用作者代码；无法完全复现时，应清楚标注“论文报告值”和“本机复现实测值”，不能混在同一统计检验中。

### 4.2 必须做的消融版本

| 版本 | 内容 |
|---|---|
| A0 | 当前 LIOM 完整基线 |
| A1 | A0 + 搜索阶段矩形终检 |
| A2 | A1 + 混合几何关键节点 + 走廊恢复 |
| A3 | A2 + 优化感知多候选初值 |
| A4 | A3 + 自适应网格和连续扫掠精化 |
| A5 | A4 + 残差平衡和可行解档案（完整 GAAR-LIOM） |

还应至少增加三个参数消融：候选数 `K∈{1,3,5}`、关键节点阈值三档、自适应网格最大节点数 `{51,76,101}`。

### 4.3 两条公平比较赛道

1. **端到端比较**：每个算法从相同地图和起终状态开始，统计搜索、优化和验证的总时间及最终成功率。
2. **优化器单独比较**：给所有优化器相同的一条无碰撞参考路径和相同时间预算，隔离碰撞约束与求解策略的贡献。

所有方法使用同一硬件、单线程/多线程设定、车辆参数、地图分辨率、最大时间预算和独立验证器。预处理、候选搜索、走廊构造和碰撞验证时间必须计入端到端耗时。

---

## 5. 数据集与预期目标

以下数值是建议提前登记的**研究目标**，不是保证实现的结果。目标分为“最低可接受”和“挑战目标”，可以防止实验完成后再按结果修改评价标准。

### 5.1 LIOM 原论文 115 场景：回归与效率

| 指标 | 当前基线 | 最低目标 | 挑战目标 |
|---|---:|---:|---:|
| 粗规划成功率 | 115/115 | 115/115 | 115/115 |
| 严格可行/收敛 | 114/115 | ≥114/115 | 115/115 |
| 独立连续碰撞验证 | 当前未完整统计 | 100% 通过 | 100% 通过 |
| 中位端到端耗时 | 重新统一测量 | 不高于基线 1.20 倍 | 不高于基线 |
| P95 耗时 | 重新统一测量 | 不高于基线 | 比基线降低 ≥20% |

该数据集主要证明新方法没有因精确几何和自适应机制破坏原有优势。

### 5.2 TPCAP2022 20 场景：主结果

| 指标 | 当前基线 | 最低目标 | 挑战目标 |
|---|---:|---:|---:|
| 前端找到矩形无碰撞候选 | 5/20 | ≥19/20 | 20/20 |
| 最终严格可行且连续安全 | 3/20 | ≥18/20（90%） | 20/20 |
| 起终状态几何假阳性导致失败 | 15/20 | 0 | 0 |
| 走廊种子导致整算法立即退出 | 2/20 | 0 | 0 |
| 离散节点碰撞/节点间扫掠碰撞 | 未独立统计 | 0/0 | 0/0 |
| 中位端到端耗时 | 仅成功样本约 0.78–3.00 s | ≤3 s | ≤2 s |
| P95 端到端耗时 | 未统一 | ≤5 s | ≤3 s |
| 最大端到端耗时 | 未统一 | ≤10 s | ≤5 s |
| 严格不可行度 | 成功阈值 `<1e-6` | `<1e-6` | `<1e-7` |

相对比较目标：

- 相比当前 LIOM：严格成功率至少提高 65 个百分点（3/20 提升到不低于 18/20），并消除走廊构造的硬退出。
- 相比 H-OBCA：成功率不低于 H-OBCA，本机中位耗时目标降低至少 30%，同时最终时间—舒适度综合代价不劣于其 10% 以上。
- 相比 TPCKC/PSRO：成功率差距控制在 5 个百分点以内；若耗时无法胜出，应至少证明在细长障碍、节点间扫掠安全或双圆假阳性方面更可靠。

不建议把“所有指标都超过竞赛第一名”写成开题目标。更可信的论文主张是：**在保留 LIOM 轻量结构的前提下，显著修复其在狭窄非结构化泊车中的几何不可行误判，并获得可验证的连续安全性。**

### 5.3 随机非结构化压力集：统计可靠性

建议另外生成不少于 500 个、最好 1000 个固定随机种子的场景，分层控制：

- 车身与障碍物最小名义间隙；
- 障碍物密度和非规则程度；
- 凹形障碍物比例；
- 起终点是否靠近障碍物；
- 所需换挡次数和通道宽度；
- 地图坐标偏移量，用于暴露数值尺度问题。

目标：总体严格成功率 ≥95%、连续安全率 100%；在最窄间隙分组中相对 LIOM 成功率提高 ≥10 个百分点；中位耗时不高于基线 1.20 倍，P95 耗时目标降低 ≥20%。报告 95% Wilson 置信区间，避免只报平均值。

### 5.4 闭环或高保真仿真

至少选择 10–20 个代表性场景，用同一跟踪控制器执行规划轨迹，统计最大横向误差、最大航向误差、控制饱和次数和带跟踪误差膨胀后的最小安全间隙。规划器本身是本文重点，但自动泊车最终要证明轨迹不是“数值上可行、控制上不可跟踪”。

---

## 6. 评价指标与失败分类

### 6.1 不应只报告成功率和平均耗时

建议完整报告：

- 搜索：成功率、扩展节点数、候选数、最小矩形间隙、换挡次数、搜索时间；
- 优化：可用解率、严格可行率、外循环次数、NLP 迭代数、节点数、关键几何约束数、初始/最终各类残差；
- 安全：离散节点最小间隙、连续扫掠最小间隙、碰撞区间数；
- 终端：位置误差、航向误差、速度/转角/加速度/转角速度终端误差；
- 舒适与质量：轨迹时间、路径长度、最大曲率、曲率变化、加速度 RMS、转向角速度 RMS、综合目标值；
- 时间：中位数、P90、P95、最大值，而不只给均值；
- 稳定性：不同随机种子或数值初值下的成功率和耗时方差。

### 6.2 统一失败编码

| 编码 | 含义 |
|---|---|
| F0 | 输入/地图边界错误 |
| F1 | 精确矩形起点或终点真实碰撞 |
| F2 | 粗搜索在时间/扩展上限内失败 |
| F3 | 双圆走廊失败且局部精确约束恢复失败 |
| F4 | NLP 数值失败或超时 |
| F5 | 节点处精确碰撞 |
| F6 | 节点间连续扫掠碰撞 |
| F7 | 动力学、控制边界或终端条件不满足 |
| F8 | 有严格可行解但超过实时预算 |

该分类能说明“不可行”究竟来自真实几何不可行、搜索不完备、走廊保守还是数值求解失败，是论文分析的重要组成部分。

---

## 7. 论文贡献的建议表述

在尚未完成实验前，建议采用谨慎的工作假设：

1. 提出一种由双圆近似误差和局部间隙联合触发的混合碰撞约束，在开阔区域保留 LIOM 轻量箱约束，在狭窄关键区域切换到矩形精确分离约束，并提供走廊失败恢复机制。
2. 提出面向后端可优化性的多候选 Hybrid A* 初值选择准则，将走廊可构造性、几何关键节点数和初始残差纳入粗路径评价，而不是只优化路径长度。
3. 提出事件驱动的时间网格与连续扫掠验证—精化机制，在换挡、高曲率和低间隙区间自适应加密，以较小问题规模保证离散节点之间的车辆安全。
4. 构建残差平衡、可行解优先的 anytime 求解流程，并在 LIOM 115 场景、TPCAP2022 和随机非结构化压力集上进行端到端与优化器级消融。

最终论文不一定要把四条都包装成同等强度的“创新”。更稳妥的结构是：**改进一为主线，改进二或三选择实验效果更强的一项作为第二主贡献，改进四作为保证稳定性的工程/算法机制。**

---

## 8. 本地论文库阅读映射

本次方案覆盖 `paper/轨迹优化`、`paper/混合A` 和 `tpcap2022` 中的全部 PDF。按与本文方案的关系归类如下，避免把不适用的方法强行拼入静态、单车、非结构化自动泊车问题。

### 8.1 直接支撑本文方法的论文

- LIOM：当前主体、双圆走廊、迭代罚函数及其局限。
- H-OBCA、OBCA：车辆多边形与障碍物凸集的精确分离约束。
- TDR-OBCA：时域/对偶热启动和可靠性改进。
- PSRO 半空间约束、Anytime PSRO：参考轨迹诱导安全子空间、信赖域、anytime 迭代。
- TPCAP 优胜方法 TPCKC：累计关键碰撞约束及非结构化停车实测。
- Efficient Optimization in Confined Environments：超平面分离和几何初始化。
- STC：安全走廊与离散步长权衡。
- B-Spline Incremental Path Flattening：连续扫掠体与增量碰撞精化。
- Smart Summon：不规则停车场中的引导搜索和通道构造。
- Multi-Heuristic Hybrid A*、两篇双向 Hybrid A*、Guided Hybrid A*：多启发式、双向和引导搜索。
- TPCAP 竞赛总结：20 个困难场景的失败类型、实时性和可比基准。

### 8.2 可作为局部设计参考的论文

- Dual-Loop Iterative Anchoring + Piecewise-Jerk：路径与速度分层、平滑性处理。
- 四篇 Elastic Band/TEB 论文：局部轨迹带、时间间隔和运动学联合优化；其软约束安全性不足，因此只借鉴时间/局部精化思想。
- Trajectory Planning for Autonomous Valet Parking：代客泊车完整流程与轨迹可执行性。
- Vertical Parking + Gradient Lifting Decision Tree：多初值/分阶段初始化，但场景过于特定。

### 8.3 不作为当前主线、用于界定研究边界的论文

- Chance-Constrained Parking：适合感知不确定性扩展；当前应先解决确定性几何失效。
- Dynamic-Obstacle Hierarchical Planning、DSMPC-DCBF：面向动态障碍，超出本阶段静态泊车主线。
- Multiple-Vehicle Cooperative Parking：多车协同，不属于当前单车规划问题。
- Mining Truck Mixed-Integer Planning：车辆和作业场景差异过大。
- Gradient-Based Differentiable Traffic Simulation：主要面向交通仿真与多主体梯度。
- Fuzzy Goal Programming、Curve Parameterization + GA：可作为多目标/全局搜索对照，但难以满足本文在线轻量目标。
- Off-Road Trajectory Optimization and Robust Tracking：主要用于说明闭环跟踪验证的重要性，不直接改变泊车规划器。

---

## 9. 最终研究决策

建议选择：

> **继续改进 `planning/self`，不整体转向 H-OBCA；以“几何近似导致的假不可行”为主问题，建立按需精确矩形约束、优化感知多初值、自适应连续安全精化和可行性优先求解。**

这条路线的优势是：问题来自你的实际复现实验，改进嵌入现有代码，适用于非结构化自动泊车，既能与 H-OBCA/PSRO/TPCKC 做清晰比较，又能通过 A0–A5 消融说明每一项贡献究竟解决了什么问题。即使最终某项指标没有超过竞赛第一名，也仍然可以形成可信的研究结论：明确指出 LIOM 在狭窄非结构化泊车中的失效边界，并以较小增量代价显著扩大其可行域与连续安全性。
