# Self H-OBCA 改进三的 TPCAP2022 验收

**按方案主配置，改进三在本次 TPCAP2022 样本上达到三项验收目标。** 5 s 内严格通过 17/20 例，粗网格只诊断通过 7/20 例。新增的 10 例均在粗网格上检出节点间冲突，并在插点重求解后通过在线验收和独立复核。比赛配置下严格通过 15/20 例。该配置的压力子集中，均匀细网格通过 0 例，缺少计算配对节点降幅所需的共同通过样本。[改进三验收标准](self_h_obca_unstructured_parking_innovation.md#3用连续车身扫掠证据触发局部网格精化)

## 验收结果

| 验收目标 | 主配置实测 | 判定 |
| --- | --- | --- |
| 交付轨迹发生 0 条整车扫掠碰撞，预设反例全部拒绝 | 局部精化交付的 51 条轨迹均通过在线验收和独立复核。转弯柱角、薄墙、无界半空间、区间内零速折返四个漏碰反例均被检出或判为未认证 | 达标 |
| 压力组严格通过率至少持平，且共同通过案例的最终节点数中位数减少至少 30% | 均匀细网格 3/11，局部精化 11/11。共同通过的 Case 2、4、16 上，节点数中位数由 135 降至 68，减少 **49.6%** | 样本内达标 |
| 相对粗网格只诊断，证明发生了真实修复，并记录首次交付时间 | 粗网格 18/20 例通过节点检查，其中 11 例回放检出碰撞。局部精化修复其中 **10/11**，Case 19 仍存在冲突。修复例的首次严格交付中位耗时 **190.7 ms** | 达标 |

在粗网格只诊断和局部精化共同通过的 7 例中，首次严格交付中位耗时分别为 30.7 ms 和 30.8 ms。主配置下，粗网格的单次扫掠验收 P50 / P95 / 最大值为 0.326 / 2.853 / 4.717 ms。局部精化的回放与重求解计入下表的端到端耗时。按场景各取一次，粗网格累计细分 836 次，局部精化含历次回放累计细分 5,867 次、执行 41 轮精化。主配置中只诊断与局部精化的未认证区间计数均为 0。主配置的全量障碍约束回退均发生于 Case 13，每种网格配置每次运行发生 1 次。

| 主配置 | 0.5 / 1 / 2 / 5 s 内严格通过数 | 全部尝试端到端 P50 / P95 / 最大值（ms） |
| --- | --- | --- |
| 冻结 A0，CDC/RK2 | 1 / 1 / 2 / 3 | 320.3 / 5,011.0 / 5,079.1 |
| 粗网格，外部验收 | 7 / 7 / 7 / 7 | 77.8 / 2,671.1 / 5,008.4 |
| 粗网格，只诊断 | 7 / 7 / 7 / 7 | 76.1 / 2,662.8 / 5,009.7 |
| 均匀细网格 | 8 / 8 / 8 / 8 | 152.8 / 3,920.7 / 5,008.1 |
| 局部精化 | **15 / 17 / 17 / 17** | 139.2 / 4,952.7 / 5,008.6 |

全部尝试的耗时包含失败。各模式的全样本首次严格交付 P95 在 5 s 内均未达到。均匀细网格与局部精化在官方集上共同通过 8 例，首次严格交付的 P50 / P95 / 最大值分别为 54.8 / 115.1 / 137.8 ms 和 31.0 / 79.8 / 93.6 ms。逐次 CSV 保留冲突见证、细分计数、回退、状态和首次交付时间。[主配置逐次结果](../output/self_h_obca_improvement3_tpcap2022/main/attempts.csv) · [逐轮 IPOPT 结果](../output/self_h_obca_improvement3_tpcap2022/main/rounds.csv) · [独立复核](../output/self_h_obca_improvement3_tpcap2022/main/independent_replay.csv)

### 官方 20 例逐例结果

✓ 表示严格通过，C 表示节点检查通过后扫掠碰撞，N 表示初始求解失败，T 表示搜索超时。首个见证指首个报告区间内记录的采样时刻。区间和凸片编号从 0 开始。耗时按只诊断、细网格、局部精化顺序给出，严格通过时即首次合格交付耗时。

| Case | 只诊断 | 细网格 | 局部精化 | 首个冲突见证 s（区间／凸片） | 局部节点数 | 精化轮次 | 全量回退 | 耗时（ms） |
| ---: | :---: | :---: | :---: | --- | ---: | ---: | ---: | --- |
| 1 | C | C | ✓ | 9.331（16／1） | 40 → 48 | 4 | 0 | 24.6 / 38.8 / 131.2 |
| 2 | ✓ | ✓ | ✓ | — | 72 → 72 | 0 | 0 | 30.7 / 57.3 / 31.3 |
| 3 | C | C | ✓ | 9.360（19／0） | 71 → 76 | 3 | 0 | 104.7 / 181.5 / 227.1 |
| 4 | C | ✓ | ✓ | 13.861（26／1） | 35 → 41 | 4 | 0 | 43.3 / 38.0 / 93.6 |
| 5 | ✓ | ✓ | ✓ | — | 33 → 33 | 0 | 0 | 23.7 / 52.2 / 23.7 |
| 6 | C | C | ✓ | 24.120（50／2） | 68 → 69 | 1 | 0 | 69.8 / 105.1 / 91.7 |
| 7 | T | T | T | — | — | 0 | 0 | 5,009.7 / 5,008.1 / 5,008.6 |
| 8 | ✓ | ✓ | ✓ | — | 61 → 61 | 0 | 0 | 30.3 / 51.9 / 30.2 |
| 9 | C | C | ✓ | 47.280（98／0） | 114 → 116 | 2 | 0 | 131.5 / 167.7 / 189.3 |
| 10 | C | C | ✓ | 6.960（14／0） | 102 → 113 | 5 | 0 | 185.9 / 320.3 / 709.1 |
| 11 | ✓ | ✓ | ✓ | — | 106 → 106 | 0 | 0 | 37.4 / 72.9 / 38.3 |
| 12 | ✓ | ✓ | ✓ | — | 79 → 79 | 0 | 0 | 31.0 / 59.3 / 30.8 |
| 13 | N | N | N | — | 49 → 49 | 0 | 1 | 464.6 / 1,133.7 / 462.3 |
| 14 | C | C | ✓ | 13.200（27／2） | 65 → 69 | 4 | 0 | 82.4 / 222.5 / 192.1 |
| 15 | C | C | ✓ | 15.600（32／2） | 82 → 85 | 3 | 0 | 92.7 / 225.4 / 147.2 |
| 16 | ✓ | ✓ | ✓ | — | 68 → 68 | 0 | 0 | 54.1 / 137.8 / 54.3 |
| 17 | ✓ | ✓ | ✓ | — | 30 → 30 | 0 | 0 | 17.3 / 27.9 / 18.4 |
| 18 | C | C | ✓ | 11.632（20／26） | 42 → 49 | 4 | 0 | 99.8 / 200.9 / 216.1 |
| 19 | C | C | C | 9.840（20／0） | 228 → 262 | 6 | 0 | 2,539.2 / 3,863.5 / 4,949.8 |
| 20 | C | C | ✓ | 11.760（24／11） | 96 → 120 | 5 | 0 | 298.2 / 623.6 / 812.0 |

Case 6 只增一个节点即通过。导出的两条轨迹保留节点上的原始控制和时间戳，便于重放冲突及修复。[只诊断轨迹](../output/self_h_obca_improvement3_tpcap2022/case6/diagnose.csv) · [局部精化轨迹](../output/self_h_obca_improvement3_tpcap2022/case6/adaptive.csv)

### 比赛限值与正净空试验

比赛限值下，只诊断、均匀细网格、局部精化分别通过 **5/20、4/20、15/20**。局部精化修复 10 例，15 条交付轨迹均通过独立复核。Case 7 在搜索阶段失败，Case 1、13、19、20 在精化后仍未通过扫掠验收。历史压力子集中，细网格 0/11，局部精化 9/11。全官方集共同通过 4 例的节点数中位数减少 49.6%。[比赛限值逐次结果](../output/self_h_obca_improvement3_tpcap2022/competition/attempts.csv) · [独立复核](../output/self_h_obca_improvement3_tpcap2022/competition/independent_replay.csv)

名义净空设为 0.02 m 时，原 11 例压力子集上，只诊断、均匀细网格、局部精化分别通过 **3/11、2/11、10/11**。Case 1 仍存在冲突。局部精化曾遇到 15 个未认证区间，最终交付轨迹均完成认证。共同通过的 Case 4、16 上，节点数中位数从 102 降到 51.5，减少 49.5%。[正净空逐次结果](../output/self_h_obca_improvement3_tpcap2022/clearance_002/attempts.csv) · [独立复核](../output/self_h_obca_improvement3_tpcap2022/clearance_002/independent_replay.csv)

## 默认规划入口的逐例复测

在比赛车体与运动限值下，使用默认的 15 s 共享预算调用改进后的 `ParkingPlanner`，保留其更密引导重试。官方 20 例各运行三次，三轮的粗路径和原生输出状态一致。找到粗路径 **19/20**，原生通过并输出轨迹 **17/20**，原生通过、到位且未检出节点间重叠 **17/20**。在首轮的 17 条输出中，节点间插值检出重叠 **0 条**，独立连续控制回放通过 **17 条**。全部 20 例端到端耗时中位数为 **144.32 ms**，P95 为 **5,788.62 ms**。各案例先取三次耗时的中位数，再跨 20 例计算分位数，计入未交付的场景。[逐例结果](../output/self_h_obca_improvement3_tpcap2022/production/analysis/per_case.csv) · [原始三轮记录](../output/self_h_obca_improvement3_tpcap2022/production/attempts.csv) · [首轮独立控制回放](../output/self_h_obca_improvement3_tpcap2022/production/independent_replay.csv)

Case 7 达到 100,000 次搜索节点扩展上限，未取得粗路径。Case 19 和 20 找到粗路径，最终未交付轨迹。更密引导重试使 Case 1 和 13 也完成交付。节点间重叠检查沿用旧版 Self H-OBCA 报告的口径，在相邻后轴位置和最短航向差之间插值，以 5 mm 为车角位移分段上界，用完整车身矩形核对原始多边形。[旧版判定口径](self_h_obca_tpcap2022_default15.md#判定与图册)

五页图册绘出首轮的实际输出。橙色虚线是 Hybrid A* 粗路径，蓝色实线是优化轨迹。[五页图册](../output/pdf/self_h_obca_improvement3_tpcap2022_trajectories.pdf) · [20 例总览](../output/self_h_obca_improvement3_tpcap2022/production/analysis/trajectories_overview.png)

```sh
work=output/self_h_obca_improvement3_tpcap2022/production
python3 examples/run_self_h_obca_validation.py \
  --binary build/self_h_obca_validation/self_h_obca_benchmark \
  --group adaptive_planner --cpu 0 --budget 15 --tpcap-competition-limits \
  --repeat 3 --trajectories --output "$work"
python3 examples/audit_self_h_obca_mesh.py "$work" --first-run-only --tpcap-competition-limits
python3 examples/report_self_h_obca_cases.py --source "$work" --mode adaptive_planner \
  --budget 15 --output "$work/analysis" \
  --pdf output/pdf/self_h_obca_improvement3_tpcap2022_trajectories.pdf
```

## 算法实现

默认的硬约束优化器以均匀粗网格开始。每个区间保持转角命令和纵向加速度恒定，以解析自行车流连接相邻节点。直行附近用 `sinc` 级数计算位移及一、二阶导数。精化后 IPOPT 为每个区间求独立步长，目标按物理时间累计行驶时间、输入代价和相邻输入差分。除第一条命令使用首区间时长外，转角命令变化率以两次发出命令之间的实际时间计算。连续回放从任务初态传播控制，并检查传播状态与优化节点的位置、航向和速度偏差。CDC/RK2 与 TCST/Euler 保留为论文配置。[动力学和目标](../planning/self_h_obca/trajectory_smooth/src/obca_problem.cpp) · [CDC 2018 §III](../paper/轨迹优化/H-OBCA/Autonomous_Parking_Using_Optimization-Based_Collision_Avoidance.pdf) · [Timed-Elastic-Bands §II](../paper/轨迹优化/TEB/Timed-Elastic-Bands_for_time-optimal_point-to-point_nonlinear_model_predictive_control.pdf)

在线验收先用子区间中点的整车分离投影下界减去车体运动上界。纵向速度过零时分段累计绝对弧长。中点判据不足时，以有符号弧长极值处的两个整车矩形构造凸包。若弧长跨度为 $\Delta s$，每个车角相对对应弦的最大偏移为 $|\kappa|(1+r_B|\kappa|)\Delta s^2/8$，其中 $r_B$ 为后轴到最远车角的距离。两种包络都失败时再递归细分，单独记录碰撞与未认证。分离投影和传播累计采用浮点余量，后验复核使用独立积分和原始多边形。认证范围为本试验的名义静态地图和区间常值命令模型。[在线回放](../planning/self_h_obca/src/replay.cpp) · [Guthrie，§III-B，式 (13)](https://arxiv.org/pdf/2302.09704) · [Zhang 等，§3.2](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/itr2.12028)

证据记录区间、凸障碍片编号和时刻。优化器优先在碰撞区间插点，用旧控制的解析流重建插点状态。原活动障碍对随节点重新编号，插点及相邻可移动节点对触发该证据的障碍片启用完整 OBCA 块。触发对额外施加 0.03 m 的局部分离余量，用于减少重求解后冲突在邻近区间迁移。各对照共用验收净空。局部步长至少 0.04 s，每轮最多加 12 点，全程最多加 36 点、重求解 6 轮。前端搜索、原时域初值和障碍累加策略沿用现有实现。[精化循环](../planning/self_h_obca/trajectory_smooth/src/mesh_refinement.cpp) · [Choi 等，B-Spline With Incremental Path Flattening §III-C、§IV-B](../paper/轨迹优化/Safe_and_Efficient_Trajectory_Optimization_for_Autonomous_Vehicles_Using_B-Spline_With_Incremental_Path_Flattening.pdf)

## 实验设置

- 主试验用 TPCAP2022 官方 20 例和官方车身尺寸。前进和倒车速度限值分别为 2.5 m/s 和 1.0 m/s，加速度限值 0.4 m/s²，转角限值 0.7 rad，转角命令速率限值 0.5 rad/s。预算 5 s，名义净空 0 m，OBCA 节点硬分离下限 10 µm。补充比赛配置使用 15 s、前后 2.5 m/s、1.0 m/s²、0.75 rad 和 0.5 rad/s。另在主配置的局部冲突压力子集上把名义净空提高到 0.02 m。
- 压力子集取改进一主配置中已记录累加版节点间碰撞的 Case 1、2、3、4、9、10、14、15、16、18、20。样本来源于官方集，结果与官方 20 例有重叠。[改进一的逐例结果](self_h_obca_improvement1_tpcap2022_results.md#官方-20-例逐例结果)
- 四种新模式共享 Hybrid A*、粗引导、连续运动模型、代价和验收器。粗网格与粗网格只诊断使用相同节点，两者分别在优化器外和优化器内执行同一验收。均匀细网格把粗网格的每个区间均分为二，优化仍用共享步长。局部精化与粗网格只诊断共享第一轮，收到区间证据后才重建网格。保留冻结的 A0 作为主组参考。受控对比直接调用轨迹优化器，避免 `ParkingPlanner` 既有的更密引导重试干扰网格消融。
- 严格通过要求在预算内完成回放，末端位置、航向和停车速度误差分别不超过 0.10 m、0.05 rad、0.10 m/s，且满足运动限值。解析模型还要求传播状态与节点偏差在各自物理单位下不超过 $10^{-4}$。独立复核从任务原始初态出发，以五点 Gauss–Legendre 积分重建位姿，用 GEOS 对原始多边形检查整车包络。在线与独立复核均须通过。独立复核和轨迹写盘在预算计时之外。[独立检查脚本](../examples/audit_self_h_obca_mesh.py)
- Release、GCC 11.4、IPOPT 3.14.20、AMD Ryzen 7 7840H。三组使用不同物理核上的逻辑 CPU 0、2、4，各数值库单线程。主组每项重复三次，只有三次均通过才计为场景通过。补充组各运行一次。配对方法轮换运行顺序。每例耗时先取重复中位数，P95 跨案例线性插值。

## 复现

```sh
cmake -S . -B build/self_h_obca_validation -DCMAKE_BUILD_TYPE=Release
cmake --build build/self_h_obca_validation -j
ctest --test-dir build/self_h_obca_validation --output-on-failure

binary=build/self_h_obca_validation/self_h_obca_benchmark
dest=build/mesh-validation
python3 examples/run_self_h_obca_mesh_validation.py --binary "$binary" \
  --output "$dest/main" --repeat 3 --cpu 0 --a0
python3 examples/audit_self_h_obca_mesh.py "$dest/main"
python3 examples/run_self_h_obca_mesh_validation.py --binary "$binary" \
  --output "$dest/competition" --repeat 1 --cpu 2 --budget 15 --tpcap-competition-limits
python3 examples/audit_self_h_obca_mesh.py "$dest/competition" --tpcap-competition-limits
python3 examples/run_self_h_obca_mesh_validation.py --binary "$binary" \
  --output "$dest/clearance_002" --repeat 1 --cpu 4 --clearance 0.02 \
  --cases 1 2 3 4 9 10 14 15 16 18 20
python3 examples/audit_self_h_obca_mesh.py "$dest/clearance_002" --clearance 0.02
```
