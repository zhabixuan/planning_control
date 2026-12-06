# Self H-OBCA 改进四在 TPCAP2022 上的验收

## 实现与论文依据

默认的硬约束自适应规划器在首条引导通过后端求解和连续回放后返回。首条引导失败时，规划器沿原搜索前沿补搜，并在总预算内最多提交三条引导。搜索继续使用二维障碍距离队列，入口附近的辅助队列保留到达挡位与转角档。常规网格难以继续时，局部减小运动基元和位姿格。前端候选通过完整矩形的连续圆弧扫掠认证后才进入后端。 [搜索实现](../planning/self_h_obca/hybrid_a_star/src/hybrid_a_star.cpp) · [规划入口](../planning/self_h_obca/src/parking_planner.cpp)

- Guided Hybrid A* §II-C 提供二维路径引导的依据。Multi-Heuristic Hybrid A* §3 提供并用主队列与辅助队列的依据。这里按距离、朝向差和车身余量辅助排序，保留原二维队列的首搜顺序。 [Guided Hybrid A*](../paper/混合A/A_Guided_Hybrid_A-Based_Path_Planning_Method_for_Autonomous_Driving.pdf) · [Multi-Heuristic Hybrid A*](../paper/混合A/Search-Based_Path_Planning_Algorithm_for_Autonomous_Parking_Multi-Heuristic_Hybrid_A.pdf)
- 双向 Hybrid A* §II-B/C 提供从目标展开并尝试 Reeds–Shepp 接续的依据。局部反向树和受限的目标侧补搜都按执行顺序重算挡位及转向过渡代价。窄环境 AVP §III-A/B 提供在入口附近细化搜索的依据。 [双向 Hybrid A*](../paper/混合A/Research_on_Automatic_Parking_Path_Planning_Based_on_Bidirectional_Hybrid_A-Star_Algorithm.pdf) · [窄环境 AVP](../paper/轨迹优化/Trajectory_Planning_for_Autonomous_Valet_Parking_.pdf)
- Distinctive Topologies §3–4 提供分别保留路线类别的依据。实现用代表性凸片射线穿越、瓶颈位置及换挡布局区分候选。时间化失败优先换挡序列不同且能通过短时初值预检的候选。已有扫掠见证时，优先离见证凸片更远、走法不同的候选。 [Distinctive Topologies](../paper/轨迹优化/TEB/Integrated%20online%20trajectory%20planning%20and%20optimization%20in%20distinctive%0Atopologies.pdf)

## 配对设置

- 官方组为 20 例。难例组预先按竞赛论文 §IV 选取 Case 7、8、9–12、19，共 7 个官方任务。再对这 7 例的起点沿原航向平移 ±0.10 m，保持障碍和目标，组成 21 例难例组。其余 13 个官方场景用于普通开销比较。 [官方样例](../datasets/TPCAP2022/README.md) · [TPCAP 竞赛论文](../tpcap2022/Online_Competition_of_Trajectory_Planning_for_Automated_Parking_Benchmarks_Achievements_Learned_Lessons_and_Future_Perspectives.pdf)
- Release、IPOPT 3.14.20、AMD Ryzen 7 7840H 的逻辑 CPU 2。每种策略三轮，单线程，逐例轮换策略顺序。每例共用 15 s 端到端截止。改进的搜索使用最多 5 s 的累计前端时间和 100,000 次节点展开，分配给初次搜索、同一前沿的延续和目标侧补搜。原单引导组沿用旧规划入口，按其展开上限和任务截止退出。
- 四组沿用比赛车辆与同一改进一至三的后端，包括分段 jerk QP、硬换挡、局部扫掠精化和 IPOPT 配置。两个多候选策略使用同一预算分配规则。首轮使用当时剩余时间的一半。三条引导均已生成时，第二轮可使用当时剩余时间的 80%。同一个截止还覆盖时间化和在线验收。
- 主指标同时要求在线严格通过和独立复核。独立复核从任务初态回放交付的转角、加速度命令，用 GEOS 在原始多边形上核查整车连续扫掠，并检查到位、运动限值、轨迹节点一致性和换挡点速度。磁盘写出和独立复核在计时之后。耗时统计以每例三轮的首次合格耗时中位数为基础。 [独立回放实现](../examples/audit_self_h_obca_mesh.py)

## 验收结果

| 验收项 | 三轮配对结果 | 判定 |
| --- | --- | --- |
| 难例严格通过率提升至少 10 个百分点 | 多标签单引导和后端反馈均为 17/21，提升 0 个百分点。 | **未达标** |
| 普通场景首次合格耗时中位数增幅 ≤10% | 13 例共同通过，92.40 → 90.54 ms，变化 -2.02%。逐例配对耗时比的中位变化为 +0.24%。 | **达标** |
| 官方粗搜覆盖至少 19/20，挑战 20/20 | 后端反馈每轮分别为 19、19、19 例。 | **达到最低目标** |
| 比赛阶段严格交付至少 19/20，保留原通过例并覆盖 Case 19、20 | 后端反馈每轮分别严格交付 19、19、19 例。Case 19、20 分别通过 3/3、3/3。 | **达标** |

计数为三轮一致时的每轮结果。出现波动时按轮列出。首次合格耗时从任务读入计时，含在线验收。

| 策略 | 官方粗搜 | 官方严格交付 | 难例粗搜 | 难例严格交付 | 102 次尝试中的输出超时 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 原单引导 | 19/20 | 19/20 | 18/21 | 17/21 | 3 |
| 多标签单引导 | 19/20 | 19/20 | 18/21 | 17/21 | 3 |
| 几何排序多引导 | 19/20 | 19/20 | 18/21 | 17/21 | 3 |
| 后端反馈多引导 | 19/20 | 19/20 | 18/21 | 17/21 | 3 |

原单引导的粗搜计数沿用原矩形边界采样，其他三组的粗搜计数均要求原运动圆弧的连续整车检查。
普通组相对原单引导有 13 例共同通过，首次合格耗时中位数 89.21 → 90.54 ms。

### 粗搜、时间化和切换诊断

- **Case 7 官方例**。三轮均首先停在粗搜，时间化尚未启动。展开节点数分别为 100000、100000、100000。
- **Case 19 官方例**。3/3 轮独立复核通过，首次合格耗时中位数 4.237 s，三轮均为第一次求解通过。
- **Case 20 官方例**。3/3 轮独立复核通过，首次合格耗时中位数 313.10 ms，首次通过的尝试序号为 1、1、1。
- **Case 19 起点前移 10 cm**。三轮均在首条引导的后端求解阶段遇到失败，随后更换挡位序列尝试目标侧候选。第二条引导未通过扫掠，第三条按该障碍见证选出，最终三轮均未能在 15 s 内交付。

- 几何排序组在官方 Case 19 三轮均先尝试目标侧引导，再用最先发现的引导完成交付。合计有 21 次交付采用了发现顺序第 2 或 3 条引导。
- 反馈组的 90 次交付都来自第一次求解。Case 19 前移扰动的三次补搜均用完三条引导。

| 候选型策略 | 生成候选 | 其中来自目标侧 | 首次合格轨迹 | 其中采用目标侧候选 |
| --- | ---: | ---: | ---: | ---: |
| 多标签单引导 | 93 | 0 | 90 | 0 |
| 几何排序多引导 | 276 | 114 | 90 | 6 |
| 后端反馈多引导 | 99 | 6 | 90 | 0 |

官方 Case 19 的几何排序组首次合格耗时中位数为 11.237 s，首次合格的尝试序号为 2、2、2。后端反馈组为 4.237 s。
四组共 360 条在线严格交付，独立复核确认 360 条。

### 原始记录与复现

- [408 次逐例配对结果与独立复核](../output/self_h_obca_improvement4_tpcap2022/attempts.csv)
- [候选的挡位、来源、切换原因、截止和耗时](../output/self_h_obca_improvement4_tpcap2022/candidates.csv)
- [官方 Case 19 交付轨迹](../output/self_h_obca_improvement4_tpcap2022/Case19_guide_feedback.csv) · [官方 Case 20 交付轨迹](../output/self_h_obca_improvement4_tpcap2022/Case20_guide_feedback.csv)
- Release 配置下 9 项 CTest 全部通过。改进四专用测试覆盖同一展开节点恢复候选枚举、目标侧候选换向，以及整车扫掠拦截离散采样间的薄障碍。 [改进四专用测试](../tests/self_h_obca_improvement4_tests.cpp)

~~~sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

PYTHONDONTWRITEBYTECODE=1 python3 examples/run_self_h_obca_guide_validation.py \
  --cpu 2 --repeat 3 --output output/self_h_obca_improvement4_tpcap2022_reproduced
~~~
