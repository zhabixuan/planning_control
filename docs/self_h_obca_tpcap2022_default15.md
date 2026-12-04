# Self H-OBCA 默认 TPCAP 比赛配置复测

`ParkingPlanner{}`、`HybridAStar{}` 和 `TrajectoryOptimizer{}` 的默认车身统一为 TPCAP 演示车辆。轴距 2.80 m，车宽 1.942 m，前悬 0.960 m，后悬 0.929 m。前进、倒车速度上限均为 2.5 m/s，加速度绝对值上限 1.0 m/s²，转角绝对值上限 0.75 rad，转角速率绝对值上限 0.50 rad/s。搜索与优化共用 15 s 墙钟预算。[规划器默认入口](../planning/self_h_obca/include/planning_control/self_h_obca/parking_planner.hpp#L20)

基准的比赛分支直接调用无参数构造的 `ParkingPlanner{}`。TPCAP2022 官方 20 例在同一逻辑 CPU 上单线程运行 3 轮，每轮均 **19/20 找到粗路径、19/20 原生通过并输出轨迹**。首轮导出的轨迹样本与[此前显式传参的比赛配置](self_h_obca_tpcap2022_retest15.md)逐案、逐字节一致。端到端耗时采用本次复跑的实测值。

| 指标 | 默认比赛配置 |
| --- | ---: |
| 找到粗路径 | **19/20** |
| 原生通过并输出轨迹 | **19/20** |
| 原生通过、到位且未检出节点间重叠 | **6/20** |
| 已输出轨迹中检出节点间重叠 | **13/19** |
| 连续控制回放严格通过 | **5/20** |
| 全部案例端到端耗时中位数 | **58.86 ms** |
| 全部案例端到端耗时 P95 | **2,641.77 ms** |

Case 07 三轮均在 100,000 次搜索节点扩展上限处退出，端到端耗时中位数 **5,551.75 ms**。连续回放严格通过的场景为 Case 06、08、11、12、17。

## 逐例结果

| Case | 找到粗路径 | 原生通过并输出轨迹 | 原生通过、到位且未检出重叠 | 节点间检出重叠 | 连续回放严格通过 | 耗时中位数（ms） |
| --- | :---: | :---: | :---: | :---: | :---: | ---: |
| 01 | 是 | 是 | 否 | 是 | 否 | 32.88 |
| 02 | 是 | 是 | 否 | 是 | 否 | 49.86 |
| 03 | 是 | 是 | 否 | 是 | 否 | 85.63 |
| 04 | 是 | 是 | 是 | 否 | 否 | 25.84 |
| 05 | 是 | 是 | 否 | 是 | 否 | 38.52 |
| 06 | 是 | 是 | 否 | 是 | 是 | 58.14 |
| 07 | 否 | 否 | 否 | 无轨迹 | 否 | 5,551.75 |
| 08 | 是 | 是 | 是 | 否 | 是 | 23.58 |
| 09 | 是 | 是 | 否 | 是 | 否 | 118.18 |
| 10 | 是 | 是 | 否 | 是 | 否 | 108.48 |
| 11 | 是 | 是 | 是 | 否 | 是 | 34.68 |
| 12 | 是 | 是 | 是 | 否 | 是 | 28.46 |
| 13 | 是 | 是 | 否 | 是 | 否 | 84.15 |
| 14 | 是 | 是 | 否 | 是 | 否 | 66.46 |
| 15 | 是 | 是 | 否 | 是 | 否 | 214.44 |
| 16 | 是 | 是 | 是 | 否 | 否 | 36.53 |
| 17 | 是 | 是 | 是 | 否 | 是 | 16.11 |
| 18 | 是 | 是 | 否 | 是 | 否 | 59.58 |
| 19 | 是 | 是 | 否 | 是 | 否 | 2,488.61 |
| 20 | 是 | 是 | 否 | 是 | 否 | 424.82 |

## 判定与图册

- 到位要求轨迹末节点后轴中心位置误差 ≤0.10 m、包角后航向误差 ≤0.05 rad、终端速度绝对值 ≤0.10 m/s。19 条输出均达到末节点阈值。
- 节点间重叠检查使用首轮轨迹，线性插值后轴位置，按最短角差插值航向，并用完整矩形车身对原始多边形做相交测试。采样子区间的车角位移上界取 5 mm。Case 06 的位姿插值检出重叠，连续控制回放通过。Case 04 和 16 的情况相反。
- 每例先取三次端到端耗时的中位数，再跨 20 例计算总体中位数与线性插值 P95。端到端时间包含任务载入、搜索、优化及在线验收，文件写出和离线插值复核另计。

橙色虚线为 Hybrid A* 粗路径，蓝色实线为优化轨迹，红叉和车身轮廓标出位姿插值首个检出重叠的位置。

[五页矢量图册](../output/pdf/self_h_obca_tpcap2022_default15_trajectories.pdf) · [20 例总览 PNG](../output/self_h_obca_tpcap2022_default15/analysis/trajectories_overview.png) · [可编辑 SVG 总览](../output/self_h_obca_tpcap2022_default15/analysis/trajectories_overview.svg)

[逐例 CSV](../output/self_h_obca_tpcap2022_default15/analysis/per_case.csv) · [三轮原始记录](../output/self_h_obca_tpcap2022_default15/attempts.csv) · [首轮轨迹目录](../output/self_h_obca_tpcap2022_default15/trajectories/official)

## 复现

```sh
cmake -S . -B build/self_h_obca_validation -DCMAKE_BUILD_TYPE=Release
cmake --build build/self_h_obca_validation -j 5
ctest --test-dir build/self_h_obca_validation --output-on-failure
work=output/self_h_obca_tpcap2022_default15
python3 examples/run_self_h_obca_validation.py \
  --binary build/self_h_obca_validation/self_h_obca_benchmark \
  --group planner --cpu 0 --budget 15 --tpcap-competition-limits \
  --repeat 3 --trajectories --output "$work"
PYTHONPATH=.agents/skills/nature-figure/scripts python3 examples/report_self_h_obca_cases.py \
  --source "$work" --mode planner --budget 15 --output "$work/analysis" \
  --pdf output/pdf/self_h_obca_tpcap2022_default15_trajectories.pdf \
  --alignment-dir "$work/analysis/qa"
```
