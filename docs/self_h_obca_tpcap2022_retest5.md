# Self H-OBCA 在 TPCAP2022 官方 20 例中的再次复测

通过当前 `planning/self_h_obca` 的常规 `ParkingPlanner` 入口复跑。沿用 5 秒主配置，每例在同一逻辑 CPU 上单线程执行三次。三轮均有 **19/20 找到粗路径、19/20 原生通过并输出轨迹**。唯一未找到粗路径的是 Case 07。

首轮导出的 19 条轨迹全部达到末节点到位阈值。其中 **8/20 原生通过、到位且未检出节点间重叠**，**11/19 条输出检出节点间重叠**。Case 13 和 19 均已输出轨迹，节点间插值分别在约 18.84 s 和 12.12 s 的轨迹时刻首次检出重叠。

全部 20 例的端到端规划耗时 **P50 为 65.41 ms，P95 为 2,539.51 ms**，包含 Case 07 的搜索超时。

## 逐例结果

| Case | 找到粗路径 | 原生通过并输出轨迹 | 原生通过、到位且未检出重叠 | 节点间检出重叠 | 规划耗时中位数（ms） |
| --- | :---: | :---: | :---: | :---: | ---: |
| 01 | 是 | 是 | 否 | 是 | 26.21 |
| 02 | 是 | 是 | 否 | 是 | 58.09 |
| 03 | 是 | 是 | 否 | 是 | 88.43 |
| 04 | 是 | 是 | 是 | 否 | 28.24 |
| 05 | 是 | 是 | 是 | 否 | 23.47 |
| 06 | 是 | 是 | 是 | 否 | 49.72 |
| 07 | 否 | 否 | 否 | 无轨迹 | 5,007.13 |
| 08 | 是 | 是 | 是 | 否 | 24.80 |
| 09 | 是 | 是 | 否 | 是 | 128.81 |
| 10 | 是 | 是 | 否 | 是 | 130.65 |
| 11 | 是 | 是 | 是 | 否 | 34.30 |
| 12 | 是 | 是 | 是 | 否 | 28.12 |
| 13 | 是 | 是 | 否 | 是 | 272.09 |
| 14 | 是 | 是 | 否 | 是 | 86.61 |
| 15 | 是 | 是 | 否 | 是 | 88.44 |
| 16 | 是 | 是 | 是 | 否 | 39.83 |
| 17 | 是 | 是 | 是 | 否 | 16.47 |
| 18 | 是 | 是 | 否 | 是 | 72.74 |
| 19 | 是 | 是 | 否 | 是 | 2,409.63 |
| 20 | 是 | 是 | 否 | 是 | 499.51 |

## 统计口径

- 到位按优化轨迹末节点判定。后轴中心位置误差 ≤0.10 m，包角后的航向误差 ≤0.05 rad，终端速度绝对值 ≤0.10 m/s。
- 对首轮实测轨迹在相邻节点之间做后轴位置线性插值和航向最短角差插值，用完整矩形车身对原始障碍多边形检测相交，边界接触计为重叠。每个子区间的最远车角位移上界为 5 mm，改用 2.5 mm 复核后分类一致。
- Case 04 和 16 在位姿插值中未检出重叠，但从共同初态连续传播控制时检出了碰撞。连续控制回放严格通过 **6/20**，分别为 Case 05、06、08、11、12、17。
- 每例先取三次端到端耗时的中位数，再对 20 个中位数计算总体 P50 和线性插值 P95。端到端时间包括任务载入、搜索、优化及在线验收，CSV 写出与离线插值复核另计。

## 20 例轨迹图

橙色虚线为 Hybrid A* 粗路径，蓝色实线为优化轨迹。绿点和紫色菱形分别标记起点与目标后轴中心，红叉与红色矩形标出首个检出重叠的插值位姿。Case 07 显示场景和起终位姿。

[五页矢量图册](../output/pdf/self_h_obca_tpcap2022_retest5_trajectories.pdf) · [20 例总览 PNG](../output/self_h_obca_tpcap2022_retest5/analysis/trajectories_overview.png) · [可编辑 SVG 总览](../output/self_h_obca_tpcap2022_retest5/analysis/trajectories_overview.svg)

[逐例 CSV](../output/self_h_obca_tpcap2022_retest5/analysis/per_case.csv) · [三轮原始记录](../output/self_h_obca_tpcap2022_retest5/attempts.csv) · [首轮轨迹目录](../output/self_h_obca_tpcap2022_retest5/trajectories/official)

## 复现

```sh
cmake --build build/self_h_obca_validation --target self_h_obca_benchmark -j 4
work=output/self_h_obca_tpcap2022_retest5
python3 examples/run_self_h_obca_validation.py \
  --binary build/self_h_obca_validation/self_h_obca_benchmark \
  --group planner --cpu 0 --budget 5 --repeat 3 --trajectories --output "$work"
PYTHONPATH=.agents/skills/nature-figure/scripts python3 examples/report_self_h_obca_cases.py \
  --source "$work" --mode planner --output "$work/analysis" \
  --pdf output/pdf/self_h_obca_tpcap2022_retest5_trajectories.pdf \
  --alignment-dir "$work/analysis/qa"
```
