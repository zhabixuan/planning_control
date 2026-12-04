# Self H-OBCA 在 TPCAP2022 比赛限值下的 20 例复测

使用当前 `planning/self_h_obca` 的常规 `ParkingPlanner`，以 TPCAP 车身和仓库的比赛运动限值执行三轮单线程测试。前进、倒车速度上限均为 2.5 m/s，加速度绝对值上限为 1.0 m/s²，转角绝对值上限为 0.75 rad，转角速度上限为 0.50 rad/s。共享墙钟预算为 15 s。

三轮均为 **19/20 找到粗路径、19/20 原生通过并输出轨迹**。唯一未找到粗路径的是 Case 07，三轮都在 100,000 次节点扩展上限处终止，端到端耗时中位数 **5,879.31 ms**。

## 与 5 秒主配置对照

| 指标 | 5 秒主配置 | 15 秒比赛配置 |
| --- | ---: | ---: |
| 找到粗路径 | 19/20 | **19/20** |
| 原生通过并输出轨迹 | 19/20 | **19/20** |
| 原生通过、到位且未检出节点间重叠 | 8/20 | **6/20** |
| 已输出轨迹中检出节点间重叠 | 11/19 | **13/19** |
| 连续控制回放严格通过 | 6/20 | **5/20** |
| 全部案例端到端耗时中位数 | 65.41 ms | **62.07 ms** |
| 全部案例端到端耗时 P95 | 2,539.51 ms | **3,105.52 ms** |

相较 5 秒主配置，Case 05 和 06 在比赛配置下的优化轨迹经位姿插值新增检出节点间重叠。Case 05 同时失去连续控制回放通过。两种配置的运动限值和墙钟预算均有差别，耗时统计包含 Case 07 的搜索终止用时。[5 秒主配置复测](self_h_obca_tpcap2022_retest5.md)

## 逐例结果

| Case | 找到粗路径 | 原生通过并输出轨迹 | 原生通过、到位且未检出重叠 | 节点间检出重叠 | 严格控制回放通过 | 耗时中位数（ms） |
| --- | :---: | :---: | :---: | :---: | :---: | ---: |
| 01 | 是 | 是 | 否 | 是 | 否 | 35.06 |
| 02 | 是 | 是 | 否 | 是 | 否 | 53.82 |
| 03 | 是 | 是 | 否 | 是 | 否 | 92.18 |
| 04 | 是 | 是 | 是 | 否 | 否 | 28.07 |
| 05 | 是 | 是 | 否 | 是 | 否 | 41.64 |
| 06 | 是 | 是 | 否 | 是 | 是 | 63.86 |
| 07 | 否 | 否 | 否 | 无轨迹 | 否 | 5,879.31 |
| 08 | 是 | 是 | 是 | 否 | 是 | 24.81 |
| 09 | 是 | 是 | 否 | 是 | 否 | 119.85 |
| 10 | 是 | 是 | 否 | 是 | 否 | 112.25 |
| 11 | 是 | 是 | 是 | 否 | 是 | 37.39 |
| 12 | 是 | 是 | 是 | 否 | 是 | 31.45 |
| 13 | 是 | 是 | 否 | 是 | 否 | 99.16 |
| 14 | 是 | 是 | 否 | 是 | 否 | 73.80 |
| 15 | 是 | 是 | 否 | 是 | 否 | 228.10 |
| 16 | 是 | 是 | 是 | 否 | 否 | 37.46 |
| 17 | 是 | 是 | 是 | 否 | 是 | 16.73 |
| 18 | 是 | 是 | 否 | 是 | 否 | 60.27 |
| 19 | 是 | 是 | 否 | 是 | 否 | 2,959.53 |
| 20 | 是 | 是 | 否 | 是 | 否 | 436.76 |

## 判定与计时

- 19 条输出轨迹的末节点均到位。阈值为后轴中心位置误差 ≤0.10 m、包角后的航向误差 ≤0.05 rad、终端速度绝对值 ≤0.10 m/s。
- 节点间重叠检查使用首轮轨迹。相邻节点间线性插值后轴位置，按最短角差插值航向，检查完整矩形车身与原始障碍多边形的相交，边界接触计为重叠。将最远车角位移上界从 5 mm 减至 2.5 mm 后，逐例分类一致。
- 连续控制回放从共同初态传播实际输出控制，严格通过 Case 06、08、11、12、17。Case 06 在位姿插值中检出重叠，连续控制回放通过。Case 04 和 16 的位姿插值未检出重叠，连续控制回放检出碰撞。
- 每例先取三次端到端耗时的中位数，再跨 20 例计算总体 P50 与线性插值 P95。端到端时间含任务载入、搜索、优化及在线验收，CSV 写出与离线插值复核另计。

## 20 例轨迹图

橙色虚线为 Hybrid A* 粗路径，蓝色实线为优化轨迹，红叉和红色矩形标出位姿插值首个检出重叠的位置。图册和总览都绘制首轮实测轨迹。

[五页矢量图册](../output/pdf/self_h_obca_tpcap2022_retest15_trajectories.pdf) · [20 例总览 PNG](../output/self_h_obca_tpcap2022_retest15/analysis/trajectories_overview.png) · [可编辑 SVG 总览](../output/self_h_obca_tpcap2022_retest15/analysis/trajectories_overview.svg)

[逐例 CSV](../output/self_h_obca_tpcap2022_retest15/analysis/per_case.csv) · [三轮原始记录](../output/self_h_obca_tpcap2022_retest15/attempts.csv) · [首轮轨迹目录](../output/self_h_obca_tpcap2022_retest15/trajectories/official)

## 复现

```sh
cmake --build build/self_h_obca_validation --target self_h_obca_benchmark -j 4
work=output/self_h_obca_tpcap2022_retest15
python3 examples/run_self_h_obca_validation.py \
  --binary build/self_h_obca_validation/self_h_obca_benchmark \
  --group planner --cpu 0 --budget 15 --tpcap-competition-limits \
  --repeat 3 --trajectories --output "$work"
PYTHONPATH=.agents/skills/nature-figure/scripts python3 examples/report_self_h_obca_cases.py \
  --source "$work" --mode planner --budget 15 --output "$work/analysis" \
  --pdf output/pdf/self_h_obca_tpcap2022_retest15_trajectories.pdf \
  --alignment-dir "$work/analysis/qa"
```
