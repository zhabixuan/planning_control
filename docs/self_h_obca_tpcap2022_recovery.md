# Self H-OBCA 粗路径与原生轨迹恢复复测

在 TPCAP2022 官方 20 例上，Self H-OBCA 的常规 `ParkingPlanner` 入口在 5 s 主配置和 15 s 竞赛配置下均达到 **19/20 找到粗路径、19/20 原生通过并输出轨迹**。各配置运行三轮，每轮均达到该结果。两种配置唯一未找到粗路径的场景均为 Case 7。

| 配置 | 找到粗路径 | 原生通过并输出轨迹 | 连续控制回放严格通过 |
| --- | ---: | ---: | ---: |
| 改进一首轮，5 s 主配置 | 18/20 | 17/20 | 6/20 |
| 恢复后，5 s 主配置 | **19/20** | **19/20** | 6/20 |
| 恢复后，15 s TPCAP 比赛限值 | **19/20** | **19/20** | 5/20 |

用户提到的历史 19/20 找到粗路径、18/20 原生输出可在 15 s 四算法对照的 H-OBCA 列找到。上表采用同为 5 s 的数据衡量本次改动的前后差异。[历史四算法对照](../output/tpcap2022_four_methods_competition15/comparison.md) · [改进一首轮逐例结果](self_h_obca_tpcap2022_cases.md)

## 改动与新增案例

- **Case 19。** 在 Hybrid A* 的障碍边界碰撞计算前，按整车轴对齐包围盒跳过已确定分离的有限障碍，保留原边界采样与矩形判据。5 s 主配置下，搜索耗时中位数为 **1.85 s**，端到端中位数为 **2.35 s**。旧版已找到的 18 条粗路径与新版逐点一致。[搜索实现](../planning/self_h_obca/hybrid_a_star/src/hybrid_a_star.cpp) · [Case 19 粗路径和优化轨迹](../output/self_h_obca_tpcap2022_recovery5/trajectories/official/Case19_0_0_planner.csv)
- **Case 13。** 硬累计模式首次 NLP 求解失败时，在同一共享截止时间内，用同一粗路径重采样一次。主配置的下采样步幅从 3 减至 2，NLP 的运动模型、车辆限值、单步时间范围和原生验收条件均沿用首次设置。三轮都通过这次重试，端到端中位数 **0.27 s**。此前成功输出的 17 条优化轨迹逐节点一致。[规划器入口](../planning/self_h_obca/include/planning_control/self_h_obca/parking_planner.hpp) · [Case 13 粗路径和优化轨迹](../output/self_h_obca_tpcap2022_recovery5/trajectories/official/Case13_0_0_planner.csv)

Case 13 和 19 的新增轨迹通过原生动力学、控制及整车节点判据。逐节点对原始障碍复核未检出重叠，连续传播控制时两例均检出碰撞。5 s 主配置的严格通过集合仍为 Case 5、6、8、11、12、17。

## 复现

```sh
cmake -S . -B build/self_h_obca_validation -DCMAKE_BUILD_TYPE=Release
cmake --build build/self_h_obca_validation -j
ctest --test-dir build/self_h_obca_validation --output-on-failure

python3 examples/run_self_h_obca_validation.py \
  --binary build/self_h_obca_validation/self_h_obca_benchmark --group planner \
  --cpu 0 --trajectories --output output/self_h_obca_tpcap2022_recovery5
python3 examples/run_self_h_obca_validation.py \
  --binary build/self_h_obca_validation/self_h_obca_benchmark --group planner \
  --cpu 2 --budget 15 --tpcap-competition-limits --trajectories \
  --output output/self_h_obca_tpcap2022_recovery15
```

[5 s 主配置逐次记录](../output/self_h_obca_tpcap2022_recovery5/attempts.csv) · [15 s 比赛限值逐次记录](../output/self_h_obca_tpcap2022_recovery15/attempts.csv)
