# Self H-OBCA 改进一在默认 TPCAP 比赛配置下的验收

**总体未达标。** 以 TPCAP2022 车身、比赛运动限值和共享 15 s 截止时间复测。[改进一验收门槛](self_h_obca_unstructured_parking_innovation.md#验收目标)

| 验收检查 | 门槛 | 本次实测 | 判定 |
| --- | --- | --- | --- |
| 约束规模 | 单场景峰值比例的中位数 ≤40% | Case 4–6 **1.39%**，主压力组 **0.36%**，扩展组 **0.40%** | 达标 |
| 压力组规划耗时 | 相对全量 OBCA，端到端 P95 下降至少 30% | 主组 1,684.23 → 70.17 ms，下降 95.8%，扩展组 1,726.28 → 70.12 ms，下降 95.9% | 达标 |
| 压力组严格通过率 | 相同截止时间内至少持平 | 主组 **20/24 → 16/24**，扩展组 **10/12 → 8/12** | 未达标 |
| 普通场景耗时 | 相对 A0，共同通过案例的端到端中位耗时增幅 ≤10% | 575.97 → 17.22 ms，变化 **-97.0%**，共同通过 1 例 | 样本内达标 |
| 薄壁反例 | 预设碰撞全部检出并触发对应整车约束 | **4/4** 场景检出并激活，累加版严格修复 **4/4** | 达标 |

## 约束规模

| TPCAP Case | 改进版峰值活跃对 / 全量对 | 比例 |
| --- | ---: | ---: |
| 04 | 16 / 1,155 | 1.39% |
| 05 | 20 / 1,736 | 1.15% |
| 06 | 45 / 2,015 | 2.23% |

每个场景跨三轮求解取最大活跃比例，全量回退按 100% 计。主、扩展压力组共出现 0 次全量回退。导出的首轮粗路径在配对方法间逐点一致，指定配置下的默认规划器在验收组内未触发更密降采样重试。

## 规划耗时与严格通过率

| 压力组 | 全量 OBCA 严格通过 | 固定筛选严格通过 | 改进版严格通过 | 固定筛选 P95 | 全量与改进版共同通过样本的 P95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 主组 | 20/24 | 20/24 | 16/24 | 35.50 ms | 1,648.98 → 70.69 ms，16 例 |
| 扩展组 | 10/12 | 10/12 | 8/12 | 34.24 ms | 1,390.81 → 70.23 ms，8 例 |

六个失去严格通过资格的布局均来自 Case 05。主组为附加 16 或 32 个障碍的布局 0 和 1，扩展组为附加 24 个障碍的布局 2 和 3。改进版在这六个布局的 18 次运行中均通过原生节点检查，连续控制回放均检出碰撞。两个压力组均无超时。

## 普通场景耗时

普通场景按前次验收口径剔除单列的 Case 4–6。共同严格通过的 Case 17 耗时中位数从 575.97 ms 降至 17.22 ms。官方 20 例上，A0 严格通过 3/20，改进版严格通过 5/20。压力组通过率按各自样本单独判定。

## 薄壁反例

| 场景 | 注入交叉后改进版 | 注入交叉后 TPCKC | 正常引导改进版 | 正常引导 TPCKC |
| --- | ---: | ---: | ---: | ---: |
| thin1 | 通过，62.36 ms | 未通过，5,267.70 ms | 通过，15.49 ms | 通过，42.28 ms |
| thin2 | 通过，63.05 ms | 未通过，2,554.29 ms | 通过，14.98 ms | 通过，41.80 ms |
| thin3 | 通过，73.89 ms | 未通过，4,459.76 ms | 通过，14.95 ms | 通过，41.48 ms |
| thin4 | 通过，65.29 ms | 未通过，3,400.03 ms | 通过，14.89 ms | 通过，44.46 ms |

在预设交叉位姿上，完整矩形检查检出 4/4，双向顶点侵入检测检出 0/4。整车约束在 12 次交叉注入运行的首轮全部激活。两法注入组的共同严格通过为 0 例。正常引导组共同严格通过 4 例，端到端中位耗时为改进版 14.97 ms、TPCKC 42.04 ms。

## 配置与复现

- 比赛车身尺寸与运动限值采用仓库 TPCAP 配置。对照共用当前 Hybrid A* 引导，CDC 时间模型、初始网格、代价与连续控制回放验收口径一致。A0 通过独立的 `planning/h_obca` 基线后端执行，压力组比较全量、单次固定筛选与累加整车 OBCA。薄壁冲突台架使用同一个人工注入的粗路径。
- 沿用 24 个主压力布局、12 个扩展布局及 4 个薄壁反例。每个配置运行三次并轮换方法顺序。官方、主压力、扩展压力、薄壁组分别固定逻辑 CPU 0、2、4、6，均使用单线程 IPOPT。
- 严格通过要求三轮均在共享截止前完成，且通过从初态连续传播控制的整车扫掠、到位和限值验收。每场景先取三次端到端耗时的中位数，再计算跨场景线性插值 P95。端到端时间含载入、搜索、装配、筛选、求解和在线检查，文件写出另计。

```sh
cmake --build build/self_h_obca_validation --target self_h_obca_benchmark -j 4
for entry in official:0 stress:2 stress_holdout:4 thin:6; do
  group=${entry%:*}
  cpu=${entry#*:}
  python3 examples/run_self_h_obca_validation.py \
    --binary build/self_h_obca_validation/self_h_obca_benchmark \
    --group "$group" --acceptance --cpu "$cpu" --budget 15 \
    --tpcap-competition-limits --repeat 3 --trajectories \
    --output "output/self_h_obca_improvement1_acceptance_competition15/$group"
done
```

[官方组原始记录](../output/self_h_obca_improvement1_acceptance_competition15/official/attempts.csv) · [逐轮稀疏统计](../output/self_h_obca_improvement1_acceptance_competition15/official/rounds.csv) · [主压力组原始记录](../output/self_h_obca_improvement1_acceptance_competition15/stress/attempts.csv) · [逐轮稀疏统计](../output/self_h_obca_improvement1_acceptance_competition15/stress/rounds.csv) · [扩展组原始记录](../output/self_h_obca_improvement1_acceptance_competition15/stress_holdout/attempts.csv) · [逐轮稀疏统计](../output/self_h_obca_improvement1_acceptance_competition15/stress_holdout/rounds.csv) · [薄壁组原始记录](../output/self_h_obca_improvement1_acceptance_competition15/thin/attempts.csv) · [逐轮稀疏统计](../output/self_h_obca_improvement1_acceptance_competition15/thin/rounds.csv)
