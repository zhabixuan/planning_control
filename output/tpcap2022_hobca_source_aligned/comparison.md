# TPCAP2022 的 H-OBCA 源码对齐复测

## 成功率与几何复核

| 指标 | 修改前 | 修改后 |
|---|---:|---:|
| 找到粗路径 | 18/20 | 19/20 |
| 输出优化轨迹 | 16/20 | 12/20 |
| 通过原基准入口的原生判据 | 16/20 | 12/20 |
| 输出轨迹到位 | 16/20 | 12/20 |
| 原生通过、到位且未检出重叠 | 9/20 | 7/20 |
| 已输出轨迹中检出节点重叠 | 0/16 | 0/12 |
| 已输出轨迹中检出节点间重叠 | 7/16 | 5/12 |
| 节点间重叠在车身内缩 1 cm 后仍存在 | 7/16 | 4/12 |

## 阶段耗时

| 统计口径 | 修改前 | 修改后 |
|---|---:|---:|
| 全部 20 例总耗时中位数 | 0.498 s | 0.648 s |
| 全部 20 例总耗时 P95 | 7.545 s | 31.206 s |
| 全部 20 例最慢单例 | 71.657 s | 47.216 s |
| 各自原生通过例总耗时中位数 | 0.376 s | 0.283 s |
| 共同原生通过 12 例的前端耗时中位数 | 0.018 s | 0.070 s |
| 共同原生通过 12 例的后端耗时中位数 | 0.234 s | 0.189 s |
| 共同原生通过 12 例的总耗时中位数 | 0.362 s | 0.283 s |
| 共同通过统一验收 5 例的总耗时中位数 | 0.246 s | 0.285 s |

## 逐例变化

- 粗路径新增通过 20。退化案例 无。
- 原生判据新增通过 无。退化案例 5、10、11、12。
- 统一验收新增通过 3、14。退化案例 5、9、11、12。
- 修改后检出节点间重叠的案例为 1、4、9、15、16。
- Case 5 原生失败。IPOPT did not solve the OBCA nonlinear program（IPOPT -1）。
- Case 7 原生失败。Hybrid A* exhausted the search space。
- Case 10 原生失败。IPOPT did not solve the OBCA nonlinear program（IPOPT 2）。
- Case 11 原生失败。IPOPT did not solve the OBCA nonlinear program（IPOPT 2）。
- Case 12 原生失败。IPOPT did not solve the OBCA nonlinear program（IPOPT 2）。
- Case 13 原生失败。IPOPT did not solve the OBCA nonlinear program（IPOPT 2）。
- Case 19 原生失败。IPOPT did not solve the OBCA nonlinear program（IPOPT -1）。
- Case 20 原生失败。IPOPT did not solve the OBCA nonlinear program（IPOPT 2）。
- 修改后最慢的是 Case 19，耗时 47.216 s。
- 按 1 s 规划预算，统一验收通过数从 8/20 变为 6/20。
- 两版都通过统一验收的 5 例里，轨迹长度中位数由 20.66 m 变为 18.16 m，执行时长中位数由 32.10 s 变为 27.36 s。

## 航向输入对照

Case 10、11、12、20 的起终航向均小于 −π。默认 Hybrid A* 会把它们归一到 [−π, π]，优化器则按原版约束传入的航向数值。因此，粗路径热启动与端点约束在同一物理方向上相差 2π。

- 只给这四例的起终航向各加 2π 后，四例粗路径逐点相同。Case 10、11、12 的 IPOPT 状态从 2 变为 0，三例均到位且未检出节点或节点间重叠。
- Case 20 归一化后仍然是 IPOPT 状态 2。对照试验使用同一份 C++ 可执行文件和等价输入，结果单独记录。[求解结果](heading_diagnostic/summary.csv) · [几何复核](heading_diagnostic/geometry.csv)

## 测试口径

- 复用了前次的 20 个输入、Case 13–15 的平移、车身尺寸和基准入口。当前 H-OBCA 使用源代码对齐后的默认搜索与优化设置，由原有多边形接口自动生成搜索点云。
- 修改前数据取同机的历史结果。修改后采用 Release、IPOPT 3.14.20/MUMPS，OpenBLAS 和 OpenMP 各 1 线程，顺序运行，每例 1 次。总耗时为 Hybrid A* 与后端优化墙钟时间之和，包含求解器内部的初值和诊断。P95 采用最近秩。
- 到位的阈值为末端后轴位置误差 0.10 m、航向误差 0.05 rad、速度绝对值 0.10 m/s。几何复核原始障碍多边形内部与矩形车身是否重叠。位置和连续航向采用线性插值，步长至多 2.5 mm 和 0.001 rad。步长减半后的检出案例集合一致。

[逐例对照](per_case_comparison.csv) · [求解器原始结果](h_obca/summary.csv) · [几何复核](geometry.csv) · [半步长复核](geometry_fine.csv) · [修改前四算法结果](../tpcap2022_four_baselines/comparison.md)
