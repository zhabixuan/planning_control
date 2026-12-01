# TPCAP2022 初赛 20 例四种泊车规划基线

## 成功率与几何复核

| 指标 | LIOM | TPCKC | H-OBCA | TDR-OBCA |
|---|---:|---:|---:|---:|
| 找到粗路径 | 5/20 | 19/20 | 18/20 | 18/20 |
| 输出优化轨迹 | 5/20 | 18/20 | 16/20 | 18/20 |
| 通过各自原生判据 | 3/20 | 18/20 | 16/20 | 18/20 |
| 输出轨迹检出节点重叠 | 0/5 | 0/18 | 0/16 | 0/18 |
| 输出轨迹检出节点间重叠 | 1/5 | 16/18 | 7/16 | 16/18 |
| 车身四边内缩 1 cm 后仍检出节点间重叠 | 0/5 | 6/18 | 7/16 | 7/18 |
| 原生通过且未检出重叠 | 3/20 | 2/20 | 9/20 | 2/20 |
| 原生通过且到位 | 3/20 | 18/20 | 16/20 | 6/20 |
| 原生通过且满足两项共同检查 | 3/20 | 2/20 | 9/20 | 1/20 |

两项共同检查包括到位和几何复核。到位要求末端后轴位置误差 ≤0.10 m、航向误差 ≤0.05 rad、速度绝对值 ≤0.10 m/s。TDR-OBCA 的末端状态为软目标，因此单独记录到位情况。

几何复核对后轴位置与局部连续航向线性插值，采样步长至多 2.5 mm 和 0.001 rad。GEOS 检查矩形车身是否与原始障碍多边形内部重叠。采样步长减半后，四种算法检出重叠的案例集合一致。几何结果对应这套插值与采样方法。

## 规划耗时

| 统计口径 | LIOM | TPCKC | H-OBCA | TDR-OBCA |
|---|---:|---:|---:|---:|
| 全部尝试的中位耗时 | 1.47 µs | 0.938 s | 0.498 s | 0.465 s |
| 全部尝试的 P95 | 2.817 s | 5.432 s | 7.545 s | 8.576 s |
| 全部尝试的最大耗时 | 3.132 s | 11.829 s | 71.657 s | 30.834 s |
| 各自原生通过案例的中位耗时 | 2.817 s | 0.861 s | 0.376 s | 0.465 s |
| 四者都通过原生判据（3 例）前端中位耗时 | 0.420 s | 0.004 s | 0.009 s | 0.004 s |
| 四者都通过原生判据（3 例）后端中位耗时 | 2.397 s | 0.541 s | 0.267 s | 0.721 s |
| 四者都通过原生判据（3 例）合计中位耗时 | 2.817 s | 0.545 s | 0.273 s | 0.725 s |

规划计时为 Hybrid A* 与后端优化的墙钟时间之和，包含求解器内部的初值和诊断。场景构建、栅格化、写结果和独立复核在计时区间外。P95 使用最近秩。

以 1 s 为示例预算，LIOM、TPCKC、H-OBCA、TDR-OBCA 分别有 0、2、8、1 例通过统一验收。四种方法共同通过原生判据的案例为 Case 10、11、16。

## 失败与末端误差

- LIOM 原生失败 Case 1、2、3、4、5、6、7、8、9、12、13、14、15、17、18、19、20。start or goal is in collision ×15，corridor seed lies in the dilated obstacle map; final corridor unavailable: corridor seed lies in the dilated obstacle map ×2。通过原生判据的轨迹末端位置误差中位数 0.0000 m，最大值 0.0000 m。
- TPCKC 原生失败 Case 7、14。TPCKC Hybrid A* exhausted the search ×1，TPCKC intermediate NLP failed (IPOPT 2) ×1。通过原生判据的轨迹末端位置误差中位数 0.0000 m，最大值 0.0000 m。
- H-OBCA 原生失败 Case 7、13、19、20。Hybrid A* reached its expansion limit ×1，IPOPT did not solve the OBCA nonlinear program（IPOPT 2） ×1，IPOPT did not solve the OBCA nonlinear program（IPOPT -1） ×1，Hybrid A* exhausted the search space ×1。通过原生判据的轨迹末端位置误差中位数 0.0000 m，最大值 0.0000 m。
- TDR-OBCA 原生失败 Case 7、20。Hybrid A* reached its expansion limit ×1，Hybrid A* exhausted the search space ×1。通过原生判据的轨迹末端位置误差中位数 0.0614 m，最大值 0.4919 m。

## 配置与原始数据

- 四种算法本批在同一台 AMD Ryzen 7 7840H 上顺序实测，每个方法每例运行一次，使用 Release 和 IPOPT 3.14.20/MUMPS，OpenBLAS 与 OpenMP 线程数设为 1。全量时间统计包含提前退出的失败案例。
- 输入为 TPCAP2022 初赛 Case 1–20。Case 13–15 的绝对坐标量级达到 10⁹ m，四种算法统一减去各自起点坐标的整数部分（向下取整），保留相对几何与航向。选择局部坐标系也确定了 TDR-OBCA 绝对状态代价的参考原点。[坐标平移记录](coordinate_translations.csv)
- OBCA 两种实现通过现有公开 API 接入同一份场景数据，统一为数据集车身尺寸，保留各自默认搜索参数与动力学上限。四种方法的车宽均为 1.942 m、轴距均为 2.80 m。最大加速度按表格顺序分别为 0.4、1.0、0.4、1.0 m/s²，最大转角为 0.70、0.75、0.60、0.50 rad。H-OBCA 的离散最小间隙为 0.05 m，TDR-OBCA 使用其默认正间隙条件和软终端代价。
- [四种方法逐例指标](per_case_comparison.csv) · [LIOM 原始结果](liom/summary.csv) · [TPCKC 原始结果](tpckc/summary.csv) · [H-OBCA 原始结果](h_obca/summary.csv) · [TDR-OBCA 原始结果](tdr_obca/summary.csv) · [OBCA 基准入口](../parking_benchmark_four_baselines_115/obca_benchmark.cpp)
