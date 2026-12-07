# 非结构化泊车跟踪控制

`planning_control_tracking` 是 C++17 控制库。它接收 `self_h_obca::ParkingPlanner::plan()` 的最终优化结果，通过同挡相位对齐跟踪参考，在实测停稳与制动确认后按原计划顺序换挡。

## 规划接入

```cpp
#include "planning_control/control/parking_tracking_controller.hpp"

namespace pc = planning_control;
namespace obca = pc::self_h_obca;
namespace ctl = pc::control;

const auto vehicle = pc::WithTpcapCompetitionLimits();
obca::TrajectoryOptimizerConfig options;
options.minimum_clearance = 0.055;  // 示例仿真净距，包含控制数值余量。
const obca::ParkingPlanner planner(vehicle, {}, options);
const auto plan = planner.plan(scene, start, goal);

ctl::ParkingTrackingController controller;
const ctl::PlanContext context{plan_id, frame, map_version, scene, start, goal,
                              vehicle, options, obca::GuideStrategy::BackendFeedback,
                              "parking-config-v1", std::nullopt};
const auto accepted = controller.setPlan(plan, context);
if (accepted.accepted) {
  const auto report = controller.step(vehicle_feedback, obstacle_snapshot, tick_time);
  // 底盘适配器在发出 Drive 前调用 CanDispatchDrive 校对最新快照与当前计划 ID。
}
```

- `PlanContext` 使用同次规划的场景、车辆和配置。控制入口接收默认 SignedDistance、Adaptive、GearJerkHard、BackendFeedback 组合。以 `switch_knots` 分段，再按原生保持转角与加速度复核连续轨迹。末点的输入字段是占位值。
- `VehicleState` 使用后轴中心、有符号速度与实际等效前轮转角。车辆反馈和障碍快照使用同一单调时钟及坐标系。新地图版本触发停车并请求重规划。同地图的障碍更新进入本拍求解及独立复核。未知区域以禁行凸片或 `observed_region` 表示。预测占据可作为凸片的保守并集提供，并用 `coverage_until` 限定有效时间。
- 实际轨迹和人工轨迹分支使用同一五状态 RK4 模型、挡位及整车距离约束。单轨迹对照使用相同的约束、扫掠和停车监督。目标代价作用于阶段节点，段尾闸口保留停车超调限制。参考速度由原生速度、转角速率和整车刹停扫掠共同限制。实现依据主论文式 (4)–(7) 和 Remark 1，后轴与姿态误差、转角连续化和相位同步分别见设计文档的 [S2]、[S5] 和 [S9]。 [设计文档](非结构化自动泊车跟踪控制设计.md)
- `Drive` 的 `a_cmd` 和 `steering_rate` 在一个控制周期内按常值执行，转角内环跟踪由实测转角开始的斜坡。 `Brake` 保持转角并减速，在零速截停并继续保持制动。 `Hold` 保持制动，只有允许原地调角时才使用所请求的转角斜坡。指令包含生效时刻、序号和有效期。
- 默认 `execution_delay=0` 用于同拍生效的虚拟时钟仿真。接实际底盘时，调度器应按配置的生效时刻执行，反馈提供从采样到该时刻的已生效输入。按实测的计算与执行延迟配置预算，校验指令使用的场景和车辆反馈仍是最新版本，由独立底盘看门狗在指令超期时接管制动。
- `ReplanRequest` 在停车和制动确认后提供最新的 `Scene`、起点、原任务目标和故障见证。同一计划的一次重规划请求按 ID 去重。从后台调用 `ParkingPlanner`，通过 `setPlan()` 安装更高版本的计划。控制器采用有界等待，过时的 IPOPT 结果被丢弃。调用 `setPaused(true)` 保留计划并在后续控制拍制动。

## 构建与仿真

在项目根目录执行。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j --target artificial_reference_nmpc_benchmark parking_tracking_tests
ctest --test-dir build -R parking_tracking_tests --output-on-failure

OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 build/artificial_reference_nmpc_benchmark \
  output/control_open --mode=both
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 build/artificial_reference_nmpc_benchmark \
  output/control_tpcap datasets/TPCAP2022/cases/Case19.csv datasets/TPCAP2022/cases/Case20.csv
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 build/artificial_reference_nmpc_benchmark \
  output/control_block --block
```

基准先调用规划器，再以 5 ms 仿真步长执行控制器命令。 `--mode=both` 复用同一计划运行单、双轨迹对照，`--offset=0.10` 注入初始横向偏置。日志保存原计划及换挡标记、规划配置、实际状态、同相位参考、人工参考、指令来源、净距下界和求解耗时。 `*_plan.csv` 的 `gear_switch` 列对应优化器最终网格。

控制库与仿真使用固定 100 ms 模板和名义转角斜坡模型。实车接入需通过底盘调度与误差标定、时延和制动界验证。设计文档第 10 节的完整统计验收应按固定主机、重复次数和预登记的扰动用例执行。

## 软件闭环验收

在项目根目录执行以下命令。示例将验收程序固定在 CPU 4，输出目录使用新的名称。

```bash
PARKING_ACCEPTANCE_CPU=4 bash control/benchmark/run_acceptance.sh \
  build output/control_tracking_acceptance_new
```

- **标称组**。TPCAP2022 Case1–Case20。每例调用一次 `self_h_obca` 并保存原生计划，随后以同一份计划、控制参数和初始条件执行三次。规划失败进入端到端分母。进入跟踪分母的计划需通过原生回放及独立几何复核。追踪精度在独立仿真真值轨迹上离线对齐至冻结参考时标。
- **扰动组**。前进和倒车分别覆盖 10 cm、20 cm 横向偏置、3°、5° 航向偏置，以及行驶中进入原参考净距范围的局部障碍，各三次。扰动组先核验同挡可行路径，再判定离开冲突区后的三拍回归、整车净距与限时到位。
- **故障组**。覆盖通道阻断、目标占据、未知边界、横穿障碍、地图版本更新、求解中计划或地图升级、挡位确认缺失与失联、定位或感知陈旧、丢拍、求解预算耗尽、晚到求解，以及初始状态超出可停车集，各三次。软件看门狗按有效期接管丢拍。初始超出可停车集的反例单独记录紧急请求时机和扫掠失守。
- **复核口径**。使用 100 ms 控制周期和 5 ms 名义仿真步长。整车真值由独立中点车辆模型和独立矩形几何检查给出，接近净距门槛时继续细分。最终度量文件为 `decision.json`，各组均保留逐拍 CSV。真实感知、底盘执行与靶机负载属于实车验收。

## 第 9 节和第 10.3 节诊断复现

`--diagnostics` 记录每拍求解与独立复核统计、障碍见证、观测误差、实际指令，以及从仿真真值重新对齐的冻结参考。原始计划、在线人工参考、车辆真值和命令均可关联到同一试次。

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
build/artificial_reference_nmpc_benchmark output/tracking_diag/abc \
  --suite=perturbation --mode=all --repeat=3 --diagnostics
build/artificial_reference_nmpc_benchmark output/tracking_diag/near_far \
  --suite=perturbation --preview=near-far --repeat=2 --diagnostics
build/artificial_reference_nmpc_benchmark output/tracking_diag/elapsed \
  --suite=perturbation --preview=elapsed --diagnostics
python3 control/benchmark/summarize_diagnostics.py output/tracking_diag abc near_far elapsed
```

`--mode=all` 复用同一份规划运行逐节点 LTV-QP、单轨迹 NMPC 与双轨迹人工参考 NMPC。LTV-QP 使用参考点的局部线性模型、保守固定分离平面和相同的非线性独立发布门禁。近密远疏模板保持 2 s 总预测窗和首个 100 ms 执行周期。

使用 `--plant=delay` 可注入已知 30 ms 命令迟延。`--plant=budget` 另外开启位置、航向和执行误差预算。`--plant=bounded` 再注入确定性观测扰动和执行器限幅。`--plant=estimated` 在同一扰动下启用基于控制输入的预测校正观测器。该观测器属于仿真对照项，真实车载误差界通过实测标定获得。

`--plant=pause` 在 2 s 暂停任务，在 3.5 s 恢复任务，可用同一计划对照进度对齐与仅按时钟推进的参考。
