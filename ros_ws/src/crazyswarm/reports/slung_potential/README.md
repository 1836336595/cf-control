# 单圈八字与三机零空间势函数离线验证

当前 [slung_payload.yaml](../../config/slung_payload.yaml) 采用 `pos_fast`，执行半速单圈正弦八字。绷紧段保留 `static_radial`，松绳段独立排斥开关保留 `false`。**强挤压下两组都触发机距保护，暂不建议把势函数作为实飞默认配置。** 结果来自本地 MuJoCo / Udaan 离线回放，未连接无线电、动捕或真机。

## 为什么旧轨迹又向前飞了一段

旧程序在 40 s 跑完两圈后，还用 5 s 把正弦振幅收缩到零。这 5 s 内相位继续前进。实飞日志 `multi_ctbr_20261214_234036.csv` 中，轨迹第 42 s 的目标 XY 约为 (0.531, 0.858) m，实测约为 (0.470, 0.818) m。到第 45 s 目标才回到 (0, 0) m。

新程序保留 MATLAB 的正弦曲线和固定偏航，将平滑起停作用在相位速度上。45 s 含首尾各 5 s 的变速段，等效匀速 40 s。两个方向幅值均为 1.20 m，实际相位速度由圈数和有效运动时间决定。第 22.5 s 在中心穿过，峰值参考速度从 0.8430 降到 0.4215 m/s。第 45 s 回到中心，速度、加速度、三阶和四阶位置导数归零。按原流程发出终点后进入协同放载，没有额外悬停等待。终点参考为零偏移，仿真负载仍有跟踪误差，首个完成帧的 XY 误差约为静态 1.93 cm、双边势 1.18 cm。

## 回放对照

固定使用 23 g 负载，三条绳按当前 YAML 分别为 0.859、0.862、0.860 m，控制频率 70 Hz，动捕 100 Hz、延迟 10 ms，EKF 50 Hz、延迟 20 ms，指令延迟 5 ms。目标高度 0.60 m。两组分别从同样的地面坐标开始，CF3、CF4、CF5 的 XY 依次为 (0.45, 0)、(-0.36, 0.38)、(-0.36, -0.38) m。单次上限 300 s。姿态误差取实际旋转和参考旋转的相对旋转角，位置误差取三维欧氏距离。

| 场景 | 零空间模式 | 位置 RMSE (cm) | 姿态 RMSE (°) | 全程最小机距 (m) | 期望张力 (N) | 最大推力指令占比 | 保护与放载 |
|---|---|---:|---:|---:|---:|---:|---|
| 悬停 | static_radial | 1.56 | 2.09 | 0.425 | 0.059–0.126 | 55.7% | 未触发，完成 |
| 悬停 | potential_ch7 | 0.94 | 1.79 | 0.434 | 0.058–0.119 | 55.6% | 未触发，完成 |
| 当前单圈八字 | static_radial | 2.09 | 1.35 | 0.425 | 0.058–0.123 | 55.7% | 未触发，完成 |
| 当前单圈八字 | potential_ch7 | 1.33 | 1.55 | 0.434 | 0.057–0.117 | 55.6% | 未触发，完成 |
| 双圆八字两圈 | static_radial | 1.52 | 20.91 | 0.419 | 0.060–0.123 | 55.9% | 未触发，完成 |
| 双圆八字两圈 | potential_ch7 | 1.02 | 21.75 | 0.428 | 0.059–0.117 | 55.8% | 未触发，完成 |

悬停取接管后 17–40 s，八字取轨迹运行区间。张力按三机分配的期望张力统计，推力取全程各机指令相对各自 1 N 上限的最大值。双圆八字两圈只用于复核交接文档，单独覆盖 `circular_lobes` 和 `revolutions: 2`。该场景姿态误差主要来自随切线变化的偏航，不能用正常落地说明偏航跟踪准确。

### CF4 与 CF5 的相向水平扰动

在接管后第 22 s 开始沿两机水平连线施加等大反向力，计划持续 1.5 s。下表取扰动开始后 5 s 内的物理真值，保护中止后没有补样。零空间力为三机分块 RMS。

| 每机扰动力 | 模式 | 最小 d₂₃ (m) | 最大零空间力 (mN) | 结果 |
|---|---|---:|---:|---|
| 0.015 N | static_radial | 0.352 | 32.56 | 完成放载 |
| 0.015 N | potential_ch7 | 0.455 | 26.75 | 完成放载 |
| 0.050 N | static_radial | 0.297 | 32.56 | 约 0.56 s 触发机距保护，未正常放载 |
| 0.050 N | potential_ch7 | 0.298 | 28.85 | 约 0.63 s 触发机距保护，未正常放载 |

强扰动时，保护器依据动捕帧分别报告 0.296 和 0.298 m。表中仿真真值与报告值存在采样时差。双边势在轻扰动时由约 22.9 mN 增至 26.8 mN，机距恢复后回落。强扰动中两组均无法保持 0.30 m，故未降低保护门限。额外试验的六组 `(tau_null_s, gain_nm)` 为 (0.15, 0.007)、(0.10, 0.007)、(0.125, 0.009)、(0.20, 0.011)、(0.16, 0.009)、(0.25, 0.012)，也都触发机距保护。

[完整数据表](comparison.csv) · [跟踪和挤压曲线](comparison.png)

![八字跟踪、两种挤压下的间距与零空间力。浅蓝色为计划扰动时间，强扰动曲线在保护触发时截止。](comparison.png)

## 配置和实现

当前默认组合为 `transport_force_mode: pos_fast`、`null_space_mode: static_radial`、`independent_potential_avoidance.enabled: false`。离线双边势对照使用以下覆盖项，其他值沿用 [当前配置](../../config/slung_payload.yaml)。

```yaml
slung_payload:
  null_space_mode: potential_ch7
  potential_avoidance:
    r_min_m: 0.22
    r_max_m: 0.98
    gain_nm: 0.007
    tau_null_s: 0.25
    zeta_null: 1.0
    max_null_rms_n: 0.070
    barrier_epsilon_m: 0.005
    max_filter_dt_s: 0.10
    sync_potential_to_hold_reference: true
  independent_potential_avoidance:
    enabled: true
    r_min_m: 0.20
    r_act_m: 0.34
    gain: 0.001
    max_accel_mps2: 1.2
    barrier_epsilon_m: 0.005
```

- `potential_repulsive` 为单侧排斥对照，激活距离 0.55 m、增益 0.0003。`none` 只允许离线回放。
- 绷紧段用无人机位置和负载旋转计算势梯度，在负载体坐标系内投影、保向软饱和并精确离散滤波。变步长上限 0.10 s，重复使用控制结果时冻结。平衡绳向从 0.30 松弛迭代开始，10 次后仍未收敛时在零空间做带回溯的数值修正，避免单侧势反复振荡。滤波器的一、二阶导数用于名义绳向前馈。速度自由观测器和 SE(3) 姿态比例反馈保持原有逻辑，新增积分只作用于偏航力矩。
- `reference_cascade` 同步位置保持参考及导数。放载时以已测绳向为基准，保留原接管、姿态修正、卸载和保护逻辑。补充悬停回放中，`reference_cascade + potential_ch7`、`coupled + potential_ch7`、`pos_fast + potential_repulsive` 均完成降落，最小机距分别为 0.451、0.434、0.366 m。
- 独立排斥仅用于独立起飞、高度调整、收绳预抬及卸载后独立下降。在同一帧有效队友位置上计算，叠加一次后执行原反馈限幅。普通对照起始机距较大，未激活独立排斥。另将 CF4、CF5 初始 Y 改为 ±0.16 m 进行近距起飞测试，控制器 CSV 共 884 行激活独立排斥，均在起飞与收绳阶段，首次 Y 向修正分别为 +0.098 和 −0.098 m/s²，完成放载和降落。

## 偏航慢速积分与扰动验证

在相同地面起点和 45 s 单圈八字上，对三架飞机施加同方向切向水平偏置。4 mN/机对应约 22° 的偏航静差。此为模拟水平力扰动，用于复现力矩效果，不代表已从真机识别出每架飞机的偏置力。只有 `velocity_free_beta`、yaw 已启用、接管 blend ≥ 0.99 且非降落阶段积分。积分限幅 ±0.0012 N·m、变化率限幅 0.00015 N·m/s；重复 tick 冻结，降落时平滑淡出。偏航比例环保持不变。

| 情形 | 八字偏航 RMSE | 峰值偏航误差 | Roll RMSE | Pitch RMSE | 结果 |
|---|---:|---:|---:|---:|---|
| 无扰动，无积分 | 1.50° | 2.32° | 0.097° | 0.412° | 完成 |
| 1.5 mN/机，有扰动，无积分 | 6.93° | 8.30° | 0.102° | 0.414° | 完成 |
| 1.5 mN/机，有扰动，Ki=0.0005 | 0.98° | 3.36° | 0.109° | 0.416° | 完成，回到 ±3° 约需 6.07 s |
| 4.0 mN/机，有扰动，无积分 | 19.81° | 22.32° | 0.187° | 0.401° | 完成 |
| 4.0 mN/机，有扰动，Ki=0.0005 | 2.37° | 8.42° | 0.190° | 0.414° | 完成，回到 ±3° 约需 7.70 s |
| 4.0 mN/机，有扰动，Ki=0.001 | **1.71°** | **6.75°** | 0.186° | 0.403° | **完成，回到 ±3° 约需 5.23 s** |

各组都完成八字、放载、降落，未触发保护。Ki=0.001 时最大积分力矩约 0.441 mN·m，低于 1.2 mN·m 限幅。回稳时间从扰动后首次超过 3° 起算，要求之后连续 1 s 留在 ±3°。Ki=0.001 比 0.0005 更接近 3–6 s 的预期。完整回放日志提供积分随时间曲线和逐行数据。

[偏航积分响应曲线](yaw_integral_comparison.png) · [偏航扰动结果 CSV](yaw_integral_comparison.csv)

## 自动化验证

全量 pytest 通过 1528 项，跳过 2 项。此次偏航积分修改后，势函数、控制器和 velocity-free 相关测试通过 115 项。两项跳过均因缺少 `test_slung_landing.py` 所需的本地历史记录。Python 3.8 语法检查和 `git diff --check` 通过。五组双边势回放中，最大零空间残差为 1.39 × 10⁻¹⁷，低于 10⁻¹²。静态偏置与旧计算逐位一致。

## 复现

在 `ros_ws/src/crazyswarm/scripts` 中使用安装了 Udaan、MuJoCo、pytest 和 Matplotlib 的环境运行。回放只调用本地模拟器。每组目录存放参数快照、控制器 CSV、模拟真值和摘要。使用 `--reuse` 可重绘同一批已有结果，代码或参数改变后请使用新目录。

```bash
export OPENBLAS_NUM_THREADS=1
python -m pytest -q -rs --tb=short
python compare_slung_potential.py /tmp/slung_comparison --jobs 4
python compare_slung_yaw_integral.py /tmp/slung_yaw_comparison
```

## 本次改动

- 轨迹与参数涉及 `config/slung_payload.yaml`、`scripts/slung_circle_reference.py`、`scripts/ctbr_payload_parameters.py` 和 `scripts/ctbr_payload_reference.py`。
- 势函数、分配和绳向涉及 `scripts/slung_potential_avoidance.py`、`scripts/slung_load_controller.py`、`scripts/slung_attitude_cone_reference.py`、`scripts/ctbr_payload_takeup.py` 和 `CMakeLists.txt`。
- 机群、独立控制和日志涉及 `scripts/ctbr_fleet_node.py`、`scripts/ctbr_geometric_controller.py`、`scripts/ctbr_independent_controller.py`、`scripts/ctbr_csv_logger.py` 和 `scripts/ctbr_vehicle_logging.py`。
- 偏航积分涉及 `scripts/slung_load_controller.py`、`scripts/ctbr_payload_parameters.py`、`scripts/ctbr_payload_reference.py`、`scripts/ctbr_vehicle_logging.py`、`scripts/ctbr_csv_logger.py`、`scripts/compare_slung_yaw_integral.py` 与 `config/slung_payload.yaml`。
- 离线验证涉及 `scripts/simulate_slung_handoff.py`、`scripts/compare_slung_potential.py`、`scripts/compare_slung_yaw_integral.py`、`scripts/test_slung_potential_avoidance.py`、`scripts/test_slung_figure_eight_reference.py`、`scripts/test_ctbr_controller_v2.py`、`scripts/test_slung_load_controller.py`、`scripts/test_slung_prelift_mujoco.py`、`scripts/test_slung_simulation_config.py` 和本报告目录。
