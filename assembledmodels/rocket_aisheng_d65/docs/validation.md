# `rocket_aisheng_d65` 导引头组合装配验证

本文件记录 `rocket_aisheng_d65` 当前运行快照的静态装配、动态生成与完整 PX4 SITL 飞行验收结果。

## 静态装配

- `test_appearance.py` 10 项测试全部通过：原生几何继承、机身裁切闭合、安装面高度（`z = 0.289 m`，组合最高点 `z = 0.380 m`）、两轴枢轴与 `yaw ±110°` / `pitch -85°～+25°` 限位及超限拒绝、相机视觉旋转、无碰撞定位标志 `ROCKET_AISHENG_D65_LOCATION_MARKER` 与再生成确定性。
- 静态 `model.sdf` 含 `26` 个 visual、无碰撞体、无关节、无插件。

## 动态装配

- `test_dynamic_model.py` 5 项测试全部通过：生成前后基础火箭与 `aisheng-d65` 模型 SHA256 不变；总质量 `5.00 kg`，PX4 airframe `4027`（`4027_gz_rocket_aisheng_d65`）；`base_link`、`mount_link`、`yaw_arm_link`、`camera_link` 与固定 `pod_mount_joint` 结构正确；
- 控制器插件 `gz-aisheng-d65-controller`（`aisheng_d65::GimbalController`），`mount_dynamic=true`，广角/长焦相机话题默认 `/rocket_aisheng_d65/image` 与 `/rocket_aisheng_d65/image_tele`，并已验证 `--topic-prefix /uav_3/pod` 前缀切换。

## 完整飞行验收

执行 `bash assembledmodels/rocket_aisheng_d65/tests/run_flight_check.sh headless` 在独立运行目录启动 Gazebo 与 PX4 SITL，完成起飞、30 s 悬停、200 km/h 巡航、300 km/h 冲刺、减速、降落上锁及 ULog 与导引头实测 LOS 稳定性门禁检查：

| 项目 | 实测结果 | 状态 |
|---|---|---|
| 起飞 / 降落 | 起飞检测、降落确认（`landing_confirmed=true`）及自动上锁 | 通过 |
| 30 s 悬停 | 最大水平漂移 `0.062 m`，最大高度误差 `0.624 m` | 通过 |
| 200 km/h 巡航 | 连续 `30.000 s`，峰值空速 `224.23 km/h`，最大高度误差 `0.223 m` | 通过 |
| 300 km/h 冲刺 | 连续 `10.000 s`，峰值空速 `319.16 km/h`，最大高度误差 `0.408 m` | 通过 |
| 悬停稳定性（ULog） | roll/pitch 角速度误差、5～35 Hz 频谱、姿态趋势残差、控制分配与电机触底门限全部达标 | 通过 |
| 导引头镜头 LOS（100 Hz） | 有效遥测 `2498` 帧（无效 `0` 帧），广角 `1920×1080` / `38° HFOV`：P95 径向 `0.65 px`（限值 `6.0 px`），最大 `1.42 px`（限值 `15.0 px`） | 通过 |

完整飞行报告与稳定性数据归档在 [flight_result.json.gz](../tests/results/flight_result.json.gz) 与 [flight_stability.json](../tests/results/flight_stability.json)。
