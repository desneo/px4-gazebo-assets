# 可选载机装配与飞行验收规范

当用户要求将新导引头装配到载机（例如仓库中的 `models/vehicles/rocket_racing_quad` 590 mm 火箭穿越机）时，在 `assembledmodels/rocket_<model_name>/` 创建独立装配目录，严禁修改基础火箭模型或基础导引头模型。

---

## 1. 两条已验证载机装配基线

### 1.1 两轴导引头载机装配（基准：`assembledmodels/rocket_aisheng_d75/`）

1. **目录与产物结构**：
   - `parameters.json`：静态安装参数、动态 PX4 airframe 编号、默认话题前缀（`/<assembly_name>`）、PX4 控制参数与飞行稳定性门限；
   - `tools/generate_model.py`：读取基础火箭机与新导引头的当前 SDF/网格，生成机身顶部裁切网格 `meshes/fuselage_cut.stl`、无碰撞/无关节/无插件的静态预览 `model.sdf`、`model.config`、`tests/world.sdf` 与 `tests/closeup.sdf`；
   - `tools/generate_dynamic_model.py`：输出到 `runtime/<assembly_name>/`（已加入 `.gitignore`，不提交入库），生成带 PX4 动力/气动/传感器的动态 `model.sdf`、`manifest.json` 与 `px4/<airframe_id>_gz_<assembly_name>`；
   - `tests/run.sh`：静态整机/近景及指定 `yaw pitch` 姿态预览入口；
   - `tests/test_appearance.py`、`tests/test_dynamic_model.py`：几何裁切闭合、安装面、质量继承、两轴关节与话题检查；
   - `tests/run_flight_check.sh` + `tools/analyze_flight_stability.py`：独立 PX4 SITL 飞行与导引头姿态稳定性分析。
2. **动态结构契约**：
   - 通过固定 `pod_mount_joint` 将导引头底座安装到火箭机头顶部安装面（如 `z = 0.289 m`，组合总高 `590 mm`、最高点 `z = +0.380 m`）；
   - 保留两轴真实 `revolute` 关节，并在导引头控制器插件中**显式设置 `mount_dynamic=true`**；
   - 单镜头两轴动态模型只生成主相机话题（`<prefix>/image`），双镜头生成 `<prefix>/image` 与 `<prefix>/image_tele`。

### 1.2 捷联导引头载机装配（基准：`assembledmodels/rocket_jielian_a2416a/`）

1. **目录与产物结构**：
   - `parameters.ini`：装配尺寸、基础模型引用、PX4 airframe 编号、浏览相机与飞行验收门限；
   - `tools/generate_model.py`：顶部机身视觉由捷联导引头外形替换（总长保持 `590 mm`，最高点 `z = +0.380 m`，底面 `z = 0.380 - height_m`），生成静态模型与整体/近景预览世界；
   - `tools/generate_dynamic_model.py`：输出到 `runtime/<assembly_name>/`，生成唯一固定安装关节 `seeker_mount_joint`（无任何活动云台关节），挂载捷联 50 Hz 真值跟踪 C++ 插件；
   - `tests/test_assembly.py`：源资产 SHA256 指纹未变、尺寸/质量/单固定关节、话题与 airframe 闭包测试；
   - `tests/run_flight_check.sh` + `tools/capture_tracking_telemetry.py` + `tools/validate_flight_tracking.py`：飞行与机载 50 Hz 真值跟踪联合验收。

---

## 2. 质量叠加、PX4 参数派生与安全边界

1. **源资产零改动校验**：
   - 静态与动态生成器开始与结束时校验基础火箭与基础导引头关键文件的 SHA256 指纹未发生变化；
   - 生成器拒绝将 `--output-dir` 指向基础模型目录或静态装配源码目录，拒绝非法话题前缀。
2. **组合质量与 PX4 参数重算**：
   - 保留原火箭机体质量与惯量，叠加导引头固定/运动 link 质量；
   - 按组合总质量重新派生并写入 PX4 airframe 文件：
     - 悬停推力 `MPC_THR_HOVER`；
     - 固定零关节名义重心（FLU）；
     - 旋翼位置 `CA_ROTOR*_P*` 与传感器偏置 `EKF2_IMU/GPS_POS_*`；
   - 原生电机、气动与加速度/jerk 限制（水平 15 m/s²、向上 12 m/s²、向下 6 m/s²）直接继承火箭基础模型。
3. **动态飞行与机载跟踪验收门禁**：
   - 完整飞行剖面：起飞 → `30 s` 悬停 → `200 km/h` 持续 `30 s` 巡航 → `300 km/h` 持续 `10 s` 冲刺 → 降落停机；
   - 捷联或两轴跟踪验收需同步记录导引头真实遥测：确认达到额定遥测频率、目标有效 `TRACK`、捷联平台专有字段全零（或两轴关节跟随稳定），原始归档结果按需保存于 `docs/validation.md`；
   - 飞行检查脚本 `run_flight_check.sh` 应支持 `PX4_INSTANCE` 覆盖（或先停止旧 SITL 后重启验收）；视图渲染/截图脚本（如 `render_views.py`）必须在 `try/finally` 中清理自身启动的 headless `gz sim` 子进程，防止残留后台进程。
4. **02 多机场景与 CJ 运行时集成（若需接入 `../PX4-Autopilot`）**：
   - 逐机话题前缀 `/uav_<id>/pod`；
   - 逐机控制/二进制遥测端口 `8001 + id - 1`，原始二进制备用转发 `9000 + id - 1`，JSON 转发 `9100 + id - 1`，内部 RTP `7001 + id - 1`，RTSP 共享端口 `8554`（按路径后缀 `/<model_name>_<id>` 区分不同飞机）；
   - 同步在仓库根目录 `.gitignore` 中添加 `assembledmodels/rocket_<model_name>/runtime/`；
   - 完整的 `../PX4-Autopilot` 侧 02 场景与 `--simulink`（CJ）集成清单及回归验收见 [PX4 02 场景与 CJ 运行时集成规范](./px4-scenario02-integration.md)。
