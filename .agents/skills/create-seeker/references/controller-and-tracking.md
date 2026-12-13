# C++ 控制器插件与真值跟踪规范

本规范定义两轴与捷联两套已验证 C++ Gazebo 插件的构建组织、核心控制/投影契约与内部 Gazebo Transport JSON 话题接口。

---

## 1. 通用架构原则

1. **物理插件与厂商二进制协议解耦**：
   - Gazebo C++ 插件**不直接解析厂商二进制字节流**，只通过内部 Gazebo Transport `gz.msgs.StringMsg` JSON 话题与网关进程通信：
     - `<prefix>/command`：网关 → 插件（控制与锁定指令）
     - `<prefix>/telemetry`：插件 → 网关（物理测量、真值候选与跟踪状态）
     - `<prefix>/command_result`：插件 → 网关（指令执行确认或拒绝原因）
   - 好处：切换不同厂商协议或 TCP/UDP 传输层时，只需改造 Python 协议/网关层，物理与跟踪插件高度稳定可复用。
2. **独立插件库、独立插件类名与完全自包含解耦**：
   - 新导引头拥有独立的 `CMakeLists.txt`、动态库名（如 `gz-<dir-name>-controller`）、独立 C++ 命名空间及独立 Gazebo 插件注册名（如 `<model_name>::GimbalController`、`<model_name>::TargetMotion`），并设置 `CXX_VISIBILITY_PRESET hidden`，防止多型号动态库符号或类名冲突。
   - 所需的公共算子源码（`kinematics`、`tracker`、`mini_json`、`control`、`inertial_los` 等）统一复制到本组件 `controller/vendor/` 下独立维护，**严禁通过相对路径引用 `two_axis_pod`、`aisheng-d75` 或其他型号目录的源码**，确保后续任意调整单型号逻辑时零相互影响。
   - 插件内默认话题前缀统一为 `/<model_name>/*`，不残留 `/two_axis_pod/*` 或其他型号名。

---

## 2. 两轴控制器插件（实现基准：`aisheng-d75/controller/`）

参考文件：`models/gimbals/aisheng-d75/controller/CMakeLists.txt`、`models/gimbals/aisheng-d75/controller/include/`、`models/gimbals/aisheng-d75/controller/src/{gimbal_controller,control,kinematics,truth_tracking,inertial_los,target_motion}.cc`。

### 2.1 核心模块与物理特性

1. **关节伺服与速度/加速度约束（`control.cc` / `control_schedule.hh`）**：
   - 读取 `parameters.json` 注入到 SDF 插件标签的参数：`yaw_limits_deg`、`pitch_limits_deg`、`max_rate_dps`、`max_acc_dps2`、`servo_kp`、`mount_dynamic`、`los_observer_cg_model`；
   - 支持模式：
     - `MANUAL`：手动角速度指令（°/s），右正/上正，**0.5 s 无续发自动停车**；
     - `GOTO` / `HOME`：比例速度环 `servo_kp` 驱动至目标机械角或机械 `0/0`，全程受 `max_rate_dps`、最大加速度与软硬限位约束（非瞬移）；
     - `TRACK`：真值跟踪控制，叠加目标惯性视线角速度前馈（`inertial_los.cc`，前馈限幅如 `±30°/s`），支持高角速度目标平滑跟瞄；
     - `STOP` / `LOCK`：立即置零速并保持当前机械角（电锁态拒绝外部速度/锁定指令，除非显式解锁或收到自动解锁命令）。
2. **真值目标检测与 `sim_truth` 单目标跟踪（`truth_tracking.cc`）**：
   - 根据 SDF 中注册的 `sim_truth_target_name` 列表读取 Gazebo 目标世界位姿，投影至当前活动相机平面，并在内部遥测中发布 `truth_candidates`（每项含 `name`、`center_px`、`depth`、`frame_seq`）；
   - 收到网关下发的 `track` 框后绑定目标实体，持续投影该同一实体，跟踪框按初始框与深度缩放并四边各扩展 5 px 裁剪至画面边界；
   - 目标暂时不可见或超出视野进入暂失，**超过 2.5 s 进入 `LOST`**（不因其他飞机经过而换锁）。
3. **单镜头 vs 双镜头裁剪规则（基于主镜头分支）**：
   - **双镜头（参考 `aisheng-d75`）**：
     - 插件同时配置主相机与 `tele_camera` 内参及话题，但**同一时刻仅订阅活动镜头图像**；
     - 支持 `set_camera`（`wide` / `tele`）切换活动镜头；
     - 保留 `lens_switch.hh`：长焦锁定有效时，原图跟踪框宽度严格大于阈值（如 `500 px`）或高度严格大于阈值（如 `300 px`）时自动切换回主（广角）镜头，按焦距换算重投影保持同一目标实体。
   - **单镜头（模型与实现均基于 `aisheng-d75` 裁剪长焦分支）**：
     - 仅保留主镜头 `camera`（原 `wide` 分支），填入新单镜头实际内参；
     - 移除 `tele_image_topic`、`camera_tele` 订阅切换及 `lens_switch` 自动切镜头逻辑；
     - 若新协议没有双镜头切换，网关收到对应保留命令时直接拒绝或忽略。
4. **动态目标验收辅助插件（`target_motion.cc`）**：
   - 编译独立目标运动插件 `gz-<dir-name>-target-motion`，配合验收世界（如 `tests/los25.world.sdf`）按物理步平滑驱动目标飞机，用于高视线角速度跟踪闭环验收。

### 2.2 内部 JSON 遥测核心字段（两轴）

插件按配置的状态上报频率（如 50 Hz，由 `controller/service/telemetry.json` 指定，独立于 100 Hz 伺服控制环）向 `<prefix>/telemetry` 发布 JSON，至少包含：
- `sim_time`、`mount.quat_world`、`mount_dynamic`
- `gimbal`: `yaw_deg`、`pitch_deg`、`yaw_rate_dps`、`pitch_rate_dps`（真实机械关节测量，不按协议提前限幅）
- `camera`: `active`（单镜头固定 `"wide"`）、`width`、`height`
- `tracking`: `state`（`IDLE`/`TRACK`/`TEMP_LOST`/`LOST`）、`target_name`、`box`（`x,y,w,h`）、`error_deg`（`yaw,pitch` 失调角）、`target_los`（`yaw_dps,pitch_dps` 实际视线角速度）
- `truth_candidates`: 当前视野内已注册目标投影列表

---

## 3. 捷联控制器插件（实现基准：`jielian-A2416A/src/`）

参考文件：`models/gimbals/jielian-A2416A/CMakeLists.txt`、`src/{strapdown_controller.cc,tracking.hh,tracking.cc}`、`tests/tracking_state_test.cc`。

### 3.1 核心投影与状态机契约

1. **无伺服、纯固定光轴投影（50 Hz 测量）**：
   - 不查询也不控制任何关节，仅读取 `seeker_link` 与已登记目标实体的世界位姿与包围盒；
   - 将目标三维包围盒 8 个角点按 `parameters.ini` 中的精确内参（`fx, fy, cx, cy`）投影到图像平面（左上原点，`X` 向右、`Y` 向下），裁剪形成检测框；要求目标中心在视野内且位于相机前方；
   - 失调角方向约定：**目标在图像右侧时偏航失调角为正，在图像上方时俯仰失调角为正**，并按配置 `misalignment_limit_deg`（如 ±20°）限幅；
   - 若世界提供球面地理坐标参考，输出目标 WGS84 经纬高；无地理参考时输出零并标注状态。
2. **距离门限与四目标排序**：
   - 区分 `auto_detection_range_m`（如 780 m，限制自动检测与自动锁定）与 `manual_tracking_range_m`（如 1200 m，限制人工点选/框选与已锁维持）；
   - 未锁定时最多保留 4 个有效目标，按检测框中心到图像中心欧氏距离升序排列（同距按实体名排序稳定破平）；
   - 锁定后**已锁目标固定占目标槽 1**，其余有效目标占槽 2～4；
   - 点选锁定支持多框重叠时选择中心距离最近者；框选锁定选择与指定 ROI 相交面积最大的有效目标，无相交则返回失败；人工锁定后不自动换锁其他实体。
3. **光标、瞄准点修正、波门与暂失状态机**：
   - 光标速度范围 `±100` 映射至 `±crosshair_max_speed_px_s`（如 `±400 px/s`），停止或 `0.5 s` 未续发速度归零；
   - 瞄准点像素修正一次性累加并限幅在当前目标投影框内；
   - 波门缩放步进 `1.1×`，比例限制 `[0.5, 4.0]`；
   - 锁定目标暂时不可见进入 `TEMP_LOST`，保持原实体 `2.5 s`，期间恢复可见则继续 `TRACK`，超时转 `LOST`；关闭自动锁定、取消跟踪或通信会话超时立即结束跟踪。

### 3.2 C++ 单元测试要求

- 两轴插件在 `BUILD_TESTING=ON` 下应保留并适配 `control_test`、`telemetry_test`、`control_schedule_test`、`inertial_los_test`（双镜头含 `lens_switch_test`），执行 `ctest --test-dir controller/build --output-on-failure` 全部通过。
- 捷联插件保留并适配 `tracking_state_test.cc`，覆盖四象限失调角符号、±20° 限幅、视场边界、780/1200 m 门限、四目标排序、人工锁定不换目标和 2.5 s 暂失重捕，执行 `ctest --test-dir build --output-on-failure` 全部通过。
