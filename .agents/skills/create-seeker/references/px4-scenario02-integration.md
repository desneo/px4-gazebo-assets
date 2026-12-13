# PX4 02 场景与 `--simulink`（CJ）运行时集成规范

当用户确认将新建载机装配 `rocket_<model_name>` 同步接入同级仓库 `../PX4-Autopilot` 的 02 场景（`scenarios/02_rocket_two_axis_pod/`）与 `--simulink`（`Tools/simulation/simulink_cj/runtime/`）时，按本清单执行端到端集成与回归验收。

---

## 1. 02 场景核心文件修改清单（独立分支解耦）

确保新机型在 02 场景中使用**独立的 `BRIDGE_KIND`、独立插件类名、独立组件路径与独立 RTSP 挂载路径**，绝不与 `rocket_aisheng_d75` 或其他既有型号共用网关/地面站分支。

1. **`scenarios/02_rocket_two_axis_pod/prepare_world.py`**
   - 在 `configure_gimbal_tracking()` 中为新导引头的独立插件类名（如 `<model_name>::GimbalController`）新增专用分支；
   - 校验插件数量唯一且实体名前缀匹配 `rocket_<model_name>_`；
   - 两轴型号写入 `tracking_backend`（`sim_truth` / `csrt`）与 `sim_truth_target_name` 列表；仅支持 `sim_truth` 的型号对 `csrt` 显式报错。
2. **`scenarios/02_rocket_two_axis_pod/start.sh`**
   - `usage()` 帮助文本与 `--aircraft-model` 白名单校验追加 `rocket_<model_name>`；
   - 进程冲突探测追加 `pgrep -f '[<首字母>]<rest>/gateway/(main|video_worker|rtsp_server)[.]py'`（按组件实际入口脚本路径）；
   - `case "$AIRCRAFT_MODEL"` 新增独立分支：`MODEL_DIR="assembledmodels/rocket_<model_name>"`、`CONTROLLER_DIR="${ASSETS_ROOT}/models/gimbals/<dir-name>/controller"`、独立 `BRIDGE_KIND=<model_name>`、`PX4_UDP_BRIDGE`（如 `aisheng_udp_bridge`）、`CONTROL_PORT_BASE=8001`、自动选用 `.venv-linux/bin/python`；
   - `required` 必检文件加入新组件的 `gateway/main.py`、`ground_station/main.py`、`common/protocol.py`、`common/hardware.py`；
   - 构建提示、端口探测（`PY_PORTS`：UDP `9000+i` / `7001+i`、TCP `8001+i` 及单个共享 TCP `8554`）、共享 `rtsp_server.py --rtsp-port "$RTSP_PORT" --stream /<model_name>_<id>:<7001+i>`、`rtsp_url`（`rtsp://${ADVERTISE_HOST}:${RTSP_PORT}/<model_name>_<id>`）、网关 `--external-rtsp` / `--rtsp-mount /<model_name>_<id>`、`ground_station` 提示命令与就绪日志标记逐项对齐；
   - PX4 airframe 文件来自资产仓动态生成器产出的 `px4/<airframe_id>_gz_rocket_<model_name>`，无需在 `PX4-Autopilot/ROMFS/` 下重复维护。
3. **`scenarios/02_rocket_two_axis_pod/stop.sh`**
   - 在全局 `pgrep` 清理列表中追加新组件网关/视频进程匹配项。
4. **`scenarios/02_rocket_two_axis_pod/test_gimbal_interfaces.py`**
   - 将 `rocket_<model_name>` 加入 `AIRCRAFT_MODELS`，并将 `run_aisheng_interfaces()`（或对应协议校验函数）按机型映射到各自组件目录 `models/gimbals/<dir-name>/ground_station/main.py`。

---

## 2. `--simulink`（CJ）运行时同步清单

1. **`Tools/simulation/simulink_cj/runtime/prepare_runtime_world.py`**
   - 将独立插件类名 `<model_name>::GimbalController`（或 `<model_name>::StrapdownController`）加入受保护载荷控制器集合 `CONTROLLERS`。
2. **`Tools/simulation/simulink_cj/runtime/launcher.py`**
   - `MODELS` 新增映射：`'rocket_<model_name>': ('<dir-name>', 'controller', 'gz-<dir-name>-controller', '<px4_udp_bridge>', 8001)`；注意第 3 项 CMake target 名须与组件 `CMakeLists.txt` 中 `add_library(...)` 完全一致；
   - 若控制链路为 TCP，加入 `TCP_CONTROL_MODELS`；
   - `business_python()` 将新机型纳入 `.venv-linux/bin/python` 选择分支；
   - `write_interfaces()` 与 `start_services()` 新增独立分支（共享 TCP `8554` + `/<model_name>_<id>` RTSP 挂载、共享 `rtsp_server.py --stream` 与网关 `--external-rtsp`、组件网关/地面站路径、`watch_child_module` 监控与 `markers` 就绪日志）。

---

## 3. 单元测试、文档与高频回归坑点

### 3.1 需同步更新的测试与文档

- `scenarios/02_rocket_two_axis_pod/test_prepare_world.py`：新增独立插件类与 `sim_truth`/`csrt` 注入及错误实体前缀拒绝用例；
- `scenarios/02_rocket_two_axis_pod/test_zhongke_launcher.py`：
  - **坑点 1（索引稳定）**：新机型必须追加到 `MODELS` 元组**末尾**，保留 `LEGACY_MODELS = MODELS[:4]`，避免破坏既有 `MODELS[0..3]` 索引引用；
  - **坑点 2（基线快照对照）**：`test_default_start_matches_pinned_legacy_script_for_all_four_models` 与 `test_default_stop_matches_legacy_with_and_without_processes` 会将当前脚本与固定历史基线比对；新增独立 `pgrep` 检测项时，需在基线预期中补入对应 `pgrep` 条目并保留注释；
  - **坑点 3（SDF 插件 `filename`）**：SDF 中 `<plugin filename="gz-<dir-name>-controller">` 使用库名主干（无 `lib` 前缀和 `.so` 后缀），离线世界测试断言须与之匹配；
  - 补充独立的多机启动隔离测试（断言网关/地面站/CMake 路径零引用其他型号、共享 `8554` 端口且路径为 `/<model_name>_<id>`、端口与 `interfaces.tsv` 准确）和真实资产离线世界生成测试（验证插件名与关节机械限位）；
- `scenarios/02_rocket_two_axis_pod/test_flight_vibration_scene.py`：`MODELS` 加入新机型；
- `scenarios/02_rocket_two_axis_pod/test_radar_manager.py`、`test_radar_integration.py`：`FRIENDLY_MODELS` 加入新机型；
- `scenarios/02_rocket_two_axis_pod/gui/TargetControl_test.cc`：`FollowsConfiguredAircraft_data()` 增加新机型前缀行；
- `Tools/simulation/simulink_cj/runtime/tests/test_lifecycle.py`、`test_prepare_runtime_world.py`：补充端口计划、`write_interfaces` 与受保护控制器测试；
- `scenarios/02_rocket_two_axis_pod/README.md`：更新机型列表、命令示例、雷达过滤列表、多机接口表及限幅说明。

---

## 4. 分层回归与实机联合验收（允许自行重启 SITL）

### 4.1 离线语法、单测与世界校验

```bash
cd ../PX4-Autopilot
bash -n scenarios/02_rocket_two_axis_pod/start.sh scenarios/02_rocket_two_axis_pod/stop.sh
python3 -m unittest \
  scenarios/02_rocket_two_axis_pod/test_prepare_world.py \
  scenarios/02_rocket_two_axis_pod/test_zhongke_launcher.py \
  scenarios/02_rocket_two_axis_pod/test_flight_vibration_scene.py \
  scenarios/02_rocket_two_axis_pod/test_radar_manager.py \
  scenarios/02_rocket_two_axis_pod/test_gimbal_validation_math.py -v
python3 -m unittest \
  Tools/simulation/simulink_cj/runtime/tests/test_prepare_runtime_world.py \
  Tools/simulation/simulink_cj/runtime/tests/test_lifecycle.py -v
# GUI C++ 测试务必使用独立 GZ_PARTITION，防止与本机运行中的 Gazebo 分区串扰
cmake -S scenarios/02_rocket_two_axis_pod/gui -B scenarios/02_rocket_two_axis_pod/gui/build \
  -DSCENARIO02_BUILD_GUI=ON -DBUILD_TESTING=ON
cmake --build scenarios/02_rocket_two_axis_pod/gui/build -j"$(nproc)"
GZ_PARTITION="test_gui_$$" GZ_IP=127.0.0.1 \
  ctest --test-dir scenarios/02_rocket_two_axis_pod/gui/build --output-on-failure
python3 scenarios/02_rocket_two_axis_pod/test_radar_integration.py \
  --metadata ../px4-gazebo-assets/worlds/geo_32_217857_119_105878/metadata.json
```

### 4.2 实机重启 SITL 联合验收

验收阶段可直接停止本机现有 02 场景 SITL 并重启目标机型进行实机闭环验证：

1. **重启 02 场景**：
   ```bash
   cd ../PX4-Autopilot
   bash scenarios/02_rocket_two_axis_pod/stop.sh
   bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_<model_name> --offline
   cat /tmp/px4-scenarios/02_rocket_two_axis_pod/interfaces.tsv
   ```
2. **闭环接口、视频、限幅与 PX4 入控验证**：
   - 运行 `../px4-gazebo-assets/.venv-linux/bin/python scenarios/02_rocket_two_axis_pod/test_gimbal_interfaces.py -n 1`；
   - 运行 `bash ../px4-gazebo-assets/models/gimbals/<dir-name>/ground_station/run.sh --host 127.0.0.1 --control-port 8001 --rtsp-url rtsp://127.0.0.1:8554/<model_name>_1 --selftest 5`；
   - 通过 TCP `8001` 实测四端机械限位与归中（两轴），并转发 104B 原始帧至 PX4 UDP `9000`，用 `px4-aisheng_udp_bridge --instance 0 status` 和 `px4-listener --instance 0 dyt_aisheng_telemetry -n 1` 核验零解析错误与实时 uORB 发布；
   - **远端抢占排查**：若自检或限幅测试中出现 `BrokenPipeError` 或状态异常，第一时间检查 `/tmp/px4-scenarios/02_rocket_two_axis_pod/logs/bridge_1.log` 是否有非本机 IP 持续重连抢占单客户端 TCP 端口，并明确提示用户停止远端客户端。
3. **停止并确认零残留**：
   - 执行 `bash scenarios/02_rocket_two_axis_pod/stop.sh`，确认 `pgrep` 与 `ss` 无残留进程和端口占用。
