# aisheng-d65 两轴导引头仿真组件

本目录提供 `aisheng-d65`（产品型号 `ASD-2-065-DD0`）双可见光两轴导引头的完全独立 Gazebo 模型、自包含 C++ 控制插件、标准二进制 TCP 网关、强制 NVIDIA 硬件编解码 RTSP 视频链路与配套中文地面站。当前已实现：

- 独立维护全部 CAD/网格、参数真源、C++ 控制插件（`aisheng_d65::GimbalController` / `aisheng_d65::TargetMotion`）及 Python 协议/网关/地面站代码；
- 内部机械零位朝 `+Z`，独立预览世界整机绕 Y 轴 `+90°` 安装实现前视机械 `0/0`；
- 每轴最大框架角速度 `60°/s`、最大角加速度 `160°/s²`，框架角限幅 **方位 `±110°`、俯仰 `-85°～+25°`**；
- 广角 `38°×22°`（16:9 方形像素，规格书标称 `38°×28°`）、长焦 `12.7°×7°` 双路 `1920×1080@30 Hz` 可见光相机，同一时刻仅订阅、编码与显示当前活动镜头；
- 标准 V3.0 `45` 字节控制帧 / `104` 字节遥测帧，TCP 服务端 `0.0.0.0:8001` 流式 `50 Hz` 状态上报推送（厂家确认；插件内部伺服控制环保持 `100 Hz`）；
- 强制 NVIDIA NVENC/NVDEC 硬件编解码单路固定 URL RTSP 视频（严禁软件回退），支持 `0x15/0x16/0x17` 编码前 OSD 叠加；
- 配套中文地面站提供单路 RTSP 显示、遥测面板、双击点选/最近目标锁定、自动锁定、取消锁定、电锁/解锁、归中、单轴归零、D65 限位指定角输入、虚拟摇杆及互不影响的 JSON / 原始 104 字节二进制双路外发链路。

当前不实现视频 SEI、红外、激光测距、地理跟踪、机载存储、除雾、图像增强、硬件网卡 IP 修改和陀螺校准；数字变焦（`1×`/`2×`/`4×`）在地面站显示端实现。

## 外观与相机预览

![外观预览](docs/preview.png)

![广角画面](docs/wide.png)

![长焦画面](docs/tele.png)

## 模型包络与规格说明

- 产品规格书 `ASD-2-065-DD0` 标称外形为 `65×72×88 mm`（球径 `Ø64 mm`）、标称重量 `≤220 g`；
- 当前仿真三维网格包络为 `Ø84 mm×91 mm`、总质量 `0.24 kg`（按各刚体 CAD 体积比均匀分配质量与惯量），球头前下方附有无碰撞、无质量的纯视觉长焦第二镜圈（`tele_lens_barrel_visual` / `tele_lens_window_visual`），与长焦相机传感器对齐；
- 广角相机与长焦相机均采用 `1920×1080@30 Hz` 方形像素针孔模型：广角 `hfov_deg = 38°` 对应 16:9 垂直视场约 `22.0°`（与 `8 mm` 焦距、`2.9 μm` 像元在 `1920×1080` 靶面下的物理视场一致）；长焦 `hfov_deg = 12.7°` 对应垂直视场约 `7.2°`。

## 坐标、零位与安装

内部机械运动链约定：

```text
R_mount_gimbal = Rx(yaw) Ry(-pitch)
los_mount = (-sin(pitch), -sin(yaw)cos(pitch), cos(yaw)cos(pitch))
```

- 内部机械零位：光轴沿本体 `+Z`；`yaw` 轴为外轴（绕本体 `+X`，范围 **`-110°～+110°`**），`pitch` 轴为内轴（绕随动 `-Y`，范围 **`-85°～+25°`**），每轴限速 `60°/s`。
- 独立预览世界中整机绕 Y 轴 `+90°` 安装，使本体 `+Z` 对准前视 `+X`：前视正前方对应内部机械 `0/0`，`yaw` 右正左负、`pitch` 上正下负，与通信协议框架角极性直接一致且前视无奇异。

## 双路相机与自动切广角

- `camera`（广角）：`1920×1080@30 Hz`，水平视场 `38°`，话题 `/aisheng_d65/camera`；
- `camera_tele`（长焦）：`1920×1080@30 Hz`，水平视场 `12.7°`，话题 `/aisheng_d65/camera_tele`；
- 外部观察相机话题：`/aisheng_d65/overview`；
- 长焦有效锁定期间，若 `1920×1080` 原图跟踪框宽度严格大于 `500 px` **或**高度严格大于 `300 px`，控制器自动切换回广角并按焦距换算跟踪框维持同一目标实体；网关同步更新遥测镜头位、将广角变倍恢复为 `1×` 并切换同一 RTSP URL 的视频源。

## 标准二进制 TCP 与硬件视频

| 项目 | 默认值 |
|---|---|
| 控制/遥测 TCP 服务端 | `0.0.0.0:8001`（建连即流式推送 `50 Hz` 状态上报遥测，厂家确认） |
| RTSP URL | `rtsp://127.0.0.1:8554/aisheng_d65_1`（广角/长焦共用，H.264；多机共享 8554 按 `/aisheng_d65_<id>` 区分） |
| 内部 RTP | `127.0.0.1:7001` |
| 硬件编解码约束 | 启动前校验 NVIDIA NVENC（`nvcudah264enc`/`nvautogpuh264enc`/`nvh264enc`）与 NVDEC（`nvh264dec`），不可用直接报错退出，严禁软件回退 |
| 地面站 JSON 外发 | `[forward]` 默认 `127.0.0.1:9100`（37 字段，启动默认关闭） |
| 地面站二进制外发 | `[binary_forward]` 默认 `127.0.0.1:9000`（复检后原样转发 104 字节，启动默认关闭） |
| 控制帧 / 遥测帧 | `45` 字节（头 `0xAA55`，长 `0x2D`）/ `104` 字节（头 `0x55AA`，长 `0x68`），小端，字节 4 起求和低 8 位 |

完整帧定义、支持命令与限幅约定见 [协议与接口](docs/protocol.md)。

## 运行入口

在仓库根目录执行：

```bash
# 构建自包含 C++ 控制插件并运行 ctest
cmake -S models/gimbals/aisheng-d65/controller \
  -B models/gimbals/aisheng-d65/controller/build \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build models/gimbals/aisheng-d65/controller/build -j"$(nproc)"
ctest --test-dir models/gimbals/aisheng-d65/controller/build --output-on-failure

# 重新生成 model.sdf 与预览/验收世界
.venv-linux/bin/python models/gimbals/aisheng-d65/tools/generate_model.py

# 完整演示：Gazebo GUI + 二进制 TCP 网关 + NVENC RTSP + 中文地面站
bash models/gimbals/aisheng-d65/tests/run_demo.sh

# 无头仿真 + 上位机，并让目标飞机运动
bash models/gimbals/aisheng-d65/tests/run_demo.sh --headless --move

# 单独启动 / 仅停止本组件地面站
bash models/gimbals/aisheng-d65/ground_station/run.sh
bash models/gimbals/aisheng-d65/ground_station/stop.sh --dry-run
bash models/gimbals/aisheng-d65/ground_station/stop.sh

# 无界面自检（需要 Gazebo 与网关已运行）
bash models/gimbals/aisheng-d65/ground_station/run.sh --selftest 5

# 外观与两轴转动近景预览（--no-sweep 不自动扫掠）
bash models/gimbals/aisheng-d65/tests/run_preview.sh

# 25°/s 动态目标视线角速度验收
bash models/gimbals/aisheng-d65/tests/run_los25.sh
```

`ground_station/run.sh` 自动选用仓库 `.venv-linux/bin/python`，可通过 `AISHENG_D65_PYTHON` 指定其他 Python 解释器；`ground_station/stop.sh` 严格核验当前用户与 `models/gimbals/aisheng-d65/ground_station/main.py` 路径，仅停止本组件地面站，不影响 Gazebo、网关及其他模型进程。

## 观察入口与定位标志

- 实体名：`AISHENG_D65`。
- 定位标志：`AISHENG_D65_LOCATION_MARKER`，位于模型左前方约 `(-0.12, -0.28, 1.55) m`，高对比度橙色箭头指向导引头，无碰撞体。
- 浏览相机初始近裁剪距离 `0.005 m`，预览脚本自动将鼠标灵敏度设为 `0.1`。近景检查时请将鼠标放在导引头表面再滚轮缩放，并使用右键缓慢拖动微调。若服务尚未就绪，可在同一 `GZ_PARTITION` 手动执行：

```bash
gz service --service /gui/camera/view_control/sensitivity \
  --reqtype gz.msgs.Double --reptype gz.msgs.Boolean \
  --timeout 2000 --req 'data: 0.1'
```

## 文件结构

- `parameters.json`：包络、质量、机械限位（`yaw ±110°`、`pitch -85°～+25°`）、`60°/s` 限速、双相机与真值目标参数真源；
- `cad/`、`meshes/`：本组件独立 CAD 与 9 个 `.dae` 网格资产；
- `tools/generate_model.py`：生成 `model.sdf`、`tests/preview.world.sdf` 与 `tests/los25.world.sdf`；
- `controller/`：完全自包含 C++ 控制插件与 `vendor/gimbal_core/` 本地核心算子，构建 `libgz-aisheng-d65-controller.so` 与 `libgz-aisheng-d65-target-motion.so`；
- `common/protocol.py`、`common/hardware.py`：标准 45/104 字节二进制协议编解码、参数限位读取与 NVIDIA 硬件编解码强制预检；
- `gateway/`：TCP 服务端二进制网关、NVENC 独立编码进程、OSD 叠加与固定挂载 RTSP 服务；
- `ground_station/`：中文地面站、独立 JSON / 原始二进制双路转发、`run.sh` 与 `stop.sh`；
- `tests/`：单元测试（`test_*.py`）、演示入口与回环验收脚本（`check_binary.py`、`check_limits.py`、`check_lock.py`、`check_tele.py`、`check_los25.py`）。

## 当前验证结果

- **C++ 单元测试（`ctest`）**：5/5 通过（`aisheng-d65-control`、`aisheng-d65-telemetry`、`aisheng-d65-control-schedule`、`aisheng-d65-target-los`、`aisheng-d65-lens-switch`），覆盖 `60°/s` 硬上限、`[-110°, +110°]` / `[-85°, +25°]` 前瞻限位与自动切广角恢复；
- **Python 单元测试**：56/56 通过（协议编解码、TCP 流式重同步、D65 限位网关夹紧、D65 限位地面站校验、OSD 烧录、镜头同步与双路转发）；
- **静态交付契约校验**：`validate_seeker_deliverables.py` 10/10 通过；
- **Gazebo + 网关 + 硬件视频 + 地面站闭环验收**：
  - 地面站 `--selftest 5`：遥测 `50.0 Hz`，NVIDIA NVENC/NVDEC H.264 RTSP 解码 `54` 帧（`960×540`），解锁后伺服状态 `100`，通过；
  - `check_binary.py`（含 `yaw = 95°`、`pitch = -40°` 大角度指定）：遥测 `50.0 Hz`，同步/校验错误 `0`；
  - `check_limits.py`：实测四向止点 `yaw+ = +109.8°`、`yaw- = -109.8°`、`pitch+ = +24.8°`、`pitch- = -84.8°`，手动速度峰值 `10.0°/s`，全部未越界；
  - `check_lock.py` & `check_tele.py`：点选 `0xB7`、框选 `0xB8`、自主识别 `0x3F`、自动锁定 `0x5F`、取消锁定 `0x8E`、电锁 `0xE9` 与长焦原生锁定及自动切广角均通过；
  - `run_los25.sh`：`100/100` 稳态 `TRACK`，内部 `|yaw_los|` 峰值 `26.08°/s`，标准帧按协议限幅 `20.00°/s`，最大失调角 `0.15°`。
