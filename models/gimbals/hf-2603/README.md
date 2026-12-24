# HF-2603 两轴可见光导引头仿真组件

`hf-2603` 为完全独立自包含的单可见光两轴导引头组件，面向末端导引拦截仿真。

## 核心规格与当前状态

- **外形与尺寸**：按《结构尺寸图.jpg》与《产品规格.jpg》参数化建模，外径 `Ø60 mm`、外露总高 `100 mm`（含底部 `8 mm` 法兰环、`R35 mm` 半透明球形光学整流罩及内部可动两轴镜头组件），总质量 `0.35 kg`。
- **安装与运动学**：零位光轴沿本体 `+Z`（头朝上竖直安装），外轴 `yaw_joint` 绕 `+X`、内轴 `pitch_joint` 绕 `-Y`，机械限位 `yaw ±13°`、`pitch ±13°`，最大转速 `30°/s`，最大角加速度 `160°/s²`。
- **光学与真值跟踪**：单可见光相机，协议坐标系 `2448×2048`、仿真传感器等比例 `1224×1024 @ 25 Hz`、`hfov = 10.0°`；`sim_truth` 作用/识别距离门限 `500 m`，暂失保持 `2.5 s`。
- **协议与网关**：32 字节固定二进制帧（帧头 `0x55 0xAA 0x55`、小端、50 Hz），SITL 中将 RS422 映射为 TCP 服务端（默认 `0.0.0.0:8001`）；当前开放控制字 `0x00 / 0x01 / 0x02 / 0x19 / 0x20 / 0x25`，上电默认开启识别（`Bit2=1`）。详细报文见 [协议说明](docs/protocol.md)。
- **视频与地面站**：强制 NVIDIA NVENC/NVDEC H.264 硬件编解码 RTSP（`rtsp://127.0.0.1:8554/hf_2603_1`，严禁软件回退），编码前叠加 HF-2603 OSD；地面站支持独立 JSON（HF-2603 原生遥测字段，默认 `127.0.0.1:9100`）与原始 32 字节二进制（默认 `127.0.0.1:9000`）双路外发，默认均关闭。

## 构建、预览与启动

```bash
# 重新生成参数化网格、model.sdf 与预览/动态跟踪世界
python3 models/gimbals/hf-2603/tools/generate_model.py

# 编译独立 C++ 插件并运行 CTest
cmake -S models/gimbals/hf-2603/controller -B models/gimbals/hf-2603/controller/build -DBUILD_TESTING=ON
cmake --build models/gimbals/hf-2603/controller/build -j"$(nproc)"
ctest --test-dir models/gimbals/hf-2603/controller/build --output-on-failure

# 启动头朝上竖直放置的 Gazebo 预览世界
bash models/gimbals/hf-2603/tests/run_preview.sh

# 启动地面站 / 停止地面站
bash models/gimbals/hf-2603/ground_station/run.sh
bash models/gimbals/hf-2603/ground_station/stop.sh
```

### 近景人工验证说明

- 预览世界中导引头实体名为 `HF_2603`，旁设无碰撞橙色箭头标志 `HF_2603_LOCATION_MARKER`。
- 浏览相机近裁剪面已设为 `0.005 m`（独立于导引头相机参数），启动脚本自动将鼠标灵敏度设为 `0.1`：
  ```bash
  gz service --service /gui/camera/view_control/sensitivity \
    --reqtype gz.msgs.Double --reptype gz.msgs.Boolean \
    --timeout 2000 --req 'data: 0.1'
  ```
- 近景检查厘米级整流罩与内部镜头时，请将鼠标悬停在实体表面，并使用右键缓慢拖动微调缩放。
