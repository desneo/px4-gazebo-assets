# 火箭穿越机与顶部 HF-2603 两轴导引头装配

`rocket_hf_2603` 为独立载机装配模型：在 590 mm 火箭穿越机（`models/vehicles/rocket_racing_quad`）机头顶部以**头朝上竖直方式**安装 `models/gimbals/hf-2603` 单可见光两轴导引头（底座平面水平朝下，零位光轴沿机体 `+Z` 竖直向上）。静态外形与安装姿态已获人工确认。

## 当前状态

- 保持整机总长 **590 mm**（机尾 `z = -210 mm`，整流罩顶点 `z = +380 mm`）；机身过渡肩部从 `z = +250 mm`（`D ≈ 63.3 mm`）平滑收口至安装面 `z = +280 mm`（`Ø60 mm`）。
- 静态 `model.sdf` 不含碰撞体、关节与控制插件；机身裁切网格保存在 `meshes/fuselage_cut.stl`。
- 动态装配总质量 **5.11 kg**（原机 `4.76 kg` + `hf-2603` `0.35 kg`，不扣除裁切机头质量），PX4 airframe 编号 **4028**；通过固定 `pod_mount_joint` 安装，保留真实两轴关节（`yaw/pitch ±13°`、`30°/s`），显式设置 `mount_dynamic=true` 与 `truth_max_range_m=500`。
- 动态话题默认 `/rocket_hf_2603/{command,telemetry,command_result,image}`；02 场景生成时覆盖为 `/uav_<id>/pod/*`。
- 原火箭机与其他基础模型零修改。

## 预览图

![整机静态预览](docs/preview.png)

![导引头近景](docs/closeup.png)

导引头旁橙色箭头为 `ROCKET_HF_2603_LOCATION_MARKER`（无碰撞体）。

## 静态预览

```bash
# 整机静态预览
sh assembledmodels/rocket_hf_2603/tests/run.sh overall

# 导引头近景预览（可传入 yaw pitch 检查 ±13° 内部镜头转动）
sh assembledmodels/rocket_hf_2603/tests/run.sh close
sh assembledmodels/rocket_hf_2603/tests/run.sh close 13 -13
```

- 实体名称：`ROCKET_HF_2603`；定位标志：`ROCKET_HF_2603_LOCATION_MARKER`。
- 浏览相机近裁剪 `0.005 m`，启动脚本自动设置鼠标灵敏度 `0.1`；近景缩放请将鼠标置于实体表面并使用右键缓慢拖动微调。

## 动态装配与 02 场景

```bash
# 生成动态装配与 PX4 airframe 4028（输出至 runtime/，不提交入库）
python3 assembledmodels/rocket_hf_2603/tools/generate_dynamic_model.py \
  --output-dir assembledmodels/rocket_hf_2603/runtime/rocket_hf_2603

# 单元测试
python3 -m unittest discover -s assembledmodels/rocket_hf_2603/tests -p 'test_*.py' -v

# 在 ../PX4-Autopilot 启动 02 场景（含独立 hf2603_udp_bridge 发布 dyt_hf2603_telemetry）
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_hf_2603 --offline
```

02 场景中首机控制/遥测使用 TCP `8001`（32 字节二进制帧，50 Hz 推流），共享 RTSP 端口 `8554`（路径 `/hf_2603_<id>`），PX4 侧由独立模块 `hf2603_udp_bridge` 监听 UDP `9000 + i - 1` 并发布 `dyt_hf2603_telemetry`；地面站同时支持原生 JSON（`9100 + i - 1`）与 32B 原始帧（`9000 + i - 1`）双路外发。
