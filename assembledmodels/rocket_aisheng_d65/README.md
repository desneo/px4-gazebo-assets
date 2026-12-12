# 火箭穿越机与顶部 aisheng-d65 导引头装配

`rocket_aisheng_d65` 是独立装配模型：590 mm 火箭穿越机顶部安装 `aisheng-d65`（`ASD-2-065-DD0`）双可见光两轴导引头。导引头以**底座平面朝下**坐在机头顶部替换切口，底环水平，零位光轴朝机体 `+Z`；框架角范围 **方位 `±110°`、俯仰 `-85°～+25°`**（悬停时 `pitch = -85°` 仅高于水平面 `5°`）。本装配同时提供静态造型模型和带 PX4 动力接口、真实两轴关节与双相机的动态装配，全部工具链与配置与仓库内其他导引头装配完全独立。

## 当前状态

- 由 `models/vehicles/rocket_racing_quad` 与 `models/gimbals/aisheng-d65` 的原生资产独立组合，基础模型均未修改；
- 火箭总长保持 `590 mm`；导引头底环安装面 `z = 289 mm`（过渡肩部起点 `z = 277 mm`），导引头高 `91 mm`，组合最高点 `z = 380 mm`；
- 导引头保留广角主镜圈与下方无碰撞长焦第二镜圈；底环 `Ø84 mm`、球头 `Ø48 mm`、机身最大 `Ø90 mm`；
- 静态 `model.sdf` 含 `26` 个 visual、无碰撞体、无关节、无插件；机身裁切网格保存在 `meshes/fuselage_cut.stl`；
- 动态装配总质量 `5.00 kg`（`4.76 kg` 机身 + `0.24 kg` 导引头），独立 PX4 airframe **`4027`**；固定 `pod_mount_joint` 连接 `base_link` 与 `mount_link`，保留两轴真实 `revolute` 关节，控制器插件为 `gz-aisheng-d65-controller`（`aisheng_d65::GimbalController`）并显式设置 `mount_dynamic=true`；
- 动态话题默认 `/rocket_aisheng_d65/{command,telemetry,command_result,image,image_tele}`，支持 `--topic-prefix /uav_<id>/pod` 按多机场景覆盖。

完整验证数据见 [装配验证](docs/validation.md)。

## 预览图

![整机静态预览](docs/preview.png)

![导引头近景](docs/closeup.png)

导引头旁高对比度橙色箭头为 `ROCKET_AISHENG_D65_LOCATION_MARKER`，无碰撞体。

## 静态预览

在仓库根目录执行：

```bash
# 整机预览
sh assembledmodels/rocket_aisheng_d65/tests/run.sh overall

# 导引头近景预览
sh assembledmodels/rocket_aisheng_d65/tests/run.sh close

# 指定大角度 yaw/pitch 姿态预览（仅静态视觉，yaw ±110°、pitch -85°～+25°）
sh assembledmodels/rocket_aisheng_d65/tests/run.sh close 100 -85
```

整机实体 `ROCKET_AISHENG_D65` 位于 `(0, 0, 0.225) m`，尾端离地 `15 mm`；安装面世界 `z = 0.514 m`、最高点 `z = 0.605 m`。浏览相机近裁剪 `0.005 m`、鼠标灵敏度 `0.1`；近景缩放请将鼠标放在实体表面，并用右键缓慢拖动微调。

## 动态装配与飞行验收

生成动态装配与 PX4 运行配置（输出至 `runtime/`，不提交入库）：

```bash
.venv-linux/bin/python assembledmodels/rocket_aisheng_d65/tools/generate_dynamic_model.py \
  --output-dir assembledmodels/rocket_aisheng_d65/runtime/rocket_aisheng_d65
```

生成目录包含 `model.sdf`、`model.config`、`parameters.json`、`manifest.json`、`px4/4027_gz_rocket_aisheng_d65`、测试世界和全部引用网格。

执行完整 PX4 SITL 飞行与导引头姿态稳定性验收：

```bash
bash assembledmodels/rocket_aisheng_d65/tests/run_flight_check.sh headless
```

重新生成静态模型与执行装配单元测试：

```bash
.venv-linux/bin/python assembledmodels/rocket_aisheng_d65/tools/generate_model.py
.venv-linux/bin/python -m unittest discover -s assembledmodels/rocket_aisheng_d65/tests -p 'test_*.py' -v
```

## 文件

- `model.sdf`、`model.config`、`meshes/fuselage_cut.stl`：生成的静态装配模型与闭合机身裁切网格；
- `parameters.json`：静态造型、动态 airframe `4027`、话题前缀、PX4 参数与稳定性门限配置；
- `tools/generate_model.py`、`tools/pod_kinematics.py`、`tools/render_views.py`：静态装配生成、运动链解析与离线渲染工具；
- `tools/generate_dynamic_model.py`、`tools/analyze_flight_stability.py`、`tools/capture_gimbal_telemetry.py`：动态装配生成、ULog 稳定性分析与导引头姿态遥测采集工具；
- `tests/run.sh`、`tests/run_flight_check.sh`、`tests/test_appearance.py`、`tests/test_dynamic_model.py`：预览入口、完整 PX4 飞行验收入口与装配单元测试；
- `tests/results/flight_result.json.gz`、`tests/results/flight_stability.json`：当前完整飞行与稳定性归档。
