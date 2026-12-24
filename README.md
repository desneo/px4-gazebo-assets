# px4-gazebo-assets

用于 PX4 + Gazebo 的仿真资产仓库，管理基础模型、装配模型、完整环境和仿真实验。相机及其参数直接维护在对应云台模型中。

## 目录结构

```text
px4-gazebo-assets/
├── README.md                  # 仓库用途、目录归属规则和使用方法
├── AGENTS.md                  # AI 工作规则与硬规则
├── .agents/skills/            # 仓库级 AI Skill（含 create-seeker 导引头创建工作流）
├── models/                    # 可复用的基础模型
│   ├── vehicles/              # 无人机本体，包含机载传感器参数
│   │   ├── rocket_racing_quad/ # 流线型火箭机身高速穿越机，含网格、生成脚本与自验证
│   │   ├── xiaomotuo/         # 小摩托：平滑三角翼外观、两叶尾桨、起落架通用固定翼
│   │   └── xiaobianfu/        # 小蝙蝠：白绿飞翼、手抛起飞、机腹着陆固定翼
│   ├── gimbals/               # 云台，包含相机、控制器及其参数
│   │   ├── aisheng-d65/       # 艾晟D65独立双光两轴导引头（方位±110°、俯仰-85°～+25°）、自包含C++插件、TCP网关、NVENC/NVDEC视频和地面站
│   │   ├── aisheng-d75/       # 艾晟D75双光两轴导引头（方位±60°、俯仰-80°～+30°）、TCP网关、视频和地面站
│   │   ├── hf-2603/           # HF-2603单可见光两轴导引头（Ø60×100 mm、方位/俯仰±13°、500 m真值跟踪、32B二进制TCP网关与地面站）
│   │   ├── two_axis_pod/      # 两轴立装吊舱，含飞机检测、自动锁定、控制、网关和地面站
│   │   ├── jielian-A2416A/    # A2416A固定光轴捷联导引头、协议网关、硬件视频和地面站
│   │   ├── zhongke-d80/       # 中科D80独立两轴云台，含二进制UDP网关、地面站与INI参数
│   │   └── three_axis_pod/
│   │       ├── controller/    # 专用 C++ 控制插件、网关、工具和单元测试
│   │       ├── ground_station/ # 吊舱配套地面站
│   │       ├── scripts/       # 组件启动、停止和配置
│   │       ├── tests/         # 组件自测与演示世界
│   │       └── docs/          # 组件功能、接口与验证说明
│   ├── mounts/                # 独立安装座、支架
│   └── props/                 # 建筑、树木、障碍物与静态美术展示
│       └── delta_wing_display/ # 小摩托外观所用的平滑三角翼独立美术展示
├── assembledmodels/           # 由基础 model 组合的复杂模型
│   ├── rocket_two_axis_pod/   # 590 mm 火箭机与顶部两轴吊舱的造型与动态装配
│   ├── rocket_aisheng_d65/    # 590 mm 火箭机与顶部艾晟D65导引头的独立静态与动态装配（airframe 4027）
│   ├── rocket_aisheng_d75/    # 590 mm 火箭机与顶部艾晟导引头的静态与动态装配
│   ├── rocket_hf_2603/        # 590 mm 火箭机与顶部头朝上竖直安装 HF-2603 两轴导引头的独立装配（airframe 4028）
│   ├── rocket_jielian_a2416a/ # 590 mm 火箭机与固定A2416A捷联导引头装配
│   └── rocket_zhongke_d80/    # 590 mm 火箭机与顶部水平中科D80的独立装配
├── assemblies/                # 已有固定支架三轴吊舱装配
├── worlds/                    # 静态环境定义、专用资源和说明
└── scenarios/                 # 大型综合测试场景的配置、启动和辅助脚本(组件自己用的测试跟model放一起)
    ├── geographic_two_axis_pod/ # 完整地理背景中的两轴立装部件测试
    ├── geographic_rocket_two_axis_pod/ # 火箭机机载两轴吊舱的往返飞行与空中目标跟踪
    ├── rocket_speed_comparison/ # 当前单机与组合体的最高稳定平飞速度对照
    └── common/                # 多个场景共用的辅助脚本
```

## 文件归属规则

- 基础模型按类别放入 `models/`，每个模型使用独立目录，其网格、材质、纹理和专用说明随模型保存。
- 多个 model 组合完成的新增复杂模型放入 `assembledmodels/`，每个装配模型使用独立目录；已有固定支架三轴吊舱保留在 `assemblies/three_axis_pod_stand/`。
- 可复用的静态环境使用独立的 `worlds/<环境名称>/` 目录，静态环境定义保存为 `world.sdf`，环境专用的网格、纹理等资源放入该目录下的 `assets/`，环境专用的原生 GUI 插件源码放入该目录下的 `gui/`，参数、数据来源和使用方法维护在该目录的 `README.md` 中。
- `scenarios/` 只放置大型综合测试场景，每个场景使用独立的 `scenarios/<场景名称>/` 目录，其 `README.md` 明确描述使用哪个 world。实验专用配置、启动和辅助脚本按需放入该目录；环境自身的内容归属对应的 world。
- 场景可以使用 `run.sh` 作为启动入口；需要配置文件时，由对应脚本读取。自定义配置文件不视为 PX4 或 Gazebo 原生支持的格式。
- 组件的使用说明、启动脚本、配置、自测试和小型演示世界均随对应模型保存，不单独放入 `scenarios/`。组件专用控制插件与网关放入模型的 `controller/`，配套地面站放入 `ground_station/`，使用脚本放入 `scripts/`，组件自测和演示世界放入 `tests/`，功能与验证说明放入 `docs/`。
- 三轴吊舱归入 `models/gimbals/three_axis_pod/`，吊舱与其内置云台一一对应，地面站是该组件的一部分。固定支架与吊舱的组合模型归入 `assemblies/three_axis_pod_stand/`。
- 两轴立装吊舱归入 `models/gimbals/two_axis_pod/`，模型、专用控制器、网关、地面站、生成工具与立装演示均随组件保存。该组件的机械角定义与三轴公共姿态协议不同。
- 多个场景共用的辅助脚本放入 `scenarios/common/`。
- 仓库级 AI Skill 放入 `.agents/skills/<skill-name>/`；其中 `create-seeker` 以经过实际开发验证的 `aisheng-d75`（两轴基准，单光型号基于 `aisheng-d75` 裁剪长焦镜头）和 `jielian-A2416A`（捷联基准）为模板，辅助基于外部协议与规格参数新建导引头组件。
- 目录与文件使用有意义的英文名称。目录结构和归属规则统一维护在本文件中，模型或场景的专用说明维护在各自目录中。

## 使用状态

仓库包含静态真实地理背景环境、四旋翼火箭穿越机、小摩托与小蝙蝠固定翼模型，以及两轴立装吊舱、固定支架三轴吊舱、演示世界、控制插件、网络网关和地面站。

固定翼资产优先基于 PX4 已有 `advanced_plane` 模型修改，分别维护几何、质量、动力、气动与机体配置。小摩托整机总长 3.3 m、翼展 2.5 m、总质量 50 kg，目标最大可持续平飞空速 200 km/h；小蝙蝠整机总长 0.40 m、翼展 1 m、总质量 1 kg，目标最大可持续平飞空速 100 km/h。两款不考虑电池容量限制，估计参数与实际验证结果随模型记录。模型和运行入口见[小摩托说明](models/vehicles/xiaomotuo/README.md)与[小蝙蝠说明](models/vehicles/xiaobianfu/README.md)。

两款外形均已在 Gazebo 中获人工确认。小摩托采用平滑融合三角翼美术外观，动力学与碰撞使用独立的通用仿真近似；纯视觉资源另提供[静态展示入口](models/props/delta_wing_display/README.md)。两款均通过当前无风平面测试世界的自动起飞、连续 30 仿真秒最大油门平飞、自动着陆和停稳停机验收；测试设置、当前配置指纹与实际数据见[小摩托验证说明](models/vehicles/xiaomotuo/docs/validation.md)和[小蝙蝠验证说明](models/vehicles/xiaobianfu/docs/validation.md)。

- 环境：`worlds/geo_32_217857_119_105878/world.sdf`，以 WGS84 坐标 `(32.21785737811048, 119.1058778440883)` 为中心，提供包含半径 5 km 区域的真实高程、地表影像和静态天空；配套 GUI 插件提供“回到地图中心”按钮，构建和安装方法见环境说明。
- 启动：在仓库根目录运行 `gz sim -r worlds/geo_32_217857_119_105878/world.sdf`。运行条件、数据来源和精度限制见 [环境说明](worlds/geo_32_217857_119_105878/README.md)。
- 场景：运行 `bash scenarios/geographic_camera/run.sh --gui`，使用上述真实地理 world 的运行副本验证立装/悬挂三轴吊舱、移动小车跟踪、NVENC 视频与 2 秒实体遮挡重捕获；不启动 PX4。目标、遮挡操作及安装方向见[场景说明](scenarios/geographic_camera/README.md)。
- 三轴吊舱：见 [组件说明](models/gimbals/three_axis_pod/README.md)和[使用说明](models/gimbals/three_axis_pod/scripts/README.md)；功能、协议和当前限制见 [系统说明](models/gimbals/three_axis_pod/docs/system.md)，自验证结果见 [验证说明](models/gimbals/three_axis_pod/docs/validation.md)。
- 两轴地理测试：运行 `bash scenarios/geographic_two_axis_pod/run.sh --gui`，在完整地理环境中测试标准立装两轴吊舱、三个飞机夹具、多目标检测、自动锁定、动态目标跟踪、实体遮挡与 UDP/RTSP 地面站；不加载载机或 PX4，见[测试场景说明](scenarios/geographic_two_axis_pod/README.md)。
- 火箭机机载两轴场景：`scenarios/geographic_rocket_two_axis_pod/`保留完整地理world、PX4往返飞行和空中纹理靶标入口。当前590 mm、5.00 kg组合采用水平外轴+X、随动内轴−Y和协议v8，固定名义重心与CA/EKF位置由原生资产派生。已有归档覆盖80 m高度、15 m/s设定速度的两次完整往返及落地停机、70秒机载图像跟踪和RTSP身份/帧号绑定；对应归档配置另已通过200/300 km/h完整飞行检查，见[场景说明](scenarios/geographic_rocket_two_axis_pod/README.md)与[验证状态](scenarios/geographic_rocket_two_axis_pod/docs/validation.md)。
- 火箭机速度对照：`scenarios/rocket_speed_comparison/`保留80 m高度、连续10 s最高稳定速度比较入口。当前单机4.76 kg、组合5.00 kg，组件自验证参考点已统一为各自固定零关节名义重心；该速度场景尚未复测，不沿用不同配置的归档结论，见[场景说明](scenarios/rocket_speed_comparison/README.md)与[验证状态](scenarios/rocket_speed_comparison/docs/validation.md)。
- 两轴立装吊舱：见[组件说明](models/gimbals/two_axis_pod/README.md)、[安装与运动学](models/gimbals/two_axis_pod/docs/mounting.md)和[验证说明](models/gimbals/two_axis_pod/docs/validation.md)。Ø84 mm 底部圆环与地面平行，导引头整体向上高 91 mm。外轴绕水平 +X 转动，范围 ±60°；内轴绕随动 −Y 转动，范围 −80°～+30°。原始零位光轴朝安装 +Z，负内轴角转向安装 +X，运动链为 `Rx(yaw) Ry(-pitch)`，控制协议为 v8 / `motion_head_joint_right_positive`。圆环、外罩和轴承座固定，两轴相交于球心；精确几何源及关节定义随组件保存在 `cad/`。组件使用单类 YOLO11 飞机模型和多目标轨迹确认；自动锁定选择画面中心最近的已确认飞机，手动框选绑定框内飞机。默认 `sim_truth` 后端在锁定后持续投影同一实体，目标在视野内即保持有效，并显示四边各扩展5 px的绿色跟踪框；显式配置 `tracking_backend=csrt` 才使用CSRT。关闭视觉、检测、自动锁定和手动框选互斥。视频强制硬件编解码，Linux 地面站使用 NVDEC，Windows 地面站显式请求并校验 D3D11 硬件解码，不可用时均直接报错。网关支持多机共用 RTSP 8554，按 `/two_axis_pod_<aircraft_id>` 路径末尾的飞机 ID 区分；网关与地面站配置相同 ID，默认 1。地面站提供16字段艾晟 JSON 发送，其中`gate_x/gate_y`为原图左上原点、右/下为正的跟踪框中心整数像素坐标，`tracking_gate_w/tracking_gate_h`为最终跟踪框像素宽高，`gyro_*_rate` 为机械关节相对转速，`*_los_rate` 为目标相对载机固定名义重心的 NED 方位角/仰角变化率（右正/上正），角度导数无效时外发0/0。Windows 专用入口使用隔离 Python 虚拟环境，安装与启动见[地面站说明](models/gimbals/two_axis_pod/ground_station/README.md#windows-专用版本)。
- 艾晟D65（aisheng-d65）导引头：完全独立自包含的双可见光两轴导引头组件（方位 `±110°`、俯仰 `-85°～+25°`、最大转速 `60°/s`），含本地内聚 C++ 插件 `aisheng_d65::GimbalController`、45/104 字节二进制 TCP 网关（50 Hz 状态上报，厂家确认）、强制 NVIDIA NVENC/NVDEC 硬件编解码 RTSP 视频（`/aisheng_d65_1`）与中文地面站；地面站通过 `bash models/gimbals/aisheng-d65/ground_station/run.sh` 启动，完整演示与验收数据见[组件说明](models/gimbals/aisheng-d65/README.md)。
- 艾晟D75（aisheng-d75）导引头：双可见光两轴导引头组件（方位 `±60°`、俯仰 `-80°～+30°`），45/104 字节二进制 TCP 网关（50 Hz 状态上报，厂家确认）；地面站通过 `bash models/gimbals/aisheng-d75/ground_station/run.sh` 启动，自动使用仓库 `.venv-linux`，加 `--help` 查看参数；完整演示与接口见[组件说明](models/gimbals/aisheng-d75/README.md)。
- HF-2603（hf-2603）导引头：完全独立自包含的单可见光两轴导引头组件（`Ø60×100 mm` + `R35` 半透明整流罩、方位/俯仰 `±13°`、最大转速 `30°/s`、`500 m` 作用距离门限），含本地自包含 C++ 插件 `hf_2603::GimbalController`、32 字节二进制 TCP 网关（帧头 `0x55 0xAA 0x55`、50 Hz 推流，开放 `0x00/0x01/0x02/0x19/0x20/0x25`，上电默认识别开启）、强制 NVIDIA NVENC/NVDEC H.264 RTSP（`/hf_2603_1`）与中文地面站（支持 HF-2603 原生 JSON `9100` 与 32B 原始帧 `9000` 双路独立转发）；入口与协议见[组件说明](models/gimbals/hf-2603/README.md)与[协议说明](models/gimbals/hf-2603/docs/protocol.md)。
- 中科D80云台：独立前视两轴仿真、手动/回零、真值指点与自动锁定，控制和遥测使用中科16/32字节二进制UDP；参数、启动入口及当前验收状态见[组件说明](models/gimbals/zhongke-d80/README.md)。
- A2416A捷联导引头：固定光轴单可见光组件，无机械框架与活动关节；提供50 Hz飞机真值检测/跟踪、45/104字节二进制TCP协议、50 Hz状态上报遥测（厂家确认）、NVIDIA H.264 RTSP和无云台角控件的配套地面站。规格、入口和硬件前置条件见[组件说明](models/gimbals/jielian-A2416A/README.md)与[开发规格](models/gimbals/jielian-A2416A/docs/development-spec.md)。
- 火箭穿越机：见[模型说明](models/vehicles/rocket_racing_quad/README.md)与[测试说明](models/vehicles/rocket_racing_quad/tests/README.md)。当前平底、四主翼与四小尾翼外形高0.590 m，整机质量4.76 kg、固定名义重心z=+0.030 m，外形已获人工确认。PX4限制为水平加速度15 m/s²、向上12 m/s²、向下6 m/s²，自动/最大jerk为30/40 m/s³；飞行验收采用8 s速度设定爬升。当前配置已通过30 s悬停、200 km/h连续30.000 s巡航、300 km/h连续10.000 s冲刺及落地停机，采用固定名义重心Gazebo真值；质量/惯性几何核验表明数学可行，未作实物标定。原始记录和15项源指纹见[验证结果](models/vehicles/rocket_racing_quad/docs/validation.md)。
- 火箭机与顶部两轴吊舱：`assembledmodels/rocket_two_axis_pod/`静态装配高590 mm，吊舱安装面z=0.289 m、肩部起点z=0.277 m、最高点z=+0.380 m，静态SDF含24个visual、无碰撞体，组合外形待人工确认。动态组合质量5.00 kg，固定零关节名义重心 `(-0.000176261396,-3.426e-9,0.044398504845) m` FLU，CA/EKF派生与真值测量支持已实现，继承相同加速度、jerk和8 s速度设定爬升配置；归档中49项源指纹的5.00 kg组合已通过30 s悬停、200 km/h连续30.000 s巡航、300 km/h连续10.016 s冲刺及落地停机；入口与结果见[装配说明](assembledmodels/rocket_two_axis_pod/README.md)。
- 火箭机与顶部艾晟D65导引头装配：`assembledmodels/rocket_aisheng_d65/` 为完全独立装配，590 mm 火箭机顶部以底座平面安装 `aisheng-d65` 导引头（安装面 `z=0.289 m`、最高点 `z=0.380 m`，静态模型含 26 个 visual、无碰撞体/关节/插件）。动态装配质量 `5.00 kg`、独立 PX4 airframe `4027`、双相机、真实两轴关节（`yaw ±110°`、`pitch -85°～+25°`）与 `mount_dynamic=true`，默认话题 `/rocket_aisheng_d65/*`，支持 `--topic-prefix /uav_<id>/pod`；完整 PX4 SITL 飞行（悬停、200 km/h 30 s 巡航、300 km/h 10 s 冲刺、降落上锁及 100 Hz 导引头 LOS 稳定性 P95 `0.65 px`）已通过验收，入口与归档见[装配说明](assembledmodels/rocket_aisheng_d65/README.md)与[验证说明](assembledmodels/rocket_aisheng_d65/docs/validation.md)。
- 火箭机与顶部艾晟导引头装配：`assembledmodels/rocket_aisheng_d75/`为独立装配，590 mm火箭机顶部以底座平面安装aisheng-d75导引头，安装面z=0.289 m、最高点z=0.380 m。静态模型含26个visual、无碰撞体、无关节/插件；动态装配质量5.00 kg、PX4 airframe 4024、双相机、真实两轴关节和`mount_dynamic=true`，默认话题`/rocket_aisheng_d75/*`，02场景可生成`/uav_<id>/pod/*`。原火箭机、两轴吊舱和导引头基础模型均未修改。入口与评审图见[装配说明](assembledmodels/rocket_aisheng_d75/README.md)。
- 火箭机与顶部 HF-2603 导引头装配：`assembledmodels/rocket_hf_2603/` 为完全独立装配，590 mm 火箭机顶部以头朝上竖直方式安装 `hf-2603` 两轴导引头（过渡肩部 `z=0.250～0.280 m`、安装面 `z=0.280 m`、最高点 `z=0.380 m`，静态外形已获人工确认）。动态装配总质量 `5.11 kg`、PX4 airframe `4028`、单可见光相机、真实两轴关节（`±13°`）与 `mount_dynamic=true`，默认话题 `/rocket_hf_2603/*`，02 场景接入独立 `hf2603_udp_bridge` 发布 `dyt_hf2603_telemetry` 并支持 `--simulink`（CJ）模式；入口与详情见[装配说明](assembledmodels/rocket_hf_2603/README.md)。
- 火箭机与A2416A捷联导引头装配：独立模型 `assembledmodels/rocket_jielian_a2416a/` 以固定关节把Ø60×60 mm占位导引头安装到机头，光轴和火箭轴线均为+Z，总长590 mm、总质量4.81 kg、PX4 airframe 4026；动态世界包含真实飞机目标夹具和完整飞行/跟踪联合验收入口。安装、生成和验收见[装配说明](assembledmodels/rocket_jielian_a2416a/README.md)。

- 火箭机与中科D80装配：独立模型 `assembledmodels/rocket_zhongke_d80/` 沿用两轴顶部安装面 z=0.289 m，底环水平、机械零位朝机体+Z；总质量按基础资产继承为4.955 kg，PX4 airframe 4025。中科控制/遥测使用独立16/32字节二进制UDP，02场景通过显式 `--aircraft-model rocket_zhongke_d80` 入口选择，原默认机型及两种旧入口保留。安装、运行和验收见[装配说明](assembledmodels/rocket_zhongke_d80/README.md)。

空目录中的 `.gitkeep` 用于让 Git 保存目录；添加实际文件后可以移除。

## 多机吊舱集成入口

每架飞机的吊舱使用独立控制/遥测端口和独立RTSP URL。RTSP服务端口统一共享8554，URL通过 `/<model_prefix>_<aircraft_id>` 路径后缀（例如 `/two_axis_pod_1`、`/aisheng_d75_1`、`/aisheng_d65_1`、`/hf_2603_1`、`/zhongke_d80_1`、`/jielian_a2416a_1`）区分不同飞机；控制端口由启动配置分别指定，不随飞机ID自动变化。网关和地面站须使用对应同一架飞机的ID、主机、控制端口和视频路径配置。

其他Agent集成前请阅读[逐机地址与端口对应表](scenarios/geographic_rocket_two_axis_pod/README.md#多机集成的地址与端口对应)及[网关共享RTSP说明](models/gimbals/two_axis_pod/controller/service/README.md#多机共享-rtsp)。组合场景当前仍使用单个PX4实例；多机接入还需分别配置Gazebo实体/话题、PX4实例、SYSID及MAVLink端口，不能只修改视频ID后双开现有启动器。

三轴吊舱的安装资料见[安装方式与对外角度约定](models/gimbals/three_axis_pod/docs/mounting.md)，其中附有可独立浏览的安装示意图。

两轴吊舱当前机械速度上限为每轴 ±20°/s，动态装配继承基础参数；该限速配置已通过组件物理验证、装配继承检查、整机飞行及快速机载目标跟踪复验，详见组件验证说明。

火箭基础模型另提供默认关闭的[实飞悬停振动实验配置](models/vehicles/rocket_racing_quad/docs/flight_vibration.md)，包含低频刚体外力/外力矩与旋翼转速相关的局部IMU谐波；仅显式启用时修改运行副本和采样链路，不改变原生资产入口。
