---
name: create-seeker
description: >-
  参考仓库内经过实际开发验证的 aisheng-d75（两轴实现与模型基准，单光型号基于 aisheng-d75 裁剪长焦镜头）
  与 jielian-A2416A（捷联实现与模型基准），根据外部输入的报文协议（docx/pdf/txt/字节帧表）、
  捷联或两轴机构形式、单/双镜头与规格参数以及用户显式指定的模型外观，在 models/gimbals/
  下创建完整的导引头 Gazebo 仿真组件，并支持按需生成 assembledmodels/ 载机装配。
  当用户要求新建、定制或接入一款导引头或光电吊舱模型时使用本 Skill。
---

# 导引头仿真组件创建指南（`create-seeker`）

本 Skill 用于在本仓库中创建完整的导引头基础仿真组件（`models/gimbals/<seeker-dir>/`）及可选载机装配（`assembledmodels/rocket_<seeker_name>/`）。所有工程实现与参考模型均严格锚定仓库内**经过实际开发与回环验证**的两套标杆资产（`aisheng-d75` 与 `jielian-A2416A`），不引用其他未纳入标杆的模型。

## 1. 核心基线与仓库红线

1. **两套唯一已验证工程与模型基线**：
   - **两轴导引头基线**：统一参考 `models/gimbals/aisheng-d75/`（装配参考 `assembledmodels/rocket_aisheng_d75/`）。
     - **两轴双镜头**：模型外观与软件实现均沿用 `aisheng-d75`（复制 `aisheng-d75` 的 CAD 网格 + 球头前下方无碰撞第二镜圈 `tele_lens_*_visual` + `camera` / `camera_tele` 双传感器 + 镜头切换与框超阈值自动切广角）。
     - **两轴单镜头**：模型外观与软件实现**同样基于 `aisheng-d75`，从中裁剪掉附加的长焦镜头分支**——即复制 `aisheng-d75` 的 CAD 网格但移除球头下方第二镜圈 `tele_lens_*_visual`，保留主镜头（原广角 `camera` 传感器与主视频/跟踪链路，填入新单镜头的实际光学参数），移除 `tele_camera` / `camera_tele`、双镜头翻转指令、框超阈值自动切镜逻辑及地面站广角/长焦切换按钮。
   - **捷联导引头基线**：统一参考 `models/gimbals/jielian-A2416A/`（装配参考 `assembledmodels/rocket_jielian_a2416a/`）。单一刚性 `seeker_link`，无机械框架与活动关节，50 Hz 真值三维包围盒投影与失调角输出，地面站不含任何云台角度/角速度控件。
2. **模型外观显式确认硬门禁（强制必停）**：
   - **禁止静默默认任何外观方案**。若用户未显式说明新导引头的外观来源（明确指定参考 `aisheng-d75`［双光保留双镜圈、单光裁剪长焦镜圈］、参考 `jielian-A2416A`，或明确给出自定义几何尺寸 / 新 CAD 网格），必须在规格确认环节先询问用户，未获明确答复前不得调用脚手架或编写模型生成器。
   - 当用户选择参考 `aisheng-d75` 的 CAD 网格（包络约 Ø84×91 mm）而外部产品规格书的标称包络不同（如 Ø75×84.5 mm 或 Ø65 mm 级）时，须向用户确认保持原复制 CAD 网格尺寸不作几何缩放，并在组件 `README.md` 记录标称值与仿真包络差异。
3. **基础资产只读隔离与新旧型号完全解耦**：
   - 严禁修改 `models/gimbals/` 或 `models/vehicles/` 下任何已有基础模型的文件。若确实发现基础模型缺陷或能力缺口，必须按根目录 `AGENTS.md` 先列明缺口、原因、涉及文件与影响范围并取得显式授权。
   - **默认完全自包含解耦**：新建型号的几何网格、C++ 控制器、Python 协议/网关/地面站、载机装配及 02 场景分支必须与参考基线完全分离。所需公共 C++ 算子复制到本组件 `controller/vendor/` 独立维护，使用独立命名空间、独立 Gazebo 插件注册名（`<model_name>::GimbalController` / `<model_name>::StrapdownController`）与 `CXX_VISIBILITY_PRESET hidden`，**禁止跨型号相对路径源码引用**，确保后续修改任一型号不影响其他型号。
4. **协议传输与链路格式边界**：
   - **地面站 ↔ 导引头网关固定使用二进制帧**：控制指令与遥测回传严格按外部厂商报文协议的二进制字节帧收发（**不使用 JSON 文本控制导引头**）；内部仅在“网关 ↔ Gazebo C++ 插件”之间使用 Gazebo Transport JSON 话题解耦物理仿真与厂商协议。
   - **SITL 优先默认使用 TCP**：地面站连接导引头网关默认优先采用 **TCP**（网关作为 TCP 服务端监听，参考 `aisheng-d75` 流式切帧解析）。当外部产品规格书定义的是**串口（RS232/RS422/UART）**或未指定网络层时，SITL 仿真中统一将串口字节流映射为 **TCP 字节流**并保持原二进制帧格式不变；仅当真实设备明确走 UDP 或用户显式指定时才采用 UDP（参考 `jielian-A2416A` 单客户端会话模式）。
5. **硬件视频与近景人工验证硬约束**：
   - 视频编解码启动前必须检查 NVIDIA GStreamer 硬件元素（NVENC `nvcudah264enc`/`nvautogpuh264enc`/`nvh264enc` 与 NVDEC `nvh264dec`），不可用时明确输出前置条件诊断并退出，**严禁回退 `x264enc` / `avdec_h264` 软件编解码**。
   - 预览世界必须随生成脚本保存鲜明且**无碰撞体**的定位标志 `<SEEKER_UPPER>_LOCATION_MARKER`（橙色箭头指向导引头），浏览相机初始近裁剪设为 `0.005 m`、鼠标灵敏度设为 `0.1`，并在组件 `README.md` 说明近景缩放操作与灵敏度服务调用方式。
6. **文档当前状态原则**：
   - 所有代码注释与文档只描述当前实际生效的设计与状态，不得写入 AI 修改历史，也不得使用临时开发阶段编号作为字段或说明。

---

## 2. 标准创建工作流

### 步骤一：外部协议与规格资料提取

当用户提供 `.docx`、`.pdf`、`.txt`、图片或对话参数时：

1. 运行文档提取脚本将外部文档转为保留完整表格的 Markdown：
   ```bash
   python3 .agents/skills/create-seeker/scripts/extract_doc_spec.py <文档路径1> [文档路径2 ...]
   ```
2. 若输入包含外形装配图（`.jpg`/`.png`）或带矢量图的 `.pdf`，配合 `read_file` 工具直接检视版面与坐标示意。
3. **同系列衍生型号自动差量比对**：若新导引头基于仓库已有基线做衍生（如相近口径或改限位版本），先自动对协议文档做 SHA256/逐字节表比对，并逐字段对比基线 `parameters.json`/`parameters.ini` 的机械限位、转速、光学内参、质量与包络，在确认单中直接给出《与基线型号差异对照表》。
4. 对照 [外部规格提取与确认清单](./references/spec-intake-checklist.md) 梳理全部输入字段、默认值及潜在冲突点（如机械限速 vs 协议字段限幅、像素坐标原点、不支持硬件指令的拒绝策略）。

### 步骤二：人工规格与外观确认门禁（单轮决策必停点）

在生成任何模型目录或业务代码前，按 [外部规格提取与确认清单](./references/spec-intake-checklist.md) 中的标准模板向用户输出 **《导引头规格与协议确认单》**（附推荐默认项），一次性取得以下 5 项显式确认；获批后连续自主推进全部实现、编译、单元测试、契约校验与实机/隔离验收，仅在需修改基础模型或推送远程仓库时暂停确认：

1. **组件命名、解耦策略与交付范围**：目录名 `models/gimbals/<dir-name>/`、模型实体名 `<model_name>`、默认完全解耦策略、是否同步创建 `assembledmodels/rocket_<model_name>/` 载机装配（及 PX4 airframe 编号），以及**是否同步集成到同级 `../PX4-Autopilot` 02 场景（含 `--simulink` CJ 运行时）**。
2. **机构形式与光学路数**：捷联固定光轴 / 两轴机械云台；单路可见光 / 广角+长焦双路可见光；分辨率、帧率、视场角（`hfov` / `vfov`）及发现/跟踪距离上限。
3. **模型外观方案（必选确认）**：明确参考 `aisheng-d75`（双光保留双镜圈，单光基于 `aisheng-d75` 裁剪长焦镜圈）、参考 `jielian-A2416A` 参数化圆柱几何，或采用用户指定的新几何/CAD 网格；确认标称包络与复制网格差异记录方式。
4. **报文协议与传输会话**：
   - 传输方式：SITL 中默认并优先选用 **TCP 服务端流式推送**（参考 `aisheng-d75`；若原协议为串口 RS232/RS422/UART，仿真中统一映射为 TCP 字节流）；仅在用户显式指定时选用 **UDP 单客户端心跳会话 2 s 超时**（参考 `jielian-A2416A`）。默认监听端口与遥测频率（如 100 Hz）；
   - 控制帧与遥测帧：地面站与网关之间固定收发**二进制帧**；确认帧头、固定字节长度、字节序、校验算法、各字段比例尺与限幅范围、已实现命令码列表及未实现命令处理方式（置零/显式拒绝）。
5. **视频与地面站外发**：RTSP 端口与挂载路径；地面站右上角 JSON 外发（`[forward]` 默认 `127.0.0.1:9100`）的目标字段表与原始二进制复检外发（`[binary_forward]` 默认 `127.0.0.1:9000`）。

### 步骤三：目录骨架与参数真源初始化

取得用户确认后，运行脚手架脚本创建组件目录、参数真源（两轴生成 `parameters.json`，捷联生成 `parameters.ini`）并只读复制所选参考外观的 CAD/网格资产：

```bash
python3 .agents/skills/create-seeker/scripts/scaffold_seeker.py \
  --dir-name <dir-name> \
  --model-name <model_name> \
  --arch <two-axis|strapdown> \
  --optics <single|dual> \
  --transport <tcp|udp> \  # 默认优先 tcp（含串口协议映射）
  --appearance-ref <aisheng-d75|jielian-A2416A|custom> \
  --control-port 8001 \
  --rtsp-port 8554
```

> 说明：`--appearance-ref` 为强制参数，缺失时脚本会拒绝执行。脚本完成后将自动写入 `.source_baseline.json` 记录参考源资产的 SHA256 基线，后续编辑不得将该临时基线或缓存之外的无关产物污染到源模型。

### 步骤四：组件核心模块实现

根据确认的分支按需读取以下专题规范（无需一次全部加载，只读当前任务涉及的文档）：

1. **几何、运动学与 SDF 生成器**：阅读 [几何、运动学与模型生成规范](./references/kinematics-and-geometry.md)
   - 两轴编写 `tools/generate_model.py`（从 `parameters.json` 生成 `model.sdf`、`model.config`、`tests/preview.world.sdf` 及动态目标验收世界；单镜头跳过 `add_tele_lens_visual` 与 `camera_tele`）。
   - 捷联编写 `scripts/generate_model.py`（从 `parameters.ini` 生成单一 `seeker_link` 的 `model.sdf`、`model.config` 与 `worlds/preview.sdf`，严格校验 `fx/fy` 与视场角一致）。
2. **C++ Gazebo 插件与真值跟踪**：阅读 [控制器插件与真值跟踪规范](./references/controller-and-tracking.md)
   - 两轴基于 `aisheng-d75/controller/` 构建独立库 `gz-<dir-name>-controller`（单镜头仅保留主 `camera` 订阅与跟踪，移除长焦切换和 `lens_switch` 自动切镜）。
   - 捷联基于 `jielian-A2416A/src/` 构建独立库（50 Hz 飞机实体包围盒 8 角点投影、距离门限、4 目标槽排序、光标与波门控制、`TEMP_LOST` 2.5 s 重捕状态机）。
3. **报文协议编解码与网关**：阅读 [二进制协议与网关实现规范](./references/protocol-and-gateway.md)
   - 将外部报文协议实现为纯函数编解码模块（`common/protocol.py` 或 `protocol/codec.py`），覆盖帧头、长度、大小端、校验和、比例量化与限幅。
   - 网关按确认的传输层选择 `aisheng-d75` 的 TCP 流式重同步模板或 `jielian-A2416A` 的 UDP 单客户端 2 s 会话模板，对接插件内部 Gazebo JSON 话题。
4. **NVENC RTSP 视频与中文地面站**：阅读 [硬件视频链路与地面站规范](./references/video-and-ground-station.md)
   - 实现 NVENC/NVDEC 硬件预检、编码前 OSD 叠加（检测红框、锁定白十字框、消隐模式）与固定 RTSP URL 推流。
   - 实现配套中文地面站（两轴保留摇杆/指定角/单轴归零/电锁，单镜头去掉广角/长焦按钮；捷联移除全部云台角度与摇杆控件）、独立的 JSON + 原始二进制双路有界队列转发、`ground_station/run.sh`（自动选用 `.venv-linux` 并支持 `--selftest` / `--snapshot`）以及基于进程身份核验的安全 `ground_station/stop.sh`。

### 步骤五：可选载机装配与 PX4 02 场景联合集成

1. **载机装配**：若用户确认交付范围包含载机装配（如安装至 `rocket_racing_quad`），阅读 [载机静态与动态装配规范](./references/vehicle-assembly.md)：
   - 两轴装配参考 `assembledmodels/rocket_aisheng_d75/`（机身裁切、顶部安装或指定安装姿态、`pod_mount_joint` + 真实两轴关节 + `mount_dynamic=true`、单/双相机话题、PX4 airframe 派生与飞行稳定性检查）。
   - 捷联装配参考 `assembledmodels/rocket_jielian_a2416a/`（机头替换静态预览、唯一固定 `seeker_mount_joint`、质量叠加与 `MPC_THR_HOVER` / 名义重心 / `CA_ROTOR*` / `EKF2_*` 派生、飞行与 50 Hz 跟踪联合验收）。
2. **PX4 02 场景与 `--simulink`（CJ）集成**：若用户确认同步接入同级 `../PX4-Autopilot` 02 场景，阅读 [PX4 02 场景与 CJ 运行时集成规范](./references/px4-scenario02-integration.md)，完成 02 场景独立分支、CJ 运行时、单测/GUI 测试及文档同步。

### 步骤六：分层测试、契约校验与实机闭环验收

1. **编译与单元测试**：构建 C++ 插件并运行 `ctest`，执行 Python 单元测试（覆盖协议黄金帧、坏包与校验错误、会话超时/粘包重同步、命令去重、像素换算、地面站 UI 与进程停止隔离）。
2. **静态交付契约与零跨引用校验**：
   ```bash
   python3 .agents/skills/create-seeker/scripts/validate_seeker_deliverables.py \
     --model-dir models/gimbals/<dir-name> \
     --arch <two-axis|strapdown> \
     --optics <single|dual> \
     [--assembly-dir assembledmodels/rocket_<model_name>]
   ```
3. **Gazebo + 网关 + 视频 + 地面站回环验收（允许自行重启本机 SITL）**：
   - 验收脚本（如 `check_limits.py`、`check_los25.py`、`run_los25.sh`）支持通过参数/环境变量覆盖控制端口与话题前缀，并在 `try/finally` 中回收临时启动的 headless `gz sim` 进程。
   - 若本机已有旧 SITL 占用端口或实例，验收阶段**可直接执行对应 `stop.sh` 停止并自行重启 SITL 进行验证**（单体独立测试亦可使用隔离端口组 + 独立 `GZ_PARTITION` 加速并行验证）；若网关日志出现外部局域网客户端持续抢占 TCP 控制端口，立即识别并提示用户。
   - 运行 `bash models/gimbals/<dir-name>/ground_station/run.sh --selftest 5` 及限幅/锁定/动态跟踪回环脚本；若接入 02 场景，按 [PX4 02 场景与 CJ 运行时集成规范](./references/px4-scenario02-integration.md) 执行实机 `start.sh` → `test_gimbal_interfaces.py` → 限幅/PX4 遥测核验 → `stop.sh` 回收检查。若环境缺少可用 NVIDIA GPU/NVCODEC，如实记录视频链路为硬件前置条件未满足，绝不改为软件编解码掩盖。
4. **文档同步**：完善组件 `README.md`、`docs/`（协议与验收说明），并按仓库规则同步更新根目录 `README.md` 的目录结构与使用状态说明。
