# 几何、运动学与模型生成规范

本规范约定两轴导引头与捷联导引头的 3D 几何来源、坐标运动链、质量惯量计算、SDF 生成与近景预览世界要求。

---

## 1. 外观来源与隔离原则

1. **禁止静默默认外观**：仅在用户明确指定外观来源后生成模型与网格。可选来源包括：
   - **两轴双镜头外观**：复制 `models/gimbals/aisheng-d75/cad/` 与 `models/gimbals/aisheng-d75/meshes/`（9 个 `.dae` 网格），并按 `models/gimbals/aisheng-d75/tools/generate_model.py` 在球头前下方保留纯视觉无碰撞第二镜圈（`tele_lens_barrel_visual` + `tele_lens_window_visual`）；
   - **两轴单镜头外观**：同样复制 `models/gimbals/aisheng-d75/cad/` 与 `models/gimbals/aisheng-d75/meshes/`，在 `tools/generate_model.py` 中裁剪掉球头下方的第二镜圈（不调用 `add_tele_lens_visual`），仅保留主镜头；
   - **捷联固定光轴外观**：参考 `models/gimbals/jielian-A2416A/scripts/generate_model.py` 生成参数化圆柱（或用户指定的方体/组合）几何；
   - **自定义外观**：导入用户提供的新网格（`.dae`/`.stl`）或按用户显式给出的尺寸编写参数化视觉与碰撞几何。
2. **不缩放复制 CAD 网格**：当复制 `aisheng-d75` 网格（外径 Ø84 mm × 高 91 mm）用于标称包络不同的新产品时，保持原 CAD 网格与关节轴心不变，仅按 `mass_kg` 缩放质量与惯量，并在组件 `README.md` 记录产品标称尺寸与仿真包络的差异。
3. **只读复制与 SHA256 校验**：绝不修改源模型目录；两轴 `tools/generate_model.py` 启动时校验 `cad/properties.json` 中 `sha256` 映射与本目录文件一致。

---

## 2. 两轴导引头模型生成（实现基准：`aisheng-d75`）

完整参考实现：`models/gimbals/aisheng-d75/tools/generate_model.py` 与 `models/gimbals/aisheng-d75/parameters.json`。

### 2.1 运动链与前视安装

- 内部机械零位：光轴朝模型本地 `+Z`（吊舱自身“朝上”），避免机械零位处两轴奇异。
- 运动链：
  - 外轴 `yaw_joint`：绕本地 `+X` 转动，轴心取 `cad/properties.json` 中 `yaw_arm_link.origin_m`（`[0, 0, 0.056]`）；
  - 内轴 `pitch_joint`：绕随动 `-Y` 转动，轴心取 `camera_link.origin_m`（`[0.015, 0, 0.056]`）；
  - 旋转矩阵与视线向量：
    ```text
    R_mount_gimbal = Rx(yaw) Ry(-pitch)
    los_mount = (-sin(pitch), -sin(yaw)cos(pitch), cos(yaw)cos(pitch))
    ```
- **前视安装方式**：在预览世界或前视场景中将整机绕 Y 轴 `+90°`（`pitch = +pi/2`）安装，使本地 `+Z` 对准前视 `+X`。此时：
  - 内部机械 `0/0` 即前视正前方；
  - `yaw` 正值向右、`pitch` 正值向上，与常见协议框架角符号同号，可直接映射且前视无奇异。

### 2.2 质量分配与惯量缩放

两轴模型的 `base_link`、`yaw_arm_link`、`camera_link` 质量由总质量 `mass_kg` 按 `cad/properties.json` 中的 `volume_fraction` 分配（`mass_distribution = "uniform_effective_density_over_cad_solids"`），各 link 惯量张量为：

```python
I_ij = link_mass * group["unit_mass_inertia_m2"][i][j]
```

### 2.3 双镜头 vs 单镜头裁剪（保留主镜头分支）

- **双镜头（参考 `aisheng-d75`）**：
  - `parameters.json` 同时包含 `camera`（主/广角）与 `tele_camera`（长焦）；
  - `camera_link` 上调用 `add_tele_lens_visual(cam_link)` 添加无碰撞、无质量的 `tele_lens_barrel_visual` 与 `tele_lens_window_visual`；
  - 生成两个 `<sensor type="camera">`：`camera`（`<prefix>/camera`）与 `camera_tele`（`<prefix>/camera_tele`），`sensor_rpy_rad = [0, -pi/2, 0]`。
- **单镜头（模型与实现均基于 `aisheng-d75` 裁剪长焦镜头）**：
  - `parameters.json` 只保留主镜头 `camera`，**填入新单镜头实际的分辨率、帧率与 `hfov_deg`**，移除 `tele_camera`；
  - `tools/generate_model.py` **不调用** `add_tele_lens_visual`，不在 `camera_link` 下生成 `camera_tele` 传感器；
  - 控制器 SDF 插件标签仅配置主相机参数与 `<prefix>/camera` 话题，不配置 `tele_image_topic`。

---

## 3. 捷联导引头模型生成（实现基准：`jielian-A2416A`）

完整参考实现：`models/gimbals/jielian-A2416A/scripts/generate_model.py` 与 `models/gimbals/jielian-A2416A/parameters.ini`。

### 3.1 单 Link 无关节结构

- 模型仅包含唯一 `<link name="seeker_link">`，**不包含任何 `<joint>`**。
- 圆柱占位体惯量（直径 $D$、半径 $r = D/2$、高 $h$、质量 $m$）：
  - $I_{xx} = I_{yy} = \frac{1}{12} m (3r^2 + h^2)$
  - $I_{zz} = \frac{1}{2} m r^2$
- 相机光轴沿本地 `+Z`（传感器 `<pose>` 绕 Y 轴 `-pi/2` 使 Gazebo 相机 `+X` 视线对齐本地 `+Z`），前端可附加无碰撞镜头窗口视觉用于辨识朝向。

### 3.2 光学内参严格一致性校验

捷联生成器从 `parameters.ini` 的 `[optics]` 读取 `width_px`、`height_px`、`hfov_deg`、`vfov_deg`、`fx_px`、`fy_px`、`cx_px`、`cy_px`，必须校验：

```python
expected_fx = width_px / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
expected_fy = height_px / (2.0 * math.tan(math.radians(vfov_deg) / 2.0))
assert abs(fx_px - expected_fx) <= 1e-6
assert abs(fy_px - expected_fy) <= 1e-6
```

并在 SDF `<sensor type="camera"><camera><lens><intrinsics>` 中显式写入 `fx`、`fy`、`cx`、`cy`、`s=0`，同时把相同数值传入捷联 C++ 投影插件，保证渲染画面与真值投影像素坐标严格对齐。

---

## 4. 预览世界与场景人工验证要素

无论两轴（`tests/preview.world.sdf`）还是捷联（`worlds/preview.sdf`），生成脚本均须确定性输出以下要素：

1. **显著无碰撞定位标志**：
   - 模型名 `<SEEKER_UPPER>_LOCATION_MARKER`，静态实体（`<static>true</static>`），位于导引头左前方近处，采用高对比度橙色箭头指向导引头中心；
   - **严禁包含 `<collision>` 标签**，防止遮挡视线或影响物理碰撞。
2. **浏览相机近景配置**：
   - `<gui><plugin filename="MinimalScene"><camera_clip><near>0.005</near>`；
   - 预览启动脚本通过服务将浏览灵敏度设为 `0.1`：
     ```bash
     gz service --service /gui/camera/view_control/sensitivity \
       --reqtype gz.msgs.Double --reptype gz.msgs.Boolean \
       --timeout 2000 --req 'data: 0.1'
     ```
3. **测试目标与外部观察相机**：
   - 导引头安装在固定台座上（两轴整机绕 Y+90° 前视；捷联按安装朝向放置）；
   - 前方布置带中心红十字的彩色靶墙与已登记的真值目标飞机夹具（如 `target_aircraft`、`target_aircraft_2` 等）；
   - 放置静态外部观察相机（话题 `/<model_name>/overview`）用于自动抓取外形与转动评审图。
