# 自定义 3D 模型目录 (`public/models/`)

将导出的 `.glb` 模型放入本目录后，刷新页面即可**自动热替换**默认参数化模型（未放置时自动使用内置高精参数化模型，不会报错）：

- `agv.glb`：自定义小车与机械臂装配体模型
- `arena.glb`：自定义赛场环境模型

> 也支持直接将本地 `.glb` 文件拖拽到浏览器 3D 视口，或点击右侧折叠面板中的「导入小车 .glb / 导入场地 .glb」按钮即时加载。

## 推荐节点命名规范（自动识别绑定）

加载 `agv.glb` 时，系统会自动扫描 GLTF 节点树并模糊匹配以下关键字（不区分大小写），也可在右侧面板手工下拉绑定、调整旋转轴（X/Y/Z）、正反号（±1）、零点偏置与缩放比例（如 STEP/SolidWorks 导出为毫米单位时将缩放设为 `0.001`）：

| 逻辑关节 | 推荐节点名称关键字 | 运动说明 |
| --- | --- | --- |
| 整车底盘 | `Chassis` / `BaseLink` / `Car` | 随 `(X, Y, θ)` 平移旋转 |
| 机械臂底座 | `Base` / `Turret` / `Yaw` / `J1` | 绕竖直轴旋转（初始 `0°`，正值逆时针） |
| 机械臂大臂 | `Bigarm` / `Big_Arm` / `LowerArm` / `J2` | 俯仰（初始 `90°`，前伸减小） |
| 机械臂小臂 | `Smallarm` / `Small_Arm` / `UpperArm` / `J3` | 俯仰（初始 `0°`） |
| 左夹爪指 | `Gripper_L` / `Grip_L` / `Finger_L` | `mcd_g=1` 闭合，`0` 张开 |
| 右夹爪指 | `Gripper_R` / `Grip_R` / `Finger_R` | `mcd_g=1` 闭合，`0` 张开 |

## 从 SolidWorks / STEP (`.stp`) 导出 `.glb` 建议
1. 用 Blender（或 FreeCAD -> Blender）导入 `.stp` 装配体；
2. 将底盘、底座、大臂、小臂、左右夹爪分别归组（Empty/Collection）并把各关节原点（Origin）对齐到对应转轴中心；
3. 导出为 `glTF Binary (.glb)`，勾选 `+Y Up` 与 `Apply Modifiers`，保存为 `public/models/agv.glb`。
