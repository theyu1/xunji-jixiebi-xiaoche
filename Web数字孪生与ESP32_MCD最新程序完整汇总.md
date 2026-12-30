# AGV 3D 数字孪生（Web Three.js + ESP32-S3 TCP Server + STM32 遥测 + NX MCD）全套程序与配置完整汇总

> 生成日期：2026-12-30  
> 本文档收录运行 **Web 3D 数字孪生（`web_twin`）**、**ESP32-S3 无线网关与 NX MCD TCP Server**、**STM32 20 Hz 遥测接口** 以及 **PC 端联调脚本** 所需的**全部完整源代码**（共 19 个文件），可直接按目录还原工程并编译运行。

---

## 一、工程目录结构与运行方式

### 1. 目录结构
```text
AGV_CP2_STLink/
├── web_twin/                         # Three.js Web 3D 数字孪生前端（Vite）
│   ├── package.json
│   ├── vite.config.js
│   ├── index.html
│   ├── public/models/
│   │   ├── agv.glb                   # 真实 CAD 导出的小车+机械臂 3D 模型
│   │   └── (arena.dxf)               # 可选：放入工程图 DXF 自动按 1:1 解析赛道
│   └── src/
│       ├── style.css
│       ├── main.js
│       ├── scene/
│       │   ├── arenaBuilder.js       # 场地、4 纯白中空矮桌、1:1 DXF 对齐赛道、后置翻转挡板门架、真实抓取
│       │   ├── agvBuilder.js         # 参数化备用小车与激光束
│       │   ├── glbLoader.js          # GLB 加载与 11 刚体组自动归类
│       │   └── dxfLoader.js          # 零依赖 ASCII DXF 解析器 (LINE/ARC/CIRCLE/LWPOLYLINE)
│       └── twin/
│           ├── twinRig.js            # 嵌套骨架、平行四连杆平移夹爪、麦轮滚转与轨迹尾迹
│           ├── espClient.js          # ESP32 20 Hz HTTP 遥测与遥控客户端
│           └── mockSimulator.js      # 本地全流程离线演示引擎 (通道① 8085mm)
├── Core/
│   ├── Inc/esp_link.h                # STM32 <-> ESP32 USART2 非阻塞通信头文件
│   └── Src/esp_link.c                # STM32 20 Hz 26 字段 $STAT,...# 遥测发送实现
├── tools/
│   └── mcd_tcp_test_server.py        # PC 端 28B 小端 TCP 验证脚本
└── ESP32/                            # ESP32-S3 PlatformIO 工程（独立目录）
    ├── platformio.ini
    └── src/
        ├── mcd_twin.h                # 通道① 8085mm 轨道位姿解算 + 28B 小端打包 (<7i)
        ├── main.cpp                  # SoftAP AGV-CTRL + HTTP 控制页 + TCP Server (192.168.4.1:5000)
        └── web_ui.h                  # 手机/电脑端无线控制与 MCD 监视网页
```

### 2. 快速启动与烧录命令
- **启动 Web 3D 数字孪生**：
  ```powershell
  cd F:\二级项目源码\AGV_CP2_STLink\AGV_CP2_STLink\web_twin
  npm install
  npm run dev     # 开发预览；npm run build 生产构建
  ```
- **编译并烧录 ESP32-S3（TCP Server 模式）**：
  ```powershell
  cd F:\二级项目源码\AGV_CP1_CP2_V4Native_StartFix2_CP1Diag_Original_Standalone\AGV_CP1_CP2_V4Native_StartFix2_CP1Diag\ESP32
  pio run -t upload
  ```
- **当前验证状态**：
  - `web_twin` (`npm run build`)：`✓ built in 1.88s`，0 错误；
  - `ESP32-S3` (`pio run`)：`[SUCCESS]`，`RAM 14.9% (48,960 B)`，`Flash 30.5% (1,018,228 B)`。

---

## 二、NX MCD 完整配置速查（直连 ESP32 TCP Server）

1. **连 Wi-Fi**：电脑连接热点 **`AGV-CTRL`**（密码 `12345678`），确认浏览器可打开 `http://192.168.4.1/`。
2. **外部信号配置（`主页 → 自动化 → 外部信号配置 → TCP/IP`）**：
   - **服务器 IP**：`192.168.4.1`
   - **服务器端口**：`5000`
   - **更新时间**：`0.020000` 秒（或 `0.05` 秒）
   - **字节序**：**小字节序（Little-Endian）**
   - **发送数据缓冲区大小**：**`28` 字节**（接收数据缓冲区填 `0`）

| 序号 | 外部信号名 | 数据类型 | 偏移量 (Byte) | MCD 内部信号 (输入 / `int`) | 物理含义与初值 |
| :---: | :--- | :---: | :---: | :--- | :--- |
| 1 | `Ext_Base` | `DInt` | `0` | `Sig_Base` | 底座角 (deg)，初值 `0`，正值逆时针 |
| 2 | `Ext_BigArm` | `DInt` | `4` | `Sig_BigArm` | 大臂角 (deg)，初值 `90` 竖直向上 |
| 3 | `Ext_SmallArm` | `DInt` | `8` | `Sig_SmallArm` | 小臂角 (deg)，初值 `0` 水平向前 |
| 4 | `Ext_Grip` | `DInt` | `12` | `Sig_Grip` | 夹爪开关：`0`=张开，`1`=夹紧 |
| 5 | `Ext_X` | `DInt` | `16` | `Sig_X` | 底盘世界坐标 X (mm)，`0 ~ 5800` |
| 6 | `Ext_Y` | `DInt` | `20` | `Sig_Y` | 底盘世界坐标 Y (mm)，`+1400 / 0 / -1400` |
| 7 | `Ext_Theta` | `DInt` | `24` | `Sig_Theta` | 底盘航向角 θ (deg)，`0°` 朝 `+X` 逆时针为正 |

3. **信号映射**：在 `主页 → 自动化 → 信号映射` 将 7 组 `Ext_*` 与 `Sig_*` 一一绑定（删除旧失效连接）。
4. **信号适配器**：在 `主页 → 自动化 → 信号适配器` 将 7 个 `Sig_*` 绑定到各位置控制 `目标位置`：
   - `PC_X.Position = Sig_X`，`PC_Y.Position = Sig_Y`，`PC_Theta.Position = Sig_Theta`
   - `PC_Base.Position = Sig_Base`，`PC_BigArm.Position = Sig_BigArm - 90`（按初态调整），`PC_SmallArm.Position = Sig_SmallArm`
   - `PC_GripL.Position = if(Sig_Grip == 1, 20, 32)`，`PC_GripR.Position = if(Sig_Grip == 1, 20, 32)`

---

## 三、Web 3D 数字孪生（`web_twin`）全套完整源码

### 3.1 `web_twin/package.json`

```json
{
  "name": "agv-web-twin",
  "version": "1.0.0",
  "private": true,
  "type": "module",
  "scripts": {
    "dev": "vite",
    "build": "vite build",
    "preview": "vite preview --host 0.0.0.0 --port 4173"
  },
  "dependencies": {
    "three": "^0.172.0"
  },
  "devDependencies": {
    "vite": "^6.1.0"
  }
}
```

### 3.2 `web_twin/vite.config.js`

```javascript
import { defineConfig } from 'vite';

export default defineConfig({
  server: {
    host: '0.0.0.0',
    port: 5173,
    proxy: {
      '/api': {
        target: 'http://192.168.4.1',
        changeOrigin: true,
        timeout: 1500,
      },
    },
  },
});
```

### 3.3 `web_twin/index.html`

```html
<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>AGV 智慧物流 3D 数字孪生系统</title>
</head>
<body>
  <div id="viewport"></div>
  <div id="dropOverlay" class="drop-overlay">释放以导入 .glb 模型（名称含 arena 替换场地，否则替换小车）</div>

  <!-- 顶部工业大屏 HUD -->
  <header class="topbar">
    <div class="brand">
      <div class="brand-dot"></div>
      <div>
        <div class="brand-title">AGV 3D 数字孪生监控台</div>
        <div class="brand-sub">STM32F407 · ESP32-S3 · Three.js 60FPS</div>
      </div>
    </div>

    <div class="top-status">
      <div id="connPill" class="pill pill-mock"><span class="dot"></span><span id="connText">离线演示模式</span></div>
      <div class="state-chip">
        <span id="stateCode" class="state-code">#01</span>
        <span id="stateName" class="state-name">等待压起点黑框</span>
      </div>
    </div>

    <div class="top-actions">
      <div class="seg-group" title="数据源切换">
        <button id="btnModeMock" class="seg-btn active" type="button">离线演示</button>
        <button id="btnModeEsp" class="seg-btn" type="button">实车联机</button>
      </div>
      <div class="seg-group" title="快捷视角 (快捷键 1/2/3/4)">
        <button data-cam="top" class="seg-btn cam-btn" type="button">1 全景</button>
        <button data-cam="iso" class="seg-btn cam-btn active" type="button">2 大屏</button>
        <button data-cam="follow" class="seg-btn cam-btn" type="button">3 跟随</button>
        <button data-cam="arm" class="seg-btn cam-btn" type="button">4 机械臂</button>
      </div>
      <button id="btnToggleLabels" class="icon-btn" type="button" title="显示/隐藏地面站点标注">站点标注</button>
      <button id="btnToggleHud" class="icon-btn" type="button" title="折叠/展开侧栏">折叠面板</button>
    </div>
  </header>

  <!-- 左侧遥测浮层 -->
  <aside id="leftHud" class="hud-panel hud-left">
    <div class="panel-sec">
      <div class="sec-head">
        <span>实时遥测</span>
        <span id="hudCarTag" class="mini-badge c1">小车 1 · 上方产线</span>
      </div>
      <div class="kv-grid">
        <div class="kv">
          <div class="k">目标颜色</div>
          <div id="valColor" class="v">--</div>
        </div>
        <div class="kv">
          <div class="k">激光 / 闸杆</div>
          <div id="valGate" class="v">--</div>
        </div>
        <div class="kv">
          <div class="k">8路循迹</div>
          <div id="valLine" class="v">--</div>
        </div>
        <div class="kv">
          <div class="k">底盘编码器</div>
          <div id="valEnc" class="v">--</div>
        </div>
      </div>
    </div>

    <div class="panel-sec">
      <div class="sec-head"><span>CP2 视觉闭环对正</span><span id="valCp2Phase" class="muted">--</span></div>
      <div class="kv-grid">
        <div class="kv">
          <div class="k">工位 / 锚点</div>
          <div id="valSlot" class="v">--</div>
        </div>
        <div class="kv">
          <div class="k">偏航补偿</div>
          <div id="valYawComp" class="v">0.0°</div>
        </div>
        <div class="kv wide">
          <div class="k">位移 / 目标 cx</div>
          <div id="valAlign" class="v">0 mm | cx 0 / 360</div>
        </div>
      </div>
    </div>

    <div class="panel-sec">
      <div class="sec-head"><span>数字孪生 7 轴信号</span><span id="valFps" class="muted">60 FPS</span></div>
      <div class="kv-grid">
        <div class="kv wide">
          <div class="k">底盘位姿 (X / Y / θ)</div>
          <div id="valPose" class="v mono">X 0 | Y 1400 | θ 0°</div>
        </div>
        <div class="kv wide">
          <div class="k">机械臂 (Base / Big / Small / Grip)</div>
          <div id="valArm" class="v mono">B 0° | L 90° | S 0° | G 0</div>
        </div>
      </div>
      <div class="btn-row" style="margin-top:8px">
        <button id="btnClearTrail" class="btn-sm" type="button">清除轨迹尾迹</button>
        <button id="btnToggleArena" class="btn-sm" type="button">隐藏/显示默认场地</button>
      </div>
    </div>
  </aside>

  <!-- 右侧折叠控制栏 -->
  <aside id="rightHud" class="hud-panel hud-right">
    <!-- 离线演示控制 -->
    <div id="mockPanel" class="panel-sec">
      <div class="sec-head"><span>离线演示引擎 (Mock)</span><span class="mini-badge mock">本地模拟</span></div>
      <div class="btn-row">
        <button id="btnMockCar1" class="btn-sm active" type="button">小车 1</button>
        <button id="btnMockCar2" class="btn-sm" type="button">小车 2</button>
        <button id="btnMockRestart" class="btn-sm primary" type="button">重新跑图</button>
      </div>
      <div class="btn-row" style="margin-top:6px">
        <button data-color="1" class="btn-sm mock-col active" type="button">红块</button>
        <button data-color="2" class="btn-sm mock-col" type="button">绿块</button>
        <button data-color="3" class="btn-sm mock-col" type="button">蓝块</button>
      </div>
      <div class="btn-row" style="margin-top:6px">
        <button data-spd="0.5" class="btn-sm mock-spd" type="button">0.5x</button>
        <button data-spd="1" class="btn-sm mock-spd active" type="button">1x</button>
        <button data-spd="2" class="btn-sm mock-spd" type="button">2x</button>
        <button id="btnMockGate" class="btn-sm" type="button">闸杆：自动</button>
      </div>
    </div>

    <!-- 实车联机控制 -->
    <div id="espPanel" class="panel-sec">
      <div class="sec-head"><span>实车无线遥控 (ESP32)</span><span id="valRxCmds" class="muted">回执 0</span></div>
      <div class="input-row">
        <input id="inpEspUrl" type="text" value="" placeholder="留空走 Vite 代理 /api，或填 http://192.168.4.1" />
        <button id="btnApplyEsp" class="btn-sm primary" type="button">应用</button>
      </div>
      <div class="btn-row" style="margin-top:8px">
        <button id="btnCar1" class="btn-sm" type="button">小车 1</button>
        <button id="btnCar2" class="btn-sm" type="button">小车 2</button>
      </div>
      <button id="btnStart" class="btn-act btn-start" type="button">确认发车 (START)</button>
      <div class="btn-row" style="margin-top:6px">
        <button id="btnReset" class="btn-act btn-reset" type="button">复位重启 (双击)</button>
        <button id="btnEstop" class="btn-act btn-estop" type="button">紧急急停 (ESTOP)</button>
      </div>
    </div>

    <!-- 模型导入与标定 -->
    <div class="panel-sec">
      <div class="sec-head"><span>3D 模型导入与坐标标定</span><span id="modelTag" class="muted">参数化模型</span></div>
      <div class="btn-row">
        <button id="btnLoadAgv" class="btn-sm primary" type="button">导入小车 .glb</button>
        <button id="btnLoadArena" class="btn-sm" type="button">导入场地 .glb</button>
        <button id="btnResetModels" class="btn-sm" type="button">恢复默认</button>
      </div>
      <input id="fileAgv" type="file" accept=".glb,.gltf" hidden />
      <input id="fileArena" type="file" accept=".glb,.gltf" hidden />

      <details class="calib-details">
        <summary>坐标与缩放标定（自动保存）</summary>
        <div class="calib-grid">
          <label>X偏置(mm)<input id="calOx" type="number" step="10" value="0" /></label>
          <label>Y偏置(mm)<input id="calOy" type="number" step="10" value="0" /></label>
          <label>θ偏置(°)<input id="calTh" type="number" step="5" value="0" /></label>
          <label>模型缩放<input id="calScale" type="number" step="0.001" value="1" /></label>
          <label>车体Y抬高(m)<input id="calLift" type="number" step="0.01" value="0" /></label>
          <label>车头朝向(°)<input id="calYawFix" type="number" step="90" value="0" /></label>
        </div>
        <div class="btn-row" style="margin-top:6px">
          <button id="btnScaleMm" class="btn-sm" type="button">mm→m (0.001)</button>
          <button id="btnCalReset" class="btn-sm" type="button">重置标定</button>
        </div>
      </details>

      <details id="jointDetails" class="calib-details" open>
        <summary>GLB 关节归组与铰链轴心 (Pivot)</summary>
        <div id="jointCounts" class="group-pills">当前为内置参数化小车</div>
        <div class="btn-row" style="margin-top:6px">
          <button id="btnToggleGizmo" class="btn-sm" type="button">显示铰链轴心 Gizmo</button>
        </div>
        <div id="pivotEditor" class="pivot-editor"></div>
      </details>

      <details class="calib-details" open>
        <summary>手动关节测试滑块</summary>
        <div class="btn-row" style="margin-top:6px">
          <button id="btnManualToggle" class="btn-sm" type="button">手动测试：关</button>
          <button id="btnManualHome" class="btn-sm primary" type="button">归位 (0, 90, 0)</button>
        </div>
        <div class="slider-list">
          <label>
            <span>底座 Base <b id="lblManBase">0°</b></span>
            <input id="sldBase" type="range" min="-120" max="120" step="1" value="0" />
          </label>
          <label>
            <span>大臂 Bigarm <b id="lblManBig">90°</b></span>
            <input id="sldBig" type="range" min="0" max="135" step="1" value="90" />
          </label>
          <label>
            <span>小臂 Smallarm <b id="lblManSmall">0°</b></span>
            <input id="sldSmall" type="range" min="-90" max="90" step="1" value="0" />
          </label>
          <div class="btn-row" style="margin-top:4px">
            <button id="btnManGripOpen" class="btn-sm active" type="button">夹爪张开 (0)</button>
            <button id="btnManGripClose" class="btn-sm" type="button">夹爪闭合 (1)</button>
          </div>
        </div>
      </details>
    </div>
  </aside>

  <div id="toast" class="toast"></div>
  <script type="module" src="/src/main.js"></script>
</body>
</html>
```

### 3.4 `web_twin/src/style.css`

```css
:root {
  --bg: #07111f;
  --panel: rgba(11, 22, 38, 0.84);
  --panel-border: rgba(56, 189, 248, 0.24);
  --card: rgba(15, 31, 54, 0.72);
  --text: #e2e8f0;
  --muted: #94a3b8;
  --accent: #38bdf8;
  --blue: #2563eb;
  --green: #10b981;
  --amber: #f59e0b;
  --red: #ef4444;
}

* {
  box-sizing: border-box;
  user-select: none;
}

html, body {
  margin: 0;
  padding: 0;
  width: 100%;
  height: 100%;
  overflow: hidden;
  background: var(--bg);
  color: var(--text);
  font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
}

#viewport {
  position: fixed;
  inset: 0;
  width: 100%;
  height: 100%;
}

.drop-overlay {
  position: fixed;
  inset: 0;
  display: none;
  align-items: center;
  justify-content: center;
  background: rgba(7, 17, 31, 0.78);
  border: 3px dashed var(--accent);
  color: #fff;
  font-size: 20px;
  font-weight: 700;
  z-index: 200;
  pointer-events: none;
}
.drop-overlay.show {
  display: flex;
}

/* 顶部栏 */
.topbar {
  position: fixed;
  top: 10px;
  left: 12px;
  right: 12px;
  z-index: 30;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 8px 14px;
  border-radius: 14px;
  background: var(--panel);
  border: 1px solid var(--panel-border);
  backdrop-filter: blur(10px);
  box-shadow: 0 8px 28px rgba(0, 0, 0, 0.35);
  flex-wrap: wrap;
}

.brand {
  display: flex;
  align-items: center;
  gap: 10px;
}
.brand-dot {
  width: 11px;
  height: 11px;
  border-radius: 50%;
  background: var(--accent);
  box-shadow: 0 0 12px var(--accent);
}
.brand-title {
  font-size: 15px;
  font-weight: 800;
  letter-spacing: 0.4px;
}
.brand-sub {
  font-size: 11px;
  color: var(--muted);
}

.top-status {
  display: flex;
  align-items: center;
  gap: 10px;
}

.pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 4px 10px;
  border-radius: 999px;
  font-size: 12px;
  font-weight: 700;
}
.pill .dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
}
.pill-on { background: rgba(16, 185, 129, 0.18); color: #6ee7b7; border: 1px solid rgba(16, 185, 129, 0.4); }
.pill-on .dot { background: var(--green); }
.pill-off { background: rgba(239, 68, 68, 0.18); color: #fca5a5; border: 1px solid rgba(239, 68, 68, 0.4); }
.pill-off .dot { background: var(--red); }
.pill-mock { background: rgba(56, 189, 248, 0.16); color: #7dd3fc; border: 1px solid rgba(56, 189, 248, 0.4); }
.pill-mock .dot { background: var(--accent); }

.state-chip {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 4px 11px;
  border-radius: 10px;
  background: rgba(15, 23, 42, 0.8);
  border: 1px solid rgba(148, 163, 184, 0.25);
}
.state-code {
  font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
  font-size: 12px;
  color: var(--accent);
  font-weight: 700;
}
.state-name {
  font-size: 13px;
  font-weight: 800;
}
.state-name.estop { color: #f87171; }

.top-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.seg-group {
  display: inline-flex;
  background: rgba(15, 23, 42, 0.8);
  border: 1px solid rgba(148, 163, 184, 0.22);
  border-radius: 9px;
  padding: 2px;
  gap: 2px;
}
.seg-btn, .icon-btn {
  border: none;
  background: transparent;
  color: var(--muted);
  font-size: 12px;
  font-weight: 700;
  padding: 5px 9px;
  border-radius: 7px;
  cursor: pointer;
  transition: all 0.15s ease;
}
.seg-btn:hover, .icon-btn:hover { color: #fff; background: rgba(56, 189, 248, 0.14); }
.seg-btn.active { background: var(--blue); color: #fff; }
.icon-btn {
  border: 1px solid rgba(148, 163, 184, 0.26);
  background: rgba(15, 23, 42, 0.72);
  color: var(--text);
}

/* 左右 HUD 面板 */
.hud-panel {
  position: fixed;
  top: 72px;
  bottom: 14px;
  z-index: 20;
  width: 304px;
  display: flex;
  flex-direction: column;
  gap: 10px;
  overflow-y: auto;
  pointer-events: auto;
  transition: transform 0.22s ease, opacity 0.22s ease;
}
.hud-left { left: 12px; }
.hud-right { right: 12px; width: 320px; }
.hud-panel.collapsed {
  opacity: 0;
  pointer-events: none;
}
.hud-left.collapsed { transform: translateX(-330px); }
.hud-right.collapsed { transform: translateX(350px); }

.panel-sec {
  background: var(--panel);
  border: 1px solid var(--panel-border);
  border-radius: 14px;
  padding: 12px;
  backdrop-filter: blur(10px);
  box-shadow: 0 8px 24px rgba(0, 0, 0, 0.3);
}
.sec-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 12px;
  font-weight: 800;
  color: #7dd3fc;
  letter-spacing: 0.3px;
  margin-bottom: 9px;
}

.mini-badge {
  font-size: 11px;
  font-weight: 700;
  padding: 2px 8px;
  border-radius: 999px;
}
.mini-badge.c1 { background: rgba(37, 99, 235, 0.28); color: #93c5fd; border: 1px solid rgba(59, 130, 246, 0.5); }
.mini-badge.c2 { background: rgba(16, 185, 129, 0.25); color: #6ee7b7; border: 1px solid rgba(16, 185, 129, 0.5); }
.mini-badge.mock { background: rgba(56, 189, 248, 0.2); color: #7dd3fc; }

.kv-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 7px;
}
.kv {
  background: var(--card);
  border: 1px solid rgba(148, 163, 184, 0.14);
  border-radius: 9px;
  padding: 7px 9px;
}
.kv.wide { grid-column: span 2; }
.kv .k { font-size: 11px; color: var(--muted); margin-bottom: 3px; }
.kv .v { font-size: 13px; font-weight: 800; display: flex; align-items: center; gap: 6px; }
.mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; font-size: 12px !important; }
.muted { color: var(--muted); font-weight: 600; }
.ok-txt { color: #34d399; }
.warn-txt { color: #fbbf24; }
.err-txt { color: #f87171; }
.c-dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }

/* 按钮与输入 */
.btn-row {
  display: flex;
  gap: 6px;
}
.btn-sm {
  flex: 1;
  border: 1px solid rgba(148, 163, 184, 0.25);
  background: rgba(15, 23, 42, 0.8);
  color: var(--text);
  font-size: 12px;
  font-weight: 700;
  padding: 7px 6px;
  border-radius: 8px;
  cursor: pointer;
  transition: all 0.14s ease;
}
.btn-sm:hover:not(:disabled) { border-color: var(--accent); color: #fff; }
.btn-sm.active { background: rgba(37, 99, 235, 0.35); border-color: #60a5fa; color: #fff; }
.btn-sm.primary { background: var(--blue); border-color: #3b82f6; color: #fff; }
.btn-sm:disabled { opacity: 0.45; cursor: not-allowed; }

.input-row {
  display: flex;
  gap: 6px;
}
.input-row input, .calib-grid input, .joint-row select, .joint-row input {
  background: rgba(2, 6, 23, 0.82);
  border: 1px solid rgba(148, 163, 184, 0.28);
  color: #fff;
  border-radius: 7px;
  padding: 6px 8px;
  font-size: 12px;
  user-select: text;
}
.input-row input { flex: 1; min-width: 0; }

.btn-act {
  width: 100%;
  border: none;
  border-radius: 10px;
  padding: 10px 8px;
  font-size: 13px;
  font-weight: 800;
  color: #fff;
  cursor: pointer;
  margin-top: 8px;
  transition: transform 0.08s ease, opacity 0.15s ease;
}
.btn-act:active:not(:disabled) { transform: scale(0.98); }
.btn-act:disabled { opacity: 0.45; cursor: not-allowed; }
.btn-start { background: linear-gradient(135deg, #10b981, #059669); }
.btn-reset { background: linear-gradient(135deg, #f59e0b, #d97706); margin-top: 0; }
.btn-reset.arming { background: linear-gradient(135deg, #ea580c, #c2410c); }
.btn-estop { background: linear-gradient(135deg, #ef4444, #b91c1c); margin-top: 0; }

/* 标定与节点绑定折叠 */
.calib-details {
  margin-top: 8px;
  background: rgba(15, 23, 42, 0.56);
  border: 1px solid rgba(148, 163, 184, 0.18);
  border-radius: 10px;
  padding: 7px 9px;
}
.calib-details summary {
  cursor: pointer;
  font-size: 12px;
  font-weight: 700;
  color: #cbd5e1;
}
.calib-grid {
  margin-top: 8px;
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
}
.calib-grid label {
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 11px;
  color: var(--muted);
}
.calib-grid input { width: 100%; }

.joint-list {
  margin-top: 8px;
  display: flex;
  flex-direction: column;
  gap: 7px;
}
.joint-row {
  background: rgba(2, 6, 23, 0.45);
  border: 1px solid rgba(148, 163, 184, 0.16);
  border-radius: 8px;
  padding: 6px;
}
.joint-row-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 11px;
  font-weight: 700;
  color: #93c5fd;
  margin-bottom: 5px;
}
.joint-row-grid {
  display: grid;
  grid-template-columns: 1fr 52px 52px 56px;
  gap: 4px;
}
.joint-row select, .joint-row input {
  width: 100%;
  padding: 4px 5px;
  font-size: 11px;
}

.group-pills {
  margin-top: 6px;
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
  font-size: 11px;
  color: var(--muted);
}
.group-pill {
  background: rgba(56, 189, 248, 0.14);
  border: 1px solid rgba(56, 189, 248, 0.3);
  color: #bae6fd;
  padding: 2px 7px;
  border-radius: 999px;
  font-weight: 700;
}

.pivot-editor {
  margin-top: 6px;
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.pivot-row {
  display: grid;
  grid-template-columns: 52px 1fr 1fr 1fr;
  gap: 4px;
  align-items: center;
  font-size: 11px;
}
.pivot-row span { color: #93c5fd; font-weight: 700; }
.pivot-row input {
  width: 100%;
  background: rgba(2, 6, 23, 0.82);
  border: 1px solid rgba(148, 163, 184, 0.25);
  color: #fff;
  border-radius: 6px;
  padding: 3px 5px;
  font-size: 11px;
  user-select: text;
}

.slider-list {
  margin-top: 8px;
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.slider-list label {
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 11px;
  color: var(--muted);
}
.slider-list label span {
  display: flex;
  justify-content: space-between;
}
.slider-list label b { color: #7dd3fc; }
.slider-list input[type="range"] {
  width: 100%;
  accent-color: #38bdf8;
}

.toast {
  position: fixed;
  left: 50%;
  bottom: 18px;
  transform: translateX(-50%);
  background: rgba(15, 23, 42, 0.94);
  border: 1px solid rgba(56, 189, 248, 0.4);
  color: #fff;
  padding: 8px 16px;
  border-radius: 999px;
  font-size: 13px;
  font-weight: 700;
  opacity: 0;
  pointer-events: none;
  transition: opacity 0.2s ease;
  z-index: 99;
}
.toast.show { opacity: 1; }

@media (max-width: 900px) {
  .hud-panel { width: 256px; }
  .hud-right { width: 266px; }
}
```

### 3.5 `web_twin/src/main.js`

```javascript
import './style.css';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';

import { buildArena } from './scene/arenaBuilder.js';
import { buildParametricAgv } from './scene/agvBuilder.js';
import { probeAndLoadGlb, loadGlbFromFile, classifyGlbMeshes, disposeObject3D } from './scene/glbLoader.js';
import { probeAndLoadDxf, loadDxfFromFile, buildDxfTrackGroup } from './scene/dxfLoader.js';
import { TwinRig } from './twin/twinRig.js';
import { EspClient } from './twin/espClient.js';
import { MockSimulator } from './twin/mockSimulator.js';

const STATE_MAP = {
  0: '开机初始化',
  1: '等待压起点黑框',
  2: '脱离起点框',
  3: '驶向CP1',
  4: 'CP1刹车',
  5: 'CP1转臂扫码',
  6: 'CP1扫码中',
  7: 'CP1底座回正',
  8: '离开CP1',
  9: 'CP1过90°弯',
  10: '驶向CP2',
  11: 'CP2刹车',
  12: 'CP2转臂取料',
  13: 'CP2视觉对正',
  14: 'CP2抓取中',
  15: '离开CP2',
  16: 'CP2驶向CP3',
  17: 'CP3刹车',
  18: '离开CP3',
  19: '通道①中间直道',
  20: 'CP3.5刹车',
  21: 'CP3.5切锁线',
  22: '驶向CP4放料',
  23: 'CP4刹车',
  24: 'CP4放料中',
  25: '离开CP4',
  26: '驶向终点停车位',
  27: '终点刹车',
  28: '任务完成',
  99: '紧急急停',
};

const COLOR_MAP = {
  1: { name: '红色 (1)', short: '红', hex: '#ef4444' },
  2: { name: '绿色 (2)', short: '绿', hex: '#10b981' },
  3: { name: '蓝色 (3)', short: '蓝', hex: '#3b82f6' },
};
const SLOT_MAP = { 1: 'S1(左)', 2: 'S2(中)', 3: 'S3(右)' };
const CP2_PHASE_MAP = { 1: '定工位', 2: '停稳采样', 3: '有界点动', 4: '已锁定' };

/* ======================== Three.js 场景初始化 ======================== */
const viewport = document.getElementById('viewport');
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x07111f);
scene.fog = new THREE.Fog(0x07111f, 12, 26);

const camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.05, 50);
camera.position.set(2.9, 5.2, 5.4);

const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.1;
viewport.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.485;
controls.minDistance = 0.5;
controls.maxDistance = 16;
controls.target.set(2.9, 0.1, 0);

/* 工业棚灯光 */
const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.9);
scene.add(hemi);

const dirLight = new THREE.DirectionalLight(0xffffff, 1.35);
dirLight.position.set(4.5, 8.5, 5.0);
dirLight.castShadow = true;
dirLight.shadow.mapSize.set(1024, 1024);
dirLight.shadow.camera.left = -5;
dirLight.shadow.camera.right = 5;
dirLight.shadow.camera.top = 4;
dirLight.shadow.camera.bottom = -4;
dirLight.shadow.camera.near = 1;
dirLight.shadow.camera.far = 20;
dirLight.shadow.bias = -0.0005;
scene.add(dirLight);

const rimLight = new THREE.DirectionalLight(0x38bdf8, 0.45);
rimLight.position.set(-4, 4, -5);
scene.add(rimLight);

/* 场地与小车 */
const arena = buildArena();
scene.add(arena.root);

const paramAgv = buildParametricAgv();
const twinRig = new TwinRig(scene, paramAgv);

let customArenaObj = null;

/* ======================== 数据源与模式 ======================== */
const espClient = new EspClient();
const mockSim = new MockSimulator();

let dataSource = 'mock'; /* 'mock' | 'esp' */
let latestTelemetry = mockSim.step(0.016);
let espNetOk = false;
let camMode = 'iso';

/* 手动关节测试状态 */
let manualTestOn = false;
const manualArm = { base: 0, big: 90, small: 0, grip: 0 };

/* Toast 提示 */
let toastTimer = null;
function showToast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.classList.add('show');
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove('show'), 1800);
}

/* ======================== 相机预设 ======================== */
function setCamMode(mode) {
  camMode = mode;
  document.querySelectorAll('.cam-btn').forEach((b) => {
    b.classList.toggle('active', b.dataset.cam === mode);
  });
  if (mode === 'top') {
    camera.position.set(2.9, 8.2, 0.01);
    controls.target.set(2.9, 0, 0);
  } else if (mode === 'iso') {
    camera.position.set(2.9, 4.9, 5.2);
    controls.target.set(2.9, 0.05, 0);
  }
}

const _carPos = new THREE.Vector3();
const _desiredPos = new THREE.Vector3();
const _desiredTgt = new THREE.Vector3();

function updateCameraFollow(dt) {
  if (camMode !== 'follow' && camMode !== 'arm') return;
  twinRig.getWorldPosition(_carPos);
  const yaw = twinRig.curYaw;
  const fwdX = Math.cos(yaw);
  const fwdZ = -Math.sin(yaw);

  if (camMode === 'follow') {
    _desiredPos.set(_carPos.x - fwdX * 1.35, 0.95, _carPos.z - fwdZ * 1.35);
    _desiredTgt.set(_carPos.x + fwdX * 0.25, 0.16, _carPos.z + fwdZ * 0.25);
  } else {
    /* 机械臂特写：位于车体斜上方近距离观察夹爪动作 */
    const sideX = -fwdZ;
    const sideZ = fwdX;
    _desiredPos.set(_carPos.x + sideX * 0.65 - fwdX * 0.35, 0.52, _carPos.z + sideZ * 0.65 - fwdZ * 0.35);
    _desiredTgt.set(_carPos.x, 0.20, _carPos.z);
  }
  const k = 1 - Math.exp(-6 * dt);
  camera.position.lerp(_desiredPos, k);
  controls.target.lerp(_desiredTgt, k);
}

/* ======================== 标定与 GLB 节点绑定 UI ======================== */
function syncCalibInputs() {
  const c = twinRig.calib;
  document.getElementById('calOx').value = c.originX;
  document.getElementById('calOy').value = c.originY;
  document.getElementById('calTh').value = c.thetaOff;
  document.getElementById('calScale').value = c.scale;
  document.getElementById('calLift').value = c.liftY;
  document.getElementById('calYawFix').value = c.yawFix;
}

function bindCalibEvents() {
  const map = [
    ['calOx', 'originX'],
    ['calOy', 'originY'],
    ['calTh', 'thetaOff'],
    ['calScale', 'scale'],
    ['calLift', 'liftY'],
    ['calYawFix', 'yawFix'],
  ];
  for (const [id, key] of map) {
    document.getElementById(id).addEventListener('input', (e) => {
      twinRig.calib[key] = parseFloat(e.target.value) || 0;
      twinRig.applyCustomTransform();
      twinRig.saveCalib();
    });
  }
  document.getElementById('btnScaleMm').addEventListener('click', () => {
    twinRig.calib.scale = 0.001;
    syncCalibInputs();
    twinRig.applyCustomTransform();
    twinRig.saveCalib();
    showToast('已将模型缩放设为 0.001 (mm→m)');
  });
  document.getElementById('btnCalReset').addEventListener('click', () => {
    twinRig.resetCalib();
    syncCalibInputs();
    if (twinRig.groupCounts) renderJointRigUI(twinRig.groupCounts);
    showToast('坐标与缩放标定已重置');
  });
}

function renderJointRigUI(counts) {
  const pillBox = document.getElementById('jointCounts');
  const pivotBox = document.getElementById('pivotEditor');
  if (!counts) {
    pillBox.innerHTML = '当前为内置参数化小车';
    pivotBox.innerHTML = '';
    return;
  }
  const names = [
    ['chassis', '底盘'],
    ['base', '底座'],
    ['bigarm', '大臂'],
    ['smallarm', '小臂'],
    ['wrist', '腕部'],
    ['gripperL', '左指'],
    ['gripperR', '右指'],
  ];
  pillBox.innerHTML = names
    .map(([k, label]) => `<span class="group-pill">${label} (${counts[k] || 0}件)</span>`)
    .join('');

  const pKeys = [
    ['base', 'Base'],
    ['bigarm', 'Big'],
    ['smallarm', 'Small'],
    ['wrist', 'Wrist'],
  ];
  pivotBox.innerHTML = '';
  for (const [k, label] of pKeys) {
    const [px, py, pz] = twinRig.calib.pivots[k];
    const row = document.createElement('div');
    row.className = 'pivot-row';
    row.innerHTML = `
      <span>${label}</span>
      <input type="number" step="0.002" value="${px.toFixed(3)}" data-pk="${k}" data-ax="0" title="X(m)" />
      <input type="number" step="0.002" value="${py.toFixed(3)}" data-pk="${k}" data-ax="1" title="Y(m)" />
      <input type="number" step="0.002" value="${pz.toFixed(3)}" data-pk="${k}" data-ax="2" title="Z(m)" />
    `;
    pivotBox.appendChild(row);
  }
  pivotBox.querySelectorAll('input').forEach((inp) => {
    inp.addEventListener('change', (e) => {
      const pk = e.target.dataset.pk;
      const ax = Number(e.target.dataset.ax);
      twinRig.calib.pivots[pk][ax] = parseFloat(e.target.value) || 0;
      twinRig.rebuildPivotPositions();
      twinRig.saveCalib();
    });
  });
}

function applyCustomAgv(glbScene, label) {
  const { groups, counts, totalMeshes } = classifyGlbMeshes(glbScene);
  twinRig.setCustomAgv(glbScene, groups, counts);
  renderJointRigUI(counts);
  document.getElementById('modelTag').textContent = label;
  document.getElementById('jointDetails').open = true;
  showToast(`已加载 ${label}（${totalMeshes} 网格已归组）`);
}

function applyCustomArena(glbScene, label) {
  if (customArenaObj) {
    scene.remove(customArenaObj);
    disposeObject3D(customArenaObj);
  }
  glbScene.traverse((o) => {
    if (o.isMesh) o.receiveShadow = true;
  });
  customArenaObj = glbScene;
  scene.add(customArenaObj);
  arena.root.visible = false;
  showToast(`已加载场地模型：${label}`);
}

/* ======================== HUD 刷新 ======================== */
function renderHud(d) {
  const isMock = dataSource === 'mock';
  const online = isMock ? true : !!d.online;

  const pill = document.getElementById('connPill');
  const connText = document.getElementById('connText');
  if (isMock) {
    pill.className = 'pill pill-mock';
    connText.textContent = '离线演示模式';
  } else if (online) {
    pill.className = 'pill pill-on';
    connText.textContent = `ESP32 在线 (${d.age_ms ?? 0}ms)`;
  } else {
    pill.className = 'pill pill-off';
    connText.textContent = espNetOk ? 'STM32 离线' : 'ESP32 未连接';
  }

  const st = Number(d.state ?? 0);
  document.getElementById('stateCode').textContent = `#${String(st).padStart(2, '0')}`;
  const stName = document.getElementById('stateName');
  stName.textContent = online ? (STATE_MAP[st] || `状态 ${st}`) : '等待连接...';
  stName.className = 'state-name' + (st === 99 ? ' estop' : '');

  const carBadge = document.getElementById('hudCarTag');
  carBadge.className = 'mini-badge ' + (d.car_mode === 2 ? 'c2' : 'c1');
  carBadge.textContent = d.car_mode === 2 ? '小车 2 · 下方产线' : '小车 1 · 上方产线';

  const cInfo = COLOR_MAP[d.target_color];
  document.getElementById('valColor').innerHTML = cInfo
    ? `<span class="c-dot" style="background:${cInfo.hex}"></span>${cInfo.name}`
    : '--';

  const gateEl = document.getElementById('valGate');
  if (!d.vl53_online) {
    gateEl.innerHTML = '<span class="err-txt">激光离线</span>';
  } else {
    const distTxt = d.vl53_mm >= 8000 ? '>1.8m' : `${d.vl53_mm}mm`;
    gateEl.innerHTML = d.gate_paused
      ? `<span class="warn-txt">停等 (${distTxt})</span>`
      : `<span class="ok-txt">通行 (${distTxt})</span>`;
  }

  document.getElementById('valLine').innerHTML = d.line_online
    ? '<span class="ok-txt">在线</span>' : '<span class="err-txt">离线</span>';
  document.getElementById('valEnc').innerHTML = d.enc_online
    ? '<span class="ok-txt">在线</span>' : '<span class="err-txt">离线</span>';
  document.getElementById('valRxCmds').textContent = `回执 ${d.rx_cmds ?? 0}`;

  document.getElementById('valCp2Phase').textContent = CP2_PHASE_MAP[d.cp2_phase] || '--';
  const sTxt = SLOT_MAP[d.cp2_slot] || '未定';
  const aInfo = COLOR_MAP[d.cp2_anchor];
  document.getElementById('valSlot').innerHTML = d.cp2_slot
    ? `${sTxt} / ${aInfo ? `盯${aInfo.short}` : '-'}` : '待进入 CP2';
  const yawDeg = ((d.cp2_yaw_x10 || 0) / 10).toFixed(1);
  document.getElementById('valYawComp').textContent = `${d.cp2_yaw_x10 > 0 ? '+' : ''}${yawDeg}°`;
  document.getElementById('valAlign').textContent = `${d.align_mm ?? 0} mm | cx ${d.align_dx ?? 0} / ${d.cp2_goal_cx ?? 0}`;

  document.getElementById('valPose').textContent =
    `X ${d.mcd_x ?? 0} | Y ${d.mcd_y ?? 0} | θ ${d.mcd_th ?? 0}°`;
  document.getElementById('valArm').textContent =
    `B ${d.mcd_b ?? 0}° | L ${d.mcd_l ?? 90}° | S ${d.mcd_s ?? 0}° | G ${d.mcd_g ?? 0}`;

  /* 遥控按钮使能 */
  const canSwitch = !isMock && online && d.can_switch === 1;
  const canStart = !isMock && online && d.state === 1 && !!d.mode_selected && !d.start_armed;
  document.getElementById('btnCar1').disabled = !canSwitch;
  document.getElementById('btnCar2').disabled = !canSwitch;
  document.getElementById('btnStart').disabled = !canStart;
  document.getElementById('btnReset').disabled = isMock || !online;
  document.getElementById('btnEstop').disabled = isMock;
}

/* ======================== 事件绑定 ======================== */
function switchDataSource(mode) {
  dataSource = mode;
  document.getElementById('btnModeMock').classList.toggle('active', mode === 'mock');
  document.getElementById('btnModeEsp').classList.toggle('active', mode === 'esp');
  document.getElementById('mockPanel').style.display = mode === 'mock' ? 'block' : 'none';
  document.getElementById('espPanel').style.display = mode === 'esp' ? 'block' : 'none';
  twinRig.clearTrail();

  if (mode === 'esp') {
    espClient.start((data, netOk) => {
      espNetOk = netOk;
      if (netOk && data) latestTelemetry = data;
      else latestTelemetry = { ...latestTelemetry, online: false };
    });
    showToast('已切换至实车联机模式 (20Hz)');
  } else {
    espClient.stop();
    mockSim.restart();
    arena.resetBlocks();
    showToast('已切换至离线演示模式');
  }
}

document.getElementById('btnModeMock').addEventListener('click', () => switchDataSource('mock'));
document.getElementById('btnModeEsp').addEventListener('click', () => switchDataSource('esp'));

document.querySelectorAll('.cam-btn').forEach((btn) => {
  btn.addEventListener('click', () => setCamMode(btn.dataset.cam));
});

window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (e.key === '1') setCamMode('top');
  else if (e.key === '2') setCamMode('iso');
  else if (e.key === '3') setCamMode('follow');
  else if (e.key === '4') setCamMode('arm');
});

let labelsVisible = true;
document.getElementById('btnToggleLabels').addEventListener('click', (e) => {
  labelsVisible = !labelsVisible;
  arena.setLabelsVisible(labelsVisible);
  e.target.textContent = labelsVisible ? '站点标注' : '显示标注';
});

let hudCollapsed = false;
document.getElementById('btnToggleHud').addEventListener('click', () => {
  hudCollapsed = !hudCollapsed;
  document.getElementById('leftHud').classList.toggle('collapsed', hudCollapsed);
  document.getElementById('rightHud').classList.toggle('collapsed', hudCollapsed);
  document.getElementById('btnToggleHud').textContent = hudCollapsed ? '展开面板' : '折叠面板';
});

document.getElementById('btnClearTrail').addEventListener('click', () => {
  twinRig.clearTrail();
  showToast('已清除轨迹尾迹');
});

document.getElementById('btnToggleArena').addEventListener('click', () => {
  arena.root.visible = !arena.root.visible;
});

/* Mock 控制 */
document.getElementById('btnMockCar1').addEventListener('click', () => {
  mockSim.setCarMode(1);
  arena.resetBlocks();
  twinRig.clearTrail();
  document.getElementById('btnMockCar1').classList.add('active');
  document.getElementById('btnMockCar2').classList.remove('active');
});
document.getElementById('btnMockCar2').addEventListener('click', () => {
  mockSim.setCarMode(2);
  arena.resetBlocks();
  twinRig.clearTrail();
  document.getElementById('btnMockCar2').classList.add('active');
  document.getElementById('btnMockCar1').classList.remove('active');
});
document.getElementById('btnMockRestart').addEventListener('click', () => {
  mockSim.restart();
  arena.resetBlocks();
  twinRig.clearTrail();
});
document.querySelectorAll('.mock-col').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.mock-col').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    mockSim.setTargetColor(Number(btn.dataset.color));
    arena.resetBlocks();
    twinRig.clearTrail();
  });
});
document.querySelectorAll('.mock-spd').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.mock-spd').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    mockSim.setSpeedScale(Number(btn.dataset.spd));
  });
});
document.getElementById('btnMockGate').addEventListener('click', (e) => {
  const m = mockSim.cycleGateMode();
  const txt = m === 'auto' ? '闸杆：自动' : (m === 'closed' ? '闸杆：常闭' : '闸杆：常开');
  e.target.textContent = txt;
});

/* ESP32 遥控 */
document.getElementById('btnApplyEsp').addEventListener('click', () => {
  const url = document.getElementById('inpEspUrl').value.trim();
  espClient.setBaseUrl(url);
  showToast(url ? `直连地址已设为 ${url}` : '已切换为 Vite /api 代理');
});
document.getElementById('btnCar1').addEventListener('click', () => {
  espClient.setCarMode(1).then(() => showToast('已下发：切换小车 1')).catch(() => showToast('指令发送失败'));
});
document.getElementById('btnCar2').addEventListener('click', () => {
  espClient.setCarMode(2).then(() => showToast('已下发：切换小车 2')).catch(() => showToast('指令发送失败'));
});
document.getElementById('btnStart').addEventListener('click', () => {
  espClient.requestStart().then(() => showToast('已下发：确认发车 (START)')).catch(() => showToast('发车失败'));
});

let resetArmUntil = 0;
document.getElementById('btnReset').addEventListener('click', (e) => {
  const now = Date.now();
  if (now > resetArmUntil) {
    resetArmUntil = now + 4000;
    e.target.classList.add('arming');
    e.target.textContent = '再点确认复位 (4s)';
    setTimeout(() => {
      if (Date.now() >= resetArmUntil) {
        e.target.classList.remove('arming');
        e.target.textContent = '复位重启 (双击)';
      }
    }, 4100);
    return;
  }
  resetArmUntil = 0;
  e.target.classList.remove('arming');
  e.target.textContent = '复位重启 (双击)';
  espClient.requestReset().then(() => showToast('已下发复位重启 (RESET)')).catch(() => showToast('复位失败'));
});

document.getElementById('btnEstop').addEventListener('click', () => {
  espClient.requestEstop().then(() => showToast('已下发紧急急停！')).catch(() => showToast('急停发送失败'));
});

/* 模型导入与拖拽 */
document.getElementById('btnLoadAgv').addEventListener('click', () => document.getElementById('fileAgv').click());
document.getElementById('btnLoadArena').addEventListener('click', () => document.getElementById('fileArena').click());
document.getElementById('fileAgv').addEventListener('change', async (e) => {
  const file = e.target.files?.[0];
  if (!file) return;
  try {
    const obj = await loadGlbFromFile(file);
    applyCustomAgv(obj, file.name);
  } catch {
    showToast('解析小车 .glb 失败');
  }
  e.target.value = '';
});
document.getElementById('fileArena').addEventListener('change', async (e) => {
  const file = e.target.files?.[0];
  if (!file) return;
  try {
    const obj = await loadGlbFromFile(file);
    applyCustomArena(obj, file.name);
  } catch {
    showToast('解析场地 .glb 失败');
  }
  e.target.value = '';
});
document.getElementById('btnResetModels').addEventListener('click', () => {
  twinRig.restoreParametric();
  renderJointRigUI(null);
  if (customArenaObj) {
    scene.remove(customArenaObj);
    disposeObject3D(customArenaObj);
    customArenaObj = null;
  }
  arena.setDxfTracks(null);
  arena.root.visible = true;
  document.getElementById('modelTag').textContent = '参数化模型';
  showToast('已恢复默认参数化模型');
});

/* 铰链 Gizmo 开关与手动关节测试滑块 */
document.getElementById('btnToggleGizmo').addEventListener('click', (e) => {
  const next = !twinRig.showGizmos;
  twinRig.setShowGizmos(next);
  e.target.classList.toggle('active', next);
  e.target.textContent = next ? '隐藏铰链轴心 Gizmo' : '显示铰链轴心 Gizmo';
});

function setManualMode(on) {
  manualTestOn = !!on;
  const btn = document.getElementById('btnManualToggle');
  btn.classList.toggle('active', manualTestOn);
  btn.textContent = manualTestOn ? '手动测试：开' : '手动测试：关';
}

function syncManualSliders() {
  document.getElementById('sldBase').value = manualArm.base;
  document.getElementById('sldBig').value = manualArm.big;
  document.getElementById('sldSmall').value = manualArm.small;
  document.getElementById('lblManBase').textContent = `${manualArm.base}°`;
  document.getElementById('lblManBig').textContent = `${manualArm.big}°`;
  document.getElementById('lblManSmall').textContent = `${manualArm.small}°`;
  document.getElementById('btnManGripOpen').classList.toggle('active', manualArm.grip === 0);
  document.getElementById('btnManGripClose').classList.toggle('active', manualArm.grip === 1);
}

document.getElementById('btnManualToggle').addEventListener('click', () => setManualMode(!manualTestOn));
document.getElementById('btnManualHome').addEventListener('click', () => {
  manualArm.base = 0;
  manualArm.big = 90;
  manualArm.small = 0;
  manualArm.grip = 0;
  syncManualSliders();
  setManualMode(true);
  showToast('已归位标准初态 (0°, 90°, 0°, 张开)');
});
document.getElementById('sldBase').addEventListener('input', (e) => {
  manualArm.base = Number(e.target.value);
  setManualMode(true);
  syncManualSliders();
});
document.getElementById('sldBig').addEventListener('input', (e) => {
  manualArm.big = Number(e.target.value);
  setManualMode(true);
  syncManualSliders();
});
document.getElementById('sldSmall').addEventListener('input', (e) => {
  manualArm.small = Number(e.target.value);
  setManualMode(true);
  syncManualSliders();
});
document.getElementById('btnManGripOpen').addEventListener('click', () => {
  manualArm.grip = 0;
  setManualMode(true);
  syncManualSliders();
});
document.getElementById('btnManGripClose').addEventListener('click', () => {
  manualArm.grip = 1;
  setManualMode(true);
  syncManualSliders();
});

const dropOverlay = document.getElementById('dropOverlay');
window.addEventListener('dragover', (e) => {
  e.preventDefault();
  dropOverlay.classList.add('show');
});
window.addEventListener('dragleave', (e) => {
  if (e.relatedTarget === null) dropOverlay.classList.remove('show');
});
window.addEventListener('drop', async (e) => {
  e.preventDefault();
  dropOverlay.classList.remove('show');
  const file = e.dataTransfer?.files?.[0];
  if (!file || !/\.(glb|gltf|dxf)$/i.test(file.name)) {
    showToast('请拖入 .glb、.gltf 或 .dxf 文件');
    return;
  }
  try {
    if (/\.dxf$/i.test(file.name)) {
      const text = await loadDxfFromFile(file);
      const dxfGroup = buildDxfTrackGroup(text, arena.lineMat, arena.makeRibbon);
      if (dxfGroup) {
        arena.setDxfTracks(dxfGroup);
        showToast(`已加载 1:1 DXF 赛道：${file.name}`);
      } else {
        showToast('DXF 文件中未检测到有效赛道几何');
      }
      return;
    }
    const obj = await loadGlbFromFile(file);
    if (/arena|field|map|track/i.test(file.name)) {
      applyCustomArena(obj, file.name);
    } else {
      applyCustomAgv(obj, file.name);
    }
  } catch {
    showToast('模型加载失败');
  }
});

/* 自动静默探测 public/models/agv.glb、arena.dxf（优先）与 arena.glb */
async function autoProbeModels() {
  const agvGlb = await probeAndLoadGlb('/models/agv.glb');
  if (agvGlb) applyCustomAgv(agvGlb, 'agv.glb');

  const arenaDxfText = await probeAndLoadDxf('/models/arena.dxf');
  if (arenaDxfText) {
    const dxfGroup = buildDxfTrackGroup(arenaDxfText, arena.lineMat, arena.makeRibbon);
    if (dxfGroup) {
      arena.setDxfTracks(dxfGroup);
      showToast('已加载 1:1 DXF 赛道：arena.dxf');
      return;
    }
  }

  const arenaGlb = await probeAndLoadGlb('/models/arena.glb');
  if (arenaGlb) applyCustomArena(arenaGlb, 'arena.glb');
}

/* ======================== 启动与 60FPS 主渲染循环 ======================== */
syncCalibInputs();
bindCalibEvents();
switchDataSource('mock');
autoProbeModels();

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

let lastTime = performance.now();
let hudAccum = 0;
let fpsFrames = 0;
let fpsAccum = 0;

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(0.05, (now - lastTime) * 0.001);
  lastTime = now;

  if (dataSource === 'mock' && !manualTestOn) {
    latestTelemetry = mockSim.step(dt);
  }

  twinRig.setTargetFromTelemetry(latestTelemetry);
  twinRig.update(dt, manualTestOn ? manualArm : null);

  const gateClosed =
    dataSource === 'mock'
      ? !!latestTelemetry._mockGateClosed
      : (!!latestTelemetry.gate_paused || (latestTelemetry.vl53_online && latestTelemetry.vl53_mm <= 500));
  arena.updateGate(gateClosed, dt);
  arena.updateQrColor(Number(latestTelemetry.target_color ?? 1));
  arena.updateBlocks(
    Number(latestTelemetry.car_mode ?? 1),
    Number(latestTelemetry.target_color ?? 1),
    Number(latestTelemetry.state ?? 0),
    Number((manualTestOn ? manualArm.grip : latestTelemetry.mcd_g) ?? 0) === 1,
    twinRig.getGripAnchor(),
    dt
  );

  updateCameraFollow(dt);
  controls.update();
  renderer.render(scene, camera);

  hudAccum += dt;
  if (hudAccum >= 0.05) {
    hudAccum = 0;
    renderHud(latestTelemetry);
  }

  fpsFrames++;
  fpsAccum += dt;
  if (fpsAccum >= 0.5) {
    document.getElementById('valFps').textContent = `${Math.round(fpsFrames / fpsAccum)} FPS`;
    fpsFrames = 0;
    fpsAccum = 0;
  }
}

requestAnimationFrame(animate);
```

### 3.6 `web_twin/src/scene/arenaBuilder.js`

```javascript
import * as THREE from 'three';

/* 坐标系对齐 ESP32/src/mcd_twin.h：
 * arena (X_mm, Y_mm) -> Three.js (x = X_mm/1000, z = -Y_mm/1000)
 * 场地板严格位于 y = 0.000，50mm 黑色循迹线 y = 0.003，160mm 横杠 y = 0.0035
 */
const LINE_Y = 0.003;
const BAR_Y = 0.0035;
const LINE_W = 0.05;

function toThree(xMm, yMm, y = LINE_Y) {
  return new THREE.Vector3(xMm * 0.001, y, -yMm * 0.001);
}

/* 修正三角形绕向朝 +Y，配合 DoubleSide 与 polygonOffset 彻底杜绝背面剔除与 Z-fighting */
function makeRibbon(points, width, material) {
  if (points.length < 2) return null;
  const positions = [];
  const indices = [];
  const half = width * 0.5;
  const up = new THREE.Vector3(0, 1, 0);
  const dir = new THREE.Vector3();
  const perp = new THREE.Vector3();

  for (let i = 0; i < points.length; i++) {
    const p = points[i];
    if (i === 0) {
      dir.subVectors(points[1], p);
    } else if (i === points.length - 1) {
      dir.subVectors(p, points[i - 1]);
    } else {
      dir.subVectors(points[i + 1], points[i - 1]);
    }
    dir.y = 0;
    if (dir.lengthSq() < 1e-9) dir.set(1, 0, 0);
    dir.normalize();
    perp.crossVectors(up, dir).normalize().multiplyScalar(half);

    positions.push(p.x - perp.x, p.y, p.z - perp.z);
    positions.push(p.x + perp.x, p.y, p.z + perp.z);

    if (i < points.length - 1) {
      const base = i * 2;
      /* 逆时针绕向朝 +Y */
      indices.push(base, base + 2, base + 1);
      indices.push(base + 1, base + 2, base + 3);
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  const mesh = new THREE.Mesh(geo, material);
  mesh.receiveShadow = true;
  return mesh;
}

function addArcPoints(out, cx, cy, r, aStart, aEnd, segs = 22) {
  for (let i = 0; i <= segs; i++) {
    const t = i / segs;
    const a = aStart + (aEnd - aStart) * t;
    out.push(toThree(cx + r * Math.cos(a), cy + r * Math.sin(a)));
  }
}

function makeCrossbar(xMm, yMm, rotDeg, mat) {
  const geo = new THREE.BoxGeometry(0.05, 0.002, 0.16);
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.copy(toThree(xMm, yMm, BAR_Y));
  mesh.rotation.y = (rotDeg * Math.PI) / 180;
  mesh.receiveShadow = true;
  return mesh;
}

/* 实景黑色三面开口 U 型线框（0.46m × 0.38m，线宽 0.03m），openDir: '+x' | '-x'
 * 起点框开口朝 -x（框底竖杠在 +w/2=230mm，与循迹黑线外缘齐平，框内纯白无黑线）；
 * 终点框开口朝 +x（框底竖杠在 -w/2=5570mm，与循迹黑线外缘齐平，框内纯白无黑线）。
 */
function makeUFrame(xMm, yMm, openDir, mat) {
  const g = new THREE.Group();
  const w = 0.46;
  const h = 0.38;
  const t = 0.03;
  const topBar = new THREE.Mesh(new THREE.BoxGeometry(w, 0.002, t), mat);
  topBar.position.set(0, BAR_Y, -h / 2);
  const botBar = new THREE.Mesh(new THREE.BoxGeometry(w, 0.002, t), mat);
  botBar.position.set(0, BAR_Y, h / 2);
  const backBar = new THREE.Mesh(new THREE.BoxGeometry(t, 0.002, h + t), mat);
  backBar.position.set(openDir === '+x' ? -w / 2 : w / 2, BAR_Y, 0);
  g.add(topBar, botBar, backBar);
  g.position.copy(toThree(xMm, yMm, 0));
  return g;
}

/* 清爽贴地浅灰小字标注（精简尺寸防重叠与裁切） */
function makeSubtleLabel(text, xMm, yMm) {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 64;
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, 256, 64);
  ctx.fillStyle = 'rgba(51, 65, 85, 0.82)';
  ctx.font = '600 28px "Microsoft YaHei", sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 128, 32);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.MeshBasicMaterial({
    map: tex,
    transparent: true,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -3,
    polygonOffsetUnits: -3,
  });
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(0.36, 0.09), mat);
  plane.rotation.x = -Math.PI / 2;
  plane.position.copy(toThree(xMm, yMm, 0.005));
  return plane;
}

/* 纯白色中空门型矮桌（#f3f5f8，顶板 + 左右立板，下方完全中空，高约 0.30m） */
function makeWhiteHollowTable(wX, lenZ, height = 0.30) {
  const g = new THREE.Group();
  const whiteMat = new THREE.MeshStandardMaterial({
    color: 0xf3f5f8,
    roughness: 0.36,
    metalness: 0.04,
  });
  const thick = 0.018;

  const top = new THREE.Mesh(new THREE.BoxGeometry(wX, thick, lenZ), whiteMat);
  top.position.y = height - thick / 2;
  top.castShadow = true;
  top.receiveShadow = true;

  const legH = height - thick;
  const leg1 = new THREE.Mesh(new THREE.BoxGeometry(wX, legH, thick), whiteMat);
  leg1.position.set(0, legH / 2, -lenZ / 2 + thick / 2);
  leg1.castShadow = true;
  leg1.receiveShadow = true;

  const leg2 = new THREE.Mesh(new THREE.BoxGeometry(wX, legH, thick), whiteMat);
  leg2.position.set(0, legH / 2, lenZ / 2 - thick / 2);
  leg2.castShadow = true;
  leg2.receiveShadow = true;

  g.add(top, leg1, leg2);
  return g;
}

/* 通道① 实景跨线双立柱银色铝型材门架 + 侧置短立柱电机翻转白色挡板
 * - 长底脚沿 X 方向，前侧为高门架（净高 0.53m >= 0.52m，双侧圆柱对射光电传感器 + 状态灯）
 * - 后侧为双短立柱（高 0.26m），单侧装步进电机驱动白色长方形挡板绕 X 轴上下翻转：
 *   关闭时横放挡住通道，放行时向上竖起微外倾（与实拍图一致）。
 */
function makeCorridorGateGantry(spanZ = 0.58, height = 0.56) {
  const g = new THREE.Group();
  const aluMat = new THREE.MeshStandardMaterial({
    color: 0xd1d9e4,
    metalness: 0.76,
    roughness: 0.26,
  });
  const darkMat = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.55,
    metalness: 0.3,
  });
  const panelMat = new THREE.MeshStandardMaterial({
    color: 0xf1f5f9,
    roughness: 0.38,
    metalness: 0.04,
  });
  const blueBatMat = new THREE.MeshStandardMaterial({
    color: 0x2563eb,
    roughness: 0.45,
  });
  const prof = 0.024;
  const footLenX = 0.24;
  const shortX = 0.10; /* 短立柱与白色翻转挡板位于高门架后方（+X / CP3.5 侧） */
  const shortH = 0.26;

  /* 左右两侧长铝型材底脚（沿 X 方向） */
  for (const side of [-1, 1]) {
    const zPos = side * (spanZ / 2);
    const foot = new THREE.Mesh(new THREE.BoxGeometry(footLenX, prof, prof), aluMat);
    foot.position.set(shortX * 0.4, prof / 2, zPos);
    foot.receiveShadow = true;
    g.add(foot);

    /* 前侧高立柱（迎向 CP3 来车方向） */
    const col = new THREE.Mesh(new THREE.BoxGeometry(prof, height, prof), aluMat);
    col.position.set(0, height / 2, zPos);
    col.castShadow = true;
    g.add(col);

    /* 后侧短立柱（位于高门架后方 +X 侧） */
    const shortCol = new THREE.Mesh(new THREE.BoxGeometry(prof, shortH, prof), aluMat);
    shortCol.position.set(shortX, shortH / 2, zPos);
    shortCol.castShadow = true;
    g.add(shortCol);

    /* 圆柱形对射光电传感器（装于高立柱上段内侧，相对对射） */
    const sensorBracket = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.036, 0.024), aluMat);
    sensorBracket.position.set(0, height - 0.10, zPos - side * (prof / 2 + 0.012));
    const sensorBody = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 0.042, 12), darkMat);
    sensorBody.rotation.x = Math.PI / 2;
    sensorBody.position.set(0, height - 0.10, zPos - side * (prof / 2 + 0.022));
    g.add(sensorBracket, sensorBody);
  }

  /* 顶部铝型材横梁（底缘净高 height - prof = 0.536m >= 0.52m） */
  const beam = new THREE.Mesh(new THREE.BoxGeometry(prof, prof, spanZ + prof), aluMat);
  beam.position.set(0, height - prof / 2, 0);
  beam.castShadow = true;
  g.add(beam);

  /* 电机侧底脚旁的驱动控制盒与蓝色电池细节 */
  const motorBox = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.042, 0.042), darkMat);
  motorBox.position.set(shortX + 0.026, 0.14, -spanZ / 2 + 0.02);
  const batPack = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.022, 0.045), blueBatMat);
  batPack.position.set(shortX + 0.05, 0.011, -spanZ / 2 - 0.045);
  g.add(motorBox, batPack);

  /* 顶部光电状态指示灯（停等红灯 / 放行绿灯） */
  const lampBase = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.018, 0.018, 16), darkMat);
  lampBase.position.set(0, height + 0.009, -spanZ / 2);
  const lampMat = new THREE.MeshStandardMaterial({
    color: 0x10b981,
    emissive: 0x10b981,
    emissiveIntensity: 0.95,
  });
  const lamp = new THREE.Mesh(new THREE.SphereGeometry(0.02, 16, 16), lampMat);
  lamp.position.set(0, height + 0.028, -spanZ / 2);
  g.add(lampBase, lamp);

  /* 联动翻转白色挡板（位于高门架后方 +X 侧，绕 X 轴上下翻转：0 = 横挡通道，-100° = 竖起微外倾放行） */
  const gatePivot = new THREE.Group();
  gatePivot.position.set(shortX + 0.026, 0.14, -spanZ / 2 + 0.02);

  const armBar = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.024, 0.24), panelMat);
  armBar.position.set(0, 0, 0.12);
  const boardLenZ = spanZ - 0.06;
  const gateBoard = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.19, boardLenZ), panelMat);
  gateBoard.position.set(0.012, 0.02, boardLenZ / 2 + 0.02);
  gateBoard.castShadow = true;
  gateBoard.receiveShadow = true;

  gatePivot.add(armBar, gateBoard);
  g.add(gatePivot);
  return { group: g, gatePivot, lampMat };
}

/* 银色铝型材跨线限高门架（通道③，立柱高 0.55m，横梁净空 >= 0.52m） */
function makeAluminumGantry(spanZ, height = 0.55) {
  const g = new THREE.Group();
  const aluMat = new THREE.MeshStandardMaterial({
    color: 0xcbd5e1,
    metalness: 0.72,
    roughness: 0.32,
  });
  const darkMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.6 });
  const prof = 0.03;

  const colL = new THREE.Mesh(new THREE.BoxGeometry(prof, height, prof), aluMat);
  colL.position.set(0, height / 2, -spanZ / 2);
  colL.castShadow = true;

  const colR = new THREE.Mesh(new THREE.BoxGeometry(prof, height, prof), aluMat);
  colR.position.set(0, height / 2, spanZ / 2);
  colR.castShadow = true;

  const footL = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.012, 0.08), darkMat);
  footL.position.set(0, 0.006, -spanZ / 2);
  const footR = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.012, 0.08), darkMat);
  footR.position.set(0, 0.006, spanZ / 2);

  const beam = new THREE.Mesh(new THREE.BoxGeometry(prof, prof, spanZ + prof), aluMat);
  beam.position.set(0, height - prof / 2, 0);
  beam.castShadow = true;

  g.add(colL, colR, footL, footR, beam);
  return { group: g };
}

/* CP1 二维码扫码立架与动态颜色屏幕 */
function makeQrStand(xMm, yMm, faceRotY) {
  const g = new THREE.Group();
  const aluMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.6, roughness: 0.35 });
  const bodyMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.5 });

  const base = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.015, 0.12), bodyMat);
  base.position.y = 0.0075;
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.32, 12), aluMat);
  pole.position.y = 0.16;
  const frame = new THREE.Mesh(new THREE.BoxGeometry(0.20, 0.15, 0.016), bodyMat);
  frame.position.set(0, 0.32, 0);
  frame.castShadow = true;

  const canvas = document.createElement('canvas');
  canvas.width = 160;
  canvas.height = 120;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const screen = new THREE.Mesh(
    new THREE.PlaneGeometry(0.17, 0.12),
    new THREE.MeshBasicMaterial({ map: tex })
  );
  screen.position.set(0, 0.32, 0.009);

  g.add(base, pole, frame, screen);
  g.position.copy(toThree(xMm, yMm, 0));
  g.rotation.y = faceRotY;

  let lastColor = -1;
  function setColor(colorId) {
    if (colorId === lastColor) return;
    lastColor = colorId;
    const bgMap = { 1: '#ef4444', 2: '#10b981', 3: '#2563eb' };
    const txtMap = { 1: 'RED', 2: 'GREEN', 3: 'BLUE' };
    ctx.fillStyle = bgMap[colorId] || '#334155';
    ctx.fillRect(0, 0, 160, 120);
    /* 简易 QR 码图案 */
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(14, 14, 62, 62);
    ctx.fillStyle = '#0f172a';
    for (let r = 0; r < 5; r++) {
      for (let c = 0; c < 5; c++) {
        if ((r + c) % 2 === 0 || (r === 0 && c === 0) || (r === 4 && c === 4)) {
          ctx.fillRect(20 + c * 10, 20 + r * 10, 8, 8);
        }
      }
    }
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 22px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(txtMap[colorId] || 'QR', 118, 56);
    ctx.font = 'bold 14px sans-serif';
    ctx.fillText('CP1 SCAN', 80, 102);
    tex.needsUpdate = true;
  }

  setColor(1);
  return { group: g, setColor };
}

export function buildArena() {
  const root = new THREE.Group();
  root.name = 'DefaultArena';

  /* 1. 7500 × 4500 mm 哑光浅灰白工业地板（顶面严格 y = 0.000） */
  const floorGeo = new THREE.PlaneGeometry(7.5, 4.5);
  const floorMat = new THREE.MeshStandardMaterial({
    color: 0xe6ebf0,
    roughness: 0.88,
    metalness: 0.02,
  });
  const floor = new THREE.Mesh(floorGeo, floorMat);
  floor.rotation.x = -Math.PI / 2;
  floor.position.set(2.9, 0.0, 0);
  floor.receiveShadow = true;
  root.add(floor);

  const subFloor = new THREE.Mesh(
    new THREE.BoxGeometry(7.66, 0.06, 4.66),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.75 })
  );
  subFloor.position.set(2.9, -0.031, 0);
  root.add(subFloor);

  const grid = new THREE.GridHelper(7.5, 30, 0xb8c4d4, 0xd4dde8);
  grid.position.set(2.9, 0.0008, 0);
  grid.scale.set(1, 1, 4.5 / 7.5);
  grid.material.opacity = 0.35;
  grid.material.transparent = true;
  root.add(grid);

  /* 50mm 纯深黑哑光循迹线材质（DoubleSide + polygonOffset 杜绝闪烁与剔除） */
  const lineMat = new THREE.MeshStandardMaterial({
    color: 0x1a1d24,
    roughness: 0.92,
    metalness: 0.02,
    side: THREE.DoubleSide,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });

  /* 参数化赛道总组（若存在 public/models/arena.dxf，则优先切换为 1:1 DXF 赛道） */
  const parametricTracks = new THREE.Group();
  parametricTracks.name = 'ParametricTracks';
  root.add(parametricTracks);

  /* 2. 主赛道（通道①）小车 1（上方）与小车 2（下方镜像） */
  for (const sign of [1, -1]) {
    const yTop = 1400 * sign;
    const yArc1 = 1100 * sign;
    const yArc2 = 300 * sign;

    /* 黑线严格止于起点 U 型框口外缘 (x=230mm) 与终点 U 型框口外缘 (x=5570mm)，框内地面纯白干净 */
    const ptsL = [];
    ptsL.push(toThree(230, yTop));
    ptsL.push(toThree(750, yTop));
    if (sign > 0) {
      addArcPoints(ptsL, 750, yArc1, 300, Math.PI / 2, 0, 18);
      ptsL.push(toThree(1050, 300));
      addArcPoints(ptsL, 1350, yArc2, 300, Math.PI, Math.PI * 1.5, 18);
    } else {
      addArcPoints(ptsL, 750, yArc1, 300, -Math.PI / 2, 0, 18);
      ptsL.push(toThree(1050, -300));
      addArcPoints(ptsL, 1350, yArc2, 300, Math.PI, Math.PI / 2, 18);
    }
    ptsL.push(toThree(1600, 0));
    parametricTracks.add(makeRibbon(ptsL, LINE_W, lineMat));

    const ptsR = [];
    ptsR.push(toThree(4200, 0));
    ptsR.push(toThree(4450, 0));
    if (sign > 0) {
      addArcPoints(ptsR, 4450, yArc2, 300, -Math.PI / 2, 0, 18);
      ptsR.push(toThree(4750, 1100));
      addArcPoints(ptsR, 5050, yArc1, 300, Math.PI, Math.PI / 2, 18);
    } else {
      addArcPoints(ptsR, 4450, yArc2, 300, Math.PI / 2, 0, 18);
      ptsR.push(toThree(4750, -1100));
      addArcPoints(ptsR, 5050, yArc1, 300, Math.PI, Math.PI * 1.5, 18);
    }
    ptsR.push(toThree(5570, yTop));
    parametricTracks.add(makeRibbon(ptsR, LINE_W, lineMat));

    /* 实景黑色三面开口 U 型起点框 (x=0，开口朝-x) & 终点停车框 (x=5800，开口朝+x) */
    parametricTracks.add(makeUFrame(0, yTop, '-x', lineMat));
    parametricTracks.add(makeUFrame(5800, yTop, '+x', lineMat));

    /* 检查点横杠 (160mm) */
    parametricTracks.add(makeCrossbar(500, yTop, 0, lineMat));          /* CP1 */
    parametricTracks.add(makeCrossbar(1050, 560 * sign, 90, lineMat));  /* CP2 */
    parametricTracks.add(makeCrossbar(4750, 560 * sign, 90, lineMat));  /* CP4 */
  }

  /* 通道① 中间直道 (2600mm) + CP3 / CP3.5 横杠 */
  parametricTracks.add(makeRibbon([toThree(1350, 0), toThree(4450, 0)], LINE_W, lineMat));
  parametricTracks.add(makeCrossbar(1600, 0, 0, lineMat));
  parametricTracks.add(makeCrossbar(4200, 0, 0, lineMat));

  /* 3. 通道③（上方 8 字水滴形限高环道，严格对齐工程图 DXF 1:1 几何）
   *    入口 R=300 向上 -> (1900,500) -> R=300 向右 -> (2390,800)
   *    -> R=1200 内切过渡弧(中心 2390,2000) -> 顶部 R=450 圆环(中心 2900,1450)
   *    -> R=1200 内切过渡弧(中心 3410,2000) -> (3600,800) -> R=300 向下 -> (3900,300) -> R=300 汇入 CP3.5
   */
  const tangDeg = (Math.atan2(550, 510) * 180) / Math.PI; /* ~47.16° */
  const aJoinR = ((360 - tangDeg) * Math.PI) / 180;       /* ~312.84° */
  const aJoinL = ((180 + tangDeg) * Math.PI) / 180;       /* ~227.16° */

  const ch3 = [];
  addArcPoints(ch3, 1600, 300, 300, Math.PI * 1.5, Math.PI * 2, 18);
  ch3.push(toThree(1900, 500));
  addArcPoints(ch3, 2200, 500, 300, Math.PI, Math.PI * 0.5, 18);
  ch3.push(toThree(2390, 800));
  addArcPoints(ch3, 2390, 2000, 1200, Math.PI * 1.5, aJoinR, 24);
  /* 顶部 R=450 环：从 312.84° 逆时针经 360°/90°/180° 至 227.16°（+2π 保证逆时针完整绕顶） */
  addArcPoints(ch3, 2900, 1450, 450, aJoinR, aJoinL + Math.PI * 2, 44);
  addArcPoints(ch3, 3410, 2000, 1200, aJoinL, Math.PI * 1.5, 24);
  ch3.push(toThree(3600, 800));
  addArcPoints(ch3, 3600, 500, 300, Math.PI * 0.5, 0, 18);
  ch3.push(toThree(3900, 300));
  addArcPoints(ch3, 4200, 300, 300, Math.PI, Math.PI * 1.5, 18);
  parametricTracks.add(makeRibbon(ch3, LINE_W, lineMat));

  /* 4. 通道②（下方连续 S 弯 + 两个 R=350 外切干扰圆，严格对齐工程图 DXF 1:1 几何）
   *    入口 R=300 向下 -> (1900,-875) -> 左谷 R=350(2250,-875) -> 中峰 R=300(2900,-875)
   *    -> 右谷 R=350(3550,-875) -> (3900,-300) -> R=300 汇入 CP3.5
   */
  const ch2 = [];
  addArcPoints(ch2, 1600, -300, 300, Math.PI * 0.5, 0, 18);
  ch2.push(toThree(1900, -875));
  addArcPoints(ch2, 2250, -875, 350, Math.PI, Math.PI * 2, 26);
  addArcPoints(ch2, 2900, -875, 300, Math.PI, 0, 26);
  addArcPoints(ch2, 3550, -875, 350, Math.PI, Math.PI * 2, 26);
  ch2.push(toThree(3900, -300));
  addArcPoints(ch2, 4200, -300, 300, Math.PI, Math.PI * 0.5, 18);
  parametricTracks.add(makeRibbon(ch2, LINE_W, lineMat));

  /* 两个 R=350 完整干扰圆，分别在 (2250,-1225) 与 (3550,-1225) 与 S 弯底谷外切 */
  for (const cx of [2250, 3550]) {
    const circlePts = [];
    addArcPoints(circlePts, cx, -1575, 350, 0, Math.PI * 2, 44);
    parametricTracks.add(makeRibbon(circlePts, LINE_W, lineMat));
  }

  /* 5. 精简贴地浅灰标注（避开料台、门架与视野边缘，杜绝重叠与裁切） */
  const labelsGroup = new THREE.Group();
  labelsGroup.name = 'ArenaLabels';
  labelsGroup.add(makeSubtleLabel('起点 1', 0, 1740));
  labelsGroup.add(makeSubtleLabel('起点 2', 0, -1740));
  labelsGroup.add(makeSubtleLabel('CP1', 500, 1180));
  labelsGroup.add(makeSubtleLabel('CP2 取料', 680, 960));
  labelsGroup.add(makeSubtleLabel('CP3', 1600, -230));
  labelsGroup.add(makeSubtleLabel('通道①', 2900, 420));
  labelsGroup.add(makeSubtleLabel('CP3.5', 4200, -230));
  labelsGroup.add(makeSubtleLabel('CP4 放料', 5120, 960));
  labelsGroup.add(makeSubtleLabel('终点 1', 5800, 1740));
  labelsGroup.add(makeSubtleLabel('终点 2', 5800, -1740));
  root.add(labelsGroup);

  /* 6. 通道① 跨线双立柱银色铝型材门架（居中于 x=2900mm, y=0，净高 0.53m >= 0.52m） */
  const corridorGate = makeCorridorGateGantry(0.58, 0.56);
  corridorGate.group.position.copy(toThree(2900, 0, 0));
  root.add(corridorGate.group);

  /* 通道③ 上方限高门架（跨于 R=450 顶部弧线 y=1900mm 处，净空 0.53m >= 0.52m 绝不擦碰机械臂） */
  const limitGantry = makeAluminumGantry(0.56, 0.56);
  limitGantry.group.position.copy(toThree(2900, 1900, 0));
  root.add(limitGantry.group);

  /* 7. CP1 二维码扫码立架（小车1 左侧 y=+1780，小车2 右侧 y=-1780） */
  const qrStand1 = makeQrStand(500, 1780, 0);
  const qrStand2 = makeQrStand(500, -1780, Math.PI);
  root.add(qrStand1.group, qrStand2.group);

  /* 8. 4 个纯白色中空门型料台（#f3f5f8，高 0.30m）+ 三色 40mm 料箱
   *    考虑机械臂底座 basePivot 相对车体中心前移 +60mm：
   *    - CP2 取料台：x=685mm, y=±500mm（车停 y=±560 朝向 ∓Y，机械臂中心严格对齐 3 个槽位 ±110/0 mm）
   *    - CP4 放料台：x=5110mm, y=±620mm（车停 y=±560 朝向 ±Y，机械臂中心严格对齐台面中心）
   */
  const blocks = [];
  const tablesMeta = [];

  for (const car of [1, 2]) {
    const sign = car === 1 ? 1 : -1;

    /* CP2 白色中空取料台 */
    const pickPos = toThree(685, 500 * sign, 0);
    const pickTable = makeWhiteHollowTable(0.26, 0.38, 0.30);
    pickTable.position.copy(pickPos);
    root.add(pickTable);
    tablesMeta.push({ cx: pickPos.x, cz: pickPos.z, hx: 0.13, hz: 0.19, topY: 0.30 });

    /* 红(1)=S1, 绿(2)=S2, 蓝(3)=S3（槽距 110mm，与小车 CP2 点动后夹爪真实世界坐标精确对齐） */
    const slotColors = [
      { id: 1, hex: 0xef4444, offY: 110 * sign },
      { id: 2, hex: 0x10b981, offY: 0 },
      { id: 3, hex: 0x2563eb, offY: -110 * sign },
    ];
    for (const sc of slotColors) {
      const box = new THREE.Mesh(
        new THREE.BoxGeometry(0.04, 0.04, 0.04),
        new THREE.MeshStandardMaterial({ color: sc.hex, roughness: 0.32, metalness: 0.08 })
      );
      const homePos = toThree(695, 500 * sign + sc.offY, 0.32);
      box.position.copy(homePos);
      box.castShadow = true;
      root.add(box);
      blocks.push({
        car,
        colorId: sc.id,
        mesh: box,
        homePos: homePos.clone(),
        state: 'free', /* 'free' | 'carried' */
        vy: 0,
      });
    }

    /* CP4 白色中空放料台（位于 +X 最外侧 x=5110mm, y=±620mm） */
    const dropPos = toThree(5110, 620 * sign, 0);
    const dropTable = makeWhiteHollowTable(0.26, 0.36, 0.30);
    dropTable.position.copy(dropPos);
    root.add(dropTable);
    tablesMeta.push({ cx: dropPos.x, cz: dropPos.z, hx: 0.13, hz: 0.18, topY: 0.30 });
  }

  let dxfTracksGroup = null;
  function setDxfTracks(dxfGroup) {
    if (dxfTracksGroup) {
      root.remove(dxfTracksGroup);
      dxfTracksGroup = null;
    }
    if (dxfGroup) {
      dxfTracksGroup = dxfGroup;
      root.add(dxfTracksGroup);
      parametricTracks.visible = false;
    } else {
      parametricTracks.visible = true;
    }
  }

  let gateFlip = -Math.PI * 0.56; /* 默认向上竖起微外倾放行（与实拍一致） */

  function updateGate(closed, dt) {
    const target = closed ? 0 : -Math.PI * 0.56;
    gateFlip += (target - gateFlip) * Math.min(1, dt * 8);
    corridorGate.gatePivot.rotation.x = gateFlip;
    const c = closed ? 0xef4444 : 0x10b981;
    corridorGate.lampMat.color.setHex(c);
    corridorGate.lampMat.emissive.setHex(c);
  }

  function updateQrColor(colorId) {
    qrStand1.setColor(colorId);
    qrStand2.setColor(colorId);
  }

  function setLabelsVisible(v) {
    labelsGroup.visible = !!v;
  }

  let carriedBlock = null;
  const _anchorWorld = new THREE.Vector3();
  const _blockWorld = new THREE.Vector3();

  function resetBlocks() {
    carriedBlock = null;
    for (const b of blocks) {
      b.state = 'free';
      b.vy = 0;
      if (b.mesh.parent !== root) {
        root.add(b.mesh);
      }
      b.mesh.position.copy(b.homePos);
      b.mesh.rotation.set(0, 0, 0);
    }
  }

  function getSupportY(x, z) {
    for (const t of tablesMeta) {
      if (Math.abs(x - t.cx) <= t.hx && Math.abs(z - t.cz) <= t.hz) {
        return t.topY + 0.02; /* 40mm 料箱半高 0.02m */
      }
    }
    return 0.02;
  }

  /**
   * 真实物理近距抓取与重力释放（无状态机瞬移吸附）：
   * - 仅当夹爪闭合且某槽位料箱真实处于两指内侧夹持包络内时，通过 attach() 原位夹起；
   * - 夹爪张开时通过 root.attach() 在当前空间原位释放，受重力平稳落到下方台面或地面。
   */
  function updateBlocks(carMode, targetColor, st, gripClosed, gripAnchor, dt = 0.016) {
    if (st === 0 || st === 1) {
      resetBlocks();
      return;
    }

    if (gripClosed && !carriedBlock && gripAnchor) {
      gripAnchor.getWorldPosition(_anchorWorld);
      let best = null;
      let bestDist = Infinity;
      for (const b of blocks) {
        if (b.state !== 'free') continue;
        b.mesh.getWorldPosition(_blockWorld);
        const dx = _blockWorld.x - _anchorWorld.x;
        const dy = _blockWorld.y - _anchorWorld.y;
        const dz = _blockWorld.z - _anchorWorld.z;
        const distXZ = Math.hypot(dx, dz);
        /* 仅当料箱真实位于两指夹持区间内（水平 <= 48mm, 竖直 <= 45mm）才夹紧 */
        if (distXZ <= 0.048 && Math.abs(dy) <= 0.045) {
          const d = Math.hypot(distXZ, dy);
          if (d < bestDist) {
            bestDist = d;
            best = b;
          }
        }
      }
      if (best) {
        carriedBlock = best;
        best.state = 'carried';
        best.vy = 0;
        /* 使用 attach() 保持世界坐标零瞬移，再随两指合拢轻微居中到夹持面 */
        gripAnchor.attach(best.mesh);
      }
    } else if (!gripClosed && carriedBlock) {
      const b = carriedBlock;
      carriedBlock = null;
      b.state = 'free';
      b.vy = 0;
      /* 原位释放，绝不瞬移到预设点 */
      root.attach(b.mesh);
    }

    /* 夹持中：两指闭合力使料箱在局部 Z 方向轻微自定心并保持竖直 */
    if (carriedBlock) {
      const k = Math.min(1, dt * 16);
      carriedBlock.mesh.position.z += (0 - carriedBlock.mesh.position.z) * k;
      carriedBlock.mesh.rotation.x += (0 - carriedBlock.mesh.rotation.x) * k;
      carriedBlock.mesh.rotation.z += (0 - carriedBlock.mesh.rotation.z) * k;
    }

    /* 自由状态料箱受重力平稳落到台面或地面 */
    for (const b of blocks) {
      if (b.state !== 'free') continue;
      const floorY = getSupportY(b.mesh.position.x, b.mesh.position.z);
      if (b.mesh.position.y > floorY + 0.0005) {
        b.vy -= 9.8 * dt;
        b.mesh.position.y += b.vy * dt;
        if (b.mesh.position.y <= floorY) {
          b.mesh.position.y = floorY;
          b.vy = 0;
        }
      } else if (b.mesh.position.y < floorY - 0.0005) {
        b.mesh.position.y = floorY;
        b.vy = 0;
      }
      b.mesh.rotation.x = 0;
      b.mesh.rotation.z = 0;
    }
  }

  return {
    root,
    lineMat,
    makeRibbon,
    setDxfTracks,
    updateGate,
    updateQrColor,
    setLabelsVisible,
    updateBlocks,
    resetBlocks,
  };
}
```

### 3.7 `web_twin/src/scene/agvBuilder.js`

```javascript
import * as THREE from 'three';

const COLOR_HEX = { 1: '#ef4444', 2: '#10b981', 3: '#3b82f6' };
const COLOR_NAME = { 1: '红', 2: '绿', 3: '蓝' };

function makeCarHudSprite() {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 80;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(0.36, 0.11, 1);
  sprite.position.set(0, 0.44, 0);

  let lastKey = '';
  function update(carMode, targetColor) {
    const key = `${carMode}-${targetColor}`;
    if (key === lastKey) return;
    lastKey = key;
    ctx.clearRect(0, 0, 256, 80);
    ctx.fillStyle = 'rgba(7, 17, 31, 0.86)';
    ctx.beginPath();
    ctx.roundRect(6, 8, 244, 64, 14);
    ctx.fill();
    ctx.strokeStyle = carMode === 2 ? '#10b981' : '#3b82f6';
    ctx.lineWidth = 4;
    ctx.stroke();

    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 28px "Microsoft YaHei", sans-serif';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(`小车 ${carMode}`, 22, 41);

    ctx.fillStyle = COLOR_HEX[targetColor] || '#94a3b8';
    ctx.beginPath();
    ctx.arc(154, 41, 11, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = '#e2e8f0';
    ctx.font = 'bold 24px "Microsoft YaHei", sans-serif';
    ctx.fillText(`目标:${COLOR_NAME[targetColor] || '-'}`, 172, 41);
    tex.needsUpdate = true;
  }

  update(1, 1);
  return { sprite, update };
}

export function buildParametricAgv() {
  const root = new THREE.Group();
  root.name = 'ParametricAGV';

  /* 1. 底盘 (400mm × 316mm, +X 为车头) */
  const bodyMat = new THREE.MeshStandardMaterial({
    color: 0x1e3a5f,
    roughness: 0.42,
    metalness: 0.35,
  });
  const deckMat = new THREE.MeshStandardMaterial({
    color: 0x0f172a,
    roughness: 0.55,
    metalness: 0.25,
  });
  const accentMat = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    emissive: 0x0284c7,
    emissiveIntensity: 0.45,
    roughness: 0.3,
  });

  const chassis = new THREE.Mesh(new THREE.BoxGeometry(0.40, 0.068, 0.23), bodyMat);
  chassis.position.set(0, 0.065, 0);
  chassis.castShadow = true;
  chassis.receiveShadow = true;
  root.add(chassis);

  const topDeck = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.014, 0.21), deckMat);
  topDeck.position.set(0, 0.106, 0);
  topDeck.castShadow = true;
  root.add(topDeck);

  /* 车头指示灯条 */
  const frontStrip = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.016, 0.18), accentMat);
  frontStrip.position.set(0.202, 0.075, 0);
  root.add(frontStrip);

  /* 8 路循迹传感器排灯（车头底部） */
  const trackerBar = new THREE.Mesh(
    new THREE.BoxGeometry(0.025, 0.012, 0.15),
    new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.6 })
  );
  trackerBar.position.set(0.21, 0.022, 0);
  root.add(trackerBar);
  for (let i = 0; i < 8; i++) {
    const led = new THREE.Mesh(
      new THREE.BoxGeometry(0.006, 0.006, 0.008),
      new THREE.MeshBasicMaterial({ color: 0xef4444 })
    );
    led.position.set(0.223, 0.022, -0.056 + i * 0.016);
    root.add(led);
  }

  /* 4 只麦轮（外宽约 0.316m，轮径 0.075m） */
  const wheels = [];
  const wheelMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.75 });
  const rimMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.35, metalness: 0.5 });
  const wheelCoords = [
    [0.13, 0.038, -0.14],
    [0.13, 0.038, 0.14],
    [-0.13, 0.038, -0.14],
    [-0.13, 0.038, 0.14],
  ];
  for (const [wx, wy, wz] of wheelCoords) {
    const wGroup = new THREE.Group();
    wGroup.position.set(wx, wy, wz);
    const tire = new THREE.Mesh(new THREE.CylinderGeometry(0.038, 0.038, 0.036, 20), wheelMat);
    tire.rotation.x = Math.PI / 2;
    tire.castShadow = true;
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.04, 12), rimMat);
    hub.rotation.x = Math.PI / 2;
    /* 轮辐刻度，转动时肉眼可见 */
    const spoke = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.008, 0.042), accentMat);
    wGroup.add(tire, hub, spoke);
    root.add(wGroup);
    wheels.push(wGroup);
  }

  /* VL53L0X 激光测距红色光束 */
  const laserMat = new THREE.MeshBasicMaterial({
    color: 0xff2a2a,
    transparent: true,
    opacity: 0.65,
  });
  const laserGeo = new THREE.CylinderGeometry(0.003, 0.003, 1, 8);
  laserGeo.rotateZ(-Math.PI / 2);
  laserGeo.translate(0.5, 0, 0);
  const laserBeam = new THREE.Mesh(laserGeo, laserMat);
  laserBeam.position.set(0.205, 0.095, 0);
  laserBeam.scale.set(0.6, 1, 1);
  root.add(laserBeam);

  /* 2. 三轴机械臂 (140mm / 140mm / 126mm) */
  const jointMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.55, roughness: 0.35 });
  const linkMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.45, roughness: 0.35 });
  const gripMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.35, metalness: 0.3 });

  const basePivot = new THREE.Group();
  basePivot.name = 'Base';
  basePivot.position.set(0.02, 0.115, 0);
  root.add(basePivot);

  const turret = new THREE.Mesh(new THREE.CylinderGeometry(0.052, 0.06, 0.045, 24), jointMat);
  turret.position.y = 0.022;
  turret.castShadow = true;
  basePivot.add(turret);

  const bigPivot = new THREE.Group();
  bigPivot.name = 'Bigarm';
  bigPivot.position.set(0, 0.055, 0);
  basePivot.add(bigPivot);

  const bigLink = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.14, 0.028), linkMat);
  bigLink.position.set(0, 0.07, 0);
  bigLink.castShadow = true;
  const bigMotor = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.042, 16), jointMat);
  bigMotor.rotation.x = Math.PI / 2;
  bigPivot.add(bigLink, bigMotor);

  /* 小臂挂在大臂顶端 (0, 0.14, 0) */
  const smallPivot = new THREE.Group();
  smallPivot.name = 'Smallarm';
  smallPivot.position.set(0, 0.14, 0);
  bigPivot.add(smallPivot);

  const elbowJoint = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.036, 16), jointMat);
  elbowJoint.rotation.x = Math.PI / 2;
  const smallLink = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.022, 0.024), linkMat);
  smallLink.position.set(0.07, 0, 0);
  smallLink.castShadow = true;
  smallPivot.add(elbowJoint, smallLink);

  /* 末端手腕 + 126mm 水平夹爪（平行四边形保持水平） */
  const wristPivot = new THREE.Group();
  wristPivot.position.set(0.14, 0, 0);
  smallPivot.add(wristPivot);

  const eeBar = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.016, 0.036), jointMat);
  eeBar.position.set(0.04, 0, 0);
  eeBar.castShadow = true;
  wristPivot.add(eeBar);

  const gripL = new THREE.Group();
  gripL.name = 'Gripper_L';
  gripL.position.set(0.08, 0, -0.026);
  const jawL = new THREE.Mesh(new THREE.BoxGeometry(0.052, 0.022, 0.01), gripMat);
  jawL.position.set(0.024, 0, 0);
  gripL.add(jawL);

  const gripR = new THREE.Group();
  gripR.name = 'Gripper_R';
  gripR.position.set(0.08, 0, 0.026);
  const jawR = new THREE.Mesh(new THREE.BoxGeometry(0.052, 0.022, 0.01), gripMat);
  jawR.position.set(0.024, 0, 0);
  gripR.add(jawR);

  const carrySlot = new THREE.Group();
  carrySlot.position.set(0.105, -0.004, 0);
  wristPivot.add(gripL, gripR, carrySlot);

  /* 车顶悬浮 HUD 标牌 */
  const hud = makeCarHudSprite();
  root.add(hud.sprite);

  function setArmAngles(baseDeg, bigDeg, smallDeg, gripVal) {
    /* MCD 约定：Base 0°=+X 正值逆时针；Bigarm 90°=竖直向上，前伸减小；Smallarm 0°=水平向前 */
    basePivot.rotation.y = (baseDeg * Math.PI) / 180;
    const bigTilt = ((90 - bigDeg) * Math.PI) / 180;
    bigPivot.rotation.z = -bigTilt;
    /* 平行四边形机构：smallDeg 为绝对角，抵消大臂倾角 */
    const smallAbs = (smallDeg * Math.PI) / 180;
    smallPivot.rotation.z = bigTilt - smallAbs;
    wristPivot.rotation.z = smallAbs;

    const zOff = gripVal ? 0.019 : 0.036;
    gripL.position.z = -zOff;
    gripR.position.z = zOff;
  }

  function spinWheels(deltaDistM) {
    const dRot = -deltaDistM / 0.038;
    for (const w of wheels) {
      w.rotation.z += dRot;
    }
  }

  function updateLaser(vl53Online, vl53Mm, gatePaused) {
    if (!vl53Online) {
      laserBeam.visible = false;
      return;
    }
    laserBeam.visible = true;
    const len = Math.max(0.06, Math.min(1.2, (vl53Mm || 1200) * 0.001));
    laserBeam.scale.set(len, 1, 1);
    laserMat.color.setHex(gatePaused || vl53Mm <= 500 ? 0xff1e1e : 0x38bdf8);
  }

  setArmAngles(0, 90, 0, 0);

  return {
    root,
    carrySlot,
    setArmAngles,
    spinWheels,
    updateLaser,
    updateHud: hud.update,
  };
}
```

### 3.8 `web_twin/src/scene/glbLoader.js`

```javascript
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { DRACOLoader } from 'three/examples/jsm/loaders/DRACOLoader.js';

const gltfLoader = new GLTFLoader();
const dracoLoader = new DRACOLoader();
dracoLoader.setDecoderPath('https://www.gstatic.com/draco/versioned/decoders/1.5.7/');
gltfLoader.setDRACOLoader(dracoLoader);

const GROUP_RULES = [
  { key: 'wheelFL',  re: /^wheel_fl/i },
  { key: 'wheelFR',  re: /^wheel_fr/i },
  { key: 'wheelRL',  re: /^wheel_rl/i },
  { key: 'wheelRR',  re: /^wheel_rr/i },
  { key: 'gripperL', re: /^(gripper_l|grip_l|finger_l|jaw_l)/i },
  { key: 'gripperR', re: /^(gripper_r|grip_r|finger_r|jaw_r)/i },
  { key: 'wrist',    re: /^(wrist|manipulator|ee_|gripper_base)/i },
  { key: 'smallarm', re: /^(smallarm|small_arm|upper_shank|upperarm|forearm|j3)/i },
  { key: 'bigarm',   re: /^(bigarm|big_arm|lower_shank|lowerarm|triplate|j2)/i },
  { key: 'base',     re: /^(base|turret|yaw|rot|j1)(_|$)/i },
  { key: 'chassis',  re: /^(chassis|baselink|base_link|car|body)/i },
];

/**
 * 扫描 GLB 场景中的所有 Mesh，按名称规则 + 空间包围盒回退归类到 11 个刚体组（含 4 只独立麦轮）。
 */
export function classifyGlbMeshes(sceneRoot) {
  sceneRoot.updateMatrixWorld(true);
  const groups = {
    chassis: [],
    wheelFL: [],
    wheelFR: [],
    wheelRL: [],
    wheelRR: [],
    base: [],
    bigarm: [],
    smallarm: [],
    wrist: [],
    gripperL: [],
    gripperR: [],
  };
  const allMeshes = [];
  const box = new THREE.Box3();
  const center = new THREE.Vector3();

  sceneRoot.traverse((obj) => {
    if (!obj.isMesh) return;
    obj.castShadow = true;
    obj.receiveShadow = false;
    allMeshes.push(obj);

    const nm = obj.name || (obj.parent ? obj.parent.name : '');
    let matched = '';
    for (const rule of GROUP_RULES) {
      if (rule.re.test(nm)) {
        matched = rule.key;
        break;
      }
    }

    if (!matched) {
      /* 空间包围盒回退分类 */
      box.setFromObject(obj);
      box.getCenter(center);
      if (center.y < 0.22) {
        matched = 'chassis';
      } else if (center.x >= 0.30) {
        matched = center.z < -0.01 ? 'gripperL' : 'gripperR';
      } else if (center.x >= 0.215 && center.y < 0.335) {
        matched = 'wrist';
      } else if (center.y >= 0.335 && center.x >= 0.145) {
        matched = 'smallarm';
      } else if (center.y >= 0.295) {
        matched = 'bigarm';
      } else {
        matched = 'base';
      }
    }

    groups[matched].push(obj);
  });

  const counts = {};
  for (const [k, list] of Object.entries(groups)) {
    counts[k] = list.length;
  }
  return { groups, counts, totalMeshes: allMeshes.length };
}

export async function probeAndLoadGlb(url) {
  try {
    const head = await fetch(url, { method: 'HEAD' });
    if (!head.ok) return null;
    const ct = head.headers.get('content-type') || '';
    if (ct.includes('text/html')) return null;
  } catch {
    return null;
  }

  return new Promise((resolve) => {
    gltfLoader.load(
      url,
      (gltf) => resolve(gltf.scene),
      undefined,
      () => resolve(null)
    );
  });
}

export function loadGlbFromFile(file) {
  return new Promise((resolve, reject) => {
    const url = URL.createObjectURL(file);
    gltfLoader.load(
      url,
      (gltf) => {
        URL.revokeObjectURL(url);
        resolve(gltf.scene);
      },
      undefined,
      (err) => {
        URL.revokeObjectURL(url);
        reject(err);
      }
    );
  });
}

export function disposeObject3D(obj) {
  if (!obj) return;
  obj.traverse((child) => {
    if (child.geometry) child.geometry.dispose();
    if (child.material) {
      const mats = Array.isArray(child.material) ? child.material : [child.material];
      for (const m of mats) m.dispose();
    }
  });
}
```

### 3.9 `web_twin/src/scene/dxfLoader.js`

```javascript
import * as THREE from 'three';

const LINE_Y = 0.003;

/**
 * 解析 ASCII DXF 的 ENTITIES 段，提取 LINE / ARC / CIRCLE / LWPOLYLINE 实体
 */
export function parseDxfEntities(text) {
  const rawLines = text.split(/\r?\n/);
  const entities = [];
  let inEntities = false;
  let cur = null;

  const flush = () => {
    if (cur) {
      entities.push(cur);
      cur = null;
    }
  };

  for (let i = 0; i < rawLines.length - 1; i += 2) {
    const code = parseInt(rawLines[i].trim(), 10);
    const val = rawLines[i + 1].trim();
    if (Number.isNaN(code)) continue;

    if (!inEntities) {
      if (code === 0 && val === 'SECTION' && i + 3 < rawLines.length) {
        const nextCode = parseInt(rawLines[i + 2].trim(), 10);
        const nextVal = rawLines[i + 3].trim();
        if (nextCode === 2 && nextVal === 'ENTITIES') {
          inEntities = true;
          i += 2;
        }
      }
      continue;
    }

    if (code === 0 && val === 'ENDSEC') {
      flush();
      break;
    }

    if (code === 0) {
      flush();
      if (val === 'LINE' || val === 'ARC' || val === 'CIRCLE' || val === 'LWPOLYLINE') {
        cur = { type: val, vertices: [], closed: false };
      } else {
        cur = null;
      }
      continue;
    }

    if (!cur) continue;

    if (cur.type === 'LINE') {
      if (code === 10) cur.x1 = parseFloat(val);
      else if (code === 20) cur.y1 = parseFloat(val);
      else if (code === 11) cur.x2 = parseFloat(val);
      else if (code === 21) cur.y2 = parseFloat(val);
    } else if (cur.type === 'ARC' || cur.type === 'CIRCLE') {
      if (code === 10) cur.cx = parseFloat(val);
      else if (code === 20) cur.cy = parseFloat(val);
      else if (code === 40) cur.r = parseFloat(val);
      else if (code === 50) cur.a1 = parseFloat(val);
      else if (code === 51) cur.a2 = parseFloat(val);
    } else if (cur.type === 'LWPOLYLINE') {
      if (code === 70) cur.closed = (parseInt(val, 10) & 1) === 1;
      else if (code === 10) cur.vertices.push({ x: parseFloat(val), y: 0, bulge: 0 });
      else if (code === 20 && cur.vertices.length > 0) cur.vertices[cur.vertices.length - 1].y = parseFloat(val);
      else if (code === 42 && cur.vertices.length > 0) cur.vertices[cur.vertices.length - 1].bulge = parseFloat(val);
    }
  }

  flush();
  return entities;
}

/**
 * 将带凸度 (bulge) 的折线段展开为 2D 点列
 */
function expandBulgeSegment(p1, p2, bulge, segs = 14) {
  if (!bulge || Math.abs(bulge) < 1e-6) return [p2];
  const dx = p2.x - p1.x;
  const dy = p2.y - p1.y;
  const chord = Math.hypot(dx, dy);
  if (chord < 1e-6) return [p2];

  const theta = 4 * Math.atan(bulge);
  const r = chord / (2 * Math.sin(Math.abs(theta) / 2));
  const midX = (p1.x + p2.x) * 0.5;
  const midY = (p1.y + p2.y) * 0.5;
  const distToCenter = Math.sqrt(Math.max(0, r * r - (chord * 0.5) * (chord * 0.5)));
  const sign = bulge > 0 ? 1 : -1;
  const dirSign = Math.abs(theta) > Math.PI ? -sign : sign;
  const nx = (-dy / chord) * dirSign;
  const ny = (dx / chord) * dirSign;
  const cx = midX + nx * distToCenter;
  const cy = midY + ny * distToCenter;

  const aStart = Math.atan2(p1.y - cy, p1.x - cx);
  const out = [];
  for (let i = 1; i <= segs; i++) {
    const a = aStart + (theta * i) / segs;
    out.push({ x: cx + r * Math.cos(a), y: cy + r * Math.sin(a) });
  }
  return out;
}

/**
 * 将实体列表采样为 2D 折线集合，并自动过滤外层图框、归一化缩放对齐至 7.5m × 4.5m 场地
 */
export function buildDxfTrackGroup(dxfText, lineMat, makeRibbonFn, lineWidth = 0.05) {
  const entities = parseDxfEntities(dxfText);
  if (entities.length === 0) return null;

  const rawPolys = [];
  for (const e of entities) {
    if (e.type === 'LINE') {
      if ([e.x1, e.y1, e.x2, e.y2].every(Number.isFinite)) {
        rawPolys.push([
          { x: e.x1, y: e.y1 },
          { x: e.x2, y: e.y2 },
        ]);
      }
    } else if (e.type === 'ARC') {
      if (![e.cx, e.cy, e.r, e.a1, e.a2].every(Number.isFinite) || e.r <= 0) continue;
      let a1 = (e.a1 * Math.PI) / 180;
      let a2 = (e.a2 * Math.PI) / 180;
      while (a2 <= a1 + 1e-6) a2 += Math.PI * 2;
      const segs = Math.max(12, Math.round(((a2 - a1) / (Math.PI * 2)) * 48));
      const pts = [];
      for (let i = 0; i <= segs; i++) {
        const a = a1 + ((a2 - a1) * i) / segs;
        pts.push({ x: e.cx + e.r * Math.cos(a), y: e.cy + e.r * Math.sin(a) });
      }
      rawPolys.push(pts);
    } else if (e.type === 'CIRCLE') {
      if (![e.cx, e.cy, e.r].every(Number.isFinite) || e.r <= 0) continue;
      const segs = 40;
      const pts = [];
      for (let i = 0; i <= segs; i++) {
        const a = (Math.PI * 2 * i) / segs;
        pts.push({ x: e.cx + e.r * Math.cos(a), y: e.cy + e.r * Math.sin(a) });
      }
      rawPolys.push(pts);
    } else if (e.type === 'LWPOLYLINE' && e.vertices.length >= 2) {
      const pts = [{ x: e.vertices[0].x, y: e.vertices[0].y }];
      const count = e.closed ? e.vertices.length : e.vertices.length - 1;
      for (let i = 0; i < count; i++) {
        const p1 = e.vertices[i];
        const p2 = e.vertices[(i + 1) % e.vertices.length];
        pts.push(...expandBulgeSegment(p1, p2, p1.bulge));
      }
      rawPolys.push(pts);
    }
  }

  if (rawPolys.length === 0) return null;

  /* 统计全部包围盒，自动判定比例尺 (1:10 图纸 / 1:1 mm / 1:1 m) */
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const poly of rawPolys) {
    for (const p of poly) {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }
  }
  const spanX = maxX - minX;
  const spanY = maxY - minY;
  if (spanX < 1e-3 || spanY < 1e-3) return null;

  /* 过滤外层工程图纸边框（如 850×550 图幅框），保留 750×450 场地内实体 */
  const filteredPolys = rawPolys.filter((poly) => {
    if (poly.length !== 2) return true;
    const len = Math.hypot(poly[1].x - poly[0].x, poly[1].y - poly[0].y);
    const onOuterX = (Math.abs(poly[0].x - minX) < 1e-2 && Math.abs(poly[1].x - minX) < 1e-2) ||
                     (Math.abs(poly[0].x - maxX) < 1e-2 && Math.abs(poly[1].x - maxX) < 1e-2);
    const onOuterY = (Math.abs(poly[0].y - minY) < 1e-2 && Math.abs(poly[1].y - minY) < 1e-2) ||
                     (Math.abs(poly[0].y - maxY) < 1e-2 && Math.abs(poly[1].y - maxY) < 1e-2);
    if ((onOuterX && len > spanY * 0.92) || (onOuterY && len > spanX * 0.92)) {
      /* 若外框明显大于 7500×4500 比例（如 850×550），剔除图纸外框 */
      if (spanX > 800 && spanX < 1000) return false;
      if (spanX > 8000 && spanX < 10000) return false;
    }
    return true;
  });

  const activePolys = filteredPolys.length > 0 ? filteredPolys : rawPolys;

  /* 重新计算有效赛道包围盒与缩放系数 */
  let aMinX = Infinity, aMaxX = -Infinity, aMinY = Infinity, aMaxY = -Infinity;
  for (const poly of activePolys) {
    for (const p of poly) {
      if (p.x < aMinX) aMinX = p.x;
      if (p.x > aMaxX) aMaxX = p.x;
      if (p.y < aMinY) aMinY = p.y;
      if (p.y > aMaxY) aMaxY = p.y;
    }
  }
  const activeSpanX = aMaxX - aMinX;
  let scaleToM = 0.001; /* 默认 mm -> m */
  if (activeSpanX >= 500 && activeSpanX <= 1200) {
    scaleToM = 0.01; /* 1:10 工程图 (1 unit = 10mm) */
  } else if (activeSpanX >= 4 && activeSpanX <= 12) {
    scaleToM = 1.0; /* 已是米制 */
  }

  const cx = (aMinX + aMaxX) * 0.5;
  const cy = (aMinY + aMaxY) * 0.5;

  const group = new THREE.Group();
  group.name = 'DxfArenaTracks';

  for (const poly of activePolys) {
    const pts3 = poly.map(
      (p) => new THREE.Vector3((p.x - cx) * scaleToM + 2.9, LINE_Y, -(p.y - cy) * scaleToM)
    );
    const mesh = makeRibbonFn(pts3, lineWidth, lineMat);
    if (mesh) group.add(mesh);
  }

  return group.children.length > 0 ? group : null;
}

export async function probeAndLoadDxf(url) {
  try {
    const resp = await fetch(url);
    if (!resp.ok) return null;
    const ct = resp.headers.get('content-type') || '';
    if (ct.includes('text/html')) return null;
    const text = await resp.text();
    if (!text.includes('ENTITIES') || !text.includes('SECTION')) return null;
    return text;
  } catch {
    return null;
  }
}

export function loadDxfFromFile(file) {
  return file.text();
}
```

### 3.10 `web_twin/src/twin/twinRig.js`

```javascript
import * as THREE from 'three';

/* 升级存储版本号，自动丢弃旧版单节点绑定缓存 */
const STORAGE_KEY = 'agv_rig_v2';

/* 从 STEP 真实 F686ZZ 轴承与连杆几何测得的精确铰链轴心（米制）与导出初角 */
const DEFAULT_CALIB = {
  originX: 0,
  originY: 0,
  thetaOff: 0,
  scale: 1,
  liftY: 0,
  yawFix: 0,
  /* STEP 导出时大臂前倾 35.4°（相对竖直）-> MCD 大臂角 54.6°；小臂下倾 54.6°（相对水平） */
  glbBigInitDeg: 54.6,
  glbSmallInitDeg: 54.6,
  baseZeroDeg: 0,
  pivots: {
    base:     [0.060, 0.225, -0.010],
    bigarm:   [0.060, 0.290, -0.010],
    smallarm: [0.141, 0.404, -0.010],
    wrist:    [0.222, 0.290, -0.010],
    gripperL: [0.298, 0.298, -0.026],
    gripperR: [0.298, 0.298,  0.007],
  },
};

function shortestAngleDiff(cur, tgt) {
  let d = (tgt - cur) % (Math.PI * 2);
  if (d > Math.PI) d -= Math.PI * 2;
  if (d < -Math.PI) d += Math.PI * 2;
  return d;
}

function makePivotGizmo(colorHex) {
  const g = new THREE.Group();
  const sphere = new THREE.Mesh(
    new THREE.SphereGeometry(0.012, 12, 12),
    new THREE.MeshBasicMaterial({ color: colorHex, depthTest: false })
  );
  sphere.renderOrder = 999;
  const axes = new THREE.AxesHelper(0.055);
  axes.renderOrder = 998;
  g.add(sphere, axes);
  g.visible = false;
  return g;
}

export class TwinRig {
  constructor(scene, parametricAgv) {
    this.scene = scene;
    this.parametricAgv = parametricAgv;
    this.rigRoot = new THREE.Group();
    this.rigRoot.name = 'AgvTwinRig';
    this.rigRoot.add(parametricAgv.root);
    scene.add(this.rigRoot);

    this.customWrapper = null;
    this.customRig = null; /* 重建后的嵌套枢轴骨架 */
    this.autoGroundOffset = 0;
    this.groupCounts = null;
    this.showGizmos = false;
    this.calib = this.loadCalib();

    /* 当前平滑状态 */
    this.curX = 0;
    this.curZ = -1.4;
    this.curYaw = 0;
    this.curBase = 0;
    this.curBig = 90;
    this.curSmall = 0;
    this.curGrip = 0;
    this.inited = false;

    /* 目标状态 */
    this.tgt = {
      xMm: 0,
      yMm: 1400,
      thDeg: 0,
      baseDeg: 0,
      bigDeg: 90,
      smallDeg: 0,
      grip: 0,
      carMode: 1,
      targetColor: 1,
      vl53Online: 1,
      vl53Mm: 1200,
      gatePaused: 0,
    };

    /* 实时运行轨迹尾迹线 */
    this.maxTrail = 900;
    this.trailPts = new Float32Array(this.maxTrail * 3);
    this.trailCount = 0;
    this.lastTrailPos = new THREE.Vector3(999, 0, 999);
    this.trailGeo = new THREE.BufferGeometry();
    this.trailGeo.setAttribute('position', new THREE.BufferAttribute(this.trailPts, 3));
    this.trailGeo.setDrawRange(0, 0);
    this.trailLine = new THREE.Line(
      this.trailGeo,
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 })
    );
    this.trailLine.frustumCulled = false;
    scene.add(this.trailLine);
  }

  loadCalib() {
    try {
      const raw = localStorage.getItem(STORAGE_KEY);
      if (!raw) return structuredClone(DEFAULT_CALIB);
      const parsed = JSON.parse(raw);
      return {
        ...structuredClone(DEFAULT_CALIB),
        ...parsed,
        pivots: {
          ...structuredClone(DEFAULT_CALIB.pivots),
          ...(parsed.pivots || {}),
        },
      };
    } catch {
      return structuredClone(DEFAULT_CALIB);
    }
  }

  saveCalib() {
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(this.calib));
    } catch {
      /* ignore */
    }
  }

  resetCalib() {
    this.calib = structuredClone(DEFAULT_CALIB);
    this.applyCustomTransform();
    this.rebuildPivotPositions();
    this.saveCalib();
  }

  /**
   * 使用 pivot.attach(mesh) 在真实铰链轴心重建严格嵌套父子运动链：
   * Chassis -> BasePivot -> BigarmPivot -> SmallarmPivot -> WristPivot -> GripperL / GripperR
   */
  setCustomAgv(glbScene, groups, counts) {
    if (this.customWrapper) {
      this.rigRoot.remove(this.customWrapper);
    }

    const wrapper = new THREE.Group();
    wrapper.name = 'CustomAgvWrapper';
    wrapper.add(glbScene);
    this.rigRoot.add(wrapper);
    this.rigRoot.updateMatrixWorld(true);

    const p = this.calib.pivots;
    const chassisGroup = new THREE.Group();
    chassisGroup.name = 'ChassisGroup';

    const basePivot = new THREE.Group();
    basePivot.name = 'BasePivot';
    basePivot.position.set(...p.base);

    const bigarmPivot = new THREE.Group();
    bigarmPivot.name = 'BigarmPivot';
    bigarmPivot.position.set(
      p.bigarm[0] - p.base[0],
      p.bigarm[1] - p.base[1],
      p.bigarm[2] - p.base[2]
    );

    const smallarmPivot = new THREE.Group();
    smallarmPivot.name = 'SmallarmPivot';
    smallarmPivot.position.set(
      p.smallarm[0] - p.bigarm[0],
      p.smallarm[1] - p.bigarm[1],
      p.smallarm[2] - p.bigarm[2]
    );

    const wristPivot = new THREE.Group();
    wristPivot.name = 'WristPivot';
    wristPivot.position.set(
      p.wrist[0] - p.smallarm[0],
      p.wrist[1] - p.smallarm[1],
      p.wrist[2] - p.smallarm[2]
    );

    const gripperLPivot = new THREE.Group();
    gripperLPivot.name = 'GripperLPivot';
    gripperLPivot.position.set(
      p.gripperL[0] - p.wrist[0],
      p.gripperL[1] - p.wrist[1],
      p.gripperL[2] - p.wrist[2]
    );

    const gripperRPivot = new THREE.Group();
    gripperRPivot.name = 'GripperRPivot';
    gripperRPivot.position.set(
      p.gripperR[0] - p.wrist[0],
      p.gripperR[1] - p.wrist[1],
      p.gripperR[2] - p.wrist[2]
    );

    /* 夹爪两指内侧夹持面中心锚点（平行四连杆夹紧 40mm 料箱时两指内缩 dx=-7mm，
     * 锯齿夹持面覆盖 local x = 0.098..0.146m，锚点置于 0.120m 使 40mm 料箱稳稳嵌于两指正中） */
    const gripAnchor = new THREE.Group();
    gripAnchor.name = 'GripAnchor';
    gripAnchor.position.set(0.120, 0.007, 0);

    /* 为 4 只独立 CAD 麦轮在真实轮轴心创建旋转枢轴 */
    const wheelKeys = [
      { key: 'wheelFL', side: -1 },
      { key: 'wheelFR', side:  1 },
      { key: 'wheelRL', side: -1 },
      { key: 'wheelRR', side:  1 },
    ];
    const wheelPivots = [];
    const wBox = new THREE.Box3();
    const wCenter = new THREE.Vector3();

    /* 嵌套骨架 */
    wrapper.add(chassisGroup);
    chassisGroup.add(basePivot);
    basePivot.add(bigarmPivot);
    bigarmPivot.add(smallarmPivot);
    smallarmPivot.add(wristPivot);
    wristPivot.add(gripperLPivot, gripperRPivot, gripAnchor);

    for (const wk of wheelKeys) {
      const list = groups[wk.key] || [];
      if (list.length === 0) continue;
      wBox.makeEmpty();
      for (const m of list) wBox.expandByObject(m);
      wBox.getCenter(wCenter);
      const wp = new THREE.Group();
      wp.name = `${wk.key}Pivot`;
      wp.position.copy(wCenter);
      chassisGroup.add(wp);
      wheelPivots.push({ pivot: wp, side: wk.side, list });
    }

    /* 先刷新骨架世界矩阵，再通过 attach() 无位移挂载所有零件 */
    wrapper.updateMatrixWorld(true);

    const attachList = (pivot, list) => {
      for (const mesh of list) {
        pivot.attach(mesh);
      }
    };
    attachList(chassisGroup, groups.chassis);
    for (const wp of wheelPivots) {
      attachList(wp.pivot, wp.list);
    }
    attachList(basePivot, groups.base);
    attachList(bigarmPivot, groups.bigarm);
    attachList(smallarmPivot, groups.smallarm);
    attachList(wristPivot, groups.wrist);
    attachList(gripperLPivot, groups.gripperL);
    attachList(gripperRPivot, groups.gripperR);

    /* 移除原空壳 glbScene 节点 */
    wrapper.remove(glbScene);

    /* 为各铰链挂载可视化 Gizmo */
    const gizmos = {
      base:     makePivotGizmo(0x38bdf8),
      bigarm:   makePivotGizmo(0xf59e0b),
      smallarm: makePivotGizmo(0x10b981),
      wrist:    makePivotGizmo(0xa855f7),
      gripperL: makePivotGizmo(0xef4444),
      gripperR: makePivotGizmo(0xef4444),
    };
    basePivot.add(gizmos.base);
    bigarmPivot.add(gizmos.bigarm);
    smallarmPivot.add(gizmos.smallarm);
    wristPivot.add(gizmos.wrist);
    gripperLPivot.add(gizmos.gripperL);
    gripperRPivot.add(gizmos.gripperR);

    this.customWrapper = wrapper;
    this.customRig = {
      chassisGroup,
      wheelPivots,
      basePivot,
      bigarmPivot,
      smallarmPivot,
      wristPivot,
      gripperLPivot,
      gripperRPivot,
      gripperLBasePos: gripperLPivot.position.clone(),
      gripperRBasePos: gripperRPivot.position.clone(),
      gripAnchor,
      gizmos,
    };
    this.groupCounts = counts;
    this.setShowGizmos(this.showGizmos);

    /* 自动测算底盘轮底 min.y，精准贴地 y = 0.000 */
    wrapper.position.set(0, 0, 0);
    wrapper.scale.set(1, 1, 1);
    wrapper.updateMatrixWorld(true);
    const chassisBox = new THREE.Box3().setFromObject(chassisGroup);
    this.autoGroundOffset = isFinite(chassisBox.min.y) ? -chassisBox.min.y : 0;

    this.parametricAgv.root.visible = false;
    this.applyCustomTransform();
    this.applyCustomRigAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
  }

  /**
   * 微调某铰链轴心时保持已挂载零件世界位置不变（先暂存到 wrapper，移枢轴后再 attach 回去）
   */
  rebuildPivotPositions() {
    if (!this.customRig || !this.customWrapper) return;
    const r = this.customRig;
    const p = this.calib.pivots;

    /* 先将所有枢轴归零到导出态再调整轴心 */
    r.basePivot.rotation.set(0, 0, 0);
    r.bigarmPivot.rotation.set(0, 0, 0);
    r.smallarmPivot.rotation.set(0, 0, 0);
    r.wristPivot.rotation.set(0, 0, 0);
    r.gripperLPivot.rotation.set(0, 0, 0);
    r.gripperRPivot.rotation.set(0, 0, 0);
    r.gripperLPivot.position.copy(r.gripperLBasePos);
    r.gripperRPivot.position.copy(r.gripperRBasePos);
    this.customWrapper.updateMatrixWorld(true);

    const saved = [
      [r.basePivot,     r.basePivot.children.filter((c) => c.isMesh)],
      [r.bigarmPivot,   r.bigarmPivot.children.filter((c) => c.isMesh)],
      [r.smallarmPivot, r.smallarmPivot.children.filter((c) => c.isMesh)],
      [r.wristPivot,    r.wristPivot.children.filter((c) => c.isMesh)],
      [r.gripperLPivot, r.gripperLPivot.children.filter((c) => c.isMesh)],
      [r.gripperRPivot, r.gripperRPivot.children.filter((c) => c.isMesh)],
    ];
    for (const [, meshes] of saved) {
      for (const m of meshes) this.customWrapper.attach(m);
    }

    r.basePivot.position.set(...p.base);
    r.bigarmPivot.position.set(p.bigarm[0] - p.base[0], p.bigarm[1] - p.base[1], p.bigarm[2] - p.base[2]);
    r.smallarmPivot.position.set(p.smallarm[0] - p.bigarm[0], p.smallarm[1] - p.bigarm[1], p.smallarm[2] - p.bigarm[2]);
    r.wristPivot.position.set(p.wrist[0] - p.smallarm[0], p.wrist[1] - p.smallarm[1], p.wrist[2] - p.smallarm[2]);
    r.gripperLPivot.position.set(p.gripperL[0] - p.wrist[0], p.gripperL[1] - p.wrist[1], p.gripperL[2] - p.wrist[2]);
    r.gripperRPivot.position.set(p.gripperR[0] - p.wrist[0], p.gripperR[1] - p.wrist[1], p.gripperR[2] - p.wrist[2]);
    r.gripperLBasePos.copy(r.gripperLPivot.position);
    r.gripperRBasePos.copy(r.gripperRPivot.position);
    this.customWrapper.updateMatrixWorld(true);

    for (const [pivot, meshes] of saved) {
      for (const m of meshes) pivot.attach(m);
    }
    this.applyCustomRigAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
  }

  setShowGizmos(show) {
    this.showGizmos = !!show;
    if (!this.customRig) return;
    for (const g of Object.values(this.customRig.gizmos)) {
      g.visible = this.showGizmos;
    }
  }

  getGripAnchor() {
    return this.customRig ? this.customRig.gripAnchor : this.parametricAgv.carrySlot;
  }

  restoreParametric() {
    if (this.customWrapper) {
      this.rigRoot.remove(this.customWrapper);
      this.customWrapper = null;
      this.customRig = null;
      this.autoGroundOffset = 0;
      this.groupCounts = null;
    }
    this.parametricAgv.root.visible = true;
  }

  applyCustomTransform() {
    if (!this.customWrapper) return;
    const s = Number(this.calib.scale) || 1;
    this.customWrapper.scale.set(s, s, s);
    this.customWrapper.position.y = this.autoGroundOffset * s + (Number(this.calib.liftY) || 0);
    this.customWrapper.rotation.y = ((Number(this.calib.yawFix) || 0) * Math.PI) / 180;
  }

  applyCustomRigAngles(baseDeg, bigDeg, smallDeg, gripVal) {
    if (!this.customRig) return;
    const r = this.customRig;
    const DEG2RAD = Math.PI / 180;

    /* 1. 底座：0° 朝车头 +X，+90° 逆时针转向小车左侧，-90° 顺时针转向小车右侧 */
    r.basePivot.rotation.y = (baseDeg + (Number(this.calib.baseZeroDeg) || 0)) * DEG2RAD;

    /* 2. 大臂：STEP 导出角 glbBigInitDeg=54.6°；输入 90° 时逆时针转 +35.4° 至竖直向上 */
    const bigInit = Number(this.calib.glbBigInitDeg ?? 54.6);
    const bigRotZ = (bigDeg - bigInit) * DEG2RAD;
    r.bigarmPivot.rotation.z = bigRotZ;

    /* 3. 小臂：STEP 导出时下倾 glbSmallInitDeg=54.6°；输入 0° 时保持水平向前 (+X) */
    const smallInit = Number(this.calib.glbSmallInitDeg ?? 54.6);
    const smallWorldRotZ = (smallInit - smallDeg) * DEG2RAD;
    const smallRotZ = smallWorldRotZ - bigRotZ;
    r.smallarmPivot.rotation.z = smallRotZ;

    /* 4. 腕部平行四边形自动水平补偿：抵消大臂 + 小臂旋转，夹爪始终保持水平 */
    r.wristPivot.rotation.z = -(bigRotZ + smallRotZ);

    /* 5. 平行四连杆平移夹爪（两指始终保持平行，不呈剪刀式张角）：
     *    GLB 导出态为两指闭合；gripVal=1 时两指平移外展至 ±20mm 贴合 40mm 料箱（沿曲柄弧微缩 dx=-7mm），
     *    gripVal=0 时两指平移外展至 ±32mm 敞开避让（沿曲柄弧后缩 dx=-18mm）。
     */
    const t = Math.max(0, Math.min(1, Number(gripVal) || 0)); /* 0=敞开, 1=夹紧40mm料箱 */
    const openZ = 0.032 + (0.020 - 0.032) * t;
    const retractX = -0.018 + (-0.007 - -0.018) * t;
    r.gripperLPivot.rotation.set(0, 0, 0);
    r.gripperRPivot.rotation.set(0, 0, 0);
    r.gripperLPivot.position.set(
      r.gripperLBasePos.x + retractX,
      r.gripperLBasePos.y,
      r.gripperLBasePos.z - openZ
    );
    r.gripperRPivot.position.set(
      r.gripperRBasePos.x + retractX,
      r.gripperRBasePos.y,
      r.gripperRBasePos.z + openZ
    );
  }

  clearTrail() {
    this.trailCount = 0;
    this.trailGeo.setDrawRange(0, 0);
    this.lastTrailPos.set(999, 0, 999);
  }

  setTargetFromTelemetry(d) {
    this.tgt.xMm = Number(d.mcd_x ?? 0);
    this.tgt.yMm = Number(d.mcd_y ?? (d.car_mode === 2 ? -1400 : 1400));
    this.tgt.thDeg = Number(d.mcd_th ?? 0);
    this.tgt.baseDeg = Number(d.mcd_b ?? 0);
    this.tgt.bigDeg = Number(d.mcd_l ?? 90);
    this.tgt.smallDeg = Number(d.mcd_s ?? 0);
    this.tgt.grip = Number(d.mcd_g ?? 0);
    this.tgt.carMode = Number(d.car_mode ?? 1);
    this.tgt.targetColor = Number(d.target_color ?? 1);
    this.tgt.vl53Online = Number(d.vl53_online ?? 1);
    this.tgt.vl53Mm = Number(d.vl53_mm ?? 1200);
    this.tgt.gatePaused = Number(d.gate_paused ?? 0);
  }

  update(dt, manualArm = null) {
    const tx = (this.tgt.xMm + (Number(this.calib.originX) || 0)) * 0.001;
    const tz = -(this.tgt.yMm + (Number(this.calib.originY) || 0)) * 0.001;
    const tyaw = ((this.tgt.thDeg + (Number(this.calib.thetaOff) || 0)) * Math.PI) / 180;

    const tgtBase = manualArm ? manualArm.base : this.tgt.baseDeg;
    const tgtBig = manualArm ? manualArm.big : this.tgt.bigDeg;
    const tgtSmall = manualArm ? manualArm.small : this.tgt.smallDeg;
    const tgtGrip = manualArm ? manualArm.grip : this.tgt.grip;

    if (!this.inited || Math.hypot(tx - this.curX, tz - this.curZ) > 1.2) {
      this.curX = tx;
      this.curZ = tz;
      this.curYaw = tyaw;
      this.curBase = tgtBase;
      this.curBig = tgtBig;
      this.curSmall = tgtSmall;
      this.curGrip = tgtGrip;
      this.inited = true;
    } else {
      const k = 1 - Math.exp(-14 * dt);
      const prevX = this.curX;
      const prevZ = this.curZ;
      const prevYaw = this.curYaw;
      this.curX += (tx - this.curX) * k;
      this.curZ += (tz - this.curZ) * k;
      this.curYaw += shortestAngleDiff(this.curYaw, tyaw) * k;

      const dx = this.curX - prevX;
      const dz = this.curZ - prevZ;
      const dYaw = shortestAngleDiff(prevYaw, this.curYaw);
      const fwdDot = dx * Math.cos(this.curYaw) - dz * Math.sin(this.curYaw);
      this.parametricAgv.spinWheels(fwdDot);

      /* 驱动真实 CAD 四只麦轮同步滚转（前行 + 差速转向） */
      if (this.customRig && this.customRig.wheelPivots) {
        const wheelRadius = 0.0565;
        const halfTrack = 0.176;
        for (const wp of this.customRig.wheelPivots) {
          const ds = fwdDot + wp.side * dYaw * halfTrack;
          wp.pivot.rotation.z -= ds / wheelRadius;
        }
      }

      const ka = 1 - Math.exp(-14 * dt);
      this.curBase += (tgtBase - this.curBase) * ka;
      this.curBig += (tgtBig - this.curBig) * ka;
      this.curSmall += (tgtSmall - this.curSmall) * ka;
      this.curGrip += (tgtGrip - this.curGrip) * ka;
    }

    this.rigRoot.position.set(this.curX, 0, this.curZ);
    this.rigRoot.rotation.y = this.curYaw;

    this.parametricAgv.setArmAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
    this.parametricAgv.updateLaser(this.tgt.vl53Online, this.tgt.vl53Mm, this.tgt.gatePaused);
    this.parametricAgv.updateHud(this.tgt.carMode, this.tgt.targetColor);

    if (this.customRig) {
      this.applyCustomRigAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
    }

    /* 追加地面轨迹尾迹 */
    if (Math.hypot(this.curX - this.lastTrailPos.x, this.curZ - this.lastTrailPos.z) >= 0.03) {
      if (this.trailCount >= this.maxTrail) {
        this.trailPts.copyWithin(0, 3);
        this.trailCount = this.maxTrail - 1;
      }
      const idx = this.trailCount * 3;
      this.trailPts[idx] = this.curX;
      this.trailPts[idx + 1] = 0.012;
      this.trailPts[idx + 2] = this.curZ;
      this.trailCount++;
      this.lastTrailPos.set(this.curX, 0.012, this.curZ);
      this.trailGeo.attributes.position.needsUpdate = true;
      this.trailGeo.setDrawRange(0, this.trailCount);
    }
  }

  getWorldPosition(out = new THREE.Vector3()) {
    return out.set(this.curX, 0.12, this.curZ);
  }
}
```

### 3.11 `web_twin/src/twin/espClient.js`

```javascript
export class EspClient {
  constructor() {
    this.baseUrl = '';
    this.enabled = false;
    this.timer = null;
    this.inFlight = false;
    this.lastData = null;
    this.connected = false;
    this.onData = null;
  }

  setBaseUrl(url) {
    this.baseUrl = (url || '').trim().replace(/\/+$/, '');
  }

  apiPath(path) {
    return this.baseUrl ? `${this.baseUrl}${path}` : path;
  }

  start(onData) {
    this.onData = onData;
    this.enabled = true;
    if (this.timer) clearInterval(this.timer);
    this.poll();
    this.timer = setInterval(() => this.poll(), 50); /* 20 Hz */
  }

  stop() {
    this.enabled = false;
    if (this.timer) {
      clearInterval(this.timer);
      this.timer = null;
    }
  }

  async poll() {
    if (!this.enabled || this.inFlight) return;
    this.inFlight = true;
    const ctrl = new AbortController();
    const tid = setTimeout(() => ctrl.abort(), 1200);
    try {
      const res = await fetch(this.apiPath('/api/status'), {
        cache: 'no-store',
        signal: ctrl.signal,
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const data = await res.json();
      this.connected = true;
      this.lastData = data;
      if (this.onData) this.onData(data, true);
    } catch {
      this.connected = false;
      if (this.onData) this.onData({ online: false }, false);
    } finally {
      clearTimeout(tid);
      this.inFlight = false;
    }
  }

  async sendPost(path) {
    const res = await fetch(this.apiPath(path), { method: 'POST' });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.json().catch(() => ({ ok: true }));
  }

  setCarMode(car) {
    return this.sendPost(`/api/mode?car=${car}`);
  }

  requestStart() {
    return this.sendPost('/api/start');
  }

  requestReset() {
    return this.sendPost('/api/reset');
  }

  requestEstop() {
    return this.sendPost('/api/estop');
  }
}
```

### 3.12 `web_twin/src/twin/mockSimulator.js`

```javascript
/* 与 ESP32/src/mcd_twin.h 完全一致的通道① 8085mm 几何参数 */
const R = 300;
const ARC90 = (Math.PI / 2) * R;
const L_START_CP1 = 500;
const L_CP1_T1 = 250;
const L_T1_CP2 = 540;
const L_CP2_T2 = 260;
const L_T2_CP3 = 250;
const L_CENTER = 2600;
const L_CP35_T3 = 250;
const L_T3_CP4 = 260;
const L_CP4_T4 = 540;
const L_T4_PARK = 750;

const S_CP1 = L_START_CP1;
const S_T1_IN = S_CP1 + L_CP1_T1;
const S_T1_OUT = S_T1_IN + ARC90;
const S_CP2 = S_T1_OUT + L_T1_CP2;
const S_T2_IN = S_CP2 + L_CP2_T2;
const S_T2_OUT = S_T2_IN + ARC90;
const S_CP3 = S_T2_OUT + L_T2_CP3;
const S_CP35 = S_CP3 + L_CENTER;
const S_T3_IN = S_CP35 + L_CP35_T3;
const S_T3_OUT = S_T3_IN + ARC90;
const S_CP4 = S_T3_OUT + L_T3_CP4;
const S_T4_IN = S_CP4 + L_CP4_T4;
const S_T4_OUT = S_T4_IN + ARC90;
const S_PARK = S_T4_OUT + L_T4_PARK;

const S_GATE_STOP = S_CP3 + 980; /* 通道①闸杆前停等弧长 */

function evalTrackPose(carMode, s) {
  const yTop = R + L_T1_CP2 + L_CP2_T2 + R; /* 1400 */
  const xT1 = L_START_CP1 + L_CP1_T1;       /* 750 */
  const xV1 = xT1 + R;                      /* 1050 */
  const xT2c = xV1 + R;                     /* 1350 */
  const xCp3 = xT2c + L_T2_CP3;             /* 1600 */
  const xCp35 = xCp3 + L_CENTER;            /* 4200 */
  const xT3c = xCp35 + L_CP35_T3;           /* 4450 */
  const xV2 = xT3c + R;                     /* 4750 */
  const xT4c = xV2 + R;                     /* 5050 */

  let lx = 0, ly = yTop, lth = 0;
  if (s <= S_T1_IN) {
    lx = s; ly = yTop; lth = 0;
  } else if (s <= S_T1_OUT) {
    const a = (s - S_T1_IN) / R;
    lx = xT1 + R * Math.sin(a);
    ly = (yTop - R) + R * Math.cos(a);
    lth = -a * (180 / Math.PI);
  } else if (s <= S_T2_IN) {
    lx = xV1;
    ly = (yTop - R) - (s - S_T1_OUT);
    lth = -90;
  } else if (s <= S_T2_OUT) {
    const a = (s - S_T2_IN) / R;
    lx = xT2c - R * Math.cos(a);
    ly = R - R * Math.sin(a);
    lth = -90 + a * (180 / Math.PI);
  } else if (s <= S_T3_IN) {
    lx = xT2c + (s - S_T2_OUT);
    ly = 0;
    lth = 0;
  } else if (s <= S_T3_OUT) {
    const a = (s - S_T3_IN) / R;
    lx = xT3c + R * Math.sin(a);
    ly = R - R * Math.cos(a);
    lth = a * (180 / Math.PI);
  } else if (s <= S_T4_IN) {
    lx = xV2;
    ly = R + (s - S_T3_OUT);
    lth = 90;
  } else if (s <= S_T4_OUT) {
    const a = (s - S_T4_IN) / R;
    lx = xT4c - R * Math.cos(a);
    ly = (yTop - R) + R * Math.sin(a);
    lth = 90 - a * (180 / Math.PI);
  } else {
    lx = xT4c + (s - S_T4_OUT);
    ly = yTop;
    lth = 0;
  }

  if (carMode === 2) {
    ly = -ly;
    lth = -lth;
  }
  return { x: Math.round(lx), y: Math.round(ly), th: Math.round(lth) };
}

function approach(cur, tgt, maxStep) {
  const d = tgt - cur;
  if (d > maxStep) return cur + maxStep;
  if (d < -maxStep) return cur - maxStep;
  return tgt;
}

export class MockSimulator {
  constructor() {
    this.carMode = 1;
    this.targetColor = 1;
    this.speedScale = 1;
    this.gateMode = 'auto'; /* 'auto' | 'open' | 'closed' */
    this.restart();
  }

  restart() {
    this.s = 0;
    this.state = 1;
    this.stageT = 0;
    this.subStep = 0;
    this.gateDone = false;
    this.gateClosed = false;
    this.alignMm = 0;
    this.alignGoalMm = 0;
    this.baseDeg = 0;
    this.bigDeg = 90;
    this.smallDeg = 0;
    this.grip = 0;
    this.cp2Phase = 0;
    this.cp2Slot = 0;
    this.cp2Cx = 0;
    this.cp2YawX10 = 0;
  }

  setCarMode(mode) {
    this.carMode = mode === 2 ? 2 : 1;
    this.restart();
  }

  setTargetColor(c) {
    this.targetColor = c;
    this.restart();
  }

  setSpeedScale(spd) {
    this.speedScale = spd;
  }

  cycleGateMode() {
    if (this.gateMode === 'auto') this.gateMode = 'closed';
    else if (this.gateMode === 'closed') this.gateMode = 'open';
    else this.gateMode = 'auto';
    return this.gateMode;
  }

  step(rawDt) {
    const dt = Math.min(0.05, rawDt) * this.speedScale;
    this.stageT += dt;

    /* 底座转角：+90°=逆时针(车左侧), -90°=顺时针(车右侧)
     * - CP1 扫码立架：小车1在左侧(+90°)，小车2在右侧(-90°)
     * - CP2 取料台(-X侧)：小车1朝-Y故在右侧(-90°)，小车2朝+Y故在左侧(+90°)
     * - CP4 放料台(+X外侧)：小车1朝+Y故在右侧(-90°)，小车2朝-Y故在左侧(+90°)
     */
    const scanBase = this.carMode === 1 ? 90 : -90;
    const pickBase = this.carMode === 1 ? -90 : 90;
    const dropBase = this.carMode === 1 ? -90 : 90;

    const cruiseV = 580; /* mm/s */
    const turnV = 440;
    const apprV = 340;
    const baseSlew = 75;
    const armSlew = 55;

    let tgtBase = this.baseDeg;
    let tgtBig = this.bigDeg;
    let tgtSmall = this.smallDeg;
    let vl53Mm = 1800;
    let gatePaused = 0;

    switch (this.state) {
      case 1: /* WAIT_START */
        if (this.stageT >= 0.8) this.go(2);
        break;
      case 2: /* LEAVE_BOX */
        this.s += 550 * dt;
        if (this.s >= 180) this.go(3);
        break;
      case 3: /* TO_CP1 */
        this.s += apprV * dt;
        if (this.s >= S_CP1) { this.s = S_CP1; this.go(4); }
        break;
      case 4: /* BRAKE_CP1 */
        if (this.stageT >= 0.35) this.go(5);
        break;
      case 5: /* CP1_TURN */
        tgtBase = scanBase;
        if (Math.abs(this.baseDeg - tgtBase) < 1) this.go(6);
        break;
      case 6: /* CP1_SCAN */
        if (this.stageT >= 1.2) this.go(7);
        break;
      case 7: /* CP1_HOME */
        tgtBase = 0;
        if (Math.abs(this.baseDeg) < 1) this.go(8);
        break;
      case 8: /* DEPART_CP1 */
        this.s += cruiseV * dt;
        if (this.s >= S_CP1 + 160) this.go(9);
        break;
      case 9: /* CP1_TO_TURN90 */
        this.s += turnV * dt;
        if (this.s >= S_T1_OUT + 120) this.go(10);
        break;
      case 10: /* TO_CP2 */
        this.s += apprV * dt;
        if (this.s >= S_CP2) { this.s = S_CP2; this.go(11); }
        break;
      case 11: /* BRAKE_CP2 */
        if (this.stageT >= 0.35) this.go(12);
        break;
      case 12: /* CP2_TURN */
        tgtBase = pickBase;
        if (Math.abs(this.baseDeg - tgtBase) < 1) {
          /* 红=S1(-110mm), 绿=S2(0mm), 蓝=S3(+110mm)，小车1/2均与料台槽位严格对齐 */
          this.cp2Slot = this.targetColor;
          this.alignGoalMm = this.targetColor === 1 ? -110 : (this.targetColor === 3 ? 110 : 0);
          this.alignMm = 0;
          this.cp2Phase = 1;
          this.cp2YawX10 = 0;
          this.go(13);
        }
        break;
      case 13: /* CP2_ALIGN */ {
        const goalCx = this.carMode === 1 ? 360 : 335;
        if (this.stageT < 0.45) {
          this.cp2Phase = 1; /* 定工位 */
          this.cp2Cx = goalCx - Math.round((this.alignGoalMm - this.alignMm) * 1.22);
        } else if (this.stageT < 0.75) {
          this.cp2Phase = 2; /* 停稳观测 */
          this.cp2Cx = goalCx - Math.round((this.alignGoalMm - this.alignMm) * 1.22);
        } else {
          this.cp2Phase = 3; /* 有界点动 */
          this.alignMm = approach(this.alignMm, this.alignGoalMm, 190 * dt);
          this.s = S_CP2 + this.alignMm;
          const remMm = this.alignGoalMm - this.alignMm;
          this.cp2Cx = goalCx - Math.round(remMm * 1.22);
          this.cp2YawX10 = Math.max(-15, Math.min(15, Math.round(remMm * 0.4)));
          if (Math.abs(remMm) < 1 && this.stageT >= 1.35) {
            this.cp2Phase = 4; /* 已锁定 */
            this.cp2Cx = goalCx;
            this.cp2YawX10 = 0;
            this.subStep = 0;
            this.go(14);
          }
        }
        break;
      }
      case 14: /* CP2_GRASP */
        if (this.subStep === 0) {
          this.grip = 0; tgtBig = 54; tgtSmall = 14;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5 && Math.abs(this.smallDeg - tgtSmall) < 1.5) {
            this.subStep = 1; this.stageT = 0;
          }
        } else if (this.subStep === 1) {
          tgtBig = 41; tgtSmall = 27;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5 && Math.abs(this.smallDeg - tgtSmall) < 1.5) {
            this.subStep = 2; this.stageT = 0;
          }
        } else if (this.subStep === 2) {
          this.grip = 1;
          if (this.stageT >= 0.35) { this.subStep = 3; this.stageT = 0; }
        } else if (this.subStep === 3) {
          tgtBig = 65; tgtSmall = 6;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5) { this.subStep = 4; this.stageT = 0; }
        } else if (this.subStep === 4) {
          tgtBig = 90; tgtSmall = 0;
          if (Math.abs(this.bigDeg - 90) < 1.5) { this.subStep = 5; this.stageT = 0; }
        } else {
          tgtBase = 0;
          if (Math.abs(this.baseDeg) < 1.5) this.go(15);
        }
        break;
      case 15: /* DEPART_CP2 */
        this.cp2Phase = 0;
        this.cp2Slot = 0;
        this.cp2Cx = 0;
        this.cp2YawX10 = 0;
        this.s += cruiseV * dt;
        if (this.s >= S_CP2 + 180) this.go(16);
        break;
      case 16: /* CP2_TO_CP3 */
        this.s += turnV * dt;
        if (this.s >= S_CP3) { this.s = S_CP3; this.go(17); }
        break;
      case 17: /* BRAKE_CP3 */
        if (this.stageT >= 0.25) this.go(18);
        break;
      case 18: /* DEPART_CP3 */
        this.s += cruiseV * dt;
        if (this.s >= S_CP3 + 160) this.go(19);
        break;
      case 19: /* CENTER_STRAIGHT */ {
        const distToGate = S_GATE_STOP + 240 - this.s;
        const shouldClose =
          this.gateMode === 'closed' ||
          (this.gateMode === 'auto' && !this.gateDone && this.s >= S_GATE_STOP - 180);
        this.gateClosed = shouldClose;

        if (shouldClose && distToGate > 0 && distToGate < 520) {
          vl53Mm = Math.max(220, Math.round(distToGate));
        }

        if (shouldClose && this.s >= S_GATE_STOP) {
          gatePaused = 1;
          vl53Mm = 260;
          if (this.gateMode === 'auto' && this.stageT >= 2.2) {
            this.gateDone = true;
            this.gateClosed = false;
          }
        } else {
          if (!shouldClose) this.stageT = 0;
          this.s += cruiseV * dt;
          if (this.s >= S_CP35) { this.s = S_CP35; this.go(20); }
        }
        break;
      }
      case 20: /* BRAKE_CP35 */
        this.gateClosed = this.gateMode === 'closed';
        if (this.stageT >= 0.25) this.go(21);
        break;
      case 21: /* EXIT_TURN */
        this.s += turnV * dt;
        if (this.s >= S_T3_OUT + 80) this.go(22);
        break;
      case 22: /* TO_CP4 */
        this.s += apprV * dt;
        if (this.s >= S_CP4) { this.s = S_CP4; this.go(23); }
        break;
      case 23: /* BRAKE_CP4 */
        if (this.stageT >= 0.35) { this.subStep = 0; this.go(24); }
        break;
      case 24: /* CP4_DROP: 先悬停台面上方，再下探对准台面中心松爪 */
        if (this.subStep === 0) {
          tgtBase = dropBase;
          if (Math.abs(this.baseDeg - tgtBase) < 1.5) { this.subStep = 1; this.stageT = 0; }
        } else if (this.subStep === 1) {
          tgtBig = 54; tgtSmall = 14;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5 && Math.abs(this.smallDeg - tgtSmall) < 1.5) {
            this.subStep = 2; this.stageT = 0;
          }
        } else if (this.subStep === 2) {
          tgtBig = 41; tgtSmall = 27;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5 && Math.abs(this.smallDeg - tgtSmall) < 1.5 && this.stageT >= 0.20) {
            this.subStep = 3; this.stageT = 0;
          }
        } else if (this.subStep === 3) {
          this.grip = 0;
          if (this.stageT >= 0.35) { this.subStep = 4; this.stageT = 0; }
        } else if (this.subStep === 4) {
          tgtBig = 65; tgtSmall = 6;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5) { this.subStep = 5; this.stageT = 0; }
        } else if (this.subStep === 5) {
          tgtBig = 90; tgtSmall = 0;
          if (Math.abs(this.bigDeg - 90) < 1.5) { this.subStep = 6; this.stageT = 0; }
        } else {
          tgtBase = 0;
          if (Math.abs(this.baseDeg) < 1.5) this.go(25);
        }
        break;
      case 25: /* DEPART_CP4 */
        this.s += cruiseV * dt;
        if (this.s >= S_CP4 + 160) this.go(26);
        break;
      case 26: /* TO_PARK */
        this.s += turnV * dt;
        if (this.s >= S_PARK) { this.s = S_PARK; this.go(27); }
        break;
      case 27: /* BRAKE_PARK */
        if (this.stageT >= 0.35) this.go(28);
        break;
      case 28: /* DONE */
      default:
        if (this.stageT >= 2.8) this.restart();
        break;
    }

    this.baseDeg = approach(this.baseDeg, tgtBase, baseSlew * dt);
    this.bigDeg = approach(this.bigDeg, tgtBig, armSlew * dt);
    this.smallDeg = approach(this.smallDeg, tgtSmall, armSlew * dt);

    const pose = evalTrackPose(this.carMode, this.s);
    const goalCx = this.carMode === 1 ? 360 : 335;

    return {
      online: true,
      car_mode: this.carMode,
      state: this.state,
      can_switch: this.state <= 1 ? 1 : 0,
      target_color: this.targetColor,
      gate_paused: gatePaused,
      line_online: 1,
      enc_online: 1,
      align_mm: Math.round(this.alignMm),
      align_dx: this.cp2Cx || goalCx,
      age_ms: 0,
      mode_selected: 1,
      start_armed: this.state >= 2 ? 1 : 0,
      rx_cmds: 0,
      vl53_online: 1,
      vl53_mm: vl53Mm,
      cp2_phase: this.cp2Phase,
      cp2_note: 0,
      cp2_slot: this.cp2Slot,
      cp2_anchor: this.targetColor,
      cp2_goal_cx: goalCx,
      cp2_yaw_x10: this.cp2YawX10,
      mcd_x: pose.x,
      mcd_y: pose.y,
      mcd_th: pose.th,
      mcd_b: Math.round(this.baseDeg),
      mcd_l: Math.round(this.bigDeg),
      mcd_s: Math.round(this.smallDeg),
      mcd_g: this.grip,
      _mockGateClosed: this.gateClosed,
    };
  }

  go(nextState) {
    this.state = nextState;
    this.stageT = 0;
  }
}
```

---

## 四、ESP32-S3 无线控制与 NX MCD TCP Server 全套完整源码

### 4.1 `ESP32/platformio.ini`

```ini
[env:esp32-s3]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino
monitor_speed = 115200
upload_speed = 460800
build_flags =
    -DARDUINO_USB_CDC_ON_BOOT=0
lib_deps =
    adafruit/Adafruit NeoPixel@^1.12.0
```

### 4.2 `ESP32/src/mcd_twin.h`

```cpp
#pragma once
#include <Arduino.h>
#include <math.h>
#include <stdint.h>

/* ======================== 1. MCD 坐标系与关节标定（现场 1 分钟对齐区） ======================== */
/* 场地局部坐标系定义：X=0 为起点中心线，Y=0 为通道①中间直道中心线，+X 向右，+Y 向上，θ=0°朝+X、逆时针为正 */
static constexpr int32_t MCD_ORIGIN_X            = 0;     /* MCD 世界坐标 X 偏置 (mm) */
static constexpr int32_t MCD_ORIGIN_Y            = 0;     /* MCD 世界坐标 Y 偏置 (mm) */
static constexpr int32_t MCD_THETA_OFFSET        = 0;     /* MCD 航向角整体偏置 (deg) */
static constexpr int8_t  MCD_X_SIGN              = 1;     /* X 轴方向 (+1 或 -1) */
static constexpr int8_t  MCD_Y_SIGN              = 1;     /* Y 轴方向 (+1 或 -1) */
static constexpr int8_t  MCD_THETA_SIGN          = 1;     /* θ 旋转方向 (+1=逆时针为正, -1=顺时针为正) */
static constexpr uint8_t MCD_SWAP_XY             = 0;     /* 1=交换输出 X 与 Y */

/* 关节初始姿态与方向（用户确认：MCD 初始姿态 Base=0°, Bigarm=90°, Smallarm=0°，底座正值逆时针） */
static constexpr float   MCD_BASE_INIT_DEG       = 0.0f;
static constexpr float   MCD_BASE_SIGN           = -1.0f; /* STM32 +90°=右(CW), -90°=左(CCW) -> 取反使正值逆时针 */
static constexpr float   MCD_BIGARM_INIT_DEG     = 90.0f;
static constexpr float   MCD_BIGARM_SIGN         = -1.0f; /* STM32 low_deg 0°竖直向上、前伸为正 -> 前伸时 MCD 从90°减小 */
static constexpr float   MCD_SMALLARM_INIT_DEG   = 0.0f;
static constexpr float   MCD_SMALLARM_SIGN       = 1.0f;  /* STM32 high_deg 初始90°水平 -> delta=(high_deg-90) */
static constexpr uint8_t MCD_SMALLARM_RELATIVE   = 0;     /* 0=平行四边形绝对角(high-90), 1=相对大臂夹角(high-90-low) */

/* 夹爪 0/1 开关映射 */
static constexpr int32_t MCD_GRIP_CLOSE_THRESH   = 55;    /* grip_deg <= 55° 判为夹紧 */
static constexpr int32_t MCD_GRIP_OPEN_VAL       = 0;
static constexpr int32_t MCD_GRIP_CLOSED_VAL     = 1;

/* 机械臂虚拟平滑插值速度（匹配实车 Emm_V5.0 4.5:1 减速比真实转速） */
static constexpr float   MCD_BASE_SLEW_DPS       = 56.0f; /* 42 rpm / 4.5 = 56 deg/s */
static constexpr float   MCD_ARM_SLEW_DPS        = 40.0f; /* 30 rpm / 4.5 = 40 deg/s */

/* ======================== 2. 通道①场地几何参数（总长 8085mm，与设计说明书一致） ======================== */
static constexpr float   TRK_R                   = 300.0f;
static constexpr float   TRK_ARC90               = 471.2389f; /* pi/2 * 300 */
static constexpr float   TRK_L_START_CP1         = 500.0f;
static constexpr float   TRK_L_CP1_T1            = 250.0f;
static constexpr float   TRK_L_T1_CP2            = 540.0f;    /* CP1->CP2 = 250 + 471.24 + 540 = 1261.24mm */
static constexpr float   TRK_L_CP2_T2            = 260.0f;
static constexpr float   TRK_L_T2_CP3            = 250.0f;
static constexpr float   TRK_L_CENTER            = 2600.0f;   /* 通道① 中间直道 2600mm */
static constexpr float   TRK_L_CP35_T3           = 250.0f;
static constexpr float   TRK_L_T3_CP4            = 260.0f;
static constexpr float   TRK_L_CP4_T4            = 540.0f;
static constexpr float   TRK_L_T4_PARK           = 750.0f;

/* 累计关键里程节点 (mm) */
static constexpr float   S_START                 = 0.0f;
static constexpr float   S_CP1                   = TRK_L_START_CP1;
static constexpr float   S_T1_IN                 = S_CP1 + TRK_L_CP1_T1;
static constexpr float   S_T1_OUT                = S_T1_IN + TRK_ARC90;
static constexpr float   S_CP2                   = S_T1_OUT + TRK_L_T1_CP2;
static constexpr float   S_T2_IN                 = S_CP2 + TRK_L_CP2_T2;
static constexpr float   S_T2_OUT                = S_T2_IN + TRK_ARC90;
static constexpr float   S_CP3                   = S_T2_OUT + TRK_L_T2_CP3;
static constexpr float   S_CP35                  = S_CP3 + TRK_L_CENTER;
static constexpr float   S_T3_IN                 = S_CP35 + TRK_L_CP35_T3;
static constexpr float   S_T3_OUT                = S_T3_IN + TRK_ARC90;
static constexpr float   S_CP4                   = S_T3_OUT + TRK_L_T3_CP4;
static constexpr float   S_T4_IN                 = S_CP4 + TRK_L_CP4_T4;
static constexpr float   S_T4_OUT                = S_T4_IN + TRK_ARC90;
static constexpr float   S_PARK                  = S_T4_OUT + TRK_L_T4_PARK;

/* 28 字节小端报文结构，严格对齐 MCD 外部信号 (7) 顺序 */
struct __attribute__((packed)) McdPacket {
  int32_t base_deg;
  int32_t bigarm_deg;
  int32_t smallarm_deg;
  int32_t gripper;
  int32_t x_mm;
  int32_t y_mm;
  int32_t theta_deg;
};
static_assert(sizeof(McdPacket) == 28, "McdPacket must be 28 bytes");

struct McdTwinInput {
  bool    online;
  int32_t car_mode;
  int32_t state;
  int32_t align_mm;
  int32_t fwd_mm;
  int32_t yaw_deg;
  int32_t low_deg;
  int32_t high_deg;
  int32_t grip_deg;
};

class McdTwinSolver {
public:
  McdPacket pkt = {0, 90, 0, 0, 0, 0, 0};

  void reset() {
    s_mm_       = 0.0f;
    has_odo_    = false;
    prev_fwd_   = 0;
    last_ms_    = 0;
    cur_base_   = 0.0f;
    cur_low_    = 0.0f;
    cur_high_   = 90.0f;
    evalPose(1, 0.0f);
    packAngles(90);
  }

  void update(uint32_t now, const McdTwinInput &in) {
    float dt = (last_ms_ == 0) ? 0.05f : ((float)(now - last_ms_) * 0.001f);
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.25f)  dt = 0.25f;
    last_ms_ = now;

    if (!in.online) {
      has_odo_ = false;
      return;
    }

    int32_t dfwd = 0;
    if (has_odo_) {
      dfwd = in.fwd_mm - prev_fwd_;
      if (dfwd < -400 || dfwd > 400) dfwd = 0; /* 防 STM32 复位瞬间里程跳变 */
    } else {
      has_odo_ = true;
    }
    prev_fwd_ = in.fwd_mm;

    /* 1. 轨道弧长推进 + 站点平滑锚定（消除麦轮打滑累积漂移） */
    int32_t st = in.state;
    if (st == 0 || st == 1) {
      s_mm_ = S_START;
    } else if (st >= 4 && st <= 7) {
      s_mm_ = approach(s_mm_, S_CP1, 180.0f * dt);
    } else if (st == 11 || st == 12) {
      s_mm_ = approach(s_mm_, S_CP2, 180.0f * dt);
    } else if (st == 13 || st == 14) {
      /* CP2 视觉对正与抓取：直接锁定在 S_CP2 + 实测 align_mm */
      s_mm_ = approach(s_mm_, S_CP2 + (float)in.align_mm, 320.0f * dt);
    } else if (st == 17) {
      s_mm_ = approach(s_mm_, S_CP3, 220.0f * dt);
    } else if (st == 20) {
      s_mm_ = approach(s_mm_, S_CP35, 220.0f * dt);
    } else if (st == 23 || st == 24) {
      s_mm_ = approach(s_mm_, S_CP4, 220.0f * dt);
    } else if (st == 27 || st == 28) {
      s_mm_ = approach(s_mm_, S_PARK, 220.0f * dt);
    } else if (st != 99) {
      s_mm_ += (float)dfwd;
    }

    if (s_mm_ < S_START) s_mm_ = S_START;
    if (s_mm_ > S_PARK)  s_mm_ = S_PARK;

    /* 2. 机械臂目标角按实车角速度平滑追随 */
    cur_base_ = approach(cur_base_, (float)in.yaw_deg,  MCD_BASE_SLEW_DPS * dt);
    cur_low_  = approach(cur_low_,  (float)in.low_deg,  MCD_ARM_SLEW_DPS  * dt);
    cur_high_ = approach(cur_high_, (float)in.high_deg, MCD_ARM_SLEW_DPS  * dt);

    evalPose(in.car_mode, s_mm_);
    packAngles(in.grip_deg);
  }

private:
  float    s_mm_     = 0.0f;
  bool     has_odo_  = false;
  int32_t  prev_fwd_ = 0;
  uint32_t last_ms_  = 0;
  float    cur_base_ = 0.0f;
  float    cur_low_  = 0.0f;
  float    cur_high_ = 90.0f;

  static float approach(float cur, float tgt, float max_step) {
    float d = tgt - cur;
    if (d >  max_step) return cur + max_step;
    if (d < -max_step) return cur - max_step;
    return tgt;
  }

  static int32_t roundI32(float v) {
    return (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
  }

  void evalPose(int32_t car_mode, float s) {
    /* 先按小车 1（上方产线）计算局部 (lx, ly, lth) */
    const float y_top = TRK_R + TRK_L_T1_CP2 + TRK_L_CP2_T2 + TRK_R; /* 1400mm */
    const float x_t1  = TRK_L_START_CP1 + TRK_L_CP1_T1;              /* 750mm */
    const float x_v1  = x_t1 + TRK_R;                                /* 1050mm */
    const float x_t2c = x_v1 + TRK_R;                                /* 1350mm */
    const float x_cp3 = x_t2c + TRK_L_T2_CP3;                        /* 1600mm */
    const float x_cp35= x_cp3 + TRK_L_CENTER;                        /* 4200mm */
    const float x_t3c = x_cp35 + TRK_L_CP35_T3;                      /* 4450mm */
    const float x_v2  = x_t3c + TRK_R;                               /* 4750mm */
    const float x_t4c = x_v2 + TRK_R;                                /* 5050mm */

    float lx = 0.0f, ly = y_top, lth = 0.0f;
    if (s <= S_T1_IN) {
      lx = s; ly = y_top; lth = 0.0f;
    } else if (s <= S_T1_OUT) {
      float a = (s - S_T1_IN) / TRK_R; /* 0 -> pi/2, CW */
      lx = x_t1 + TRK_R * sinf(a);
      ly = (y_top - TRK_R) + TRK_R * cosf(a);
      lth = -a * 57.2957795f;
    } else if (s <= S_T2_IN) {
      lx = x_v1;
      ly = (y_top - TRK_R) - (s - S_T1_OUT);
      lth = -90.0f;
    } else if (s <= S_T2_OUT) {
      float a = (s - S_T2_IN) / TRK_R; /* 0 -> pi/2, CCW */
      lx = x_t2c - TRK_R * cosf(a);
      ly = TRK_R - TRK_R * sinf(a);
      lth = -90.0f + a * 57.2957795f;
    } else if (s <= S_T3_IN) {
      lx = x_t2c + (s - S_T2_OUT);
      ly = 0.0f;
      lth = 0.0f;
    } else if (s <= S_T3_OUT) {
      float a = (s - S_T3_IN) / TRK_R; /* 0 -> pi/2, CCW */
      lx = x_t3c + TRK_R * sinf(a);
      ly = TRK_R - TRK_R * cosf(a);
      lth = a * 57.2957795f;
    } else if (s <= S_T4_IN) {
      lx = x_v2;
      ly = TRK_R + (s - S_T3_OUT);
      lth = 90.0f;
    } else if (s <= S_T4_OUT) {
      float a = (s - S_T4_IN) / TRK_R; /* 0 -> pi/2, CW */
      lx = x_t4c - TRK_R * cosf(a);
      ly = (y_top - TRK_R) + TRK_R * cosf(a);
      lth = 90.0f - a * 57.2957795f;
    } else {
      lx = x_t4c + (s - S_T4_OUT);
      ly = y_top;
      lth = 0.0f;
    }

    /* 小车 2（下方产线）关于 Y=0 完全镜像 */
    if (car_mode == 2) {
      ly  = -ly;
      lth = -lth;
    }

    int32_t out_x = MCD_ORIGIN_X + (int32_t)MCD_X_SIGN * roundI32(lx);
    int32_t out_y = MCD_ORIGIN_Y + (int32_t)MCD_Y_SIGN * roundI32(ly);
    if (MCD_SWAP_XY) {
      int32_t tmp = out_x; out_x = out_y; out_y = tmp;
    }
    pkt.x_mm      = out_x;
    pkt.y_mm      = out_y;
    pkt.theta_deg = MCD_THETA_OFFSET + (int32_t)MCD_THETA_SIGN * roundI32(lth);
  }

  void packAngles(int32_t grip_deg) {
    float small_src = (cur_high_ - 90.0f) - (MCD_SMALLARM_RELATIVE ? cur_low_ : 0.0f);
    pkt.base_deg     = roundI32(MCD_BASE_INIT_DEG     + MCD_BASE_SIGN     * cur_base_);
    pkt.bigarm_deg   = roundI32(MCD_BIGARM_INIT_DEG   + MCD_BIGARM_SIGN   * cur_low_);
    pkt.smallarm_deg = roundI32(MCD_SMALLARM_INIT_DEG + MCD_SMALLARM_SIGN * small_src);
    pkt.gripper      = (grip_deg <= MCD_GRIP_CLOSE_THRESH) ? MCD_GRIP_CLOSED_VAL : MCD_GRIP_OPEN_VAL;
  }
};
```

### 4.3 `ESP32/src/main.cpp`

```cpp
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <stdlib.h>
#include <string.h>

#include "web_ui.h"
#include "mcd_twin.h"

/* ======================== 硬件与网络参数 ======================== */
static constexpr int      STM32_RX_PIN        = 18;      /* 接 STM32 PA2 (USART2_TX) */
static constexpr int      STM32_TX_PIN        = 17;      /* 接 STM32 PA3 (USART2_RX) */
static constexpr uint32_t STM32_BAUD          = 115200;

static constexpr int      RGB_LED_PIN         = 48;
static constexpr uint16_t RGB_LED_COUNT       = 1;
static constexpr uint8_t  RGB_LED_BRIGHTNESS  = 25;

static constexpr char     AP_SSID[]           = "AGV-CTRL";
static constexpr char     AP_PASS[]           = "12345678";
static const IPAddress    AP_IP(192, 168, 4, 1);
static const IPAddress    AP_MASK(255, 255, 255, 0);

static constexpr uint16_t DNS_PORT            = 53;
static constexpr uint16_t HTTP_PORT           = 80;

static constexpr uint32_t STM32_PING_MS       = 1000UL;
static constexpr uint32_t STM32_OFFLINE_MS    = 1500UL;
static constexpr size_t   RX_BUF_MAX          = 256;

static constexpr uint32_t MCD_STEP_MS         = 50UL;

/* ======================== STM32 遥测状态 ======================== */
struct Stm32Status {
  bool     has_rx       = false;
  bool     online       = false;
  uint32_t last_rx_ms   = 0;
  int32_t  car_mode     = 1;
  int32_t  state        = 0;
  int32_t  can_switch   = 0;
  int32_t  target_color = 1;
  int32_t  gate_paused  = 0;
  int32_t  line_online  = 0;
  int32_t  enc_online   = 0;
  int32_t  align_mm      = 0;
  int32_t  align_dx      = 0;
  int32_t  mode_selected = 0;
  int32_t  start_armed   = 0;
  int32_t  rx_cmds       = 0;
  int32_t  vl53_online   = 0;
  int32_t  vl53_mm       = 8190;
  int32_t  cp2_phase     = 0;
  int32_t  cp2_note      = 0;
  int32_t  cp2_slot      = 0;
  int32_t  cp2_anchor    = 0;
  int32_t  cp2_goal_cx   = 0;
  int32_t  cp2_yaw_x10   = 0;
  int32_t  fwd_mm        = 0;
  int32_t  yaw_mm        = 0;
  int32_t  arm_yaw       = 0;
  int32_t  arm_low       = 0;
  int32_t  arm_high      = 90;
  int32_t  arm_grip      = 90;
};

static Stm32Status       g_stm32;
static WebServer         g_server(HTTP_PORT);
static DNSServer         g_dns;
static Preferences       g_prefs;
static WiFiServer       *g_mcdServer     = nullptr;
static WiFiClient        g_mcdClient;
static McdTwinSolver     g_mcdTwin;
static Adafruit_NeoPixel g_rgb(RGB_LED_COUNT, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);

static String            g_mcdIp         = "192.168.4.1";
static uint16_t          g_mcdPort       = 5000;
static bool              g_mcdEnable     = true;
static uint32_t          g_mcdTxCount    = 0;
static uint32_t          s_mcdLastStepMs = 0;

static char              s_rx_buf[RX_BUF_MAX];
static size_t            s_rx_len       = 0;
static bool              s_in_frame     = false;
static uint32_t          s_last_ping_ms = 0;
static uint32_t          s_last_led_col = 0xFFFFFFFFUL;

/* ======================== 串口协议解析 ======================== */
static bool parseStatFrame(const char *frame, uint32_t now) {
  if (strncmp(frame, "STAT,", 5) != 0) {
    return false;
  }

  int32_t vals[26];
  int count = 0;
  const char *p = frame + 5;
  while (count < 26) {
    char *end = nullptr;
    long v = strtol(p, &end, 10);
    if (end == p) {
      return false;
    }
    vals[count++] = static_cast<int32_t>(v);
    if (*end == ',') {
      p = end + 1;
    } else if (*end == '\0') {
      break;
    } else {
      return false;
    }
  }
  if (count != 12 && count != 14 && count != 20 && count != 26) {
    return false;
  }

  g_stm32.car_mode      = vals[0];
  g_stm32.state         = vals[1];
  g_stm32.can_switch    = vals[2];
  g_stm32.target_color  = vals[3];
  g_stm32.gate_paused   = vals[4];
  g_stm32.line_online   = vals[5];
  g_stm32.enc_online    = vals[6];
  g_stm32.align_mm      = vals[7];
  g_stm32.align_dx      = vals[8];
  g_stm32.mode_selected = vals[9];
  g_stm32.start_armed   = vals[10];
  g_stm32.rx_cmds       = vals[11];
  if (count >= 14) {
    g_stm32.vl53_online = vals[12];
    g_stm32.vl53_mm     = vals[13];
  }
  if (count >= 20) {
    g_stm32.cp2_phase   = vals[14];
    g_stm32.cp2_note    = vals[15];
    g_stm32.cp2_slot    = vals[16];
    g_stm32.cp2_anchor  = vals[17];
    g_stm32.cp2_goal_cx = vals[18];
    g_stm32.cp2_yaw_x10 = vals[19];
  }
  if (count == 26) {
    g_stm32.fwd_mm      = vals[20];
    g_stm32.yaw_mm      = vals[21];
    g_stm32.arm_yaw     = vals[22];
    g_stm32.arm_low     = vals[23];
    g_stm32.arm_high    = vals[24];
    g_stm32.arm_grip    = vals[25];
  }
  g_stm32.has_rx        = true;
  g_stm32.online        = true;
  g_stm32.last_rx_ms    = now;
  return true;
}

static void pollStm32Uart(uint32_t now) {
  while (Serial1.available() > 0) {
    int ch = Serial1.read();
    if (ch < 0) break;
    char c = static_cast<char>(ch);

    if (c == '$') {
      s_in_frame = true;
      s_rx_len   = 0;
      continue;
    }
    if (!s_in_frame) continue;
    if (c == '\r' || c == '\n') continue;

    if (c == '#') {
      s_rx_buf[s_rx_len] = '\0';
      s_in_frame = false;
      s_rx_len   = 0;
      parseStatFrame(s_rx_buf, now);
    } else if (s_rx_len < (RX_BUF_MAX - 1)) {
      s_rx_buf[s_rx_len++] = c;
    } else {
      s_in_frame = false;
      s_rx_len   = 0;
    }
  }

  if (!g_stm32.has_rx || (now - g_stm32.last_rx_ms) > STM32_OFFLINE_MS) {
    g_stm32.online = false;
  }

  bool needPing = (!g_stm32.has_rx) || ((now - g_stm32.last_rx_ms) > STM32_PING_MS);
  if (needPing && (now - s_last_ping_ms) >= STM32_PING_MS) {
    s_last_ping_ms = now;
    Serial1.print("$PING#\n");
  }
}

/* ======================== NX MCD TCP 服务端（20Hz 28B 小端，供 NX MCD 客户端直连） ======================== */
static void loadMcdPrefs() {
  g_prefs.begin("mcd", true);
  g_mcdPort   = static_cast<uint16_t>(g_prefs.getUShort("port", 5000));
  g_mcdEnable = g_prefs.getBool("en", true);
  g_prefs.end();
  g_mcdIp = AP_IP.toString();
  if (g_mcdPort == 0) g_mcdPort = 5000;
}

static void saveMcdPrefs() {
  g_prefs.begin("mcd", false);
  g_prefs.putUShort("port", g_mcdPort);
  g_prefs.putBool("en", g_mcdEnable);
  g_prefs.end();
}

static void restartMcdServer() {
  if (g_mcdClient) {
    g_mcdClient.stop();
  }
  if (g_mcdServer != nullptr) {
    g_mcdServer->stop();
    delete g_mcdServer;
    g_mcdServer = nullptr;
  }
  if (g_mcdEnable) {
    g_mcdServer = new WiFiServer(g_mcdPort);
    g_mcdServer->begin();
    g_mcdServer->setNoDelay(true);
  }
}

static void serviceMcdTcp(uint32_t now) {
  bool stepDue = ((uint32_t)(now - s_mcdLastStepMs) >= MCD_STEP_MS);
  if (stepDue) {
    s_mcdLastStepMs = now;
    McdTwinInput in;
    in.online   = g_stm32.online;
    in.car_mode = g_stm32.car_mode;
    in.state    = g_stm32.state;
    in.align_mm = g_stm32.align_mm;
    in.fwd_mm   = g_stm32.fwd_mm;
    in.yaw_deg  = g_stm32.arm_yaw;
    in.low_deg  = g_stm32.arm_low;
    in.high_deg = g_stm32.arm_high;
    in.grip_deg = g_stm32.arm_grip;
    g_mcdTwin.update(now, in);
  }

  if (!g_mcdEnable || g_mcdServer == nullptr) {
    if (g_mcdClient) {
      g_mcdClient.stop();
    }
    return;
  }

  /* 接收新的 NX MCD 客户端连接；若有新连接则无缝替换旧连接，防止仿真重启后被旧句柄卡住 */
  WiFiClient incoming = g_mcdServer->available();
  if (incoming) {
    if (g_mcdClient) {
      g_mcdClient.stop();
    }
    g_mcdClient = incoming;
    g_mcdClient.setNoDelay(true);
  }

  if (!g_mcdClient || !g_mcdClient.connected()) {
    return;
  }

  while (g_mcdClient.available() > 0) {
    (void)g_mcdClient.read();
  }

  if (stepDue) {
    size_t sent = g_mcdClient.write(
      reinterpret_cast<const uint8_t *>(&g_mcdTwin.pkt),
      sizeof(McdPacket)
    );
    if (sent == sizeof(McdPacket)) {
      g_mcdTxCount++;
    } else {
      g_mcdClient.stop();
    }
  }
}

/* ======================== GPIO48 RGB 状态灯 ======================== */
static void updateRgbLed(uint32_t now) {
  uint32_t target = 0;

  if (!g_stm32.online) {
    /* 离线：黄色慢闪 (500ms 周期) */
    target = (((now / 250UL) & 1UL) == 0UL) ? g_rgb.Color(255, 180, 0) : 0;
  } else if (g_stm32.state == 99) {
    /* 急停：红色快闪 (150ms 周期) */
    target = (((now / 75UL) & 1UL) == 0UL) ? g_rgb.Color(255, 0, 0) : 0;
  } else if (g_stm32.state == 1 && g_stm32.mode_selected == 0) {
    /* 等待选模式：青白色慢闪 (500ms 周期) */
    target = (((now / 250UL) & 1UL) == 0UL) ? g_rgb.Color(160, 245, 255) : 0;
  } else if (g_stm32.car_mode == 2) {
    /* 小车 2：绿色常亮 */
    target = g_rgb.Color(0, 255, 0);
  } else {
    /* 小车 1：蓝色常亮 */
    target = g_rgb.Color(0, 80, 255);
  }

  if (target != s_last_led_col) {
    s_last_led_col = target;
    g_rgb.setPixelColor(0, target);
    g_rgb.show();
  }
}

/* ======================== HTTP 接口处理 ======================== */
static void handleRoot() {
  g_server.sendHeader("Cache-Control", "no-store");
  g_server.send_P(200, "text/html; charset=utf-8", WEB_UI_HTML);
}

static void handleApiStatus() {
  uint32_t now = millis();
  uint32_t age = g_stm32.has_rx ? (now - g_stm32.last_rx_ms) : 99999UL;

  char json[768];
  snprintf(
    json, sizeof(json),
    "{\"online\":%s,\"car_mode\":%ld,\"state\":%ld,\"can_switch\":%ld,"
    "\"target_color\":%ld,\"gate_paused\":%ld,\"line_online\":%ld,"
    "\"enc_online\":%ld,\"align_mm\":%ld,\"align_dx\":%ld,\"age_ms\":%lu,"
    "\"mode_selected\":%ld,\"start_armed\":%ld,\"rx_cmds\":%ld,"
    "\"vl53_online\":%ld,\"vl53_mm\":%ld,"
    "\"cp2_phase\":%ld,\"cp2_note\":%ld,\"cp2_slot\":%ld,"
    "\"cp2_anchor\":%ld,\"cp2_goal_cx\":%ld,\"cp2_yaw_x10\":%ld,"
    "\"mcd_enable\":%s,\"mcd_conn\":%s,\"mcd_ip\":\"%s\",\"mcd_port\":%u,"
    "\"mcd_tx\":%lu,\"mcd_x\":%ld,\"mcd_y\":%ld,\"mcd_th\":%ld,"
    "\"mcd_b\":%ld,\"mcd_l\":%ld,\"mcd_s\":%ld,\"mcd_g\":%ld}",
    g_stm32.online ? "true" : "false",
    static_cast<long>(g_stm32.car_mode),
    static_cast<long>(g_stm32.state),
    static_cast<long>(g_stm32.can_switch),
    static_cast<long>(g_stm32.target_color),
    static_cast<long>(g_stm32.gate_paused),
    static_cast<long>(g_stm32.line_online),
    static_cast<long>(g_stm32.enc_online),
    static_cast<long>(g_stm32.align_mm),
    static_cast<long>(g_stm32.align_dx),
    static_cast<unsigned long>(age),
    static_cast<long>(g_stm32.mode_selected),
    static_cast<long>(g_stm32.start_armed),
    static_cast<long>(g_stm32.rx_cmds),
    static_cast<long>(g_stm32.vl53_online),
    static_cast<long>(g_stm32.vl53_mm),
    static_cast<long>(g_stm32.cp2_phase),
    static_cast<long>(g_stm32.cp2_note),
    static_cast<long>(g_stm32.cp2_slot),
    static_cast<long>(g_stm32.cp2_anchor),
    static_cast<long>(g_stm32.cp2_goal_cx),
    static_cast<long>(g_stm32.cp2_yaw_x10),
    g_mcdEnable ? "true" : "false",
    g_mcdClient.connected() ? "true" : "false",
    g_mcdIp.c_str(),
    static_cast<unsigned>(g_mcdPort),
    static_cast<unsigned long>(g_mcdTxCount),
    static_cast<long>(g_mcdTwin.pkt.x_mm),
    static_cast<long>(g_mcdTwin.pkt.y_mm),
    static_cast<long>(g_mcdTwin.pkt.theta_deg),
    static_cast<long>(g_mcdTwin.pkt.base_deg),
    static_cast<long>(g_mcdTwin.pkt.bigarm_deg),
    static_cast<long>(g_mcdTwin.pkt.smallarm_deg),
    static_cast<long>(g_mcdTwin.pkt.gripper)
  );

  g_server.sendHeader("Cache-Control", "no-store");
  g_server.send(200, "application/json", json);
}

static void handleApiMcd() {
  bool needRestart = false;
  if (g_server.hasArg("port")) {
    long p = g_server.arg("port").toInt();
    if (p >= 1 && p <= 65535) {
      uint16_t np = static_cast<uint16_t>(p);
      if (np != g_mcdPort) {
        g_mcdPort = np;
        needRestart = true;
      }
    }
  }
  if (g_server.hasArg("enable")) {
    String enArg = g_server.arg("enable");
    bool newEn = (enArg == "1" || enArg == "true" || enArg == "on");
    if (newEn != g_mcdEnable) {
      g_mcdEnable = newEn;
      needRestart = true;
    }
  }

  saveMcdPrefs();
  if (needRestart) {
    restartMcdServer();
  }

  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiMode() {
  if (!g_server.hasArg("car")) {
    g_server.send(400, "application/json", "{\"ok\":false,\"error\":\"missing car\"}");
    return;
  }

  String carArg = g_server.arg("car");
  if (carArg == "1") {
    Serial1.print("$MODE,1#\n");
    g_server.send(200, "application/json", "{\"ok\":true,\"sent\":1}");
  } else if (carArg == "2") {
    Serial1.print("$MODE,2#\n");
    g_server.send(200, "application/json", "{\"ok\":true,\"sent\":2}");
  } else {
    g_server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid car\"}");
  }
}

static void handleApiStart() {
  Serial1.print("$START#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$START#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiEstop() {
  Serial1.print("$ESTOP#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$ESTOP#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiReset() {
  Serial1.print("$RESET#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$RESET#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleNotFound() {
  if (g_server.method() == HTTP_OPTIONS) {
    g_server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
    g_server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
    g_server.send(204);
    return;
  }
  g_server.sendHeader("Location", "http://192.168.4.1/", true);
  g_server.send(302, "text/plain", "");
}

/* ======================== 初始化与主循环 ======================== */
void setup() {
  Serial.begin(115200);
  Serial1.setRxBufferSize(512);
  Serial1.begin(STM32_BAUD, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);

  loadMcdPrefs();
  g_mcdTwin.reset();

  g_rgb.begin();
  g_rgb.setBrightness(RGB_LED_BRIGHTNESS);
  g_rgb.clear();
  g_rgb.show();

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  WiFi.softAP(AP_SSID, AP_PASS);

  g_dns.start(DNS_PORT, "*", AP_IP);

  g_server.enableCORS(true);
  g_server.on("/", HTTP_GET, handleRoot);
  g_server.on("/api/status", HTTP_GET, handleApiStatus);
  g_server.on("/api/mcd", HTTP_POST, handleApiMcd);
  g_server.on("/api/mode", HTTP_POST, handleApiMode);
  g_server.on("/api/start", HTTP_POST, handleApiStart);
  g_server.on("/api/estop", HTTP_POST, handleApiEstop);
  g_server.on("/api/reset", HTTP_POST, handleApiReset);
  g_server.onNotFound(handleNotFound);
  g_server.begin();

  restartMcdServer();
  s_last_ping_ms = millis() - STM32_PING_MS;
}

void loop() {
  uint32_t now = millis();
  pollStm32Uart(now);
  serviceMcdTcp(now);
  g_dns.processNextRequest();
  g_server.handleClient();
  updateRgbLed(now);
}
```

### 4.4 `ESP32/src/web_ui.h`（完整网页控制端源码）

```cpp
#pragma once
#include <pgmspace.h>

static const char WEB_UI_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>AGV 无线控制端</title>
<style>
  :root {
    --bg: #f4f7fb;
    --card: #ffffff;
    --border: #e2e8f0;
    --text: #0f172a;
    --muted: #64748b;
    --blue: #1d4ed8;
    --blue-dark: #1e3a8a;
    --blue-soft: #eff6ff;
    --green: #059669;
    --green-dark: #065f46;
    --green-soft: #ecfdf5;
    --red: #dc2626;
    --red-dark: #b91c1c;
    --red-soft: #fef2f2;
    --amber: #d97706;
    --amber-soft: #fffbeb;
  }
  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
  body {
    margin: 0;
    padding: 14px 14px 28px;
    font-family: -apple-system, BlinkMacSystemFont, "PingFang SC", "Microsoft YaHei", "Helvetica Neue", Arial, sans-serif;
    background: var(--bg);
    color: var(--text);
  }
  .wrap { max-width: 480px; margin: 0 auto; }

  .card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 16px;
    padding: 16px;
    margin-bottom: 14px;
    box-shadow: 0 2px 10px rgba(15, 23, 42, 0.04);
  }

  /* 顶部状态栏 */
  .top-row {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    margin-bottom: 12px;
  }
  .title { font-size: 16px; font-weight: 700; color: var(--blue-dark); }
  .pill {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    padding: 5px 11px;
    border-radius: 999px;
    font-size: 12px;
    font-weight: 700;
  }
  .pill .dot {
    width: 8px; height: 8px; border-radius: 50%; display: inline-block;
  }
  .pill-on  { background: var(--green-soft); color: var(--green-dark); }
  .pill-on .dot { background: var(--green); }
  .pill-off { background: var(--amber-soft); color: #92400e; }
  .pill-off .dot { background: var(--amber); }
  .pill-gray { background: #f1f5f9; color: #475569; }
  .pill-gray .dot { background: #94a3b8; }

  .mcd-row {
    display: flex;
    gap: 8px;
    margin-top: 10px;
  }
  .mcd-input {
    flex: 1;
    min-width: 0;
    height: 40px;
    padding: 0 10px;
    border: 1px solid var(--border);
    border-radius: 10px;
    font-size: 14px;
    font-weight: 600;
    color: var(--text);
    background: #fff;
  }
  .mcd-port { width: 88px; flex: 0 0 88px; }
  .mcd-btn {
    height: 40px;
    padding: 0 12px;
    border: none;
    border-radius: 10px;
    font-size: 13px;
    font-weight: 700;
    cursor: pointer;
    color: #fff;
    background: var(--blue);
    flex: 1;
  }
  .mcd-btn.sec { background: #64748b; }
  .mcd-btn.on  { background: var(--green); }

  .hero {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 14px;
    border-radius: 14px;
    background: #f8fafc;
    border: 1px solid var(--border);
  }
  .car-badge {
    display: inline-flex;
    align-items: center;
    justify-content: center;
    min-width: 96px;
    padding: 10px 14px;
    border-radius: 12px;
    font-size: 20px;
    font-weight: 800;
    color: #fff;
    background: #94a3b8;
    letter-spacing: 0.5px;
    flex-shrink: 0;
  }
  .car-badge.c1 { background: linear-gradient(135deg, #2563eb, #1e3a8a); }
  .car-badge.c2 { background: linear-gradient(135deg, #10b981, #047857); }
  .car-badge.pending {
    background: linear-gradient(135deg, #0ea5e9, #0284c7);
    font-size: 14px;
    padding: 10px 10px;
  }
  .car-badge.estop { background: linear-gradient(135deg, #ef4444, #991b1b); }

  .state-box { flex: 1; min-width: 0; }
  .state-label { font-size: 12px; color: var(--muted); margin-bottom: 3px; }
  .state-name {
    font-size: 18px;
    font-weight: 800;
    color: var(--text);
    line-height: 1.25;
    word-break: break-word;
  }
  .state-name.estop { color: var(--red); }

  /* 模式切换区 */
  .sec-title {
    font-size: 13px;
    font-weight: 700;
    color: var(--muted);
    margin: 0 0 12px;
    letter-spacing: 0.3px;
  }
  .mode-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 12px;
  }
  .mode-btn {
    appearance: none;
    border: 2px solid var(--border);
    border-radius: 14px;
    background: #ffffff;
    padding: 16px 10px;
    min-height: 82px;
    cursor: pointer;
    text-align: center;
    transition: transform 0.08s ease, border-color 0.15s ease, background 0.15s ease;
    color: var(--text);
  }
  .mode-btn:active:not(:disabled) { transform: scale(0.97); }
  .mode-btn .m-main { display: block; font-size: 18px; font-weight: 800; margin-bottom: 4px; }
  .mode-btn .m-sub  { display: block; font-size: 12px; color: var(--muted); font-weight: 600; }

  .mode-btn.active-c1 {
    border-color: var(--blue);
    background: var(--blue-soft);
    color: var(--blue-dark);
    box-shadow: 0 0 0 2px rgba(37, 99, 235, 0.16);
  }
  .mode-btn.active-c1 .m-sub { color: var(--blue); }

  .mode-btn.active-c2 {
    border-color: var(--green);
    background: var(--green-soft);
    color: var(--green-dark);
    box-shadow: 0 0 0 2px rgba(5, 150, 105, 0.16);
  }
  .mode-btn.active-c2 .m-sub { color: var(--green); }

  .mode-btn:disabled {
    opacity: 0.52;
    cursor: not-allowed;
  }

  .guide-tip {
    margin-top: 10px;
    padding: 10px 12px;
    border-radius: 10px;
    font-size: 13px;
    font-weight: 700;
    background: var(--blue-soft);
    color: var(--blue-dark);
    display: none;
  }
  .guide-tip.show { display: block; }
  .guide-tip.warn { background: var(--amber-soft); color: #92400e; }
  .guide-tip.ok   { background: var(--green-soft); color: var(--green-dark); }

  .start-btn {
    width: 100%;
    margin-top: 12px;
    min-height: 58px;
    border: none;
    border-radius: 14px;
    background: linear-gradient(135deg, #10b981, #059669);
    color: #ffffff;
    font-size: 18px;
    font-weight: 800;
    letter-spacing: 0.6px;
    cursor: pointer;
    box-shadow: 0 5px 14px rgba(5, 150, 105, 0.28);
    transition: transform 0.08s ease, opacity 0.15s ease;
  }
  .start-btn:active:not(:disabled) { transform: scale(0.98); }
  .start-btn:disabled {
    background: #cbd5e1;
    color: #64748b;
    box-shadow: none;
    cursor: not-allowed;
  }

  /* 实时遥测卡片 */
  .tele-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
  }
  .tele-item {
    background: #f8fafc;
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 11px 12px;
  }
  .tele-item.wide { grid-column: span 2; }
  .t-k { font-size: 12px; color: var(--muted); margin-bottom: 4px; }
  .t-v { font-size: 16px; font-weight: 800; color: var(--text); display: flex; align-items: center; gap: 6px; }
  .c-dot { width: 11px; height: 11px; border-radius: 50%; display: inline-block; flex-shrink: 0; }
  .ok-txt   { color: var(--green-dark); }
  .warn-txt { color: var(--amber); }
  .err-txt  { color: var(--red); }

  /* 底部操作区：复位重启与紧急急停分列，留足间距防误触 */
  .reset-wrap { margin-top: 22px; }
  .reset-btn {
    width: 100%;
    min-height: 54px;
    border: none;
    border-radius: 14px;
    background: linear-gradient(135deg, #f59e0b, #d97706);
    color: #ffffff;
    font-size: 17px;
    font-weight: 800;
    letter-spacing: 0.6px;
    cursor: pointer;
    box-shadow: 0 5px 14px rgba(217, 119, 6, 0.26);
    transition: transform 0.08s ease, opacity 0.15s ease;
  }
  .reset-btn:active:not(:disabled) { transform: scale(0.98); }
  .reset-btn:disabled {
    background: #cbd5e1;
    color: #64748b;
    box-shadow: none;
    cursor: not-allowed;
  }
  .reset-btn.arming {
    background: linear-gradient(135deg, #ea580c, #c2410c);
    box-shadow: 0 5px 16px rgba(234, 88, 12, 0.36);
  }
  .estop-wrap { margin-top: 24px; }
  .estop-btn {
    width: 100%;
    min-height: 66px;
    border: none;
    border-radius: 16px;
    background: linear-gradient(135deg, #ef4444, #b91c1c);
    color: #ffffff;
    font-size: 20px;
    font-weight: 900;
    letter-spacing: 1px;
    cursor: pointer;
    box-shadow: 0 6px 18px rgba(220, 38, 38, 0.32);
    transition: transform 0.08s ease, filter 0.12s ease;
  }
  .estop-btn:active { transform: scale(0.98); filter: brightness(0.92); }
  .estop-hint {
    text-align: center;
    font-size: 12px;
    color: var(--muted);
    margin-top: 8px;
  }

  .toast {
    position: fixed;
    left: 50%;
    bottom: 18px;
    transform: translateX(-50%);
    background: rgba(15, 23, 42, 0.9);
    color: #fff;
    padding: 9px 16px;
    border-radius: 999px;
    font-size: 13px;
    font-weight: 600;
    opacity: 0;
    pointer-events: none;
    transition: opacity 0.2s ease;
    z-index: 99;
    white-space: nowrap;
  }
  .toast.show { opacity: 1; }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <div class="top-row">
      <div class="title">AGV 无线控制端</div>
      <div id="linkPill" class="pill pill-off"><span class="dot"></span><span id="linkText">STM32 离线</span></div>
    </div>
    <div class="hero">
      <div id="carBadge" class="car-badge">--</div>
      <div class="state-box">
        <div class="state-label">当前状态机 <span id="stateCode"></span></div>
        <div id="stateName" class="state-name">等待 STM32 响应...</div>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="sec-title">车辆模式切换（通道①）</div>
    <div class="mode-grid">
      <button id="btnCar1" class="mode-btn" type="button" onclick="setCarMode(1)" disabled>
        <span class="m-main">小车 1</span>
        <span class="m-sub">上方产线</span>
      </button>
      <button id="btnCar2" class="mode-btn" type="button" onclick="setCarMode(2)" disabled>
        <span class="m-main">小车 2</span>
        <span class="m-sub">下方产线</span>
      </button>
    </div>
    <div id="guideTip" class="guide-tip warn show">仅发车前等待态可切换，发车后已自动锁定</div>
    <button id="btnStart" class="start-btn" type="button" onclick="triggerStart()" disabled>确认发车 (START)</button>
  </div>

  <div class="card">
    <div class="sec-title">实时遥测</div>
    <div class="tele-grid">
      <div class="tele-item">
        <div class="t-k">目标颜色</div>
        <div id="valColor" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">闸杆避障</div>
        <div id="valGate" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">8路循迹</div>
        <div id="valLine" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">底盘编码器</div>
        <div id="valEnc" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">控制指令回执</div>
        <div id="valRxCmds" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">CP2 识别工位 / 锚点</div>
        <div id="valSlot" class="t-v">--</div>
      </div>
      <div class="tele-item wide">
        <div class="t-k">CP2 闭环对正（位移 / 锚点cx / 偏航补偿）</div>
        <div id="valAlign" class="t-v">0 mm | cx 0 / 0 px | 0.0°</div>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="top-row" style="margin-bottom:10px">
      <div class="sec-title" style="margin:0">NX MCD 数字孪生 (TCP Server)</div>
      <div id="mcdPill" class="pill pill-gray"><span class="dot"></span><span id="mcdState">已关闭</span></div>
    </div>
    <div class="tele-grid">
      <div class="tele-item wide">
        <div class="t-k">底盘位姿 X / Y / θ (mm / deg)</div>
        <div id="valMcdPose" class="t-v">X 0 | Y 0 | θ 0°</div>
      </div>
      <div class="tele-item wide">
        <div class="t-k">机械臂 Base / Big / Small / Grip</div>
        <div id="valMcdArm" class="t-v">B 0° | L 90° | S 0° | G 0</div>
      </div>
    </div>
    <div class="mcd-row">
      <input id="mcdIp" class="mcd-input" type="text" value="192.168.4.1" readonly title="ESP32 TCP 服务端地址（在 NX MCD 中填此 IP）">
      <input id="mcdPort" class="mcd-input mcd-port" type="number" min="1" max="65535" placeholder="5000">
    </div>
    <div class="mcd-row">
      <button class="mcd-btn" type="button" onclick="saveMcdCfg()">应用监听端口</button>
      <button id="btnMcdToggle" class="mcd-btn sec" type="button" onclick="toggleMcd()">停止服务</button>
    </div>
  </div>

  <div class="reset-wrap">
    <button id="btnReset" class="reset-btn" type="button" onclick="triggerReset()" disabled>复位重启 (RESET)</button>
  </div>

  <div class="estop-wrap">
    <button id="btnEstop" class="estop-btn" type="button" onclick="triggerEstop()">紧急急停 (ESTOP)</button>
    <div class="estop-hint">急停后可点上方「复位重启」软重启主控，无需断电</div>
  </div>
</div>

<div id="toast" class="toast"></div>

<script>
const STATE_MAP = {
  0: "开机初始化",
  1: "等待压起点黑框",
  2: "脱离起点框",
  3: "驶向CP1",
  4: "CP1刹车",
  5: "CP1转臂扫码",
  6: "CP1扫码中",
  7: "CP1底座回正",
  8: "离开CP1",
  9: "CP1过90°弯",
  10: "驶向CP2",
  11: "CP2刹车",
  12: "CP2转臂取料",
  13: "CP2视觉对正",
  14: "CP2抓取中",
  15: "离开CP2",
  16: "CP2驶向CP3",
  17: "CP3刹车",
  18: "离开CP3",
  19: "通道1中间直道",
  20: "CP3.5刹车",
  21: "CP3.5切锁线",
  22: "驶向CP4放料",
  23: "CP4刹车",
  24: "CP4放料中",
  25: "离开CP4",
  26: "驶向终点停车位",
  27: "终点刹车",
  28: "任务完成",
  99: "紧急急停"
};

const COLOR_MAP = {
  1: { name: "红色 (1)", shortName: "红", hex: "#dc2626" },
  2: { name: "绿色 (2)", shortName: "绿", hex: "#059669" },
  3: { name: "蓝色 (3)", shortName: "蓝", hex: "#2563eb" }
};

const SLOT_MAP = {
  1: "S1(左)",
  2: "S2(中)",
  3: "S3(右)"
};

const CP2_PHASE_MAP = {
  1: "定工位",
  2: "停稳采样",
  3: "有界点动",
  4: "已锁定"
};

const CP2_NOTE_MAP = {
  0: "",
  1: "定位超时兜底",
  2: "视觉短丢兜底",
  3: "对正超时兜底",
  4: "限距兜底",
  5: "停滞兜底"
};

let polling = false;
let toastTimer = null;
let resetNoticeUntil = 0;
let resetConfirmUntil = 0;
let resetConfirmTimer = null;
let mcdEnabled = true;

function showToast(msg) {
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.classList.add("show");
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove("show"), 1600);
}

function renderStatus(d) {
  const online = !!d.online;
  const linkPill = document.getElementById("linkPill");
  const linkText = document.getElementById("linkText");
  linkPill.className = "pill " + (online ? "pill-on" : "pill-off");
  linkText.textContent = online ? ("STM32 在线 (" + d.age_ms + "ms)") : "STM32 离线";

  const carBadge = document.getElementById("carBadge");
  const stateCode = document.getElementById("stateCode");
  const stateName = document.getElementById("stateName");

  const modeSelected = !!d.mode_selected;
  const startArmed = !!d.start_armed;
  const waitSelect = online && (d.state === 1) && !modeSelected;

  if (!online) {
    carBadge.className = "car-badge";
    carBadge.textContent = "离线";
    stateCode.textContent = "";
    stateName.className = "state-name";
    stateName.textContent = "未收到 STM32 状态帧";
  } else {
    const isEstop = (d.state === 99);
    if (isEstop) {
      carBadge.className = "car-badge estop";
      carBadge.textContent = (d.car_mode === 2) ? "小车 2" : "小车 1";
    } else if (waitSelect) {
      carBadge.className = "car-badge pending";
      carBadge.textContent = "待选择模式";
    } else {
      carBadge.className = "car-badge " + (d.car_mode === 2 ? "c2" : "c1");
      carBadge.textContent = (d.car_mode === 2) ? "小车 2" : "小车 1";
    }
    stateCode.textContent = "#" + d.state;
    stateName.className = "state-name" + (isEstop ? " estop" : "");
    stateName.textContent = STATE_MAP[d.state] || ("未知状态 (" + d.state + ")");
  }

  const btn1 = document.getElementById("btnCar1");
  const btn2 = document.getElementById("btnCar2");
  const btnStart = document.getElementById("btnStart");
  const btnReset = document.getElementById("btnReset");
  const guideTip = document.getElementById("guideTip");
  const canSwitch = online && (d.can_switch === 1);
  const canStart = online && (d.state === 1) && modeSelected && !startArmed;

  btn1.disabled = !canSwitch;
  btn2.disabled = !canSwitch;
  btn1.className = "mode-btn" + (online && !waitSelect && d.car_mode === 1 ? " active-c1" : "");
  btn2.className = "mode-btn" + (online && !waitSelect && d.car_mode === 2 ? " active-c2" : "");
  btnStart.disabled = !canStart;
  btnReset.disabled = !online;

  if (Date.now() < resetNoticeUntil) {
    guideTip.className = "guide-tip warn show";
    guideTip.textContent = "已发送复位指令，等待小车重启就绪...";
  } else if (!online || !canSwitch) {
    guideTip.className = "guide-tip warn show";
    guideTip.textContent = "仅发车前等待态可切换，发车后已自动锁定";
  } else if (d.state === 1 && !modeSelected) {
    guideTip.className = "guide-tip show";
    guideTip.textContent = "第 1 步：请选择小车 1 或小车 2";
  } else if (d.state === 1 && modeSelected && !startArmed) {
    guideTip.className = "guide-tip ok show";
    guideTip.textContent = "第 2 步：确认车头已压起点黑框，点击下方按钮发车";
  } else if (d.state === 1 && startArmed) {
    guideTip.className = "guide-tip ok show";
    guideTip.textContent = "已授权发车！等待 8 路循迹压上起点黑框...";
  } else {
    guideTip.className = "guide-tip";
  }

  const valColor = document.getElementById("valColor");
  const valGate = document.getElementById("valGate");
  const valLine = document.getElementById("valLine");
  const valEnc = document.getElementById("valEnc");
  const valRxCmds = document.getElementById("valRxCmds");
  const valSlot = document.getElementById("valSlot");
  const valAlign = document.getElementById("valAlign");

  renderMcd(d);

  if (!online) {
    valColor.textContent = "--";
    valGate.textContent = "--";
    valLine.textContent = "--";
    valEnc.textContent = "--";
    valRxCmds.textContent = "--";
    valSlot.textContent = "--";
    valAlign.textContent = "--";
    return;
  }

  const cInfo = COLOR_MAP[d.target_color];
  if (cInfo) {
    valColor.innerHTML = '<span class="c-dot" style="background:' + cInfo.hex + '"></span>' + cInfo.name;
  } else {
    valColor.textContent = "未知 (" + d.target_color + ")";
  }

  if (!d.vl53_online) {
    valGate.innerHTML = '<span class="err-txt">激光离线</span>';
  } else {
    const distTxt = (d.vl53_mm >= 8000) ? '>1.8m' : (d.vl53_mm + 'mm');
    valGate.innerHTML = d.gate_paused
      ? ('<span class="warn-txt">停等 (' + distTxt + ')</span>')
      : ('<span class="ok-txt">通行 (' + distTxt + ')</span>');
  }
  valLine.innerHTML = d.line_online ? '<span class="ok-txt">在线</span>' : '<span class="err-txt">离线</span>';
  valEnc.innerHTML  = d.enc_online  ? '<span class="ok-txt">在线</span>' : '<span class="err-txt">离线</span>';
  valRxCmds.textContent = d.rx_cmds;

  if (!d.cp2_slot && !d.cp2_phase) {
    valSlot.textContent = "待进入 CP2";
  } else {
    const sTxt = SLOT_MAP[d.cp2_slot] || "未定";
    const aInfo = COLOR_MAP[d.cp2_anchor];
    const aHtml = aInfo
      ? (' / <span class="c-dot" style="background:' + aInfo.hex + '"></span>盯' + aInfo.shortName)
      : " / 无锚点";
    const nTxt = CP2_NOTE_MAP[d.cp2_note] || "";
    const nHtml = nTxt ? (' <span class="warn-txt" style="font-size:12px">[' + nTxt + ']</span>') : "";
    valSlot.innerHTML = sTxt + aHtml + nHtml;
  }

  const yawDeg = ((d.cp2_yaw_x10 || 0) / 10).toFixed(1);
  const yawSign = (d.cp2_yaw_x10 > 0) ? "+" : "";
  const phTxt = CP2_PHASE_MAP[d.cp2_phase] || "";
  const phTail = phTxt ? (" · " + phTxt) : "";
  valAlign.textContent = d.align_mm + " mm | cx " + d.align_dx + "/" + (d.cp2_goal_cx || 0) + " | " + yawSign + yawDeg + "°" + phTail;
}

function renderMcd(d) {
  if (typeof d.mcd_enable === "undefined") return;
  mcdEnabled = !!d.mcd_enable;
  const pill = document.getElementById("mcdPill");
  const stEl = document.getElementById("mcdState");
  const btnT = document.getElementById("btnMcdToggle");
  if (!mcdEnabled) {
    pill.className = "pill pill-gray";
    stEl.textContent = "已关闭 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn on";
    btnT.textContent = "开启推送";
  } else if (d.mcd_conn) {
    pill.className = "pill pill-on";
    stEl.textContent = "已连接 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn sec";
    btnT.textContent = "暂停推送";
  } else {
    pill.className = "pill pill-off";
    stEl.textContent = "重连中 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn sec";
    btnT.textContent = "暂停推送";
  }
  document.getElementById("valMcdPose").textContent =
    "X " + (d.mcd_x || 0) + " | Y " + (d.mcd_y || 0) + " | θ " + (d.mcd_th || 0) + "°";
  document.getElementById("valMcdArm").textContent =
    "B " + (d.mcd_b || 0) + "° | L " + (d.mcd_l || 90) + "° | S " + (d.mcd_s || 0) + "° | G " + (d.mcd_g || 0);

  const ipEl = document.getElementById("mcdIp");
  const portEl = document.getElementById("mcdPort");
  if (document.activeElement !== ipEl && d.mcd_ip) {
    ipEl.value = d.mcd_ip;
  }
  if (document.activeElement !== portEl && d.mcd_port) {
    portEl.value = String(d.mcd_port);
  }
}

async function saveMcdCfg() {
  const ip = (document.getElementById("mcdIp").value || "").trim();
  const port = (document.getElementById("mcdPort").value || "").trim();
  if (!ip || !port) {
    showToast("请填写 MCD 服务端 IP 与端口");
    return;
  }
  try {
    const q = "ip=" + encodeURIComponent(ip) + "&port=" + encodeURIComponent(port) + "&enable=1";
    const res = await fetch("/api/mcd?" + q, { method: "POST" });
    if (res.ok) {
      showToast("已保存 MCD 配置并触发重连");
      setTimeout(pollStatus, 100);
    } else {
      showToast("保存失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function toggleMcd() {
  const nextEn = mcdEnabled ? "0" : "1";
  try {
    const res = await fetch("/api/mcd?enable=" + nextEn, { method: "POST" });
    if (res.ok) {
      showToast(nextEn === "1" ? "已开启 MCD 推送" : "已暂停 MCD 推送");
      setTimeout(pollStatus, 100);
    } else {
      showToast("操作失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function pollStatus() {
  if (polling) return;
  polling = true;
  try {
    const res = await fetch("/api/status", { cache: "no-store" });
    if (res.ok) {
      const data = await res.json();
      renderStatus(data);
    }
  } catch (e) {
    renderStatus({ online: false });
  } finally {
    polling = false;
  }
}

async function setCarMode(car) {
  try {
    const res = await fetch("/api/mode?car=" + car, { method: "POST" });
    if (res.ok) {
      showToast("已下发：切换小车 " + car);
      setTimeout(pollStatus, 80);
    } else {
      showToast("切换指令失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function triggerStart() {
  try {
    const res = await fetch("/api/start", { method: "POST" });
    if (res.ok) {
      showToast("已下发：确认发车 (START)");
      setTimeout(pollStatus, 80);
    } else {
      showToast("发车指令失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

function clearResetConfirm() {
  resetConfirmUntil = 0;
  if (resetConfirmTimer) {
    clearTimeout(resetConfirmTimer);
    resetConfirmTimer = null;
  }
  const btnReset = document.getElementById("btnReset");
  if (btnReset) {
    btnReset.classList.remove("arming");
    btnReset.textContent = "复位重启 (RESET)";
  }
}

async function triggerReset() {
  const now = Date.now();
  const btnReset = document.getElementById("btnReset");
  /* 页内双击确认：彻底避开手机 Captive Portal 认证页禁用 window.confirm() 导致按键无响应的问题 */
  if (now > resetConfirmUntil) {
    resetConfirmUntil = now + 4000;
    btnReset.classList.add("arming");
    btnReset.textContent = "再次点击确认复位 (4s)";
    showToast("请确认机械臂已回正，4秒内再点一次立即复位");
    if (resetConfirmTimer) clearTimeout(resetConfirmTimer);
    resetConfirmTimer = setTimeout(clearResetConfirm, 4100);
    return;
  }
  clearResetConfirm();
  try {
    const res = await fetch("/api/reset", { method: "POST" });
    if (res.ok) {
      resetNoticeUntil = Date.now() + 2500;
      const guideTip = document.getElementById("guideTip");
      guideTip.className = "guide-tip warn show";
      guideTip.textContent = "已发送复位指令，等待小车重启就绪...";
      showToast("已发送复位指令，等待小车重启就绪...");
      setTimeout(pollStatus, 120);
    } else {
      showToast("复位指令失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function triggerEstop() {
  try {
    const res = await fetch("/api/estop", { method: "POST" });
    if (res.ok) {
      showToast("已下发紧急急停指令！");
      setTimeout(pollStatus, 80);
    } else {
      showToast("急停请求失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("急停通信异常，请检查 Wi-Fi");
  }
}

pollStatus();
setInterval(pollStatus, 300);
</script>
</body>
</html>
)rawliteral";
```

---

## 五、STM32 端数字孪生遥测通信接口源码（20 Hz / 26 字段）

### 5.1 `Core/Inc/esp_link.h`

```c
/**
 * @file    esp_link.h
 * @brief   全非阻塞 ESP32-S3 双向通信模块（USART2: PA2=TX, PA3=RX, 115200 8N1）
 */
#ifndef __ESP_LINK_H__
#define __ESP_LINK_H__

#include "main.h"
#include <stdint.h>

void EspLink_Init(void);
void EspLink_Update(uint32_t now);
void EspLink_OnRxCplt(UART_HandleTypeDef *huart);
void EspLink_OnRxError(UART_HandleTypeDef *huart);

#endif /* __ESP_LINK_H__ */
```

### 5.2 `Core/Src/esp_link.c`

```c
/**
 * @file    esp_link.c
 * @brief   全非阻塞 ESP32-S3 双向通信（USART2: PA2/PA3, 115200 8N1）
 *          - 中断单字节接收写入 128B 环形缓冲 + 临界区 rx_arm() 自愈
 *          - 直接写 USART2->DR 非阻塞轮询发送（4ms 超时保护），绝不与 Receive_IT 抢锁
 *          - 零 HAL_Delay，禁止 printf/snprintf/sscanf 以节约 Flash
 */
#include "esp_link.h"
#include "usart.h"
#include "agv_app.h"
#include "arm_drv.h"
#include "chassis_drv.h"
#include "line_drv.h"
#include "vl53l0x.h"
#include <string.h>

#define ERX_SIZE            128U
#define ERX_MASK            (ERX_SIZE - 1U)
#define ESP_CMD_MAX         32U
#define ESP_STAT_PERIOD_MS  50U

static volatile uint8_t s_ring[ERX_SIZE];
static volatile uint8_t s_head, s_tail;
static uint8_t          s_rx_byte;

static char             s_cmd[ESP_CMD_MAX];
static uint8_t          s_cmd_len;
static uint8_t          s_in_cmd;
static uint8_t          s_report_now;
static uint32_t         s_last_tx_ms;

static char *put_str(char *dst, const char *s)
{
    while (*s) *dst++ = *s++;
    return dst;
}

static char *put_i32(char *dst, int32_t v)
{
    char tmp[12];
    uint32_t mag, n = 0U;
    if (v < 0) {
        *dst++ = '-';
        mag = (uint32_t)(-(v + 1)) + 1U;
    } else {
        mag = (uint32_t)v;
    }
    if (mag == 0U) {
        *dst++ = '0';
        return dst;
    }
    while (mag != 0U) {
        tmp[n++] = (char)('0' + (mag % 10U));
        mag /= 10U;
    }
    while (n != 0U) {
        *dst++ = tmp[--n];
    }
    return dst;
}

static char     s_tx_buf[168];
static uint16_t s_tx_len;
static uint16_t s_tx_pos;

static void uart2_tx_pump(void)
{
    while (s_tx_pos < s_tx_len && (USART2->SR & USART_SR_TXE) != 0U) {
        USART2->DR = (uint8_t)s_tx_buf[s_tx_pos++];
    }
}

static void rx_clear_err(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
}

static void rx_arm(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (huart2.RxState == HAL_UART_STATE_READY || (USART2->CR1 & USART_CR1_RXNEIE) == 0U) {
        if (huart2.RxState != HAL_UART_STATE_READY) {
            huart2.RxState = HAL_UART_STATE_READY;
        }
        huart2.Lock = HAL_UNLOCKED;
        rx_clear_err(&huart2);
        (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
    }
    if (!primask) __enable_irq();
}

static void handle_cmd(const char *cmd)
{
    if (strcmp(cmd, "MODE,1") == 0) {
        g_agv.esp_rx_cmds++;
        (void)AgvApp_SetCarMode((uint8_t)AGV_CAR_1);
        s_report_now = 1U;
    } else if (strcmp(cmd, "MODE,2") == 0) {
        g_agv.esp_rx_cmds++;
        (void)AgvApp_SetCarMode((uint8_t)AGV_CAR_2);
        s_report_now = 1U;
    } else if (strcmp(cmd, "START") == 0) {
        g_agv.esp_rx_cmds++;
        (void)AgvApp_RequestStart();
        s_report_now = 1U;
    } else if (strcmp(cmd, "ESTOP") == 0) {
        g_agv.esp_rx_cmds++;
        AgvApp_TriggerRemoteEstop();
        s_report_now = 1U;
    } else if (strcmp(cmd, "RESET") == 0) {
        g_agv.esp_rx_cmds++;
        AgvApp_TriggerRemoteReset();
        s_report_now = 1U;
    } else if (strcmp(cmd, "PING") == 0) {
        s_report_now = 1U;
    }
}

static void parse_byte(uint8_t c)
{
    if (c == '$') {
        s_in_cmd  = 1U;
        s_cmd_len = 0U;
        return;
    }
    if (!s_in_cmd) return;
    if (c == '\r' || c == '\n') return;

    if (c == '#') {
        s_cmd[s_cmd_len] = '\0';
        s_in_cmd  = 0U;
        s_cmd_len = 0U;
        handle_cmd(s_cmd);
    } else if (s_cmd_len < (ESP_CMD_MAX - 1U)) {
        s_cmd[s_cmd_len++] = (char)c;
    } else {
        s_in_cmd  = 0U;
        s_cmd_len = 0U;
    }
}

static void send_status(void)
{
    char *p;
    if (s_tx_pos < s_tx_len) return;
    p = s_tx_buf;

    p = put_str(p, "$STAT,");
    p = put_i32(p, (int32_t)g_agv.car_mode);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.state);
    *p++ = ',';
    p = put_i32(p, (int32_t)AgvApp_CanSwitchCarMode());
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.target_color);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.gate_paused);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_line.online);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_chassis.enc_online);
    *p++ = ',';
    p = put_i32(p, g_agv.align_mm);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.align_dx_filt);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.mode_selected);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.start_armed);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.esp_rx_cmds);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_vl53l0x.online);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_vl53l0x.dist_mm);
    /* 旧ESP32仍只读取前14项。扩展字段均为有界整数。 */
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_phase);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_fault);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_slot);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_anchor);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_goal_cx);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_yaw_x10);
    /* 数字孪生扩展字段 21..26 */
    *p++ = ',';
    p = put_i32(p, Chassis_TicksToMm(g_chassis.signed_fwd_ticks));
    *p++ = ',';
    p = put_i32(p, Chassis_TicksToMm(g_chassis.signed_yaw_ticks));
    *p++ = ',';
    p = put_i32(p, (int32_t)g_arm.yaw_deg);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_arm.low_deg);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_arm.high_deg);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_arm.grip_deg);
    *p++ = '#';
    *p++ = '\n';

    s_tx_len = (uint16_t)(p - s_tx_buf);
    s_tx_pos = 0U;
    uart2_tx_pump();
}

void EspLink_Init(void)
{
    s_head       = 0U;
    s_tail       = 0U;
    s_cmd_len    = 0U;
    s_in_cmd     = 0U;
    s_tx_len     = 0U;
    s_tx_pos     = 0U;
    s_report_now = 1U;
    s_last_tx_ms = HAL_GetTick() - ESP_STAT_PERIOD_MS;
    rx_arm();
}

void EspLink_Update(uint32_t now)
{
    uart2_tx_pump();
    rx_arm();

    while (s_tail != s_head) {
        uint8_t c = s_ring[s_tail];
        s_tail = (uint8_t)((s_tail + 1U) & ERX_MASK);
        parse_byte(c);
    }

    if (s_tx_pos >= s_tx_len &&
        (s_report_now || (uint32_t)(now - s_last_tx_ms) >= ESP_STAT_PERIOD_MS)) {
        s_report_now = 0U;
        s_last_tx_ms = now;
        send_status();
    }
}

void EspLink_OnRxCplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        uint8_t next = (uint8_t)((s_head + 1U) & ERX_MASK);
        if (next != s_tail) {
            s_ring[s_head] = s_rx_byte;
            s_head = next;
        }
        rx_arm();
    }
}

void EspLink_OnRxError(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_clear_err(huart);
        (void)HAL_UART_AbortReceive_IT(huart);
        rx_arm();
    }
}
```

---

## 六、PC 端本地 TCP 测试工具源码

### 6.1 `tools/mcd_tcp_test_server.py`

```python
#!/usr/bin/env python3
"""
NX MCD TCP 数字孪生本地联调服务端（零第三方依赖）
监听 0.0.0.0:5000，实时接收 ESP32-S3 推送的 28 字节小端报文 (<7i)：
  [Base, Big, Small, Grip, X, Y, Theta]
用法：
  python tools/mcd_tcp_test_server.py [--host 0.0.0.0] [--port 5000]
"""
import argparse
import socket
import struct
import time

PACKET_FMT = "<7i"
PACKET_SIZE = struct.calcsize(PACKET_FMT)  # 28 bytes


def recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)


def run_server(host: str, port: int) -> None:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(2)
    print(f"[MCD-TEST] Listening on {host}:{port} (expecting {PACKET_SIZE}B little-endian <7i) ...")

    try:
        while True:
            conn, addr = srv.accept()
            print(f"[MCD-TEST] Client connected: {addr[0]}:{addr[1]}")
            frame_cnt = 0
            t0 = time.monotonic()
            try:
                with conn:
                    while True:
                        raw = recv_exact(conn, PACKET_SIZE)
                        if not raw:
                            print(f"[MCD-TEST] Client disconnected: {addr[0]}:{addr[1]} (frames={frame_cnt})")
                            break
                        base_deg, big_deg, small_deg, grip, x_mm, y_mm, theta_deg = struct.unpack(PACKET_FMT, raw)
                        frame_cnt += 1
                        elapsed = time.monotonic() - t0
                        hz = frame_cnt / elapsed if elapsed > 0.2 else 0.0
                        print(
                            f"[{frame_cnt:05d} | {hz:4.1f}Hz] "
                            f"Base={base_deg:+4d}  Big={big_deg:+4d}  Small={small_deg:+4d}  Grip={grip} | "
                            f"X={x_mm:+5d}  Y={y_mm:+5d}  Theta={theta_deg:+4d}"
                        )
            except (ConnectionResetError, OSError) as exc:
                print(f"[MCD-TEST] Connection error: {exc}")
    except KeyboardInterrupt:
        print("\n[MCD-TEST] Stopped by user.")
    finally:
        srv.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="NX MCD 28B TCP test server")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=5000, help="Bind port (default: 5000)")
    args = parser.parse_args()
    run_server(args.host, args.port)


if __name__ == "__main__":
    main()
```

---

