# ABB 六轴机器人实训台 · 网页仿真（源码）

成品是上一级目录里的 **`abb-robot-workcell.html`**，单个文件、双击即可打开（three.js 已内联，不需要联网、不需要服务器）。

## 想改参数？

### 方法一：直接改成品 HTML（推荐，改完刷新即可）
用记事本 / VS Code 打开 `abb-robot-workcell.html`，搜索 `【改参数看这里】`（约在文件后半部分的 `<script>` 里，未压缩、带中文注释）。`CONFIG` 对象里可以改：

| 参数 | 含义 |
| --- | --- |
| `CONFIG.robot.home` | 机器人原点姿态 `[J1..J6]`，单位度 |
| `CONFIG.robot.approachLift` | 抓取 / 放置前上方安全点的高度（米） |
| `CONFIG.conveyor.pickZ` / `x` | 到位传感器 / 抓取点位置 |
| `CONFIG.conveyor.speed` | 皮带速度（米/秒） |
| `CONFIG.tray.cols` / `rows` / `order` | 料盘 8 个料位的 X / Z 坐标与码放顺序 |
| `CONFIG.timings.*` | 各步动作时长（秒） |
| `CONFIG.robot.poseOverride` | 可选：强行指定某个关键姿态的 6 个角度，如 `{ pick: [0,0,0,0,0,0] }` |
| `CONFIG.robot.jointLimits` | 手动滑杆的各关节范围 |

抓取点 / 放置点的关节角度由程序按点位自动做 IK 求出，打开页面后浏览器控制台（F12）会用 `console.table` 打印所有关键姿态角度，方便对照微调。

### 方法二：改源码重新构建
```bash
cd abb-workcell
npm install
node build.mjs        # 生成 ../abb-robot-workcell.html
```
- `src/app.js`：全部场景 / 运动学 / 状态机 / UI 代码（同样以 `CONFIG` 开头）
- `src/template.html`：页面结构、CSS、面板
- `src/lib-entry.js`：打包的 three.js r169 + addons 清单

## 调试用 URL 参数
- `?quality=high|balanced|fast`：固定画质档（默认 high，低帧率自动降档）
- `?test=1`：暂停自动时钟，在控制台用 `__app.advance(秒)` 手动推进仿真、`__app.renderNow()` 立即渲染（自动化测试用）
- 浏览器控制台可用 `__app.M` 查看状态机数据、`__app.POCKETS` 查看料位姿态。

## 说明
- 页面里有 `ABB / IRB 1200` 字样仅用于教学识别，属非官方仿真演示，与 ABB 官方无关。
- 单文件用 Chrome / Edge / Firefox 打开；需要浏览器支持 WebGL2。
