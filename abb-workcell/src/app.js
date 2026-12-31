/* =====================================================================
   ABB 六轴机器人实训台 · 单文件网页仿真（非官方教学演示）
   ---------------------------------------------------------------------
   【改参数看这里】所有可调参数都在下面的 CONFIG 里：
     - CONFIG.robot.home          机器人原点姿态（6 个关节角度，单位：度）
     - CONFIG.robot.approachLift  抓取 / 放置前“上方安全点”的高度（米）
     - CONFIG.conveyor.pickZ      传送带到位传感器 / 抓取点的 Z 坐标
     - CONFIG.tray.cols / rows    料盘 8 个料位的 X / Z 坐标
     - CONFIG.robot.jointLimits   手动模式下 6 个关节滑杆的范围
   抓取点、放置点的关节角度由程序按点位自动做逆运动学（IK）求出，改点位即可；
   关节姿态会打印在浏览器控制台（console.table），方便对照微调。
   ===================================================================== */
(() => {
'use strict';

const {
  Scene, PerspectiveCamera, WebGLRenderer, Color, Vector2, Vector3, Quaternion, Group, Mesh,
  BoxGeometry, CylinderGeometry, SphereGeometry, PlaneGeometry, CircleGeometry, TorusGeometry, TubeGeometry,
  LatheGeometry, ExtrudeGeometry, Shape, Path, CatmullRomCurve3, MeshStandardMaterial, MeshPhysicalMaterial,
  MeshBasicMaterial, CanvasTexture, PMREMGenerator, ACESFilmicToneMapping, PCFSoftShadowMap, SRGBColorSpace,
  RepeatWrapping, DoubleSide, HemisphereLight, DirectionalLight, Fog, MathUtils, EffectComposer, RenderPass,
  GTAOPass, UnrealBloomPass, OutputPass, RoomEnvironment, RoundedBoxGeometry, OrbitControls,
  HalfFloatType, WebGLRenderTarget, InstancedMesh, Matrix4, Raycaster
} = LIB;

/* =====================================================================
   1. CONFIG —— 尺寸、关节角度、抓取 / 放置点位（单位：米 / 度）
   ===================================================================== */
const CONFIG = {
  table: { topY: 0.76, width: 2.10, depth: 1.10 },

  robot: {
    x: 0.0, z: 0.0,               // 机器人底座在台面上的位置
    pedestalH: 0.06,              // 底座垫高块高度
    shoulderY: 0.36,              // 肩关节（joint2 轴）离底座安装面的高度
    L1: 0.46,                     // 大臂长（joint2 → joint3）
    L2: 0.38,                     // 小臂长（joint3 → 腕心 joint4/5）
    wristToFlange: 0.065,         // 腕心 → 法兰盘（joint6 原点）
    flangeToTCP: 0.085,           // 法兰盘 → 夹爪夹持中心（TCP）
    approachLift: 0.13,           // 抓取 / 放置前上方安全点高度（m）
    home: [0, 20, 50, 0, 110, 0], // 原点姿态 J1..J6（度）—— 可改成你喜欢的待机姿态
    jointLimits: [                // 手动滑杆范围 [min, max]
      [-180, 180], [-40, 140], [-30, 140], [-180, 180], [-30, 150], [-180, 180]
    ],
    // 单个关节的角度覆盖（可选，默认 {}；例：{ pick: [0,0,0,0,0,0] } 强行指定抓取姿态）
    poseOverride: {},
  },

  conveyor: {
    x: -0.44,                     // 传送带中心 X
    halfLen: 0.50,                // 半长（沿 Z）
    beltTopY: 0.878,              // 皮带表面高度
    width: 0.27,                  // 皮带宽度
    startZ: -0.42,                // 工件出现在皮带上的 Z（后端上料点）
    pickZ: 0.14,                  // 到位传感器 / 抓取点 Z
    speed: 0.22,                  // 皮带速度 m/s（受速度滑杆倍率影响）
  },

  workpiece: { radius: 0.028, height: 0.044 },  // 工件：圆柱形，直径 56mm，高 44mm

  tray: {
    centerX: 0.44, centerZ: 0.10,
    floorY: 0.872,                // 料位底面高度（= 料盘底板顶面）
    cols: [0.34, 0.44, 0.54],     // 九宫格 3 列料位 X
    rows: [0.20, 0.10, 0.00],     // 九宫格 3 排料位 Z（从前往后）
    // 码放顺序：[列, 排]；默认从前往后、从左到右
    order: [[0, 0], [1, 0], [2, 0], [0, 1], [1, 1], [2, 1], [0, 2], [1, 2], [2, 2]],
  },

  timings: {                      // 各步时长（秒，1× 速度时）
    idle: 0.6,                    // 待机
    sensorHold: 0.5,              // 到位感应停带
    toAbovePick: 0.9,             // 移到抓取点上方
    toPick: 0.55,                 // 下降到抓取点
    grip: 0.45,                   // 手爪闭合
    lift: 0.6,                    // 抬起
    toAbovePlace: 1.0,            // 旋转移到料位上方
    toPlace: 0.6,                 // 下降放置
    open: 0.45,                   // 手爪张开
    retreat: 0.55,                // 从料位抬起
    home: 1.0,                    // 回原点
    resetHome: 0.75,              // 复位 / 手动回零动画时长
  },
};

// ---- 由 CONFIG 推导出的常量 ----
const DEG = Math.PI / 180;
const TABLE_Y = CONFIG.table.topY;
const R = CONFIG.robot;
const ROBOT_Y = TABLE_Y + R.pedestalH;
const WRIST_TO_TCP = R.wristToFlange + R.flangeToTCP;
const TCP_LOCAL_Y = R.flangeToTCP;
const CV = CONFIG.conveyor;
const BELT_TOP = CV.beltTopY;
const H = CONFIG.workpiece.height;
const R_PUCK = CONFIG.workpiece.radius;
const FINGER_CLOSED = R_PUCK + 0.013;   // 闭合时手指中心偏移（夹住工件）
const FINGER_OPEN = FINGER_CLOSED + 0.021;
const FINGER_PAD_INNER = 0.014;         // 手指中心 → 内侧橡胶垫表面

const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const clamp01 = (v) => clamp(v, 0, 1);
const ease = (k) => k * k * (3 - 2 * k);
const lerp = (a, b, t) => a + (b - a) * t;
const lerpPose = (a, b, t) => a.map((v, i) => lerp(v, b[i], t));
const poseNear = (a, b, eps = 0.05) => a.every((v, i) => Math.abs(v - b[i]) < eps);

/* ---- 逆运动学：把 TCP 放到 (x,y,z)，工具竖直向下（J4 = J6 = 0） ---- */
function solveIK(x, y, z, j4 = 0, j6 = 0) {
  const dx = x - R.x, dz = z - R.z;
  const j1 = Math.atan2(dx, dz);
  const radial = Math.hypot(dx, dz);
  const wy = (y + WRIST_TO_TCP) - (ROBOT_Y + R.shoulderY);
  const d = Math.hypot(wy, radial);
  const reach = R.L1 + R.L2;
  if (d > reach * 0.999) console.warn('[IK] 目标超出机器人可达范围:', x.toFixed(3), y.toFixed(3), z.toFixed(3), 'd =', d.toFixed(3));
  const c3 = clamp((d * d - R.L1 * R.L1 - R.L2 * R.L2) / (2 * R.L1 * R.L2), -1, 1);
  const j3 = Math.acos(c3);                                    // 肘部朝上（正弯）
  const alpha = Math.atan2(radial, wy);
  const beta = Math.atan2(R.L2 * Math.sin(j3), R.L1 + R.L2 * Math.cos(j3));
  const j2 = alpha - beta;
  const j5 = Math.PI - j2 - j3;                                // 保证工具朝下
  const r2d = 180 / Math.PI;
  return [j1 * r2d, j2 * r2d, j3 * r2d, j4, j5 * r2d, j6].map((v) => Math.round(v * 100) / 100);
}

/* ---- 关键点位（改 CONFIG 后自动更新） ---- */
const HOME_POSE = R.home.slice();
const PICK_Y = BELT_TOP + H / 2;                               // 抓取时 TCP 高度（工件中心）
const PICK_POSE = R.poseOverride.pick ? R.poseOverride.pick.slice() : solveIK(CV.x, PICK_Y, CV.pickZ);
const PICK_ABOVE_POSE = R.poseOverride.pickAbove ? R.poseOverride.pickAbove.slice()
  : solveIK(CV.x, PICK_Y + R.approachLift, CV.pickZ);
const POCKETS = CONFIG.tray.order.map(([ci, ri]) => {
  const x = CONFIG.tray.cols[ci], z = CONFIG.tray.rows[ri];
  const y = CONFIG.tray.floorY + H / 2;
  return {
    x, z, y,
    above: solveIK(x, y + R.approachLift, z),
    place: solveIK(x, y, z),
  };
});
console.log('%c[实训台] 关键姿态（J1..J6，度）', 'color:#4da3ff;font-weight:bold');
console.table({
  home: Object.fromEntries(HOME_POSE.map((v, i) => ['J' + (i + 1), v])),
  pickAbove: Object.fromEntries(PICK_ABOVE_POSE.map((v, i) => ['J' + (i + 1), v])),
  pick: Object.fromEntries(PICK_POSE.map((v, i) => ['J' + (i + 1), v])),
  placeAbove_1: Object.fromEntries(POCKETS[0].above.map((v, i) => ['J' + (i + 1), v])),
  place_1: Object.fromEntries(POCKETS[0].place.map((v, i) => ['J' + (i + 1), v])),
});

/* =====================================================================
   2. 渲染基础：renderer / camera / 后处理 / 灯光 / 环境
   ===================================================================== */
const params = new URLSearchParams(location.search);
const TEST = params.has('test');   // 测试钩子：暂停自动时钟，用 __app.advance(秒) 手动推进
const canvas = document.getElementById('gl');
const renderer = new WebGLRenderer({ canvas, antialias: false, powerPreference: 'high-performance', stencil: false });
renderer.toneMapping = ACESFilmicToneMapping;
renderer.toneMappingExposure = 0.96;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = PCFSoftShadowMap;
let pixelRatio = Math.min(devicePixelRatio, 2);
renderer.setPixelRatio(pixelRatio);
renderer.setSize(innerWidth, innerHeight, false);

const scene = new Scene();
const camera = new PerspectiveCamera(38, innerWidth / innerHeight, 0.05, 120);

// 简洁的影棚背景：竖向浅灰渐变
const bgTex = (() => {
  const c = document.createElement('canvas'); c.width = 16; c.height = 256;
  const g = c.getContext('2d');
  const gr = g.createLinearGradient(0, 0, 0, 256);
  gr.addColorStop(0.0, '#edf1f5');
  gr.addColorStop(0.35, '#dfe5eb');
  gr.addColorStop(0.72, '#cbd3dc');
  gr.addColorStop(1.0, '#b7c1cd');
  g.fillStyle = gr; g.fillRect(0, 0, 16, 256);
  const t = new CanvasTexture(c); t.colorSpace = SRGBColorSpace;
  return t;
})();
scene.background = bgTex;
scene.fog = new Fog(0xd8dee5, 9, 30);

const DEFAULT_VIEW = { pos: new Vector3(2.08, 1.72, 2.52), tgt: new Vector3(0.0, 0.93, 0.03) };
camera.position.copy(DEFAULT_VIEW.pos);
const controls = new OrbitControls(camera, canvas);
controls.target.copy(DEFAULT_VIEW.tgt);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.rotateSpeed = 0.82;
controls.zoomSpeed = 0.9;
controls.panSpeed = 0.85;
controls.minDistance = 1.3;
controls.maxDistance = 9;
controls.minPolarAngle = 0.06;
controls.maxPolarAngle = 1.52;
controls.update();
canvas.addEventListener('dblclick', () => {
  camera.position.copy(DEFAULT_VIEW.pos);
  controls.target.copy(DEFAULT_VIEW.tgt);
  controls.update();
});

function fitFov(aspect, base = 38, baseAspect = 16 / 9) {
  if (aspect >= baseAspect) return base;
  const h = Math.tan(MathUtils.degToRad(base) / 2) * baseAspect;
  return Math.min(MathUtils.radToDeg(2 * Math.atan(h / aspect)), 75);
}
camera.fov = fitFov(camera.aspect);
camera.updateProjectionMatrix();

// 室内环境光照（RoomEnvironment → PMREM），让白漆、铝型材有干净的反射
const pmrem = new PMREMGenerator(renderer);
pmrem.compileEquirectangularShader();
const envRT = pmrem.fromScene(new RoomEnvironment(), 0.04);
scene.environment = envRT.texture;
scene.environmentIntensity = 0.5;
pmrem.dispose();

// 主光：左前上方来光，投射柔和阴影
const keyLight = new DirectionalLight(0xfff0dc, 2.85);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(4096, 4096);
keyLight.shadow.camera.left = -3.1; keyLight.shadow.camera.right = 3.1;
keyLight.shadow.camera.top = 3.1; keyLight.shadow.camera.bottom = -3.1;
keyLight.shadow.camera.near = 0.5; keyLight.shadow.camera.far = 16;
keyLight.shadow.bias = -0.00025;
keyLight.shadow.normalBias = 0.022;
keyLight.shadow.radius = 4;
{
  const d = new Vector3(-0.58, 1.0, 0.58).normalize();
  const c = new Vector3(0, 0.8, 0.05);
  keyLight.target.position.copy(c);
  keyLight.position.copy(c).addScaledVector(d, 7.5);
  scene.add(keyLight, keyLight.target);
}
// 辅光 / 轮廓光 / 半球环境光
const fillLight = new DirectionalLight(0xcfe2ff, 0.25);
fillLight.position.set(3.4, 2.6, 2.4);
fillLight.target.position.set(0, 0.9, 0);
scene.add(fillLight, fillLight.target);
const rimLight = new DirectionalLight(0xffffff, 0.4);
rimLight.position.set(0.6, 3.0, -3.4);
rimLight.target.position.set(0, 1.0, 0);
scene.add(rimLight, rimLight.target);
const hemi = new HemisphereLight(0xeaf2ff, 0x8f8a83, 0.2);
scene.add(hemi);

// 后处理：MSAA 半浮点缓冲 → GTAO → Bloom → 色调映射 / sRGB
class SelectiveGTAO extends GTAOPass {
  overrideVisibility() {
    super.overrideVisibility();
    this.scene.traverse((o) => { if (o.userData.noAO) o.visible = false; });
  }
}
const bufSize = renderer.getDrawingBufferSize(new Vector2());
const composerTarget = new WebGLRenderTarget(bufSize.x, bufSize.y, { type: HalfFloatType, samples: 4 });
const composer = new EffectComposer(renderer, composerTarget);
composer.addPass(new RenderPass(scene, camera));
const gtao = new SelectiveGTAO(scene, camera, bufSize.x, bufSize.y);
gtao.updateGtaoMaterial({ radius: 0.22, distanceExponent: 1.6, thickness: 0.5, scale: 1.0, samples: 16 });
gtao.updatePdMaterial({ radius: 4, rings: 2, samples: 16 });
gtao.blendIntensity = 0.62;
composer.addPass(gtao);
const bloom = new UnrealBloomPass(new Vector2(bufSize.x, bufSize.y), 0.07, 0.45, 0.9);
composer.addPass(bloom);
composer.addPass(new OutputPass());

function resize() {
  camera.aspect = innerWidth / innerHeight;
  camera.fov = fitFov(camera.aspect);
  camera.updateProjectionMatrix();
  renderer.setPixelRatio(pixelRatio);
  renderer.setSize(innerWidth, innerHeight, false);
  composer.setPixelRatio(pixelRatio);
  composer.setSize(innerWidth, innerHeight);
}
addEventListener('resize', resize);

// 画质档位（?quality=high|balanced|fast），低帧率时自动降一档
const TIERS = ['high', 'balanced', 'fast'];
let quality = TIERS.includes(params.get('quality')) ? params.get('quality') : 'high';
function setQuality(q) {
  quality = q;
  pixelRatio = q === 'high' ? Math.min(devicePixelRatio, 2) : q === 'balanced' ? Math.min(devicePixelRatio, 1.5) : 1;
  gtao.enabled = q !== 'fast';
  const ms = q === 'high' ? 4096 : 2048;
  if (keyLight.shadow.mapSize.x !== ms) {
    keyLight.shadow.mapSize.set(ms, ms);
    keyLight.shadow.map?.dispose();
    keyLight.shadow.map = null;
  }
  resize();
}
setQuality(quality);
const perf = { sum: 0, n: 0, since: performance.now() / 1000 };
function watchFrameTime(dt, now) {
  if (params.has('quality') || dt > 0.25) return;
  perf.sum += dt; perf.n++;
  if (now - perf.since > 3 && perf.n > 45) {
    if (perf.sum / perf.n > 1 / 38 && quality !== 'fast') setQuality(TIERS[TIERS.indexOf(quality) + 1]);
    perf.sum = 0; perf.n = 0; perf.since = now;
  }
}

/* =====================================================================
   3. 程序化纹理与材质
   ===================================================================== */
function rng(seed = 1) {
  let s = (seed >>> 0) || 1;
  return () => ((s = (Math.imul(s, 1664525) + 1013904223) >>> 0) / 4294967296);
}
function makeCanvasTex(w, h, draw, opts = {}) {
  const c = document.createElement('canvas'); c.width = w; c.height = h;
  draw(c.getContext('2d'), w, h);
  const t = new CanvasTexture(c);
  t.colorSpace = SRGBColorSpace;
  t.anisotropy = opts.aniso || 8;
  if (opts.repeat) {
    t.wrapS = t.wrapT = RepeatWrapping;
    t.repeat.set(opts.repeat[0], opts.repeat[1]);
  }
  return t;
}

// 拉丝不锈钢 / 铝板
function brushedTex(repeatX, repeatY, base = 'c6cbd1') {
  return makeCanvasTex(512, 512, (g, w, h) => {
    g.fillStyle = '#' + base; g.fillRect(0, 0, w, h);
    const r = rng(11);
    for (let i = 0; i < 3200; i++) {
      const y = r() * h, len = 30 + r() * 320, x = r() * w - 140;
      const v = 168 + Math.floor(r() * 62);
      g.strokeStyle = 'rgba(' + v + ',' + (v + 3) + ',' + (v + 6) + ',' + (0.05 + r() * 0.12).toFixed(3) + ')';
      g.lineWidth = 0.5 + r() * 1.3;
      g.beginPath(); g.moveTo(x, y); g.lineTo(x + len, y); g.stroke();
    }
  }, { repeat: [repeatX, repeatY] });
}

// 水泥 / 环氧地坪
const floorTex = makeCanvasTex(512, 512, (g, w, h) => {
  g.fillStyle = '#8f9aa6'; g.fillRect(0, 0, w, h);
  const r = rng(23);
  for (let i = 0; i < 26; i++) {
    const x = r() * w, y = r() * h, rad = 40 + r() * 110;
    const gr = g.createRadialGradient(x, y, 0, x, y, rad);
    const dark = r() > 0.5;
    gr.addColorStop(0, dark ? 'rgba(110,118,128,0.055)' : 'rgba(255,255,255,0.07)');
    gr.addColorStop(1, 'rgba(0,0,0,0)');
    g.fillStyle = gr; g.beginPath(); g.arc(x, y, rad, 0, Math.PI * 2); g.fill();
  }
  for (let i = 0; i < 5200; i++) {
    const v = r() > 0.5 ? '90,98,108' : '255,255,255';
    g.fillStyle = 'rgba(' + v + ',' + (0.025 + r() * 0.07).toFixed(3) + ')';
    const s = 0.6 + r() * 1.6;
    g.fillRect(r() * w, r() * h, s, s);
  }
}, { repeat: [14, 14] });

// 深绿 PVC 传送带（细菱形织物纹）
const beltTex = makeCanvasTex(256, 256, (g, w, h) => {
  g.fillStyle = '#0b5733'; g.fillRect(0, 0, w, h);
  const r = rng(31);
  // 菱形细织物纹
  g.lineWidth = 1;
  for (let k = -256; k < 512; k += 8) {
    g.strokeStyle = 'rgba(190,255,215,0.05)';
    g.beginPath(); g.moveTo(k, 0); g.lineTo(k + 256, 256); g.stroke();
    g.strokeStyle = 'rgba(0,0,0,0.16)';
    g.beginPath(); g.moveTo(k, 256); g.lineTo(k + 256, 0); g.stroke();
  }
  for (let i = 0; i < 2400; i++) {
    g.fillStyle = r() > 0.5 ? 'rgba(0,0,0,0.11)' : 'rgba(110,210,150,0.05)';
    g.fillRect(r() * w, r() * h, 1.5, 1.5);
  }
  // 很淡的 V 形接缝（便于看出皮带运动）
  g.strokeStyle = 'rgba(3,34,19,0.32)'; g.lineWidth = 5; g.lineJoin = 'miter';
  for (let k = -128; k < 300; k += 128) {
    g.beginPath(); g.moveTo(-12, k + 10); g.lineTo(128, k + 78); g.lineTo(268, k + 10); g.stroke();
  }
  g.fillStyle = 'rgba(2,30,17,0.45)'; g.fillRect(0, 0, 4, h); g.fillRect(w - 4, 0, 4, h);
}, { repeat: [1, 6] });

// 大臂侧面：上方圆形校徽 + 下方红色书法体竖排“天津剑儒自动化培训学校”
const schoolDecalTex = makeCanvasTex(256, 1280, (g, w, h) => {
  g.clearRect(0, 0, w, h);
  // 圆形校徽
  const cx = 128, cy = 136, R0 = 96;
  g.fillStyle = '#7c1f1a'; g.beginPath(); g.arc(cx, cy, R0, 0, Math.PI * 2); g.fill();
  g.fillStyle = '#f3e9d6'; g.beginPath(); g.arc(cx, cy, R0 - 13, 0, Math.PI * 2); g.fill();
  g.strokeStyle = '#7c1f1a'; g.lineWidth = 3.5; g.beginPath(); g.arc(cx, cy, R0 - 27, 0, Math.PI * 2); g.stroke();
  // 环上小字
  g.fillStyle = '#7c1f1a'; g.font = '700 15px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
  const ringText = '天津剑儒自动化培训学校';
  for (let i = 0; i < ringText.length; i++) {
    const a = -Math.PI * 0.88 + (i / (ringText.length - 1)) * Math.PI * 0.76;
    g.save(); g.translate(cx + Math.cos(a) * (R0 - 20), cy + Math.sin(a) * (R0 - 20)); g.rotate(a + Math.PI / 2); g.fillText(ringText[i], 0, 0); g.restore();
  }
  g.font = '700 9px Arial, sans-serif';
  for (let i = 0; i < ringText.length; i++) {
    const a = Math.PI * 0.12 + (i / (ringText.length - 1)) * Math.PI * 0.76;
    g.save(); g.translate(cx + Math.cos(a) * (R0 - 19), cy + Math.sin(a) * (R0 - 19)); g.rotate(a - Math.PI / 2); g.fillText(ringText[i], 0, 0); g.restore();
  }
  // 内圈：齿轮 + 火焰/书本图形
  g.fillStyle = '#7c1f1a';
  for (let i = 0; i < 12; i++) {
    const a = i / 12 * Math.PI * 2;
    g.save(); g.translate(cx + Math.cos(a) * 45, cy + Math.sin(a) * 45); g.rotate(a); g.fillRect(-7, -7, 14, 14); g.restore();
  }
  g.beginPath(); g.arc(cx, cy, 37, 0, Math.PI * 2); g.fill();
  g.fillStyle = '#f3e9d6'; g.beginPath(); g.arc(cx, cy, 28, 0, Math.PI * 2); g.fill();
  g.fillStyle = '#7c1f1a';
  g.beginPath(); g.moveTo(cx, cy - 18); g.quadraticCurveTo(cx + 15, cy - 4, cx, cy + 14); g.quadraticCurveTo(cx - 15, cy - 4, cx, cy - 18); g.fill();
  g.fillRect(cx - 16, cy + 11, 32, 5);
  // 竖排红色书法字
  const text = '天津剑儒自动化培训学校';
  const r = rng(77);
  const font = '"STKaiti", "KaiTi", "楷体", "SimSun", serif';
  let y = 296;
  for (let i = 0; i < text.length; i++) {
    const size = 82 + Math.floor(r() * 10);
    g.save();
    g.translate(128 + (r() - 0.5) * 9, y + 46);
    g.rotate((r() - 0.5) * 0.12);
    g.font = '700 ' + size + 'px ' + font;
    g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillStyle = '#c2231b';
    g.fillText(text[i], 0, 0);
    g.restore();
    y += 77;
  }
});

// 小臂侧面：红色 ABB + IRB 1200 字样（沿小臂方向竖排）
const forearmDecalTex = makeCanvasTex(256, 1280, (g, w, h) => {
  g.clearRect(0, 0, w, h);
  g.save();
  g.translate(w / 2, h / 2);
  g.rotate(Math.PI / 2);
  g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillStyle = '#e2231a';
  g.font = '900 200px "Arial Black", Arial, sans-serif';
  g.fillText('ABB', 0, -38);
  g.fillStyle = '#4c525a';
  g.font = '700 54px Arial, sans-serif';
  g.fillText('IRB 1200', 0, 86);
  g.restore();
});

// MCGS 品牌字样
const mcgsTex = makeCanvasTex(256, 64, (g, w, h) => {
  g.clearRect(0, 0, w, h);
  g.fillStyle = '#565c64'; g.font = '700 46px Arial, sans-serif';
  g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('MCGS', w / 2, h / 2 + 2);
});

// 底座接线盒标签 R1 MP
const r1Tex = makeCanvasTex(256, 128, (g, w, h) => {
  g.fillStyle = '#f2f3f4'; g.fillRect(0, 0, w, h);
  g.strokeStyle = '#8a9098'; g.lineWidth = 4; g.strokeRect(4, 4, w - 8, h - 8);
  g.fillStyle = '#22262b'; g.font = '700 46px Arial, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('R1 MP', w / 2, 48);
  g.font = '600 20px Arial, sans-serif'; g.fillStyle = '#555b63';
  g.fillText('SMB / POWER', w / 2, 96);
});

// 黄色三角警示贴
const warningTex = makeCanvasTex(128, 128, (g, w, h) => {
  g.clearRect(0, 0, w, h);
  g.fillStyle = '#f2c21f'; g.strokeStyle = '#1c1c1c'; g.lineWidth = 6; g.lineJoin = 'round';
  g.beginPath(); g.moveTo(64, 12); g.lineTo(116, 108); g.lineTo(12, 108); g.closePath(); g.fill(); g.stroke();
  g.fillStyle = '#1c1c1c'; g.font = '900 62px Arial, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('!', 64, 76);
});

// 示教器屏幕画面（静态程序界面）
const pendCanvas = document.createElement('canvas');
pendCanvas.width = 480; pendCanvas.height = 300;
const pendTex = new CanvasTexture(pendCanvas);
pendTex.colorSpace = SRGBColorSpace;
pendTex.anisotropy = 8;
function drawPendant() {
  const g = pendCanvas.getContext('2d'); const w = 480, h = 300;
  g.fillStyle = '#eef1f4'; g.fillRect(0, 0, w, h);
  g.fillStyle = '#1b5fae'; g.fillRect(0, 0, w, 26);
  g.fillStyle = '#ffffff'; g.font = '600 14px "Microsoft YaHei", Arial, sans-serif'; g.textBaseline = 'middle'; g.textAlign = 'left';
  g.fillText('Home  ›  MainModule', 8, 13);
  g.textAlign = 'right'; g.fillText('自动 · 运行中 24%', w - 8, 13);
  const lines = [
    ['102', 'WaitTime 1;', '#333'],
    ['103', 'set PN_DO_QDZ;  !反馈取走', '#333'],
    ['104', '料台上', '#333'],
    ['105', 'MoveL P32, v300, z250, fine', '#333'],
    ['106', 'MoveL P33, v50, fine', '#333'],
    ['108', '料台', '#333'],
    ['109', 'MoveL P33, v50, fine', '#333'],
    ['110', 'Reset PN_DO_JZ;  !打开夹爪', '#333'],
    ['112', '料台上', '#333'],
    ['113', 'MoveL P32, v50, z5, to', '#333'],
    ['115', 'Reset PN_DO_KX;  !打开夹爪', '#333'],
    ['116', '料环上', '#333'],
    ['119', 'MoveL P41, v50, fine', '#333'],
    ['120', 'set PN_DO_JZ;  !闭合夹爪', '#333'],
  ];
  g.font = '14px Consolas, "Courier New", monospace';
  for (let i = 0; i < lines.length; i++) {
    const y = 44 + i * 18.2;
    g.textAlign = 'left'; g.fillStyle = '#7a8794';
    g.fillText(lines[i][0], 8, y);
    g.fillStyle = i === 4 ? '#1b5fae' : '#2b323a';
    g.fillText(lines[i][1], 44, y);
  }
  g.fillStyle = '#c9d3dd'; g.fillRect(0, h - 16, w, 16);
  g.fillStyle = '#1b5fae'; g.font = '600 11px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left'; g.fillText('电机: 开    模式: 自动    已解锁', 8, h - 8);
  pendTex.needsUpdate = true;
}

// 波纹管纹理（机器人背后黑色线缆管）
const conduitTex = makeCanvasTex(32, 8, (g, w, h) => {
  g.fillStyle = '#17191c'; g.fillRect(0, 0, w, h);
  for (let x = 0; x < w; x += 4) {
    g.fillStyle = '#2c3035'; g.fillRect(x, 0, 2, h);
  }
}, { repeat: [34, 2] });

// 3D 触摸屏画面（由 drawHMI 实时重绘）
const hmiCanvas = document.createElement('canvas');
hmiCanvas.width = 660; hmiCanvas.height = 440;
const hmiTex = new CanvasTexture(hmiCanvas);
hmiTex.colorSpace = SRGBColorSpace;
hmiTex.anisotropy = 8;

// ---- 材质 ----
const MAT = {
  white: new MeshPhysicalMaterial({ color: 0xf3f2ee, roughness: 0.33, metalness: 0.02, clearcoat: 0.55, clearcoatRoughness: 0.22, envMapIntensity: 0.95 }),
  whiteMatte: new MeshStandardMaterial({ color: 0xe8e8e4, roughness: 0.62, metalness: 0.02 }),
  alu: new MeshStandardMaterial({ color: 0xd2d6db, roughness: 0.3, metalness: 0.72, envMapIntensity: 1.45 }),
  aluBright: new MeshStandardMaterial({ color: 0xe4e7eb, roughness: 0.24, metalness: 0.8, envMapIntensity: 1.6 }),
  aluBrushed: new MeshStandardMaterial({ color: 0xffffff, roughness: 0.4, metalness: 0.7, map: brushedTex(1.4, 1.4, 'd4d9de'), envMapIntensity: 1.3 }),
  steel: new MeshStandardMaterial({ color: 0xc6ccd3, roughness: 0.26, metalness: 0.82, envMapIntensity: 1.6 }),
  stainless: new MeshStandardMaterial({ color: 0xffffff, roughness: 0.34, metalness: 0.62, map: brushedTex(2.4, 1.4, 'd6dade'), envMapIntensity: 1.45 }),
  stainlessFine: new MeshStandardMaterial({ color: 0xffffff, roughness: 0.34, metalness: 0.68, map: brushedTex(1.2, 1.2, 'e0e4e8'), envMapIntensity: 1.55 }),
  trayBase: new MeshStandardMaterial({ color: 0x2e353d, roughness: 0.44, metalness: 0.55, envMapIntensity: 1.1 }),
  cabinet: new MeshStandardMaterial({ color: 0xd3d4d3, roughness: 0.48, metalness: 0.22, envMapIntensity: 0.85 }),
  cabinetDoor: new MeshStandardMaterial({ color: 0xdbdcda, roughness: 0.44, metalness: 0.24, envMapIntensity: 0.9 }),
  cabinetSeam: new MeshStandardMaterial({ color: 0x7e8389, roughness: 0.6, metalness: 0.2 }),
  cabinetLed: new MeshBasicMaterial({ color: 0x33d67f }),
  acrylic: new MeshPhysicalMaterial({ color: 0xffffff, roughness: 0.06, metalness: 0, transparent: true, opacity: 0.2, clearcoat: 1, clearcoatRoughness: 0.04, envMapIntensity: 1.8, side: DoubleSide, depthWrite: false }),
  acrylicEdge: new MeshPhysicalMaterial({ color: 0xe8f4ff, roughness: 0.08, metalness: 0, transparent: true, opacity: 0.5, clearcoat: 1, clearcoatRoughness: 0.04, envMapIntensity: 2.0, depthWrite: false }),
  dark: new MeshStandardMaterial({ color: 0x24272c, roughness: 0.52, metalness: 0.35 }),
  black: new MeshStandardMaterial({ color: 0x131518, roughness: 0.68, metalness: 0.1 }),
  rubber: new MeshStandardMaterial({ color: 0x0d0e10, roughness: 0.92, metalness: 0.0 }),
  conduit: new MeshStandardMaterial({ color: 0xffffff, map: conduitTex, roughness: 0.58, metalness: 0.15 }),
  greenCable: new MeshStandardMaterial({ color: 0x2aa851, roughness: 0.5, metalness: 0.05 }),
  redCable: new MeshStandardMaterial({ color: 0xc9312b, roughness: 0.55, metalness: 0.05 }),
  blueFitting: new MeshStandardMaterial({ color: 0x2f6fd0, roughness: 0.4, metalness: 0.3 }),
  yellowLine: new MeshStandardMaterial({ color: 0xe3b224, roughness: 0.78, metalness: 0.0 }),
  amber: new MeshStandardMaterial({ color: 0xf2a412, roughness: 0.3, metalness: 0.45, envMapIntensity: 1.1 }),
  beltSide: new MeshStandardMaterial({ color: 0x0a3d25, roughness: 0.7, metalness: 0.0 }),
  beltTop: new MeshStandardMaterial({ color: 0xffffff, map: beltTex, roughness: 0.68, metalness: 0.0, envMapIntensity: 0.5 }),
  consoleBody: new MeshStandardMaterial({ color: 0xd9dde1, roughness: 0.45, metalness: 0.25 }),
  pendBody: new MeshStandardMaterial({ color: 0xd9dadc, roughness: 0.42, metalness: 0.18 }),
  floor: new MeshStandardMaterial({ color: 0xffffff, map: floorTex, roughness: 0.93, metalness: 0.0, envMapIntensity: 0.22 }),
  schoolDecal: new MeshBasicMaterial({ map: schoolDecalTex, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  forearmDecal: new MeshBasicMaterial({ map: forearmDecalTex, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  mcgsLabel: new MeshBasicMaterial({ map: mcgsTex, transparent: true, depthWrite: false }),
  r1Label: new MeshBasicMaterial({ map: r1Tex }),
  warningLabel: new MeshBasicMaterial({ map: warningTex, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  hmiScreen: new MeshBasicMaterial({ map: hmiTex, toneMapped: false }),
  pendScreen: new MeshBasicMaterial({ map: pendTex, toneMapped: false }),
  greenBtn: new MeshStandardMaterial({ color: 0x1fae4f, emissive: 0x0c5c26, emissiveIntensity: 0.9, roughness: 0.35, metalness: 0.1 }),
  redBtn: new MeshStandardMaterial({ color: 0xd2342c, emissive: 0x5e0f0b, emissiveIntensity: 0.8, roughness: 0.38, metalness: 0.1 }),
  estopRed: new MeshStandardMaterial({ color: 0xe02b2b, roughness: 0.35, metalness: 0.1 }),
  estopYellow: new MeshStandardMaterial({ color: 0xf2c21f, roughness: 0.5, metalness: 0.05 }),
  sensorBody: new MeshStandardMaterial({ color: 0x1a1c20, roughness: 0.5, metalness: 0.3 }),
  reflector: new MeshStandardMaterial({ color: 0xf2f4f6, roughness: 0.25, metalness: 0.1, emissive: 0x333333, emissiveIntensity: 0.4 }),
  ringLight: new MeshStandardMaterial({ color: 0xf0f3f6, emissive: 0xbfd4e8, emissiveIntensity: 0.35, roughness: 0.4 }),
  ringLed: new MeshBasicMaterial({ color: 0xeaf4ff }),
};

/* =====================================================================
   4. 几何辅助
   ===================================================================== */
const extGeoCache = new Map();
function extrusionShape(s = 0.02) {
  // 40×40 铝型材断面：四边各一个 T 型槽
  const a = s, m = 0.0056, c = 0.0105, d1 = 0.004, d2 = 0.0095;
  const sh = new Shape();
  sh.moveTo(-a, -a);
  sh.lineTo(a, -a);
  // 右侧
  sh.lineTo(a, -m); sh.lineTo(a - d1, -m); sh.lineTo(a - d1, -c); sh.lineTo(a - d2, -c);
  sh.lineTo(a - d2, c); sh.lineTo(a - d1, c); sh.lineTo(a - d1, m); sh.lineTo(a, m);
  sh.lineTo(a, a);
  // 上侧（从右往左）
  sh.lineTo(m, a); sh.lineTo(m, a - d1); sh.lineTo(c, a - d1); sh.lineTo(c, a - d2);
  sh.lineTo(-c, a - d2); sh.lineTo(-c, a - d1); sh.lineTo(-m, a - d1); sh.lineTo(-m, a);
  sh.lineTo(-a, a);
  // 左侧（从上往下）
  sh.lineTo(-a, m); sh.lineTo(-a + d1, m); sh.lineTo(-a + d1, c); sh.lineTo(-a + d2, c);
  sh.lineTo(-a + d2, -c); sh.lineTo(-a + d1, -c); sh.lineTo(-a + d1, -m); sh.lineTo(-a, -m);
  sh.lineTo(-a, -a);
  // 下侧（从左往右）
  sh.lineTo(-m, -a); sh.lineTo(-m, -a + d1); sh.lineTo(-c, -a + d1); sh.lineTo(-c, -a + d2);
  sh.lineTo(c, -a + d2); sh.lineTo(c, -a + d1); sh.lineTo(m, -a + d1); sh.lineTo(m, -a);
  sh.lineTo(a, -a);
  sh.closePath();
  return sh;
}
function extrusionGeo(len, profile = 0.04) {
  const key = profile + '|' + len.toFixed(3);
  if (!extGeoCache.has(key)) {
    const g = new ExtrudeGeometry(extrusionShape(profile), { depth: len, bevelEnabled: false, steps: 1 });
    g.translate(0, 0, -len / 2);
    g.computeVertexNormals();
    extGeoCache.set(key, g);
  }
  return extGeoCache.get(key);
}
function addExtrusion(parent, len, x, y, z, axis = 'y', profile = 0.04, mat = MAT.alu) {
  const m = new Mesh(extrusionGeo(len, profile), mat);
  if (axis === 'y') m.rotation.x = Math.PI / 2;
  else if (axis === 'x') m.rotation.y = Math.PI / 2;
  m.position.set(x, y, z);
  m.castShadow = true; m.receiveShadow = true;
  parent.add(m);
  return m;
}
function box(parent, w, h, d, mat, x = 0, y = 0, z = 0, rx = 0, ry = 0, rz = 0) {
  const m = new Mesh(new BoxGeometry(w, h, d), mat);
  m.position.set(x, y, z); m.rotation.set(rx, ry, rz);
  m.castShadow = true; m.receiveShadow = true;
  parent.add(m);
  return m;
}
function rbox(parent, w, h, d, r, mat, x = 0, y = 0, z = 0) {
  const m = new Mesh(new RoundedBoxGeometry(w, h, d, 4, r), mat);
  m.position.set(x, y, z);
  m.castShadow = true; m.receiveShadow = true;
  parent.add(m);
  return m;
}
function cyl(parent, rTop, rBot, h, mat, x = 0, y = 0, z = 0, opts = {}) {
  const g = new CylinderGeometry(rTop, rBot, h, opts.seg || 36, 1, false);
  if (opts.axis === 'x') g.rotateZ(Math.PI / 2);
  else if (opts.axis === 'z') g.rotateX(Math.PI / 2);
  const m = new Mesh(g, mat);
  m.position.set(x, y, z);
  m.castShadow = opts.cast !== false; m.receiveShadow = opts.receive !== false;
  parent.add(m);
  return m;
}
function tube(parent, points, radius, mat, seg = 32, radial = 10) {
  const curve = new CatmullRomCurve3(points.map((p) => new Vector3(p[0], p[1], p[2])));
  const m = new Mesh(new TubeGeometry(curve, seg, radius, radial, false), mat);
  m.castShadow = true; m.receiveShadow = true;
  parent.add(m);
  return m;
}

// 螺钉实例集合：银色螺钉头 + 黑色内六角槽（所有静态螺钉最终合成 2 个 InstancedMesh）
const screwMats = [];
const _screwUp = new Vector3(0, 1, 0);
function addScrew(parent, x, y, z, nx = 0, ny = 1, nz = 0, scale = 1) {
  parent.updateWorldMatrix(true, false);
  const n = new Vector3(nx, ny, nz).normalize();
  const q = new Quaternion().setFromUnitVectors(_screwUp, n);
  const m = new Matrix4().compose(new Vector3(x, y, z), q, new Vector3(scale, scale, scale));
  m.premultiply(parent.matrixWorld);
  screwMats.push(m);
}
function buildScrews() {
  const n = screwMats.length; if (!n) return;
  const headGeo = new CylinderGeometry(0.0075, 0.0075, 0.004, 14); headGeo.translate(0, 0.002, 0);
  const sockGeo = new CylinderGeometry(0.0032, 0.0032, 0.0048, 6); sockGeo.translate(0, 0.0022, 0);
  const heads = new InstancedMesh(headGeo, MAT.steel, n);
  const socks = new InstancedMesh(sockGeo, MAT.black, n);
  for (let i = 0; i < n; i++) { heads.setMatrixAt(i, screwMats[i]); socks.setMatrixAt(i, screwMats[i]); }
  heads.castShadow = false; heads.receiveShadow = true; socks.castShadow = false; socks.receiveShadow = false;
  heads.name = 'screwHeads'; socks.name = 'screwSockets';
  world.add(heads, socks);
}

/* =====================================================================
   5. 搭建场景
   ===================================================================== */
const world = new Group();
world.name = 'world';
scene.add(world);

// ---------- 地面 + 安全线 ----------
{
  const g = new Mesh(new CircleGeometry(34, 64), MAT.floor);
  g.rotation.x = -Math.PI / 2;
  g.receiveShadow = true;
  world.add(g);

  // 工位周边黄色警示线
  const lineY = 0.0009, t = 0.0018, wLine = 0.045;
  const x0 = -1.42, x1 = 1.42, z0 = -0.88, z1 = 0.88;
  const mk = (w, d, x, z) => {
    const m = box(world, w, t, d, MAT.yellowLine, x, lineY, z);
    m.castShadow = false;
  };
  mk(x1 - x0 + wLine, wLine, 0, z1);
  mk(x1 - x0 + wLine, wLine, 0, z0);
  mk(wLine, z1 - z0, x0, 0);
  mk(wLine, z1 - z0, x1, 0);
}

// ---------- 拉丝不锈钢台面 + 实心柜体 ----------
{
  const g = new Group(); g.name = 'bench'; world.add(g);
  const TW = CONFIG.table.width, TD = CONFIG.table.depth, TY = TABLE_Y;
  // 整块拉丝不锈钢台面（厚 0.045，上表面 = TY）
  box(g, TW, 0.045, TD, MAT.stainless, 0, TY - 0.0225, 0);
  // 台面下沿薄铝包边
  box(g, TW - 0.006, 0.012, TD - 0.006, MAT.alu, 0, TY - 0.051, 0);
  // 实心柜体（浅灰喷塑钣金）
  const cabW = TW - 0.12, cabD = TD - 0.10, cabTop = TY - 0.057, cabBot = 0.045;
  const cabH = cabTop - cabBot;
  box(g, cabW, cabH, cabD, MAT.cabinet, 0, cabBot + cabH / 2, 0);
  // 底部内缩踢脚
  box(g, cabW - 0.10, 0.045, cabD - 0.10, MAT.dark, 0, 0.0225, 0);
  // 右侧底部绿色 LED 灯带
  const led = box(g, 0.004, 0.008, 0.70, MAT.cabinetLed, cabW / 2 + 0.002, cabBot + 0.018, 0.04);
  led.castShadow = false; led.receiveShadow = false; led.userData.noAO = true;
  // 前面两扇柜门（门缝压痕 + 锁 + 合页）
  const doorZ = cabD / 2 + 0.007;
  for (const sx of [-1, 1]) {
    const dx = sx * (cabW / 4 + 0.003);
    box(g, cabW / 2 - 0.014, cabH - 0.08, 0.012, MAT.cabinetDoor, dx, cabBot + cabH / 2, doorZ);
    box(g, cabW / 2 - 0.075, 0.005, 0.004, MAT.cabinetSeam, dx, cabBot + 0.10, doorZ + 0.0065);
    box(g, cabW / 2 - 0.075, 0.005, 0.004, MAT.cabinetSeam, dx, cabTop - 0.06, doorZ + 0.0065);
    const lx = sx * 0.078;
    box(g, 0.018, 0.09, 0.016, MAT.dark, lx, cabBot + cabH * 0.55, doorZ + 0.014);
    cyl(g, 0.008, 0.008, 0.016, MAT.steel, lx, cabBot + cabH * 0.55 + 0.032, doorZ + 0.026, { axis: 'z', seg: 14 });
    for (const hy of [0.16, 0.52, 0.86]) box(g, 0.010, 0.055, 0.012, MAT.dark, sx * (cabW / 2 - 0.006), cabBot + hy * cabH, doorZ + 0.006);
  }
  box(g, 0.005, cabH - 0.08, 0.004, MAT.cabinetSeam, 0, cabBot + cabH / 2, doorZ + 0.007);
  // 右侧面检修门 + 门锁
  const sideX = cabW / 2 + 0.007;
  box(g, 0.012, cabH - 0.12, cabD - 0.16, MAT.cabinetDoor, sideX, cabBot + cabH / 2, 0);
  box(g, 0.016, 0.085, 0.02, MAT.dark, sideX + 0.008, cabBot + cabH * 0.5, -cabD * 0.26);
  // 台面周边沉头螺钉
  for (const sx of [-0.96, -0.48, 0, 0.48, 0.96]) for (const sz of [-0.51, 0.51]) addScrew(g, sx, TY, sz, 0, 1, 0, 1.15);
  for (const sz of [-0.25, 0.25]) for (const sx of [-1.01, 1.01]) addScrew(g, sx, TY, sz, 0, 1, 0, 1.15);
}

// ---------- 机器人安装垫块 ----------
{
  const g = new Group(); world.add(g);
  box(g, 0.28, R.pedestalH, 0.28, MAT.alu, R.x, TABLE_Y + R.pedestalH / 2, R.z);
  for (const [bx, bz] of [[-0.105, -0.105], [0.105, -0.105], [-0.105, 0.105], [0.105, 0.105]]) {
    cyl(g, 0.011, 0.011, 0.012, MAT.steel, R.x + bx, ROBOT_Y + 0.004, R.z + bz, { seg: 6 });
  }
}

// ---------- 左侧深绿传送带 + 透明料管 + 视觉相机 ----------
let sensorLedMat = null;
{
  const g = new Group(); g.name = 'conveyor'; world.add(g);
  const cx = CV.x, half = CV.halfLen;
  // 支腿
  for (const sx of [-0.13, 0.13]) for (const sz of [-half + 0.08, half - 0.08]) {
    addExtrusion(g, 0.075, cx + sx, TABLE_Y + 0.0375, sz, 'y', 0.04);
  }
  // 侧梁（40×40 型材，顶 0.875）
  addExtrusion(g, half * 2, cx - 0.15, 0.855, 0, 'z');
  addExtrusion(g, half * 2, cx + 0.15, 0.855, 0, 'z');
  // 侧梁顶部挡边 + 沉头螺钉
  box(g, 0.018, 0.012, half * 2, MAT.aluBright, cx - 0.15, 0.881, 0);
  box(g, 0.018, 0.012, half * 2, MAT.aluBright, cx + 0.15, 0.881, 0);
  for (const sz of [-0.35, -0.12, 0.12, 0.35]) for (const sx of [-0.15, 0.15]) addScrew(g, cx + sx, 0.887, sz, 0, 1, 0, 0.75);
  // 两端滚筒（带轴头）
  for (const ez of [-half + 0.035, half - 0.035]) {
    cyl(g, 0.025, 0.025, 0.30, MAT.steel, cx, 0.853, ez, { axis: 'x', seg: 24 });
    cyl(g, 0.008, 0.008, 0.022, MAT.dark, cx - 0.161, 0.853, ez, { axis: 'x', seg: 12 });
    cyl(g, 0.008, 0.008, 0.022, MAT.dark, cx + 0.161, 0.853, ez, { axis: 'x', seg: 12 });
  }
  // 皮带（顶面 0.878，深绿菱形纹）
  const beltGeo = new BoxGeometry(CV.width, 0.008, 0.94);
  const beltMats = [MAT.beltSide, MAT.beltSide, MAT.beltTop, MAT.beltSide, MAT.beltSide, MAT.beltSide];
  const belt = new Mesh(beltGeo, beltMats);
  belt.position.set(cx, 0.874, 0);
  belt.castShadow = true; belt.receiveShadow = true;
  g.add(belt);

  // 到位传感器（右侧梁上方，光电对射）
  const sg = new Group(); g.add(sg);
  box(sg, 0.024, 0.04, 0.05, MAT.sensorBody, cx + 0.15, 0.906, CV.pickZ);
  cyl(sg, 0.008, 0.008, 0.01, MAT.dark, cx + 0.137, 0.906, CV.pickZ, { axis: 'x', seg: 16 });
  sensorLedMat = new MeshBasicMaterial({ color: 0x3a1412 });
  const led = new Mesh(new SphereGeometry(0.0042, 12, 10), sensorLedMat);
  led.position.set(cx + 0.136, 0.921, CV.pickZ + 0.017);
  sg.add(led);
  // 对侧反光板
  box(sg, 0.012, 0.034, 0.034, MAT.reflector, cx - 0.15, 0.906, CV.pickZ);
  // 传感器小支架
  box(sg, 0.03, 0.012, 0.06, MAT.aluBright, cx + 0.15, 0.889, CV.pickZ);

  // 后上方：视觉相机立柱（铝型材 + 相机 + 镜头 + 环形光源 + 线缆）
  const postX = -0.66, postZ = -0.44;
  addExtrusion(g, 0.84, postX, TABLE_Y + 0.42, postZ, 'y', 0.04);
  box(g, 0.07, 0.01, 0.07, MAT.aluBrushed, postX, TABLE_Y + 0.005, postZ);
  for (const sp of [[-0.025, -0.025], [0.025, -0.025], [-0.025, 0.025], [0.025, 0.025]]) addScrew(g, postX + sp[0], TABLE_Y + 0.01, postZ + sp[1], 0, 1, 0, 0.7);
  addExtrusion(g, 0.24, postX + 0.12, 1.56, postZ, 'x', 0.04);
  box(g, 0.012, 0.046, 0.046, MAT.dark, postX + 0.244, 1.56, postZ);
  // 相机（垂直向下）
  const camX = CV.x, camY = 1.50;
  box(g, 0.058, 0.036, 0.058, MAT.aluBrushed, camX, camY + 0.052, postZ);
  addScrew(g, camX + 0.032, camY + 0.052, postZ, 1, 0, 0, 0.8);
  addScrew(g, camX - 0.032, camY + 0.052, postZ, -1, 0, 0, 0.8);
  cyl(g, 0.034, 0.034, 0.088, MAT.dark, camX, camY, postZ, { seg: 28 });
  cyl(g, 0.037, 0.037, 0.008, MAT.steel, camX, camY + 0.026, postZ, { seg: 28 });
  // 镜头筒（多层）
  cyl(g, 0.027, 0.030, 0.020, MAT.dark, camX, camY - 0.052, postZ, { seg: 28 });
  cyl(g, 0.019, 0.020, 0.022, MAT.black, camX, camY - 0.072, postZ, { seg: 28 });
  cyl(g, 0.013, 0.013, 0.005, MAT.aluBright, camX, camY - 0.085, postZ, { seg: 24 });
  // 环形光源 + 8 颗 LED
  const ring = new Mesh(new TorusGeometry(0.047, 0.006, 10, 40), MAT.ringLight);
  ring.rotation.x = Math.PI / 2; ring.position.set(camX, camY - 0.080, postZ); ring.castShadow = true; g.add(ring);
  for (let i = 0; i < 8; i++) {
    const a = i / 8 * Math.PI * 2;
    const rl = new Mesh(new SphereGeometry(0.0042, 10, 8), MAT.ringLed);
    rl.position.set(camX + Math.cos(a) * 0.047, camY - 0.0875, postZ + Math.sin(a) * 0.047);
    g.add(rl);
  }
  // 相机连接支架（横臂到相机）
  box(g, 0.032, 0.03, 0.085, MAT.alu, camX, 1.557, postZ - 0.008);
  // 绿色线缆：从相机顶部绕到立柱
  tube(g, [
    [camX, camY + 0.068, postZ], [camX - 0.035, camY + 0.12, postZ - 0.005],
    [postX + 0.135, 1.635, postZ], [postX + 0.05, 1.56, postZ + 0.005], [postX, 1.50, postZ + 0.02],
  ], 0.006, MAT.greenCable, 32, 8);
  // 黑色电源线
  tube(g, [
    [camX + 0.02, camY + 0.064, postZ + 0.012], [postX + 0.16, 1.61, postZ + 0.02], [postX + 0.03, 1.52, postZ + 0.03], [postX, 1.42, postZ + 0.035],
  ], 0.0035, MAT.rubber, 24, 6);
  // 立柱上小接线盒
  box(g, 0.045, 0.07, 0.028, MAT.dark, postX + 0.01, 1.40, postZ + 0.03);

  // 传送带末端透明亚克力料管（立在台面上）
  const tg = new Group(); tg.name = 'acrylicTube'; tg.position.set(cx + 0.205, TABLE_Y, 0.475); g.add(tg);
  const tW = 0.075, tH = 0.215, tT = 0.005;
  const addWall = (w, h, d, x, y, z, mat) => {
    const m = box(tg, w, h, d, mat, x, y, z); m.castShadow = false; m.receiveShadow = false; m.userData.noAO = true; return m;
  };
  addWall(tW, tH, tT, 0, tH / 2, tW / 2 - tT / 2, MAT.acrylic);
  addWall(tW, tH, tT, 0, tH / 2, -tW / 2 + tT / 2, MAT.acrylic);
  addWall(tT, tH, tW, tW / 2 - tT / 2, tH / 2, 0, MAT.acrylic);
  addWall(tT, tH, tW, -tW / 2 + tT / 2, tH / 2, 0, MAT.acrylic);
  addWall(tW, 0.008, tW, 0, 0.004, 0, MAT.acrylic);
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
    addWall(0.006, tH, 0.006, sx * (tW / 2 - 0.003), tH / 2, sz * (tW / 2 - 0.003), MAT.acrylicEdge);
  }
  for (const sz of [-1, 1]) addWall(tW, 0.006, 0.006, 0, tH - 0.003, sz * (tW / 2 - 0.003), MAT.acrylicEdge);
  for (const sx of [-1, 1]) addWall(0.006, 0.006, tW, sx * (tW / 2 - 0.003), tH - 0.003, 0, MAT.acrylicEdge);
}

// ---------- 机器人本体（白色 ABB 六轴 + 校徽/校名贴图 + 粗波纹管线缆 + 底座接线盒） ----------
const RJ = {}; // 关节对象
const robot = new Group();
robot.name = 'robot';
robot.position.set(R.x, ROBOT_Y, R.z);
world.add(robot);
{
  // 固定底座
  box(robot, 0.25, 0.014, 0.25, MAT.dark, 0, 0.007, 0);
  for (const [bx, bz] of [[-0.095, -0.095], [0.095, -0.095], [-0.095, 0.095], [0.095, 0.095]]) {
    cyl(robot, 0.011, 0.011, 0.014, MAT.steel, bx, 0.018, bz, { seg: 6 });
  }
  cyl(robot, 0.125, 0.135, 0.12, MAT.white, 0, 0.074, 0, { seg: 48 });
  cyl(robot, 0.139, 0.142, 0.02, MAT.dark, 0, 0.022, 0, { seg: 48 });

  // 底座接线盒（右侧，带 R1 MP 标签 + 电缆接头 + 下行电缆）
  {
    const bx = 0.166, by = 0.085, bz = -0.055;
    box(robot, 0.075, 0.10, 0.16, MAT.consoleBody, bx, by, bz);
    box(robot, 0.079, 0.012, 0.164, MAT.alu, bx, by + 0.044, bz);
    const lbl = new Mesh(new PlaneGeometry(0.056, 0.028), MAT.r1Label);
    lbl.position.set(bx + 0.0382, by - 0.006, bz); lbl.rotation.y = Math.PI / 2; lbl.userData.noAO = true;
    robot.add(lbl);
    // 两个金属电缆接头（朝 +Z）
    cyl(robot, 0.014, 0.014, 0.022, MAT.steel, bx - 0.018, by + 0.02, bz + 0.088, { axis: 'z', seg: 16 });
    cyl(robot, 0.011, 0.011, 0.02, MAT.steel, bx + 0.018, by + 0.02, bz + 0.088, { axis: 'z', seg: 16 });
    // 黑色电缆从接头垂到台面
    tube(robot, [[bx - 0.018, by + 0.02, bz + 0.10], [bx - 0.02, 0.045, bz + 0.112], [bx - 0.035, 0.005, bz + 0.10]], 0.009, MAT.rubber, 20, 10);
    // 盒顶出线护套（接波纹管）
    cyl(robot, 0.017, 0.019, 0.024, MAT.dark, bx - 0.01, by + 0.062, bz - 0.045, { seg: 16 });
  }

  // joint1（绕 Y 轴回转）
  const j1 = new Group(); j1.name = 'joint1'; robot.add(j1);
  cyl(j1, 0.122, 0.122, 0.012, MAT.black, 0, 0.138, 0, { seg: 48 });
  cyl(j1, 0.12, 0.12, 0.05, MAT.white, 0, 0.168, 0, { seg: 48 });
  rbox(j1, 0.24, 0.25, 0.21, 0.055, MAT.white, 0, 0.26, -0.005);
  box(j1, 0.09, 0.05, 0.03, MAT.dark, 0, 0.21, -0.118);
  // 黄色三角警示贴
  const warn = new Mesh(new PlaneGeometry(0.034, 0.034), MAT.warningLabel);
  warn.position.set(0.0, 0.212, 0.1010); warn.userData.noAO = true; j1.add(warn);
  // 底座 → 肩部的粗黑波纹管
  tube(j1, [
    [0.15, 0.135, -0.095], [0.155, 0.19, -0.175], [0.10, 0.285, -0.228], [0.03, 0.335, -0.20], [0.0, 0.345, -0.158],
  ], 0.025, MAT.conduit, 44, 14);

  // joint2（绕 X 轴俯仰，肩部）
  const j2 = new Group(); j2.name = 'joint2'; j2.position.set(0, R.shoulderY, 0); j1.add(j2);
  cyl(j2, 0.095, 0.095, 0.225, MAT.white, 0, 0, 0, { axis: 'x', seg: 48 });
  cyl(j2, 0.078, 0.078, 0.016, MAT.dark, 0.118, 0, 0, { axis: 'x', seg: 40 });
  cyl(j2, 0.078, 0.078, 0.016, MAT.dark, -0.118, 0, 0, { axis: 'x', seg: 40 });
  cyl(j2, 0.027, 0.027, 0.02, MAT.steel, 0.128, 0, 0, { axis: 'x', seg: 24 });
  cyl(j2, 0.027, 0.027, 0.02, MAT.steel, -0.128, 0, 0, { axis: 'x', seg: 24 });
  // 大臂
  rbox(j2, 0.135, 0.50, 0.15, 0.032, MAT.white, 0, 0.225, 0);
  // 大臂两侧贴图：上方圆形校徽 + 下方竖排红色书法体“天津剑儒自动化培训学校”（贴合肩/肘之间平面）
  for (const side of [1, -1]) {
    const d = new Mesh(new PlaneGeometry(0.056, 0.28), MAT.schoolDecal);
    d.position.set(side * 0.0683, 0.238, 0);
    d.rotation.y = side * Math.PI / 2;
    d.userData.noAO = true;
    j2.add(d);
  }
  // 大臂背面粗黑波纹管线缆
  tube(j2, [
    [0.0, -0.075, -0.128], [0.0, 0.03, -0.158], [0.0, 0.22, -0.136], [0.0, 0.40, -0.108], [0.0, 0.475, -0.085],
  ], 0.027, MAT.conduit, 48, 16);
  // 大臂线缆卡箍（套在波纹管上，黑色橡皮套 + 小支架）
  cyl(j2, 0.036, 0.036, 0.042, MAT.black, 0, 0.205, -0.136, { seg: 22 });
  box(j2, 0.03, 0.03, 0.055, MAT.dark, 0, 0.205, -0.088);

  // joint3（绕 X 轴俯仰，肘部）
  const j3 = new Group(); j3.name = 'joint3'; j3.position.set(0, R.L1, 0); j2.add(j3);
  cyl(j3, 0.082, 0.082, 0.19, MAT.white, 0, 0, 0, { axis: 'x', seg: 48 });
  cyl(j3, 0.066, 0.066, 0.014, MAT.dark, 0.10, 0, 0, { axis: 'x', seg: 40 });
  cyl(j3, 0.066, 0.066, 0.014, MAT.dark, -0.10, 0, 0, { axis: 'x', seg: 40 });
  cyl(j3, 0.02, 0.02, 0.018, MAT.steel, 0.11, 0, 0, { axis: 'x', seg: 20 });
  cyl(j3, 0.02, 0.02, 0.018, MAT.steel, -0.11, 0, 0, { axis: 'x', seg: 20 });
  // 小臂
  rbox(j3, 0.115, 0.42, 0.125, 0.03, MAT.white, 0, 0.175, 0);
  // 小臂两侧贴图：红色 ABB + IRB 1200（-X 侧把贴图平面绕法线转 180°，保证文字正向可读）
  for (const side of [1, -1]) {
    const d = new Mesh(new PlaneGeometry(0.060, 0.30), MAT.forearmDecal);
    d.position.set(side * 0.0583, 0.18, 0);
    d.rotation.set(0, side * Math.PI / 2, side < 0 ? Math.PI : 0);
    d.userData.noAO = true;
    j3.add(d);
  }
  // 小臂背面波纹管 + 束带
  tube(j3, [
    [0.0, -0.085, -0.092], [0.0, 0.02, -0.098], [0.0, 0.18, -0.086], [0.0, 0.31, -0.078], [0.0, 0.37, -0.066],
  ], 0.021, MAT.conduit, 40, 14);
  cyl(j3, 0.030, 0.030, 0.036, MAT.black, 0, 0.205, -0.087, { seg: 22 });
  box(j3, 0.026, 0.026, 0.042, MAT.dark, 0, 0.205, -0.043);

  // joint4（绕 Y 轴，腕部回转）
  const j4 = new Group(); j4.name = 'joint4'; j4.position.set(0, R.L2, 0); j3.add(j4);
  cyl(j4, 0.062, 0.062, 0.01, MAT.dark, 0, -0.032, 0, { seg: 36 });
  cyl(j4, 0.056, 0.06, 0.062, MAT.white, 0, -0.004, 0, { seg: 36 });

  // joint5（绕 X 轴，腕部俯仰）与 joint4 同轴心
  const j5 = new Group(); j5.name = 'joint5'; j4.add(j5);
  cyl(j5, 0.056, 0.056, 0.115, MAT.white, 0, 0, 0, { axis: 'x', seg: 40 });
  cyl(j5, 0.044, 0.044, 0.012, MAT.dark, 0.062, 0, 0, { axis: 'x', seg: 32 });
  cyl(j5, 0.044, 0.044, 0.012, MAT.dark, -0.062, 0, 0, { axis: 'x', seg: 32 });
  cyl(j5, 0.015, 0.015, 0.014, MAT.steel, 0.072, 0, 0, { axis: 'x', seg: 18 });
  cyl(j5, 0.015, 0.015, 0.014, MAT.steel, -0.072, 0, 0, { axis: 'x', seg: 18 });
  cyl(j5, 0.046, 0.046, 0.046, MAT.white, 0, 0.04, 0, { seg: 36 });

  // joint6（绕 Y 轴，法兰 / 工具回转）
  const j6 = new Group(); j6.name = 'joint6'; j6.position.set(0, R.wristToFlange, 0); j5.add(j6);
  cyl(j6, 0.042, 0.042, 0.012, MAT.steel, 0, -0.006, 0, { seg: 36 });
  // 夹爪本体
  rbox(j6, 0.15, 0.048, 0.07, 0.01, MAT.dark, 0, 0.028, 0);
  box(j6, 0.128, 0.006, 0.022, MAT.steel, 0, 0.006, 0);
  // 两个蓝色气动快插接头
  cyl(j6, 0.008, 0.008, 0.02, MAT.blueFitting, 0.036, 0.034, -0.044, { axis: 'z', seg: 14 });
  cyl(j6, 0.008, 0.008, 0.02, MAT.blueFitting, -0.036, 0.034, -0.044, { axis: 'z', seg: 14 });

  // 夹爪两指（沿 ±X 平移开合）
  const mkFinger = (side) => {
    const f = new Group();
    f.position.set(side * FINGER_OPEN, 0, 0);
    const fm = new Mesh(new RoundedBoxGeometry(0.016, 0.054, 0.04, 2, 0.0035), MAT.steel);
    fm.position.set(0, 0.078, 0);
    fm.castShadow = true; fm.receiveShadow = true;
    f.add(fm);
    const pad = new Mesh(new BoxGeometry(0.006, 0.032, 0.036), MAT.rubber);
    pad.position.set(-side * 0.011, 0.080, 0);   // 内侧橡胶垫
    pad.castShadow = true;
    f.add(pad);
    j6.add(f);
    return f;
  };
  const fingerL = mkFinger(-1);
  const fingerR = mkFinger(1);

  RJ.j1 = j1; RJ.j2 = j2; RJ.j3 = j3; RJ.j4 = j4; RJ.j5 = j5; RJ.j6 = j6;
  RJ.fingerL = fingerL; RJ.fingerR = fingerR;
  RJ.tcp = new Vector3(0, TCP_LOCAL_Y, 0);
}

/* ---- 关节角度应用 ---- */
function setJointAngles(arr) {
  M.angles = arr.slice();
  RJ.j1.rotation.y = arr[0] * DEG;
  RJ.j2.rotation.x = arr[1] * DEG;
  RJ.j3.rotation.x = arr[2] * DEG;
  RJ.j4.rotation.y = arr[3] * DEG;
  RJ.j5.rotation.x = arr[4] * DEG;
  RJ.j6.rotation.y = arr[5] * DEG;
}
function applyGripper() {
  const off = lerp(FINGER_OPEN, FINGER_CLOSED, M.gripper);
  RJ.fingerL.position.x = -off;
  RJ.fingerR.position.x = off;
}
const _tcpWorld = new Vector3();
function getTcpWorld(target = _tcpWorld) {
  robot.updateMatrixWorld(true);
  return target.set(0, TCP_LOCAL_Y, 0).applyMatrix4(RJ.j6.matrixWorld);
}

// ---------- 右侧：九宫格料盘（3×3 工位） ----------
{
  const g = new Group(); g.name = 'tray'; world.add(g);
  const tx = CONFIG.tray.centerX, tz = CONFIG.tray.centerZ;
  // 平台支腿（40×40 型材 0.08 高）
  for (const sx of [-0.15, 0.15]) for (const sz of [-0.15, 0.15]) {
    addExtrusion(g, 0.08, tx + sx, TABLE_Y + 0.04, tz + sz, 'y', 0.04);
  }
  // 平台板（拉丝铝，顶 0.86）
  box(g, 0.40, 0.02, 0.40, MAT.aluBrushed, tx, 0.85, tz);
  for (const sx of [-0.18, 0.18]) for (const sz of [-0.18, 0.18]) addScrew(g, tx + sx, 0.86, tz + sz, 0, 1, 0, 1.0);
  // 料盘底板（0.86 → 0.872）
  box(g, 0.312, 0.012, 0.312, MAT.trayBase, tx, 0.866, tz);
  // 井字分隔筋（高 0.018，顶 0.890）
  const ribY = CONFIG.tray.floorY + 0.009;
  const hw = 0.156, t = 0.012;
  box(g, t, 0.018, 0.312, MAT.aluBright, tx - hw + t / 2, ribY, tz);
  box(g, t, 0.018, 0.312, MAT.aluBright, tx + hw - t / 2, ribY, tz);
  box(g, 0.312, 0.018, t, MAT.aluBright, tx, ribY, tz - hw + t / 2);
  box(g, 0.312, 0.018, t, MAT.aluBright, tx, ribY, tz + hw - t / 2);
  for (const dx of [-0.05, 0.05]) box(g, t, 0.018, 0.288, MAT.aluBright, tx + dx, ribY, tz);
  for (const dz of [-0.05, 0.05]) box(g, 0.288, 0.018, t, MAT.aluBright, tx, ribY, tz + dz);
}

// ---------- 右后：斜面料台（圆形 / 方形 / 六边形金属工件） ----------
{
  const g = new Group(); g.name = 'worktable'; world.add(g);
  const wx = 0.86, wz = -0.20;
  for (const sx of [-0.13, 0.13]) for (const sz of [-0.15, 0.15]) {
    addExtrusion(g, 0.08, wx + sx, TABLE_Y + 0.04, wz + sz, 'y', 0.04);
  }
  box(g, 0.32, 0.02, 0.36, MAT.aluBrushed, wx, 0.85, wz);
  for (const sx of [-0.14, 0.14]) for (const sz of [-0.16, 0.16]) addScrew(g, wx + sx, 0.86, wz + sz, 0, 1, 0, 0.85);
  // 倾斜料板（前低后高）
  const pg = new Group();
  pg.position.set(wx, 0.874, wz);
  pg.rotation.x = 0.38;
  g.add(pg);
  box(pg, 0.28, 0.012, 0.34, MAT.aluBrushed, 0, 0, 0);
  // 前缘挡边
  box(pg, 0.27, 0.022, 0.012, MAT.aluBright, 0, 0.014, 0.164);
  for (const sx of [-0.125, 0.125]) for (const sz of [-0.155, 0.155]) addScrew(pg, sx, 0.006, sz, 0, 1, 0, 0.8);
  // 板后支撑块
  box(g, 0.24, 0.06, 0.03, MAT.alu, wx, 0.888, wz - 0.152);
  // 圆形金属工件（法兰盘）
  cyl(pg, 0.045, 0.045, 0.020, MAT.steel, -0.072, 0.016, -0.070, { seg: 40 });
  cyl(pg, 0.016, 0.016, 0.004, MAT.dark, -0.072, 0.0275, -0.070, { seg: 24 });
  // 方形金属工件
  box(pg, 0.078, 0.024, 0.078, MAT.aluBright, 0.068, 0.018, -0.055, 0, 0.22, 0);
  // 六边形金属工件 ×2
  const hex1 = cyl(pg, 0.044, 0.044, 0.024, MAT.steel, 0.0, 0.018, 0.070, { seg: 6 });
  hex1.rotation.y = 0.25;
  const hex2 = cyl(pg, 0.030, 0.030, 0.020, MAT.steel, 0.095, 0.016, 0.085, { seg: 6 });
  hex2.rotation.y = -0.2;
  box(pg, 0.052, 0.018, 0.052, MAT.aluBright, -0.085, 0.015, 0.088, 0, 0.5, 0);
}

// ---------- 右前：斜面 MCGS 触摸屏操作台（屏幕 / 实体按钮均可点击） ----------
const HMI = { interactive: [], btn: {}, hover: null, alarmPhase: 0 };
{
  const g = new Group(); g.name = 'hmi';
  g.position.set(0.82, TABLE_Y, 0.43);
  g.rotation.y = -0.50;
  world.add(g);
  // 底板（拉丝铝）+ 立柱
  box(g, 0.34, 0.012, 0.24, MAT.aluBrushed, 0, 0.006, -0.02);
  for (const sx of [-0.15, 0.15]) for (const sz of [-0.115, 0.075]) addScrew(g, sx, 0.012, sz - 0.02, 0, 1, 0, 0.9);
  addExtrusion(g, 0.25, -0.12, 0.135, -0.07, 'y', 0.03);
  addExtrusion(g, 0.25, 0.12, 0.135, -0.07, 'y', 0.03);
  box(g, 0.27, 0.024, 0.03, MAT.alu, 0, 0.24, -0.07);

  // 倾斜操作面板
  const panel = new Group();
  panel.position.set(0, 0.345, 0.03);
  panel.rotation.x = -0.52;
  g.add(panel);
  HMI.panel = panel;

  // 外壳（浅灰钣金）+ 四角螺钉
  const body = new Mesh(new RoundedBoxGeometry(0.46, 0.30, 0.04, 4, 0.012), MAT.consoleBody);
  body.castShadow = true; body.receiveShadow = true;
  panel.add(body);
  for (const sx of [-0.212, 0.212]) for (const sy of [-0.128, 0.128]) addScrew(panel, sx, sy, 0.0205, 0, 0, 1, 0.9);
  // MCGS 丝印
  const mcgs = new Mesh(new PlaneGeometry(0.062, 0.0155), MAT.mcgsLabel);
  mcgs.position.set(-0.182, 0.130, 0.0208); mcgs.userData.noAO = true; panel.add(mcgs);

  // 屏幕黑边框 + 屏幕（Canvas 贴图，可点击）
  box(panel, 0.30, 0.21, 0.008, MAT.black, -0.07, 0, 0.0225);
  const screen = new Mesh(new PlaneGeometry(0.278, 0.185), MAT.hmiScreen);
  screen.position.set(-0.07, 0, 0.0272);
  screen.userData.noAO = true;
  screen.userData.action = 'screen';
  panel.add(screen);
  HMI.screen = screen;
  HMI.interactive.push(screen);

  // 右侧按钮列：绿(启动) 红(停止) 黑色旋钮(自动/手动) 红色急停蘑菇头
  const bx = 0.168;
  const mkButton = (y, mat, action, radius = 0.0175) => {
    const grp = new Group(); grp.position.set(bx, y, 0.02); grp.userData.action = action; panel.add(grp);
    const ring = new Mesh(new CylinderGeometry(0.023, 0.023, 0.007, 26), MAT.dark);
    ring.rotation.x = Math.PI / 2; ring.position.z = 0.0035; grp.add(ring);
    const cap = new Mesh(new CylinderGeometry(radius, radius, 0.015, 26), mat);
    cap.rotation.x = Math.PI / 2; cap.position.z = 0.012; grp.add(cap);
    grp.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    HMI.interactive.push(grp);
    return grp;
  };
  HMI.btnGreen = mkButton(0.098, MAT.greenBtn, 'start');
  HMI.btnRed = mkButton(0.052, MAT.redBtn, 'stop');
  // 黑色选择旋钮（自动 / 手动）
  {
    const grp = new Group(); grp.position.set(bx, 0.006, 0.02); grp.userData.action = 'mode'; panel.add(grp);
    const ring = new Mesh(new CylinderGeometry(0.022, 0.022, 0.007, 26), MAT.dark);
    ring.rotation.x = Math.PI / 2; ring.position.z = 0.0035; grp.add(ring);
    const knob = new Mesh(new CylinderGeometry(0.012, 0.014, 0.022, 20), MAT.black);
    knob.rotation.x = Math.PI / 2; knob.position.z = 0.015; grp.add(knob);
    const tick = new Mesh(new BoxGeometry(0.003, 0.014, 0.003), MAT.consoleBody);
    tick.position.set(0, 0.007, 0.0272); tick.rotation.z = 0.5; grp.add(tick);
    grp.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    HMI.knob = grp;
    HMI.interactive.push(grp);
  }
  // 红色急停蘑菇头（按下时沿面板法线缩进）
  {
    const grp = new Group(); grp.position.set(bx, -0.062, 0.02); grp.userData.action = 'estop'; panel.add(grp);
    const base = new Mesh(new CylinderGeometry(0.031, 0.031, 0.008, 30), MAT.estopYellow);
    base.rotation.x = Math.PI / 2; base.position.z = 0.004; grp.add(base);
    const cap = new Group(); grp.add(cap);
    const stem = new Mesh(new CylinderGeometry(0.011, 0.013, 0.016, 20), MAT.estopRed);
    stem.rotation.x = Math.PI / 2; stem.position.z = 0.016; cap.add(stem);
    const head = new Mesh(new CylinderGeometry(0.023, 0.021, 0.016, 28), MAT.estopRed);
    head.rotation.x = Math.PI / 2; head.position.z = 0.030; cap.add(head);
    const dome = new Mesh(new SphereGeometry(0.023, 24, 12, 0, Math.PI * 2, 0, Math.PI / 2), MAT.estopRed);
    dome.rotation.x = Math.PI / 2; dome.position.z = 0.038; dome.scale.set(1, 0.45, 1); cap.add(dome);
    HMI.estopCap = cap;
    grp.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    HMI.interactive.push(grp);
  }
  // 屏幕下方的小状态指示灯
  HMI.panelLedMat = new MeshBasicMaterial({ color: 0x2c6e46 });
  const pled = new Mesh(new SphereGeometry(0.006, 12, 10), HMI.panelLedMat);
  pled.position.set(-0.2, -0.128, 0.023);
  panel.add(pled);
  HMI.panelLed = pled;
}

// ---------- 中间前方：换工具台（备用夹爪支架） ----------
{
  const g = new Group(); g.name = 'toolstand'; world.add(g);
  const tx = 0.10, tz = 0.43;
  box(g, 0.16, 0.01, 0.13, MAT.aluBrushed, tx, TABLE_Y + 0.005, tz);
  for (const sx of [-0.065, 0.065]) for (const sz of [-0.045, 0.045]) addScrew(g, tx + sx, TABLE_Y + 0.01, tz + sz, 0, 1, 0, 0.8);
  addExtrusion(g, 0.12, tx - 0.04, TABLE_Y + 0.07, tz - 0.045, 'y', 0.025);
  box(g, 0.085, 0.022, 0.075, MAT.alu, tx - 0.005, TABLE_Y + 0.133, tz - 0.018);
  // 备用夹爪（挂在支架上）
  const tg = new Group(); tg.position.set(tx + 0.008, TABLE_Y + 0.108, tz + 0.014); g.add(tg);
  rbox(tg, 0.105, 0.036, 0.055, 0.008, MAT.dark, 0, 0, 0);
  box(tg, 0.09, 0.006, 0.02, MAT.steel, 0, 0.021, 0);
  for (const sx of [-0.03, 0.03]) {
    rbox(tg, 0.014, 0.045, 0.034, 0.003, MAT.steel, sx, -0.04, 0);
    box(tg, 0.005, 0.028, 0.03, MAT.rubber, sx + (sx < 0 ? 0.009 : -0.009), -0.042, 0);
  }
  cyl(tg, 0.007, 0.007, 0.02, MAT.blueFitting, -0.028, 0.0, -0.038, { axis: 'z', seg: 12 });
  cyl(tg, 0.007, 0.007, 0.02, MAT.blueFitting, 0.028, 0.0, -0.038, { axis: 'z', seg: 12 });
}

// ---------- 中间前方：气缸滑台（导轨 + 气缸 + 滑块夹具 + 蓝色气管） ----------
{
  const g = new Group(); g.name = 'slide'; world.add(g);
  const sx0 = -0.16, sz0 = 0.31;
  box(g, 0.17, 0.012, 0.16, MAT.aluBrushed, sx0, TABLE_Y + 0.006, sz0);
  for (const cx of [-0.07, 0.07]) for (const cz of [-0.065, 0.065]) addScrew(g, sx0 + cx, TABLE_Y + 0.012, sz0 + cz, 0, 1, 0, 0.75);
  // 两端座
  for (const ez of [-0.06, 0.06]) box(g, 0.12, 0.04, 0.035, MAT.alu, sx0, TABLE_Y + 0.032, sz0 + ez);
  // 两根圆导轨
  for (const rx of [-0.038, 0.038]) cyl(g, 0.006, 0.006, 0.15, MAT.steel, sx0 + rx, TABLE_Y + 0.04, sz0, { axis: 'z', seg: 16 });
  // 气缸缸体 + 活塞杆
  cyl(g, 0.017, 0.017, 0.13, MAT.dark, sx0, TABLE_Y + 0.048, sz0, { axis: 'z', seg: 24 });
  cyl(g, 0.007, 0.007, 0.026, MAT.steel, sx0, TABLE_Y + 0.048, sz0 + 0.078, { axis: 'z', seg: 14 });
  // 滑块
  const car = new Group(); car.position.set(sx0, TABLE_Y + 0.055, sz0 + 0.015); g.add(car);
  box(car, 0.10, 0.018, 0.065, MAT.aluBrushed, 0, 0.012, 0);
  for (const rx of [-0.038, 0.038]) box(car, 0.026, 0.016, 0.03, MAT.dark, rx, 0.0, 0);
  box(car, 0.06, 0.022, 0.05, MAT.alu, 0, 0.032, 0);
  // 小齿轮环夹具
  const ring = new Mesh(new TorusGeometry(0.021, 0.006, 10, 28), MAT.steel);
  ring.rotation.x = Math.PI / 2; ring.position.set(0, 0.050, 0); ring.castShadow = true; car.add(ring);
  cyl(car, 0.012, 0.012, 0.007, MAT.dark, 0, 0.047, 0, { seg: 20 });
  // 蓝色气管两条
  tube(g, [[sx0 + 0.014, TABLE_Y + 0.052, sz0 + 0.07], [sx0 + 0.055, TABLE_Y + 0.062, sz0 + 0.092], [sx0 + 0.078, TABLE_Y + 0.085, sz0 + 0.05], [sx0 + 0.07, TABLE_Y + 0.095, sz0 + 0.0]], 0.0035, MAT.blueFitting, 24, 6);
  tube(g, [[sx0 - 0.014, TABLE_Y + 0.052, sz0 - 0.07], [sx0 - 0.055, TABLE_Y + 0.062, sz0 - 0.092], [sx0 - 0.078, TABLE_Y + 0.085, sz0 - 0.04], [sx0 - 0.07, TABLE_Y + 0.095, sz0 + 0.0]], 0.0035, MAT.blueFitting, 24, 6);
  // 白色快插接头
  cyl(g, 0.009, 0.009, 0.018, MAT.consoleBody, sx0 + 0.07, TABLE_Y + 0.1, sz0, { seg: 12 });
  cyl(g, 0.009, 0.009, 0.018, MAT.consoleBody, sx0 - 0.07, TABLE_Y + 0.1, sz0, { seg: 12 });
}

// ---------- 左侧台边：示教器（屏幕 + 摇杆 + 急停 + 红缆） ----------
{
  const g = new Group(); g.name = 'pendant';
  g.position.set(-0.86, TABLE_Y, 0.40);
  g.rotation.y = 0.55;
  world.add(g);
  // 底座 + 支撑立柱（示教器斜靠）
  box(g, 0.20, 0.012, 0.15, MAT.aluBrushed, 0, 0.006, 0);
  for (const sx of [-0.085, 0.085]) for (const sz of [-0.06, 0.06]) addScrew(g, sx, 0.012, sz, 0, 1, 0, 0.8);
  addExtrusion(g, 0.17, 0, 0.097, -0.085, 'y', 0.03);
  box(g, 0.15, 0.012, 0.02, MAT.alu, 0, 0.012, 0.10);

  const pg = new Group();
  pg.position.set(0, 0.12, 0.005);
  pg.rotation.x = -1.0;
  g.add(pg);
  // 机身
  const body = new Mesh(new RoundedBoxGeometry(0.26, 0.22, 0.038, 5, 0.022), MAT.pendBody);
  body.castShadow = true; body.receiveShadow = true; pg.add(body);
  // 屏幕
  const bezel = new Mesh(new RoundedBoxGeometry(0.228, 0.106, 0.01, 3, 0.012), MAT.black);
  bezel.position.set(0, 0.036, 0.019); bezel.castShadow = true; pg.add(bezel);
  const scr = new Mesh(new PlaneGeometry(0.214, 0.092), MAT.pendScreen);
  scr.position.set(0, 0.036, 0.0244); scr.userData.noAO = true; pg.add(scr);
  // 下半操作面板 + 摇杆
  const low = new Mesh(new RoundedBoxGeometry(0.228, 0.062, 0.008, 3, 0.01), MAT.black);
  low.position.set(0, -0.064, 0.019); low.castShadow = true; pg.add(low);
  cyl(pg, 0.030, 0.034, 0.008, MAT.rubber, 0, -0.064, 0.028, { seg: 24 });
  cyl(pg, 0.017, 0.021, 0.014, MAT.black, 0, -0.064, 0.036, { seg: 24 });
  cyl(pg, 0.011, 0.013, 0.024, MAT.black, 0, -0.064, 0.048, { seg: 24 });
  const ball = new Mesh(new SphereGeometry(0.016, 20, 14), MAT.rubber);
  ball.position.set(0, -0.064, 0.064); ball.scale.set(1, 1, 0.75); ball.castShadow = true; pg.add(ball);
  // 两侧白色小按键
  for (const sx of [-0.09, 0.09]) for (const sy of [-0.052, -0.076]) {
    const b = new Mesh(new RoundedBoxGeometry(0.024, 0.016, 0.004, 2, 0.003), MAT.consoleBody);
    b.position.set(sx, sy, 0.024); pg.add(b);
  }
  // 顶部红色急停
  cyl(pg, 0.02, 0.02, 0.008, MAT.estopYellow, 0, 0.114, 0, { seg: 24 });
  cyl(pg, 0.014, 0.016, 0.016, MAT.estopRed, 0, 0.124, 0, { seg: 24 });
  const etop = new Mesh(new SphereGeometry(0.015, 18, 10, 0, Math.PI * 2, 0, Math.PI / 2), MAT.estopRed);
  etop.position.set(0, 0.132, 0); etop.castShadow = true; pg.add(etop);
  // 红色线缆
  tube(g, [[0.07, 0.085, 0.0], [0.12, 0.045, -0.03], [0.17, 0.02, -0.085], [0.215, 0.008, -0.105]], 0.006, MAT.redCable, 26, 8);
}

// 生成所有静态螺钉实例 + 示教器屏幕
buildScrews();
drawPendant();

// ---------- 工件（黄色阳极氧化圆柱） ----------
function makePartGeometry() {
  const r = R_PUCK, h = H;
  const b = Math.min(0.0022, h * 0.08), boreR = r * 0.42, boreD = h * 0.28;
  const pts = [
    [0, -h / 2], [r - b, -h / 2], [r, -h / 2 + b], [r, h / 2 - b], [r - b, h / 2],
    [boreR, h / 2], [boreR, h / 2 - boreD], [0.0001, h / 2 - boreD],
  ].map(([x, y]) => new Vector2(x, y));
  const geo = new LatheGeometry(pts, 40);
  geo.computeVertexNormals();
  return geo;
}
const partGeo = makePartGeometry();
const partMat = MAT.amber;

/* =====================================================================
   6. 工艺流程状态机
   ===================================================================== */
const STEP_NAMES = [
  '待机', '传送带送料', '到位感应停带', '移至抓取点', '手爪闭合抓取',
  '抬起工件', '移至工件台上方', '下降放置', '手爪张开', '回原点',
];
const STEP_TAGS = ['IDLE', 'FEED', 'SENSOR', 'MOVE', 'GRIP', 'LIFT', 'MOVE', 'DOWN', 'OPEN', 'HOME'];

const M = {
  mode: 'auto',            // 'auto' | 'manual'
  running: false,
  started: false,
  estop: false,
  single: false,
  speed: 1.0,
  step: 0,
  stepT: 0,
  motion: null,
  activePocket: null,
  tween: null,
  angles: HOME_POSE.slice(),
  runtime: 0,
  count: 0,
  gripper: 0,              // 0 张开 → 1 闭合
  beltOn: false,
  beltScroll: 0,
  part: null,              // { mesh, state: 'belt' | 'held', z }
  placed: [],              // 已码放到料盘的工件 Mesh
  released: false,
  manualDirty: false,
};
let uiDirty = true;

function spawnPart() {
  const mesh = new Mesh(partGeo, partMat);
  mesh.castShadow = true; mesh.receiveShadow = true;
  mesh.position.set(CV.x, BELT_TOP + H / 2, CV.startZ);
  scene.add(mesh);
  M.part = { mesh, state: 'belt', z: CV.startZ };
}
function clearTray() {
  for (const m of M.placed) { m.parent?.remove(m); }
  M.placed = [];
}
function clearLoosePart() {
  if (!M.part) return;
  if (M.part.mesh.parent) M.part.mesh.parent.remove(M.part.mesh);
  if (M.part.state === 'held') M.count = Math.max(0, M.count - 1);
  M.part = null;
}
function attachPart() {
  if (M.part && M.part.state === 'belt') { M.part.state = 'held'; M.beltOn = false; return true; }
  return false;
}
function releasePart() {
  if (!M.part || M.part.state !== 'held') return;
  const pk = M.activePocket || POCKETS[0];
  M.part.mesh.position.set(pk.x, pk.y, pk.z);
  M.part.mesh.quaternion.identity();
  M.placed.push(M.part.mesh);
  M.part = null;
  M.released = true;
  uiDirty = true;
}
function startMotion(segs) {
  M.motion = {
    from: M.angles.slice(),
    segs: segs.map((s) => ({ to: s.to.slice(), dur: s.dur })),
    i: 0, t: 0,
  };
}
function runMotion(dt) {
  const mo = M.motion;
  if (!mo) return true;
  const seg = mo.segs[mo.i];
  mo.t += dt;
  const k = Math.min(mo.t / seg.dur, 1);
  setJointAngles(lerpPose(mo.from, seg.to, ease(k)));
  if (k >= 1) {
    mo.from = seg.to.slice();
    mo.i++; mo.t = 0;
    if (mo.i >= mo.segs.length) { M.motion = null; return true; }
  }
  return false;
}
function enterStep(i) {
  M.step = i;
  M.stepT = 0;
  M.motion = null;
  M.released = false;
  const T = CONFIG.timings;
  switch (i) {
    case 0:
      M.beltOn = false;
      break;
    case 1:
      if (M.placed.length >= POCKETS.length) clearTray();   // 料盘满了，清盘再码
      if (!M.part) spawnPart();
      break;
    case 3:
      startMotion([{ to: PICK_ABOVE_POSE, dur: T.toAbovePick }, { to: PICK_POSE, dur: T.toPick }]);
      break;
    case 5:
      startMotion([{ to: PICK_ABOVE_POSE, dur: T.lift }]);
      break;
    case 6: {
      M.activePocket = POCKETS[M.placed.length % POCKETS.length];
      startMotion([{ to: M.activePocket.above, dur: T.toAbovePlace }]);
      break;
    }
    case 7:
      startMotion([{ to: (M.activePocket || POCKETS[0]).place, dur: T.toPlace }]);
      break;
    case 9:
      startMotion([
        { to: (M.activePocket || POCKETS[0]).above, dur: T.retreat },
        { to: HOME_POSE, dur: T.home },
      ]);
      break;
  }
  uiDirty = true;
}
function advanceStep() {
  const next = (M.step + 1) % STEP_NAMES.length;
  if (M.single) M.running = false;     // 单步：当前步结束即停，指针已指向下一步
  enterStep(next);
  uiDirty = true;
}

function updateMachine(dtReal) {
  if (M.estop) { M.beltOn = false; return; }

  // 复位 / 手动切回自动时的平滑回零
  if (M.tween) {
    const tw = M.tween;
    tw.t += dtReal;
    const k = Math.min(tw.t / tw.dur, 1), e = ease(k);
    setJointAngles(lerpPose(tw.from, tw.to, e));
    M.gripper = lerp(tw.gripFrom, 0, e);
    M.beltOn = false;
    if (k >= 1) {
      setJointAngles(tw.to.slice());
      M.gripper = 0;
      M.tween = null;
    }
    return;
  }

  if (M.mode !== 'auto' || !M.running) { M.beltOn = false; return; }

  M.runtime += dtReal;
  const dt = dtReal * M.speed;
  M.stepT += dt;
  const T = CONFIG.timings;

  switch (M.step) {
    case 0:
      M.beltOn = false;
      if (M.stepT >= T.idle) advanceStep();
      break;
    case 1: {
      if (!M.part) spawnPart();
      if (M.part.state !== 'belt') { advanceStep(); break; }
      M.beltOn = true;
      const dz = CV.speed * dt;
      const remain = CV.pickZ - M.part.z;
      const move = Math.min(dz, Math.max(remain, 0));
      M.part.z += move;
      M.beltScroll += move;
      if (M.part.z >= CV.pickZ - 1e-6) {
        M.part.z = CV.pickZ;
        M.beltOn = false;
        advanceStep();
      }
      break;
    }
    case 2:
      M.beltOn = false;
      if (M.stepT >= T.sensorHold) advanceStep();
      break;
    case 3:
    case 5:
    case 6:
    case 7:
    case 9:
      M.beltOn = false;
      if (runMotion(dt)) advanceStep();
      break;
    case 4: {
      M.beltOn = false;
      const k = Math.min(M.stepT / T.grip, 1);
      M.gripper = ease(k);
      if (k >= 1) {
        M.gripper = 1;
        if (attachPart()) M.count++;
        advanceStep();
      }
      break;
    }
    case 8: {
      M.beltOn = false;
      const k = Math.min(M.stepT / T.open, 1);
      M.gripper = 1 - ease(k);
      // 指垫离开工件表面后判定为“松开”
      const inner = lerp(FINGER_OPEN, FINGER_CLOSED, M.gripper) - FINGER_PAD_INNER;
      if (!M.released && inner > R_PUCK + 0.0015) releasePart();
      if (k >= 1) { M.gripper = 0; advanceStep(); }
      break;
    }
  }
}

// 传感器状态：工件停在皮带的到位点（挡住对射光束）
function sensorTriggered() {
  return !!(M.part && M.part.state === 'belt' && M.part.z >= CV.pickZ - 0.004);
}
function robotIsMoving() {
  if (M.estop) return false;
  if (M.tween) return true;
  return M.mode === 'auto' && M.running && !!M.motion;
}

/* ---- 复位 ---- */
function resetAll(quiet = false) {
  M.estop = false;
  M.running = false;
  M.started = false;
  M.mode = 'auto';
  M.step = 0; M.stepT = 0;
  M.motion = null;
  M.activePocket = null;
  M.beltOn = false;
  M.beltScroll = 0;
  M.runtime = 0;
  M.count = 0;
  M.released = false;
  M.manualDirty = false;
  clearLoosePart();
  clearTray();
  const from = M.angles.slice(), gripFrom = M.gripper;
  M.gripper = 0;
  applyGripper();
  enterStep(0);
  if (!poseNear(from, HOME_POSE, 0.05)) {
    M.tween = { from, to: HOME_POSE.slice(), t: 0, dur: CONFIG.timings.resetHome, gripFrom };
  } else {
    setJointAngles(HOME_POSE.slice());
  }
  uiDirty = true;
  if (!quiet) showToast('已复位：流程回到待机，计数清零');
}

function toggleEstop() {
  if (M.estop) {
    M.estop = false;
    M.beltOn = false;
    showToast('急停已解除 — 点击“启动”继续当前步序');
  } else {
    M.estop = true;
    M.running = false;
    M.beltOn = false;
    showToast('急停！所有动作已停止 — 复位或再次点击解除');
  }
  uiDirty = true;
}

/* ---- 自动 / 手动 ---- */
function setMode(mode) {
  if (mode === M.mode) return;
  if (M.estop) { showToast('急停状态 — 请先复位'); return; }
  if (M.tween) { showToast('机器人正在回零，请稍候…'); return; }
  if (mode === 'manual') {
    M.mode = 'manual';
    M.running = false;
    M.beltOn = false;
    M.manualDirty = false;
    syncSlidersFromAngles();
    showToast('手动模式：拖动 J1–J6 滑杆可实时转动关节');
  } else {
    // 手动 → 自动
    M.mode = 'auto';
    if (M.manualDirty) {
      // 手动动过关节：清掉当前循环，平滑回原点后从待机重新开始
      clearLoosePart();
      M.step = 0; M.stepT = 0; M.motion = null; M.started = false; M.running = false; M.released = false;
      M.gripper = 0;
      enterStep(0);
      const from = M.angles.slice();
      if (!poseNear(from, HOME_POSE, 0.05)) {
        M.tween = { from, to: HOME_POSE.slice(), t: 0, dur: CONFIG.timings.resetHome, gripFrom: 0 };
      } else {
        setJointAngles(HOME_POSE.slice());
      }
      showToast('已切回自动：机器人回原点，流程从待机重新开始');
    } else if (M.started) {
      showToast('已切回自动：点击“启动”继续');
    } else {
      showToast('已切回自动模式');
    }
  }
  uiDirty = true;
  syncUI(true);
}

/* ---- 启动 / 暂停 / 单步 ---- */
function onStart() {
  if (M.estop) { showToast('急停中 — 请先复位或再次点击急停解除'); return; }
  if (M.mode === 'manual') { showToast('手动模式下请先切换到自动模式'); return; }
  if (M.tween) { showToast('机器人正在回零，请稍候…'); return; }
  if (M.running) return;
  if (!M.started) {
    M.started = true;
    if (M.single && M.step === 0) { enterStep(1); }
    else { enterStep(M.step); }
  } else if (M.single && M.step === 0) {
    enterStep(1);
  }
  M.running = true;
  uiDirty = true;
}
function onPause() {
  if (M.estop || M.mode !== 'auto') return;
  if (M.tween) return;
  if (M.running) {
    M.running = false;
    showToast('已暂停 — 点击“启动”继续');
  } else if (M.started) {
    M.running = true;
    showToast('继续运行');
  }
  uiDirty = true;
}

// 停止（屏幕“停止”/ 操作台红色按钮）：只停不继续，继续需按“启动”
function onStop() {
  if (M.estop) { showToast('急停中 — 请先按“复位”解除'); return; }
  if (M.mode === 'manual') { showToast('手动模式下不执行自动流程'); return; }
  if (M.tween) return;
  if (M.running) {
    M.running = false;
    showToast('已停止 — 点击“启动”继续');
  }
  uiDirty = true;
}

/* =====================================================================
   7. 3D 触摸屏画面（装饰 + 同步部分状态）
   ===================================================================== */
function drawHMI() {
  const g = hmiCanvas.getContext('2d');
  const w = 660, h = 440;
  const rr = (x, y, ww, hh, r) => {
    g.beginPath();
    g.moveTo(x + r, y); g.lineTo(x + ww - r, y); g.arcTo(x + ww, y, x + ww, y + r, r);
    g.lineTo(x + ww, y + hh - r); g.arcTo(x + ww, y + hh, x + ww - r, y + hh, r);
    g.lineTo(x + r, y + hh); g.arcTo(x, y + hh, x, y + hh - r, r);
    g.lineTo(x, y + r); g.arcTo(x, y, x + r, y, r);
    g.closePath();
  };
  // 背景
  g.fillStyle = '#0d1722'; g.fillRect(0, 0, w, h);
  // 顶栏
  g.fillStyle = '#1d5fae'; g.fillRect(0, 0, w, 52);
  g.fillStyle = '#ffffff'; g.textBaseline = 'middle'; g.textAlign = 'left';
  g.font = '700 26px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('ABB 机器人实训台', 18, 27);
  g.textAlign = 'right'; g.font = '600 17px "Microsoft YaHei", Arial, sans-serif'; g.fillStyle = '#d7e8ff';
  g.fillText(M.mode === 'manual' ? '手动 MANUAL' : '自动 AUTO', w - 16, 27);
  // 卡片
  const card = (x, y, ww, hh) => {
    g.fillStyle = 'rgba(255,255,255,0.055)';
    rr(x, y, ww, hh, 10); g.fill();
    g.strokeStyle = 'rgba(255,255,255,0.09)'; g.lineWidth = 1.5; g.stroke();
  };
  const label = (txt, x, y) => {
    g.fillStyle = '#7f93a8'; g.font = '600 14px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left'; g.textBaseline = 'middle';
    g.fillText(txt, x, y);
  };
  // 运行状态
  card(14, 64, 376, 86);
  label('运行状态', 28, 84);
  const st = M.estop ? ['急停报警', '#ff5a52'] : M.mode === 'manual' ? ['手动模式', '#2dd4bf'] : M.tween ? ['回零中', '#4da3ff'] : M.running ? ['运行中', '#3ddc84'] : M.started ? ['已暂停', '#ffb020'] : ['待机', '#9fb0c2'];
  g.fillStyle = st[1]; g.font = '700 40px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left'; g.textBaseline = 'middle';
  g.fillText(st[0], 28, 120);
  g.beginPath(); g.arc(356, 112, 9, 0, Math.PI * 2); g.fillStyle = st[1]; g.fill();
  g.strokeStyle = st[1]; g.lineWidth = 3; g.beginPath(); g.arc(356, 112, 16, 0, Math.PI * 2); g.stroke();
  // 抓取计数 / 运行时间
  card(14, 160, 182, 96);
  label('抓取计数', 28, 181);
  g.fillStyle = '#ffffff'; g.font = '700 46px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left'; g.textBaseline = 'middle';
  g.fillText(String(M.count).padStart(3, '0'), 28, 224);
  g.fillStyle = '#7f93a8'; g.font = '600 16px "Microsoft YaHei", Arial, sans-serif'; g.fillText('件', 134, 232);
  card(206, 160, 184, 96);
  label('运行时间', 220, 181);
  const rt = M.runtime;
  const rtTxt = String(Math.floor(rt / 60)).padStart(2, '0') + ':' + String(Math.floor(rt % 60)).padStart(2, '0') + '.' + Math.floor((rt * 10) % 10);
  g.fillStyle = '#ffffff'; g.font = '700 34px Consolas, "Microsoft YaHei", monospace'; g.textBaseline = 'middle';
  g.fillText(rtTxt, 220, 222);
  // 当前步序
  card(14, 266, 376, 66);
  label('当前步序', 28, 284);
  g.fillStyle = '#d6e7ff'; g.font = '700 23px "Microsoft YaHei", Arial, sans-serif'; g.textBaseline = 'middle';
  g.fillText(String(M.step + 1).padStart(2, '0') + ' · ' + STEP_NAMES[M.step], 28, 310);
  // 速度 / 模式 / 单步
  card(14, 342, 376, 52);
  g.fillStyle = '#9cb2c8'; g.font = '600 17px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left'; g.textBaseline = 'middle';
  g.fillText('速度 ' + M.speed.toFixed(1) + '×', 28, 369);
  g.fillText('模式 ' + (M.mode === 'manual' ? '手动' : '自动'), 158, 369);
  g.fillText(M.single ? '单步' : '连续', 290, 369);
  // 右侧三个大按钮
  const BTN = {
    start: { x: 404, y: 64, w: 242, h: 104, label: '启动', sub: 'START', c: ['#1d9a57', '#27b467'], hover: '#2fc775' },
    stop: { x: 404, y: 182, w: 242, h: 104, label: '停止', sub: 'STOP', c: ['#b83a34', '#cf463f'], hover: '#e05a52' },
    reset: { x: 404, y: 300, w: 242, h: 104, label: '复位', sub: 'RESET', c: ['#3b5f85', '#48779f'], hover: '#5d92c2' },
  };
  HMI.btn = BTN;
  const drawBtn = (id, b) => {
    const hovered = HMI.hover === id;
    const grad = g.createLinearGradient(0, b.y, 0, b.y + b.h);
    grad.addColorStop(0, hovered ? b.hover : b.c[1]);
    grad.addColorStop(1, hovered ? b.c[1] : b.c[0]);
    g.fillStyle = grad; rr(b.x, b.y, b.w, b.h, 14); g.fill();
    g.strokeStyle = hovered ? '#ffffff' : 'rgba(255,255,255,0.22)'; g.lineWidth = hovered ? 3 : 2; g.stroke();
    if ((id === 'start' && M.running) || (id === 'stop' && M.started && !M.running && !M.estop)) {
      g.strokeStyle = '#ffe28a'; g.lineWidth = 4; rr(b.x - 3, b.y - 3, b.w + 6, b.h + 6, 16); g.stroke();
    }
    if (id === 'reset' && M.estop) {
      g.strokeStyle = HMI.alarmPhase ? '#ffd24a' : '#ff5a52'; g.lineWidth = 7; rr(b.x - 5, b.y - 5, b.w + 10, b.h + 10, 18); g.stroke();
    }
    g.fillStyle = '#ffffff'; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.font = '700 40px "Microsoft YaHei", Arial, sans-serif';
    g.fillText(b.label, b.x + b.w / 2, b.y + b.h / 2 - 10);
    g.fillStyle = 'rgba(255,255,255,0.72)'; g.font = '700 14px Arial, sans-serif';
    g.fillText(b.sub, b.x + b.w / 2, b.y + b.h / 2 + 30);
  };
  drawBtn('start', BTN.start); drawBtn('stop', BTN.stop); drawBtn('reset', BTN.reset);
  // 底部进度条
  g.fillStyle = '#1c2a3a'; g.fillRect(14, 420, 632, 8);
  g.fillStyle = '#4da3ff'; g.fillRect(14, 420, 632 * ((M.step + 1) / STEP_NAMES.length), 8);
  // 急停报警覆盖层（盖在左侧信息区上，不挡右侧按钮）
  if (M.estop) {
    g.fillStyle = 'rgba(150,16,16,' + (HMI.alarmPhase ? 0.92 : 0.78) + ')';
    rr(14, 64, 376, 330, 12); g.fill();
    g.strokeStyle = '#ff6b5e'; g.lineWidth = 4; rr(14, 64, 376, 330, 12); g.stroke();
    g.fillStyle = '#ffd24a'; g.beginPath(); g.moveTo(202, 124); g.lineTo(248, 204); g.lineTo(156, 204); g.closePath(); g.fill();
    g.fillStyle = '#8e1010'; g.font = '900 54px Arial, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('!', 202, 170);
    g.fillStyle = '#ffffff'; g.font = '900 46px "Microsoft YaHei", Arial, sans-serif';
    g.fillText('急停报警', 202, 246);
    g.font = '700 20px Arial, sans-serif'; g.fillStyle = '#ffd9d5';
    g.fillText('EMERGENCY STOP', 202, 288);
    g.font = '600 20px "Microsoft YaHei", Arial, sans-serif'; g.fillStyle = '#ffe7a3';
    g.fillText('请按下【复位】解除急停', 202, 334);
    g.strokeStyle = HMI.alarmPhase ? '#ff3b30' : '#ff7a70'; g.lineWidth = 12;
    g.strokeRect(6, 6, w - 12, h - 12);
  }
  hmiTex.needsUpdate = true;
}

/* =====================================================================
   8. UI 绑定
   ===================================================================== */
const $ = (id) => document.getElementById(id);
const ui = {};

// 步骤列表
const stepListEl = $('stepList');
const stepItems = STEP_NAMES.map((name, i) => {
  const li = document.createElement('li');
  li.innerHTML = '<span class="num">' + (i + 1) + '</span><span>' + name + '</span><em class="tag">' + STEP_TAGS[i] + '</em>';
  li.style.listStyle = 'none';
  stepListEl.appendChild(li);
  return li;
});

// IO 指示
const IO_DEFS = [
  { key: 'belt', label: '传送带运行', color: '#3ddc84' },
  { key: 'sensor', label: '到位传感器', color: '#ff9f1a' },
  { key: 'robot', label: '机器人动作', color: '#4da3ff' },
  { key: 'grip', label: '手爪闭合', color: '#2dd4bf' },
  { key: 'estop', label: '急停', color: '#ff4b4b' },
  { key: 'enable', label: '系统使能', color: '#9be564' },
];
const ioEls = {};
{
  const grid = $('ioGrid');
  for (const d of IO_DEFS) {
    const el = document.createElement('div');
    el.className = 'io';
    el.style.setProperty('--c', d.color);
    el.innerHTML = '<i></i><span>' + d.label + '</span>';
    grid.appendChild(el);
    ioEls[d.key] = el;
  }
}

// 手动关节滑杆
const jointRows = [];
{
  const wrap = $('jointRows');
  for (let i = 0; i < 6; i++) {
    const [mn, mx] = R.jointLimits[i];
    const row = document.createElement('div');
    row.className = 'joint-row';
    row.innerHTML = '<label>J' + (i + 1) + '</label><input type="range" min="' + mn + '" max="' + mx + '" step="0.5" value="' + HOME_POSE[i] + '"><b>0.0°</b>';
    wrap.appendChild(row);
    const slider = row.querySelector('input');
    const label = row.querySelector('b');
    slider.disabled = true;
    slider.addEventListener('input', () => {
      if (M.mode !== 'manual' || M.estop || M.tween) return;
      const arr = M.angles.slice();
      arr[i] = parseFloat(slider.value);
      M.manualDirty = true;
      setJointAngles(arr);
      label.textContent = arr[i].toFixed(1) + '°';
      uiDirty = true;
    });
    jointRows.push({ slider, label, row });
  }
}
function syncSlidersFromAngles() {
  for (let i = 0; i < 6; i++) {
    const v = Math.round(M.angles[i] * 2) / 2;
    jointRows[i].slider.value = v;
    jointRows[i].label.textContent = M.angles[i].toFixed(1) + '°';
  }
}

// 状态面板缓存
const uiCache = {};
function setText(el, txt, key) {
  if (uiCache[key] !== txt) { uiCache[key] = txt; el.textContent = txt; }
}
function setClass(el, cls, on, key) {
  const k = key + ':' + cls;
  if (uiCache[k] !== on) { uiCache[k] = on; el.classList.toggle(cls, on); }
}

function syncUI(force = false) {
  if (force) uiDirty = true;

  // 状态标签
  let st;
  if (M.estop) st = ['alarm', '急停'];
  else if (M.mode === 'manual') st = ['manual', '手动模式'];
  else if (M.tween) st = ['reset', '回零中'];
  else if (M.running) st = ['run', '运行中'];
  else if (M.started) st = ['pause', '已暂停'];
  else st = ['idle', '待机'];
  const pill = $('statePill');
  if (uiCache.pill !== st[1]) {
    uiCache.pill = st[1];
    pill.textContent = st[1];
    pill.className = 'pill ' + st[0];
  }

  // 步骤高亮
  if (uiCache.step !== M.step) {
    uiCache.step = M.step;
    stepItems.forEach((li, i) => {
      li.classList.toggle('active', i === M.step);
      li.classList.toggle('done', i < M.step);
    });
  }

  // IO 灯
  const sensor = sensorTriggered();
  const ioState = {
    belt: M.beltOn,
    sensor,
    robot: robotIsMoving(),
    grip: M.gripper > 0.88,
    estop: M.estop,
    enable: !M.estop,
  };
  for (const d of IO_DEFS) {
    const on = !!ioState[d.key];
    const k = 'io:' + d.key;
    if (uiCache[k] !== on) {
      uiCache[k] = on;
      ioEls[d.key].classList.toggle('on', on);
    }
  }

  // 计数 & 时间
  setText($('countVal'), String(M.count).padStart(3, '0'), 'count');
  const rt = M.runtime;
  const mm = Math.floor(rt / 60), ss = Math.floor(rt % 60), tt = Math.floor((rt * 10) % 10);
  setText($('runtimeVal'), String(mm).padStart(2, '0') + ':' + String(ss).padStart(2, '0') + '.' + tt, 'runtime');

  // 按钮 / 控件状态
  const inManual = M.mode === 'manual';
  setClass($('btnPause'), 'on', M.started && !M.running && !M.estop && !inManual, 'btnPauseOn');
  setClass($('btnEstop'), 'on', M.estop, 'estopOn');
  setText($('estopLabel'), M.estop ? '急停中 · 点击解除' : '急 停', 'estopLabel');
  const modePill = $('modePill');
  if (uiCache.modePill !== M.mode) {
    uiCache.modePill = M.mode;
    modePill.textContent = inManual ? '手动' : '自动';
    modePill.className = 'pill ' + (inManual ? 'manual' : 'idle');
    document.querySelectorAll('#modeSeg button').forEach((b) => b.classList.toggle('on', b.dataset.mode === M.mode));
    $('manualBlock').classList.toggle('off', !inManual);
    $('manualHint').textContent = inManual ? '拖动滑杆实时调整关节' : '切换到手动后可拖动';
    document.body.classList.toggle('manual-mode', inManual);
  }
  const sliderDisabled = !inManual || M.estop || !!M.tween;
  if (uiCache.sliderDisabled !== sliderDisabled) {
    uiCache.sliderDisabled = sliderDisabled;
    for (const jr of jointRows) jr.slider.disabled = sliderDisabled;
  }
  if (uiCache.single !== M.single) {
    uiCache.single = M.single;
    $('chkSingle').checked = M.single;
  }
  setText($('speedVal'), M.speed.toFixed(1) + '×', 'speedVal');
  if (uiCache.speedInput !== M.speed) {
    uiCache.speedInput = M.speed;
    $('rngSpeed').value = M.speed;
  }
  if (inManual) {
    for (let i = 0; i < 6; i++) {
      const lbl = M.angles[i].toFixed(1) + '°';
      if (jointRows[i].label.textContent !== lbl) jointRows[i].label.textContent = lbl;
      if (document.activeElement !== jointRows[i].slider) {
        const v = Math.round(M.angles[i] * 2) / 2;
        if (parseFloat(jointRows[i].slider.value) !== v) jointRows[i].slider.value = v;
      }
    }
  }

  // 3D 操作台：状态灯 / 旋钮 / 急停按下 / 屏幕报警闪烁
  if (HMI.panelLedMat) HMI.panelLedMat.color.setHex(M.estop ? 0xd1352b : M.running ? 0x35d47f : M.started ? 0xe0a52a : 0x2c6e46);
  if (HMI.knob && uiCache.knobMode !== M.mode) {
    uiCache.knobMode = M.mode;
    HMI.knob.rotation.z = M.mode === 'manual' ? -0.7 : 0.7;
  }
  if (HMI.estopCap && uiCache.estopCap !== M.estop) {
    uiCache.estopCap = M.estop;
    HMI.estopCap.position.z = M.estop ? -0.009 : 0;
  }
  if (M.estop) {
    const ph = Math.floor(performance.now() / 450) % 2;
    if (ph !== HMI.alarmPhase) { HMI.alarmPhase = ph; uiDirty = true; }
  } else if (HMI.alarmPhase !== 0) {
    HMI.alarmPhase = 0; uiDirty = true;
  }
  if (uiDirty) {
    uiDirty = false;
    drawHMI();
  }
}

let toastTimer = 0;
function showToast(text) {
  const el = $('toast');
  el.textContent = text;
  el.classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove('show'), 2300);
}

/* ---- 3D 屏幕上按钮 / 操作台实体按钮：射线拾取点击 ---- */
const raycaster = new Raycaster();
const _ndc = new Vector2();
function pickHMI(ev) {
  const rect = canvas.getBoundingClientRect();
  _ndc.set(((ev.clientX - rect.left) / rect.width) * 2 - 1, -((ev.clientY - rect.top) / rect.height) * 2 + 1);
  raycaster.setFromCamera(_ndc, camera);
  const hits = raycaster.intersectObjects(HMI.interactive, true);
  if (!hits.length) return null;
  const hit = hits[0];
  let o = hit.object, action = null;
  while (o && !action) { action = (o.userData && o.userData.action) || null; o = o.parent; }
  if (!action) return null;
  if (action === 'screen') {
    if (!hit.uv) return { action: null, hover: null, onScreen: true };
    const px = hit.uv.x * hmiCanvas.width, py = (1 - hit.uv.y) * hmiCanvas.height;
    for (const id of ['start', 'stop', 'reset']) {
      const b = HMI.btn[id];
      if (b && px >= b.x && px <= b.x + b.w && py >= b.y && py <= b.y + b.h) return { action: 'scr-' + id, hover: id, onScreen: true };
    }
    return { action: null, hover: null, onScreen: true };
  }
  let hover = null;
  if (action === 'start') hover = 'start';
  else if (action === 'stop') hover = 'stop';
  return { action, hover, onScreen: false };
}
function triggerHMI(action) {
  if (!action) return;
  if (action === 'start' || action === 'scr-start') onStart();
  else if (action === 'stop' || action === 'scr-stop') onStop();
  else if (action === 'reset' || action === 'scr-reset') resetAll();
  else if (action === 'mode') setMode(M.mode === 'auto' ? 'manual' : 'auto');
  else if (action === 'estop') toggleEstop();
  uiDirty = true;
}
let hmiDown = null;
canvas.addEventListener('pointerdown', (ev) => {
  if (ev.button !== 0) return;
  const hit = pickHMI(ev);
  if (!hit || (!hit.action && !hit.onScreen)) return;
  ev.stopPropagation();
  ev.preventDefault();
  hmiDown = { x: ev.clientX, y: ev.clientY, action: hit.action };
  controls.enabled = false;
}, { capture: true });
canvas.addEventListener('pointermove', (ev) => {
  if (hmiDown) return;
  const hit = pickHMI(ev);
  const hover = hit ? hit.hover : null;
  if (hover !== HMI.hover) { HMI.hover = hover; uiDirty = true; }
  canvas.style.cursor = hit && (hit.action || hit.onScreen) ? 'pointer' : 'grab';
});
function hmiPointerEnd(ev, fire) {
  if (!hmiDown) return;
  const info = hmiDown; hmiDown = null;
  controls.enabled = true;
  const moved = Math.hypot(ev.clientX - info.x, ev.clientY - info.y);
  if (fire && !moved && info.action) triggerHMI(info.action);
}
canvas.addEventListener('pointerup', (ev) => hmiPointerEnd(ev, true), { capture: true });
canvas.addEventListener('pointercancel', (ev) => hmiPointerEnd(ev, false), { capture: true });
canvas.addEventListener('pointerleave', () => { if (HMI.hover) { HMI.hover = null; uiDirty = true; } });

// 按钮事件
$('btnStart').addEventListener('click', onStart);
$('btnPause').addEventListener('click', onPause);
$('btnReset').addEventListener('click', resetAll);
$('btnEstop').addEventListener('click', toggleEstop);
$('chkSingle').addEventListener('change', (e) => {
  M.single = e.target.checked;
  showToast(M.single ? '单步模式：每按一次“启动”执行一步' : '连续模式：循环自动运行');
});
$('rngSpeed').addEventListener('input', (e) => {
  M.speed = parseFloat(e.target.value);
  uiDirty = true;
});
document.querySelectorAll('#modeSeg button').forEach((b) => {
  b.addEventListener('click', () => setMode(b.dataset.mode));
});

/* =====================================================================
   9. 视觉同步 & 主循环
   ===================================================================== */
const _q = new Quaternion();
function updateVisuals() {
  // 手爪开合
  applyGripper();

  // 皮带纹理滚动（+Z 方向送料）
  beltTex.offset.y = (M.beltScroll * 6 / 0.94) % 1;

  // 传感器 LED
  if (sensorLedMat) sensorLedMat.color.setHex(sensorTriggered() ? 0xff3b30 : 0x3a1412);

  // 工件位置
  if (M.part) {
    if (M.part.state === 'belt') {
      M.part.mesh.position.set(CV.x, BELT_TOP + H / 2, M.part.z);
      M.part.mesh.quaternion.identity();
    } else if (M.part.state === 'held') {
      getTcpWorld(M.part.mesh.position);
      robot.updateMatrixWorld(true);
      RJ.j6.getWorldQuaternion(_q);
      M.part.mesh.quaternion.copy(_q);
    }
  }
}

let lastT = performance.now() / 1000;
let frameCount = 0;
function frame() {
  const now = performance.now() / 1000;
  const dtReal = Math.min(Math.max(now - lastT, 0), 0.1);
  lastT = now;

  if (!TEST) {
    updateMachine(dtReal);
    updateVisuals();
    controls.update();
    syncUI();
    composer.render();
    watchFrameTime(dtReal, now);
  } else {
    updateVisuals();
    controls.update();
    syncUI();
  }

  if (++frameCount === 3) {
    document.getElementById('loader').classList.add('done');
    window.__ready = true;
  }
  requestAnimationFrame(frame);
}

/* ---- 初始化 ---- */
resetAll(true);           // 静默复位：阶段进到“待机”，计数 / 时间清零
syncSlidersFromAngles();
syncUI(true);
window.__app = {
  CONFIG, M, POCKETS, HOME_POSE, PICK_POSE, PICK_ABOVE_POSE,
  solveIK, setJointAngles, resetAll, setMode, onStart, onPause, onStop, toggleEstop, triggerHMI, HMI, camera, controls, scene, renderer, RJ,
  // 调试 / 自动化测试用：按固定步长推进仿真并立刻渲染一帧
  advance(seconds, dt = 1 / 60) {
    let t = 0;
    while (t < seconds - 1e-9) {
      const d = Math.min(dt, seconds - t);
      updateMachine(d);
      updateVisuals();
      t += d;
    }
    controls.update();
    syncUI();
  },
  renderNow() {
    updateVisuals();
    controls.update();
    syncUI();
    composer.render();
  },
};
requestAnimationFrame(frame);

})();
