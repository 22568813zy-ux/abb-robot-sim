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
  RepeatWrapping, HemisphereLight, DirectionalLight, Fog, MathUtils, EffectComposer, RenderPass,
  GTAOPass, UnrealBloomPass, OutputPass, RoomEnvironment, RoundedBoxGeometry, OrbitControls,
  HalfFloatType, WebGLRenderTarget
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
    centerX: 0.36, centerZ: 0.10,
    floorY: 0.872,                // 料位底面高度（= 料盘底板顶面）
    cols: [0.292, 0.428],         // 2 列料位 X（相对机器人底座，向前方伸出）
    rows: [0.2575, 0.1525, 0.0475, -0.0575], // 4 排料位 Z
    // 码放顺序：[列, 排]；默认从前往后、从左到右
    order: [[0, 0], [1, 0], [0, 1], [1, 1], [0, 2], [1, 2], [0, 3], [1, 3]],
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

// 绿色 PVC 传送带
const beltTex = makeCanvasTex(256, 256, (g, w, h) => {
  g.fillStyle = '#147f49'; g.fillRect(0, 0, w, h);
  const r = rng(31);
  for (let i = 0; i < 2600; i++) {
    const dark = r() > 0.5;
    g.fillStyle = dark ? 'rgba(6,60,33,0.10)' : 'rgba(120,230,170,0.06)';
    g.fillRect(r() * w, r() * h, 1 + r() * 2, 1 + r() * 2);
  }
  // 织物纹理：细横线
  g.strokeStyle = 'rgba(0,40,20,0.08)'; g.lineWidth = 1;
  for (let y = 4; y < h; y += 7) { g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); }
  // 人字纹（便于观察皮带运动方向）
  g.strokeStyle = 'rgba(5,58,32,0.5)'; g.lineWidth = 9; g.lineJoin = 'miter';
  for (let k = -128; k < 300; k += 128) {
    g.beginPath(); g.moveTo(-12, k + 10); g.lineTo(128, k + 78); g.lineTo(268, k + 10); g.stroke();
  }
  // 两侧边线
  g.fillStyle = 'rgba(4,50,28,0.35)'; g.fillRect(0, 0, 5, h); g.fillRect(w - 5, 0, 5, h);
}, { repeat: [1, 6] });

// 机器人大臂上的 ABB / IRB 1200 字样（丝印）
const abbDecalTex = makeCanvasTex(512, 256, (g) => {
  g.clearRect(0, 0, 512, 256);
  g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillStyle = '#e2231a';
  g.font = '900 150px "Arial Black", Arial, sans-serif';
  g.fillText('ABB', 256, 98);
  g.fillStyle = '#5b6068';
  g.font = '700 46px Arial, sans-serif';
  g.fillText('IRB 1200', 256, 204);
});
abbDecalTex.anisotropy = 8;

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
  steel: new MeshStandardMaterial({ color: 0xc6ccd3, roughness: 0.26, metalness: 0.82, envMapIntensity: 1.6 }),
  stainless: new MeshStandardMaterial({ color: 0xffffff, roughness: 0.36, metalness: 0.6, map: brushedTex(2.4, 1.4, 'd9dde2'), envMapIntensity: 1.45 }),
  stainlessFine: new MeshStandardMaterial({ color: 0xffffff, roughness: 0.34, metalness: 0.68, map: brushedTex(1.2, 1.2, 'e0e4e8'), envMapIntensity: 1.55 }),
  trayBase: new MeshStandardMaterial({ color: 0x2e353d, roughness: 0.44, metalness: 0.55, envMapIntensity: 1.1 }),
  dark: new MeshStandardMaterial({ color: 0x24272c, roughness: 0.52, metalness: 0.35 }),
  black: new MeshStandardMaterial({ color: 0x131518, roughness: 0.68, metalness: 0.1 }),
  rubber: new MeshStandardMaterial({ color: 0x0d0e10, roughness: 0.92, metalness: 0.0 }),
  conduit: new MeshStandardMaterial({ color: 0xffffff, map: conduitTex, roughness: 0.58, metalness: 0.15 }),
  greenCable: new MeshStandardMaterial({ color: 0x2aa851, roughness: 0.5, metalness: 0.05 }),
  blueFitting: new MeshStandardMaterial({ color: 0x2f6fd0, roughness: 0.4, metalness: 0.3 }),
  yellowLine: new MeshStandardMaterial({ color: 0xe3b224, roughness: 0.78, metalness: 0.0 }),
  amber: new MeshStandardMaterial({ color: 0xf2a412, roughness: 0.3, metalness: 0.45, envMapIntensity: 1.1 }),
  beltSide: new MeshStandardMaterial({ color: 0x0f5f38, roughness: 0.7, metalness: 0.0 }),
  beltTop: new MeshStandardMaterial({ color: 0xffffff, map: beltTex, roughness: 0.62, metalness: 0.0, envMapIntensity: 0.55 }),
  consoleBody: new MeshStandardMaterial({ color: 0xd9dde1, roughness: 0.45, metalness: 0.25 }),
  floor: new MeshStandardMaterial({ color: 0xffffff, map: floorTex, roughness: 0.93, metalness: 0.0, envMapIntensity: 0.22 }),
  decal: new MeshBasicMaterial({ map: abbDecalTex, transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  hmiScreen: new MeshBasicMaterial({ map: hmiTex, toneMapped: false }),
  greenBtn: new MeshStandardMaterial({ color: 0x1fae4f, emissive: 0x0c5c26, emissiveIntensity: 0.9, roughness: 0.35, metalness: 0.1 }),
  redBtn: new MeshStandardMaterial({ color: 0xd2342c, emissive: 0x5e0f0b, emissiveIntensity: 0.8, roughness: 0.38, metalness: 0.1 }),
  estopRed: new MeshStandardMaterial({ color: 0xe02b2b, roughness: 0.35, metalness: 0.1 }),
  estopYellow: new MeshStandardMaterial({ color: 0xf2c21f, roughness: 0.5, metalness: 0.05 }),
  sensorBody: new MeshStandardMaterial({ color: 0x1a1c20, roughness: 0.5, metalness: 0.3 }),
  reflector: new MeshStandardMaterial({ color: 0xf2f4f6, roughness: 0.25, metalness: 0.1, emissive: 0x333333, emissiveIntensity: 0.4 }),
  ringLight: new MeshStandardMaterial({ color: 0xf0f3f6, emissive: 0xbfd4e8, emissiveIntensity: 0.35, roughness: 0.4 }),
};

/* =====================================================================
   4. 几何辅助
   ===================================================================== */
const extGeoCache = new Map();
function extrusionShape(s = 0.02) {
  // 40×40 铝型材断面：四边各一个 T 型槽
  const a = s, m = 0.0045, c = 0.0085, d1 = 0.0035, d2 = 0.008;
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

// ---------- 铝型材台架 ----------
{
  const g = new Group(); g.name = 'bench'; world.add(g);
  const TW = CONFIG.table.width, TD = CONFIG.table.depth, TY = TABLE_Y;
  // 台面：拉丝不锈钢板（0.72 → 0.76）
  box(g, TW - 0.02, 0.04, TD - 0.02, MAT.stainless, 0, TY - 0.02, 0);
  // 上层横梁（40×40 型材，0.68 → 0.72）
  const rx = TW / 2 - 0.02, rz = TD / 2 - 0.02;
  addExtrusion(g, TW - 0.04, 0, 0.70, rz, 'x');
  addExtrusion(g, TW - 0.04, 0, 0.70, -rz, 'x');
  addExtrusion(g, TD - 0.04, rx, 0.70, 0, 'z');
  addExtrusion(g, TD - 0.04, -rx, 0.70, 0, 'z');
  // 下层横梁（0.18 → 0.22）
  addExtrusion(g, TW - 0.04, 0, 0.20, rz, 'x');
  addExtrusion(g, TW - 0.04, 0, 0.20, -rz, 'x');
  addExtrusion(g, TD - 0.04, rx, 0.20, 0, 'z');
  addExtrusion(g, TD - 0.04, -rx, 0.20, 0, 'z');
  // 四条立柱（0.018 → 0.682）+ 地脚
  const legPos = [[-rx, -rz], [rx, -rz], [-rx, rz], [rx, rz]];
  for (const [lx, lz] of legPos) {
    addExtrusion(g, 0.664, lx, 0.35, lz, 'y');
    cyl(g, 0.026, 0.03, 0.018, MAT.rubber, lx, 0.009, lz, { seg: 20 });
  }
  // 下层置物板
  const shelf = box(g, TW - 0.10, 0.018, TD - 0.10, MAT.whiteMatte, 0, 0.229, 0);
  shelf.castShadow = false;
  // 台面四角沉头螺栓
  for (const [bx, bz] of [[-rx + 0.06, -rz + 0.06], [rx - 0.06, -rz + 0.06], [-rx + 0.06, rz - 0.06], [rx - 0.06, rz - 0.06]]) {
    cyl(g, 0.012, 0.012, 0.004, MAT.steel, bx, TY + 0.002, bz, { seg: 16 });
  }
}

// ---------- 机器人安装垫块 ----------
{
  const g = new Group(); world.add(g);
  box(g, 0.28, R.pedestalH, 0.28, MAT.alu, R.x, TABLE_Y + R.pedestalH / 2, R.z);
  for (const [bx, bz] of [[-0.105, -0.105], [0.105, -0.105], [-0.105, 0.105], [0.105, 0.105]]) {
    cyl(g, 0.011, 0.011, 0.012, MAT.steel, R.x + bx, ROBOT_Y + 0.004, R.z + bz, { seg: 6 });
  }
}

// ---------- 左侧绿色传送带 ----------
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
  // 侧梁顶部挡边
  box(g, 0.018, 0.012, half * 2, MAT.aluBright, cx - 0.15, 0.881, 0);
  box(g, 0.018, 0.012, half * 2, MAT.aluBright, cx + 0.15, 0.881, 0);
  // 两端滚筒
  for (const ez of [-half + 0.035, half - 0.035]) {
    cyl(g, 0.025, 0.025, 0.29, MAT.steel, cx, 0.853, ez, { axis: 'x', seg: 24 });
  }
  // 皮带（顶面 0.878）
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

  // 后上方：视觉相机立柱（铝型材 + 相机 + 环形光源 + 绿色线缆）
  const postX = -0.66, postZ = -0.44;
  addExtrusion(g, 0.84, postX, TABLE_Y + 0.42, postZ, 'y', 0.04);
  box(g, 0.05, 0.008, 0.05, MAT.aluBright, postX, TABLE_Y + 0.004, postZ);
  addExtrusion(g, 0.24, postX + 0.12, 1.56, postZ, 'x', 0.04);
  // 相机（垂直向下）
  const camX = CV.x, camY = 1.50;
  cyl(g, 0.034, 0.034, 0.09, MAT.dark, camX, camY, postZ, { seg: 28 });
  cyl(g, 0.022, 0.024, 0.028, MAT.black, camX, camY - 0.058, postZ, { seg: 24 });
  cyl(g, 0.016, 0.016, 0.006, MAT.aluBright, camX, camY - 0.075, postZ, { seg: 24 });
  const ring = new Mesh(new TorusGeometry(0.042, 0.0055, 10, 36), MAT.ringLight);
  ring.rotation.x = Math.PI / 2; ring.position.set(camX, camY - 0.072, postZ); ring.castShadow = true;
  g.add(ring);
  // 相机与横梁的连接件
  box(g, 0.05, 0.03, 0.05, MAT.aluBright, camX, camY + 0.048, postZ);
  // 绿色线缆：从相机顶部绕到立柱
  tube(g, [
    [camX, camY + 0.055, postZ], [camX - 0.03, camY + 0.115, postZ - 0.005],
    [postX + 0.13, 1.63, postZ], [postX + 0.045, 1.56, postZ], [postX, 1.50, postZ + 0.01],
  ], 0.0055, MAT.greenCable, 30, 8);
  // 立柱上一个小接线盒
  box(g, 0.045, 0.07, 0.028, MAT.dark, postX + 0.01, 1.40, postZ + 0.03);
}

// ---------- 机器人本体（白色 ABB 六轴） ----------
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

  // joint1（绕 Y 轴回转）
  const j1 = new Group(); j1.name = 'joint1'; robot.add(j1);
  cyl(j1, 0.122, 0.122, 0.012, MAT.black, 0, 0.138, 0, { seg: 48 });
  cyl(j1, 0.12, 0.12, 0.05, MAT.white, 0, 0.168, 0, { seg: 48 });
  rbox(j1, 0.24, 0.25, 0.21, 0.055, MAT.white, 0, 0.26, -0.005);
  box(j1, 0.09, 0.05, 0.03, MAT.dark, 0, 0.21, -0.118);

  // joint2（绕 X 轴俯仰，肩部）
  const j2 = new Group(); j2.name = 'joint2'; j2.position.set(0, R.shoulderY, 0); j1.add(j2);
  cyl(j2, 0.095, 0.095, 0.225, MAT.white, 0, 0, 0, { axis: 'x', seg: 48 });
  cyl(j2, 0.078, 0.078, 0.016, MAT.dark, 0.118, 0, 0, { axis: 'x', seg: 40 });
  cyl(j2, 0.078, 0.078, 0.016, MAT.dark, -0.118, 0, 0, { axis: 'x', seg: 40 });
  cyl(j2, 0.027, 0.027, 0.02, MAT.steel, 0.128, 0, 0, { axis: 'x', seg: 24 });
  cyl(j2, 0.027, 0.027, 0.02, MAT.steel, -0.128, 0, 0, { axis: 'x', seg: 24 });
  // 大臂
  rbox(j2, 0.135, 0.50, 0.15, 0.032, MAT.white, 0, 0.225, 0);
  // ABB / IRB 1200 丝印
  const decal = new Mesh(new PlaneGeometry(0.085, 0.0425), MAT.decal);
  decal.position.set(0, 0.27, 0.0756);
  decal.userData.noAO = true;
  j2.add(decal);
  // 背面黑色波纹线缆管
  tube(j2, [
    [0, -0.06, -0.118], [0, 0.04, -0.142], [0, 0.22, -0.122], [0, 0.39, -0.10], [0, 0.46, -0.086],
  ], 0.018, MAT.conduit, 40, 12);
  box(j2, 0.05, 0.04, 0.03, MAT.dark, 0, 0.44, -0.085);

  // joint3（绕 X 轴俯仰，肘部）
  const j3 = new Group(); j3.name = 'joint3'; j3.position.set(0, R.L1, 0); j2.add(j3);
  cyl(j3, 0.082, 0.082, 0.19, MAT.white, 0, 0, 0, { axis: 'x', seg: 48 });
  cyl(j3, 0.066, 0.066, 0.014, MAT.dark, 0.10, 0, 0, { axis: 'x', seg: 40 });
  cyl(j3, 0.066, 0.066, 0.014, MAT.dark, -0.10, 0, 0, { axis: 'x', seg: 40 });
  cyl(j3, 0.02, 0.02, 0.018, MAT.steel, 0.11, 0, 0, { axis: 'x', seg: 20 });
  cyl(j3, 0.02, 0.02, 0.018, MAT.steel, -0.11, 0, 0, { axis: 'x', seg: 20 });
  // 小臂
  rbox(j3, 0.115, 0.42, 0.125, 0.03, MAT.white, 0, 0.175, 0);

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

// ---------- 右侧：料盘平台 + 8 工位料盘 ----------
{
  const g = new Group(); g.name = 'tray'; world.add(g);
  const tx = CONFIG.tray.centerX, tz = CONFIG.tray.centerZ;
  // 平台支腿（40×40 型材 0.08 高）
  for (const sx of [-0.14, 0.14]) for (const sz of [-0.21, 0.21]) {
    addExtrusion(g, 0.08, tx + sx, TABLE_Y + 0.04, tz + sz, 'y', 0.04);
  }
  // 平台板（顶 0.86）
  box(g, 0.36, 0.02, 0.50, MAT.stainless, tx, 0.85, tz);
  // 料盘底板（0.86 → 0.872）
  box(g, 0.288, 0.012, 0.436, MAT.trayBase, tx, 0.866, tz);
  // 分隔筋（高 0.018，顶 0.890）
  const ribY = CONFIG.tray.floorY + 0.009;
  box(g, 0.014, 0.018, 0.436, MAT.aluBright, tx - 0.137, ribY, tz);
  box(g, 0.014, 0.018, 0.436, MAT.aluBright, tx + 0.137, ribY, tz);
  box(g, 0.012, 0.018, 0.408, MAT.aluBright, tx, ribY, tz);
  box(g, 0.288, 0.018, 0.014, MAT.aluBright, tx, ribY, tz - 0.211);
  box(g, 0.288, 0.018, 0.014, MAT.aluBright, tx, ribY, tz + 0.211);
  for (const dz of [-0.105, 0, 0.105]) {
    box(g, 0.262, 0.018, 0.012, MAT.aluBright, tx, ribY, tz + dz);
  }
}

// ---------- 右后：工件台（倾斜展示板 + 六角/圆盘工件） ----------
{
  const g = new Group(); g.name = 'worktable'; world.add(g);
  const wx = 0.86, wz = -0.28;
  for (const sx of [-0.11, 0.11]) for (const sz of [-0.12, 0.12]) {
    addExtrusion(g, 0.08, wx + sx, TABLE_Y + 0.04, wz + sz, 'y', 0.03);
  }
  box(g, 0.28, 0.02, 0.32, MAT.alu, wx, 0.85, wz);
  // 倾斜铝板（带孔）
  const pg = new Group();
  pg.position.set(wx, 0.878, wz);
  pg.rotation.set(0.32, 0.10, 0);
  g.add(pg);
  const pw = 0.245, pd = 0.265;
  const sh = new Shape();
  sh.moveTo(-pw / 2, -pd / 2); sh.lineTo(pw / 2, -pd / 2); sh.lineTo(pw / 2, pd / 2); sh.lineTo(-pw / 2, pd / 2); sh.closePath();
  const hole = (x, y, r) => { const p = new Path(); p.absarc(x, y, r, 0, Math.PI * 2, true); return p; };
  sh.holes.push(hole(-0.06, 0.055, 0.03), hole(0.06, 0.055, 0.03), hole(0.0, -0.05, 0.036));
  const plateGeo = new ExtrudeGeometry(sh, { depth: 0.012, bevelEnabled: false, curveSegments: 24 });
  plateGeo.rotateX(-Math.PI / 2);
  plateGeo.translate(0, -0.006, 0);
  const plate = new Mesh(plateGeo, MAT.aluBright);
  plate.castShadow = true; plate.receiveShadow = true;
  pg.add(plate);
  // 板上的零件：两个六角铝件 + 一个圆盘
  const hex1 = cyl(pg, 0.028, 0.028, 0.024, MAT.aluBright, -0.06, 0.018, 0.075, { seg: 6 });
  hex1.rotation.y = 0.3;
  const hex2 = cyl(pg, 0.028, 0.028, 0.024, MAT.aluBright, 0.06, 0.018, 0.075, { seg: 6 });
  hex2.rotation.y = -0.2;
  cyl(pg, 0.034, 0.034, 0.02, MAT.steel, 0.0, 0.016, -0.085, { seg: 36 });
  // 倾斜板后支撑
  box(g, 0.22, 0.055, 0.03, MAT.alu, wx, 0.888, wz - 0.13);
}

// ---------- 右前：触摸屏操作台（台面上的倾斜控制盒） ----------
const HMI = {};
{
  const g = new Group(); g.name = 'hmi';
  g.position.set(0.82, TABLE_Y, 0.41);
  g.rotation.y = -0.50;
  world.add(g);
  // 底板与立柱
  box(g, 0.34, 0.012, 0.24, MAT.alu, 0, 0.006, -0.02);
  addExtrusion(g, 0.25, -0.12, 0.135, -0.07, 'y', 0.03);
  addExtrusion(g, 0.25, 0.12, 0.135, -0.07, 'y', 0.03);
  box(g, 0.27, 0.024, 0.03, MAT.alu, 0, 0.24, -0.07);

  // 倾斜操作面板
  const panel = new Group();
  panel.position.set(0, 0.345, 0.03);
  panel.rotation.x = -0.52;
  g.add(panel);
  HMI.panel = panel;

  // 外壳
  const body = new Mesh(new RoundedBoxGeometry(0.46, 0.30, 0.04, 4, 0.012), MAT.consoleBody);
  body.castShadow = true; body.receiveShadow = true;
  panel.add(body);
  // 屏幕黑边框 + 屏幕
  box(panel, 0.30, 0.21, 0.008, MAT.black, -0.07, 0, 0.0225);
  const screen = new Mesh(new PlaneGeometry(0.278, 0.185), MAT.hmiScreen);
  screen.position.set(-0.07, 0, 0.0272);
  screen.userData.noAO = true;
  panel.add(screen);
  HMI.screen = screen;

  // 右侧按钮列：绿(启动) 红(停止) 黑色旋钮 红色急停蘑菇头
  const bx = 0.168;
  const btnRing = (y) => cyl(panel, 0.022, 0.022, 0.006, MAT.dark, bx, y, 0.022, { axis: 'z', seg: 24 });
  btnRing(0.098);
  cyl(panel, 0.017, 0.017, 0.014, MAT.greenBtn, bx, 0.098, 0.03, { axis: 'z', seg: 24 });
  btnRing(0.052);
  cyl(panel, 0.017, 0.017, 0.014, MAT.redBtn, bx, 0.052, 0.03, { axis: 'z', seg: 24 });
  btnRing(0.006);
  const knob = cyl(panel, 0.012, 0.014, 0.02, MAT.black, bx, 0.006, 0.032, { axis: 'z', seg: 20 });
  knob.rotation.z = 0.6;
  // 急停
  cyl(panel, 0.03, 0.03, 0.008, MAT.estopYellow, bx, -0.062, 0.023, { axis: 'z', seg: 28 });
  cyl(panel, 0.021, 0.024, 0.016, MAT.estopRed, bx, -0.062, 0.033, { axis: 'z', seg: 28 });
  const mTop = new Mesh(new SphereGeometry(0.021, 20, 12, 0, Math.PI * 2, 0, Math.PI / 2), MAT.estopRed);
  mTop.rotation.x = Math.PI / 2; mTop.position.set(bx, -0.062, 0.041); mTop.castShadow = true;
  panel.add(mTop);
  // 屏幕下方的小指示灯
  HMI.panelLedMat = new MeshBasicMaterial({ color: 0x2c6e46 });
  const pled = new Mesh(new SphereGeometry(0.006, 12, 10), HMI.panelLedMat);
  pled.position.set(-0.2, -0.128, 0.023);
  panel.add(pled);
}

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

/* =====================================================================
   7. 3D 触摸屏画面（装饰 + 同步部分状态）
   ===================================================================== */
function drawHMI() {
  const g = hmiCanvas.getContext('2d');
  const w = 660, h = 440;
  // 背景
  g.fillStyle = '#e9eef3'; g.fillRect(0, 0, w, h);
  // 顶栏
  g.fillStyle = '#1d5fae'; g.fillRect(0, 0, w, 58);
  g.fillStyle = '#ffffff';
  g.textBaseline = 'middle'; g.textAlign = 'left';
  g.font = '700 27px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('ABB 机器人实训台', 20, 30);
  g.textAlign = 'right';
  g.font = '600 18px Arial, sans-serif';
  g.fillStyle = '#cfe2ff';
  g.fillText(M.mode === 'manual' ? '手动 MANUAL' : '自动 AUTO', w - 18, 30);
  // 左侧：当前步序列表
  g.fillStyle = '#ffffff'; g.fillRect(14, 72, 372, 352);
  g.strokeStyle = '#cdd7e2'; g.lineWidth = 2; g.strokeRect(14, 72, 372, 352);
  g.fillStyle = '#5a6b7d'; g.font = '600 16px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('流程步序', 30, 96);
  for (let i = 0; i < STEP_NAMES.length; i++) {
    const y = 124 + i * 29;
    const active = i === M.step;
    if (active) {
      g.fillStyle = '#dcecff'; g.fillRect(24, y - 13, 352, 25);
      g.fillStyle = '#1d5fae'; g.fillRect(24, y - 13, 5, 25);
    }
    g.textAlign = 'left';
    g.fillStyle = active ? '#123e73' : '#7c8a99';
    g.font = (active ? '700 ' : '500 ') + '17px "Microsoft YaHei", Arial, sans-serif';
    g.fillText(String(i + 1).padStart(2, '0'), 38, y);
    g.fillText(STEP_NAMES[i], 78, y);
    if (active) {
      g.textAlign = 'right'; g.fillStyle = '#1d5fae'; g.font = '700 13px Arial, sans-serif';
      g.fillText(STEP_TAGS[i], 366, y);
    }
  }
  // 右侧：状态与按钮
  const rx = 400, rw = 246;
  g.textAlign = 'left';
  const card = (y, hh, label, value, vcolor) => {
    g.fillStyle = '#ffffff'; g.fillRect(rx, y, rw, hh);
    g.strokeStyle = '#cdd7e2'; g.lineWidth = 2; g.strokeRect(rx, y, rw, hh);
    g.fillStyle = '#7c8a99'; g.font = '500 14px "Microsoft YaHei", Arial, sans-serif';
    g.fillText(label, rx + 12, y + 20);
    g.fillStyle = vcolor; g.font = '700 22px "Microsoft YaHei", Arial, sans-serif';
    g.fillText(value, rx + 12, y + 46);
  };
  const stateText = M.estop ? '急停' : M.mode === 'manual' ? '手动' : M.running ? '运行中' : (M.started ? '已暂停' : '待机');
  const stateColor = M.estop ? '#d1352b' : M.running ? '#1b8d4f' : M.started ? '#c07f13' : '#55677a';
  card(72, 62, '运行状态', stateText, stateColor);
  card(142, 62, '抓取计数', String(M.count).padStart(3, '0') + ' 件', '#1d5fae');
  card(212, 62, '速度倍率', M.speed.toFixed(1) + '×', '#1d5fae');
  // 按钮块
  const btn = (x, y, bw, bh, bg, txt, fg) => {
    g.fillStyle = bg; g.fillRect(x, y, bw, bh);
    g.fillStyle = fg; g.textAlign = 'center'; g.font = '700 19px "Microsoft YaHei", Arial, sans-serif';
    g.fillText(txt, x + bw / 2, y + bh / 2 + 1);
  };
  btn(rx, 288, 116, 58, M.running ? '#1b8d4f' : '#3aa568', '启动', '#ffffff');
  btn(rx + 130, 288, 116, 58, '#d29a2a', '暂停', '#ffffff');
  btn(rx, 356, 116, 58, '#4a6078', '复位', '#ffffff');
  btn(rx + 130, 356, 116, 58, M.estop ? '#c0271f' : '#c9403a', '急停', '#ffffff');
  // 底部进度条
  g.fillStyle = '#cbd6e2'; g.fillRect(14, 430, w - 28, 4);
  g.fillStyle = '#1d5fae'; g.fillRect(14, 430, (w - 28) * ((M.step + 1) / STEP_NAMES.length), 4);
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
  if (M.estop) st = ['estop', '急停'];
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

  // 3D 面板小灯 & 屏幕
  if (HMI.panelLedMat) HMI.panelLedMat.color.setHex(M.estop ? 0xd1352b : M.running ? 0x35d47f : M.started ? 0xe0a52a : 0x2c6e46);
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
  solveIK, setJointAngles, resetAll, setMode, onStart, onPause, toggleEstop, camera, controls, scene, renderer, RJ,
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
