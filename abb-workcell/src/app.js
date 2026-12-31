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
  MeshBasicMaterial, MeshLambertMaterial, CanvasTexture, PMREMGenerator, ACESFilmicToneMapping, PCFSoftShadowMap, SRGBColorSpace,
  LinearSRGBColorSpace, RepeatWrapping, DoubleSide, FrontSide, BackSide, HemisphereLight, DirectionalLight, RectAreaLight, PointLight, MathUtils, EffectComposer, RenderPass,
  GTAOPass, OutputPass, SMAAPass, RectAreaLightUniformsLib, RoundedBoxGeometry, OrbitControls,
  HalfFloatType, WebGLRenderTarget, InstancedMesh, Matrix4, Raycaster, mergeGeometries
} = LIB;
const lin = (r, g, b) => new Color().setRGB(r, g, b, LinearSRGBColorSpace);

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
    pickZ: 0.314,                  // 到位传感器 / 抓取点 Z
    speed: 0.22,                  // 皮带速度 m/s（受速度滑杆倍率影响）
  },

  workpiece: { radius: 0.028, height: 0.044 },  // 圆形料块半径 28mm；三种料块高度均 44mm

  feeder: {                       // 三筒上料 + 推料气缸（传送带左侧，向 +X 推到皮带中心线）
    x: -0.652,                    // 料筒 / 活塞杆中心线 X
    zs: { round: -0.34, square: -0.20, hex: -0.06 }, // 圆 / 方 / 六边形 三个工位的 Z
    deckTop: 0.895,               // 推料台面板顶面高度
    max: 5,                       // 每个料筒最多叠 5 块
    extend: 0.45, hold: 0.05, retract: 0.4, drop: 0.24, addDrop: 0.38,
  },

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
const FINGER_CLOSED = R_PUCK + 0.014;   // 闭合时手指中心偏移（夹住工件）
const FINGER_OPEN = FINGER_CLOSED + 0.009;
const FINGER_PAD_INNER = 0.014;         // 手指中心 → 内侧橡胶垫表面
const TYPES = ['round', 'square', 'hex'];
const TYPE_CN = { round: '圆形', square: '方形', hex: '六边形' };

const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const clamp01 = (v) => clamp(v, 0, 1);
const ease = (k) => k * k * (3 - 2 * k);
const lerp = (a, b, t) => a + (b - a) * t;
const lerpPose = (a, b, t) => a.map((v, i) => lerp(v, b[i], t));
const poseNear = (a, b, eps = 0.05) => a.every((v, i) => Math.abs(v - b[i]) < eps);

/* ---- 逆运动学：把 TCP 放到 (x,y,z)，工具竖直向下（J4 = 0，J6 补偿腰转） ---- */
function solveIK(x, y, z, j4 = 0, j6 = 0) {
  const dx = x - R.x, dz = z - R.z;
  const j1 = Math.atan2(dx, dz);
  if (arguments.length < 5) j6 = j1 * 180 / Math.PI; // 抵消腰转，保持夹指与料位平行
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
renderer.toneMappingExposure = 0.72;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = PCFSoftShadowMap;
let pixelRatio = Math.min(devicePixelRatio, 2);
renderer.setPixelRatio(pixelRatio);
renderer.setSize(innerWidth, innerHeight, false);

const scene = new Scene();
const camera = new PerspectiveCamera(35.1, innerWidth / innerHeight, 0.05, 120);
scene.background = new Color(0x9a9da0);

// 默认视角与 Blender 整体渲染机位一致（Blender 机位 (1.80,-2.52,1.60) → three (1.80,1.60,2.52)）
const DEFAULT_VIEW = { pos: new Vector3(1.80, 1.60, 2.52), tgt: new Vector3(0.01, 0.94, 0.0) };
camera.position.copy(DEFAULT_VIEW.pos);
const controls = new OrbitControls(camera, canvas);
controls.target.copy(DEFAULT_VIEW.tgt);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.rotateSpeed = 0.82;
controls.zoomSpeed = 0.9;
controls.panSpeed = 0.85;

controls.maxDistance = 6.2;
controls.minPolarAngle = 0.12;
controls.maxPolarAngle = 1.48;
// 环绕整台设备。缩放由房间边界及机台外包围盒共同限制。
controls.minDistance = 1.18;
const viewDirection = new Vector3();
controls.update();
function clampView() {
  controls.target.x = MathUtils.clamp(controls.target.x, -0.85, 0.85);
  controls.target.y = MathUtils.clamp(controls.target.y, 0.35, 1.35);
  controls.target.z = MathUtils.clamp(controls.target.z, -0.45, 0.45);
  const t = controls.target;
  const dir = viewDirection.subVectors(camera.position, t);
  const distance = dir.length();
  dir.normalize();
  const limit = (x, v, lo, hi) => Math.abs(v) < 1e-6 ? Infinity : ((v > 0 ? hi : lo)-x)/v;
  const room = Math.min(limit(t.x,dir.x,-4.68,4.68),limit(t.y,dir.y,.12,3.01),
    limit(t.z,dir.z,-2.48,5.85));
  // 后方辅助台的前缘。
  const auxiliary = dir.x < 0 && dir.z < 0 && t.y < 1.12
    ? Math.max((-2.56-t.x)/dir.x,(-1.35-t.z)/dir.z) : Infinity;
  const maxDistance = t.y+dir.y*auxiliary < 1.12 ? Math.min(auxiliary,room) : room;
  const cell = Math.min(limit(t.x,dir.x,-1.24,1.24),limit(t.y,dir.y,0,1.85),
    limit(t.z,dir.z,-.76,.79 + .87*Math.max(DOORS.L.k,DOORS.R.k)));
  camera.position.copy(t).addScaledVector(dir, MathUtils.clamp(distance,cell,maxDistance));
  camera.lookAt(t);
}
canvas.addEventListener('dblclick', () => {
  camera.position.copy(DEFAULT_VIEW.pos);
  controls.target.copy(DEFAULT_VIEW.tgt);
  controls.update();
});

function fitFov(aspect, base = 35.1, baseAspect = 16 / 9) {
  if (aspect >= baseAspect) return base;
  const h = Math.tan(MathUtils.degToRad(base) / 2) * baseAspect;
  return Math.min(MathUtils.radToDeg(2 * Math.atan(h / aspect)), 75);
}
camera.fov = fitFov(camera.aspect);
camera.updateProjectionMatrix();

/* ---- 环境贴图（自建实训室光棚 → PMREM）：与 Blender 布光一致：顶部柔光箱+条形灯、右后冷白窗光、正面补光 ---- */
{
  const es = new Scene();
  const bm = (r, g, b) => new MeshBasicMaterial({ color: new Color().setRGB(r, g, b, LinearSRGBColorSpace), side: DoubleSide });
  const shell = new Mesh(new BoxGeometry(14, 10, 14), new MeshBasicMaterial({ color: new Color().setRGB(0.27, 0.26, 0.245, LinearSRGBColorSpace), side: BackSide }));
  shell.position.set(0, 0.8, 0); es.add(shell);
  const quad = (w, h, pos, tgt, mat) => {
    const m = new Mesh(new PlaneGeometry(w, h), mat);
    m.position.set(pos[0], pos[1], pos[2]); m.lookAt(tgt[0], tgt[1], tgt[2]); es.add(m); return m;
  };
  quad(3.2, 2.6, [0.35, 2.9, 0.45], [0, 0.75, 0.05], bm(3.45, 3.48, 3.55));          // 顶部大柔光箱
  quad(2.6, 0.18, [0.30, 2.95, 1.05], [0.10, 0.9, 0.35], bm(11.0, 10.5, 9.9));     // 顶部条形灯1
  quad(2.2, 0.15, [-0.55, 2.95, -0.75], [-0.15, 0.9, -0.15], bm(8.8, 9.0, 9.4)); // 顶部条形灯2
  quad(2.4, 1.35, [2.35, 1.85, -2.64], [0.05, 0.88, 0.25], bm(5.6, 6.9, 8.7));   // 右后窗冷日光
  quad(2.6, 2.2, [-2.9, 2.1, 2.8], [0, 0.9, 0], bm(0.85, 0.9, 0.98));             // 正面补光
  quad(1.8, 1.4, [2.7, 1.25, 2.4], [0.35, 0.95, 0], bm(0.8, 0.78, 0.74));        // 右前反光板
  for (const [px, pz] of [[-1.6, 2.4], [0.6, 0.2], [2.8, -1.8], [-1.6, -0.2], [0.6, -2.4]]) {
    quad(0.6, 0.6, [px, 3.02, pz], [px * 0.2, 0, pz * 0.2], bm(4.6, 4.8, 5.1));   // 顶灯盘
  }
  // 竖向窗带和暗面形成机加工金属上的宽窄反光。
  for (const x of [-3.2, 3.2]) {
    quad(1.05, 3.4, [x, 1.15, -0.55], [0, 1, 0], bm(2.6, 2.9, 3.3));
    quad(0.7, 3.0, [x, 1.1, 0.52], [0, 1, 0], bm(0.06, 0.07, 0.09));
  }
  quad(3.8, 0.58, [0, 1.5, -2.75], [0, 1, 0], bm(2.3, 2.55, 2.9));
  quad(4.2, 0.65, [0, 0.35, 2.4], [0, 1, 0], bm(0.08, 0.095, 0.12));
  const pmrem = new PMREMGenerator(renderer);
  pmrem.compileEquirectangularShader();
  const envRT = pmrem.fromScene(es, 0.03);
  scene.environment = envRT.texture;
  scene.environmentIntensity = 0.76;
  pmrem.dispose();
}

/* ---- 实时光源：面光源（反射/高光，对应 Blender 面光）+ 主方向光（柔和阴影） ---- */
// 面光源开销较大：改为环境贴图（含柔光箱/条形灯/窗光）+ 方向主光/补光承担，显著提升帧率
// （正面补光与反光板已由环境贴图/半球光承担，减少逐像素面光源开销）

const keyLight = new DirectionalLight(0xfff5e9, 2.85);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.camera.left = -2.0; keyLight.shadow.camera.right = 2.0;
keyLight.shadow.camera.top = 2.25; keyLight.shadow.camera.bottom = -1.25;
keyLight.shadow.camera.near = 1.0; keyLight.shadow.camera.far = 12;
keyLight.shadow.bias = -0.00018;
keyLight.shadow.normalBias = 0.002;
keyLight.shadow.radius = 4;
{
  const d = new Vector3(0.35, 2.17, 0.40).normalize();   // 与顶部柔光箱同向
  const c = new Vector3(0.0, 0.85, 0.05);
  keyLight.target.position.copy(c);
  keyLight.position.copy(c).addScaledVector(d, 8.0);
  scene.add(keyLight, keyLight.target);
}
// 左上补光 + 右前低角度反光（用方向光代替面光，零面光源开销）
const fillLight = new DirectionalLight(0xe0ebff, 0.78);
fillLight.position.set(-2.9, 2.1, 2.8); fillLight.target.position.set(0, 0.9, 0);
scene.add(fillLight, fillLight.target);
const bounceLight = new DirectionalLight(0xfff4e8, 0.46);
bounceLight.position.set(2.7, 1.25, 2.4); bounceLight.target.position.set(0.35, 0.95, 0);
scene.add(bounceLight, bounceLight.target);
const hemi = new HemisphereLight(0xe8eef7, 0x8a8781, 0.32);
scene.add(hemi);

// 同一帧、同一分辨率的颜色与深度。只在镜头焦平面后方柔化背景。
const composerTarget = new WebGLRenderTarget(1, 1, { type: HalfFloatType, samples: 4 });
const previewTarget = new WebGLRenderTarget(1, 1, { type: HalfFloatType });
const composer = new EffectComposer(renderer, composerTarget);
composer.addPass(new RenderPass(scene, camera));
const output = new OutputPass();
composer.addPass(output);
for (const rt of [composer.readBuffer, composer.writeBuffer, previewTarget]) {
  rt.depthTexture = new LIB.DepthTexture(rt.width, rt.height);
}
const lens = output.uniforms;
Object.assign(lens, {
  zMap: { value: null }, pixel: { value: new Vector2() },
  clipRange: { value: new Vector2() }, focal: { value: 1 }, preview: { value: false },
});
output.material.fragmentShader = output.material.fragmentShader
  .replace('void main() {', `
    uniform sampler2D zMap;
    uniform vec2 pixel, clipRange;
    uniform float focal;
    uniform bool preview;
    float distanceAt(vec2 uv) {
      float z = texture2D(zMap,uv).x;
      return clipRange.x*clipRange.y / mix(clipRange.y,clipRange.x,z);
    }
    vec3 photograph() {
      vec3 center = texture2D(tDiffuse,vUv).rgb;
      vec2 offset = vUv - .5;
      if (!preview) {
        float depth = distanceAt(vUv);
        float blur = smoothstep(.25,1.55, depth-focal);
        vec3 sum = center, glow = vec3(0.);
        float weight = 1.;
        vec2 ray = vec2(1.,0.);
        for (int i=0; i<12; i++) {
          ray = mat2(-.73737,.67549,-.67549,-.73737)*ray;
          vec2 uv = vUv + ray*pixel*(1.2+blur*3.5)*sqrt((float(i)+.5)/12.);
          vec3 c = texture2D(tDiffuse,uv).rgb;
          // 不把远景颜色叠到前景轮廓或反向带出亮边。
          float keep = 1.-smoothstep(.07,.24,abs(distanceAt(uv)-depth)/depth);
          sum += c*keep;
          weight += keep;
          glow += clamp(c-1.08,0.,3.)*keep;
        }
        center = mix(center,sum/weight,blur*.96) + .105*glow/weight;
      }
      float light = smoothstep(.04,1.2,dot(center,vec3(.213,.715,.072)));
      center = center*mix(vec3(.96,1.,1.065),vec3(1.035,1.,.97),light)+.009;
      return center*(1.-.23*smoothstep(.06,.50,dot(offset,offset)));
    }
    void main() {`)
  .replace('texture2D( tDiffuse, vUv )', 'vec4(photograph(),1.)');

let dragging = false, dragEndTimer = 0;
function resize() {
  camera.aspect = innerWidth / innerHeight;
  camera.fov = fitFov(camera.aspect);
  camera.updateProjectionMatrix();
  renderer.setPixelRatio(pixelRatio);
  renderer.setSize(innerWidth, innerHeight, false);
  composer.setPixelRatio(pixelRatio);
  composer.setSize(innerWidth, innerHeight);
  const scale = Math.min(.85, Math.sqrt(790000 / (innerWidth * innerHeight)));
  previewTarget.setSize(Math.round(innerWidth * scale), Math.round(innerHeight * scale));
}
addEventListener('resize', resize);
function setDragging(v, delay = 0) {
  clearTimeout(dragEndTimer);
  if (v) dragging = true;
  else dragEndTimer = setTimeout(() => { dragging = false; }, delay);
}
controls.addEventListener('start', () => setDragging(true));
controls.addEventListener('end', () => setDragging(false, 180));

let shadowState = '';
renderer.shadowMap.autoUpdate = false;
function renderScene() {
  // 光源与机台都不随观察者转动。仅在投影物变化时更新深度图。
  const state = [quality, DOORS.L.k, DOORS.R.k, M.gripper, ...M.angles,
    M.part?.z, M.part?.state, M.push?.type, M.push?.ext, M.placed.length, M.estop,
    ...TYPES.flatMap(t => M.tubes[t].blocks.map(b => b.mesh.position.y))].join('/');
  if (state !== shadowState) renderer.shadowMap.needsUpdate = true;
  shadowState = state;
  const rt = dragging ? previewTarget : composer.readBuffer;
  lens.zMap.value = rt.depthTexture;
  lens.clipRange.value.set(camera.near, camera.far);
  lens.focal.value = camera.position.distanceTo(controls.target);
  lens.pixel.value.set(1/rt.width, 1/rt.height);
  lens.preview.value = dragging;
  if (dragging) {
    renderer.setRenderTarget(rt);
    renderer.render(scene, camera);
    output.renderToScreen = true;
    output.render(renderer, null, rt);
  } else composer.render();
}


// 画质档位（?quality=high|balanced|fast），低帧率时自动降一档
const TIERS = ['high', 'balanced', 'fast'];
let quality = TIERS.includes(params.get('quality')) ? params.get('quality') : 'high';
function setQuality(q) {
  quality = q;
  pixelRatio = q === 'high' ? Math.min(devicePixelRatio, 1.5) : q === 'balanced' ? Math.min(devicePixelRatio, 1.25) : 1;
  const ms = q === 'high' ? 2048 : 1024;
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
    if (perf.sum / perf.n > 1 / 52 && quality !== 'fast') setQuality(TIERS[TIERS.indexOf(quality) + 1]);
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

// 大臂侧面：上方蓝色校徽（直接使用原图贴图，圆形裁剪，不重绘）+ 下方红色书法体竖排“天津剑儒自动化培训学校”
const schoolDecalCanvas = document.createElement('canvas');
schoolDecalCanvas.width = 256; schoolDecalCanvas.height = 1280;
const schoolDecalTex = new CanvasTexture(schoolDecalCanvas);
schoolDecalTex.colorSpace = SRGBColorSpace;
schoolDecalTex.anisotropy = 8;
let schoolBadgeImg = null;
function drawSchoolDecal() {
  const g = schoolDecalCanvas.getContext('2d');
  const w = 256, h = 1280;
  g.clearRect(0, 0, w, h);
  // 圆形校徽：位置与大小和原来的红色齿轮图标完全一致（圆心 128,136，直径 192）
  if (schoolBadgeImg && schoolBadgeImg.complete && schoolBadgeImg.naturalWidth) {
    g.save();
    g.beginPath(); g.arc(128, 136, 95.5, 0, Math.PI * 2); g.clip();
    g.drawImage(schoolBadgeImg, 32, 40, 192, 192);
    g.restore();
  }
  // 竖排红色书法字（保持不变）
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
  schoolDecalTex.needsUpdate = true;
}
drawSchoolDecal();
// 从内嵌的原图 data URI 载入蓝色校徽（build.mjs 把 src/badge.png 写入 #badgeSrc）
{
  const srcEl = document.getElementById('badgeSrc');
  if (srcEl && srcEl.getAttribute('src')) {
    const img = new Image();
    img.onload = () => { schoolBadgeImg = img; drawSchoolDecal(); };
    img.src = srcEl.getAttribute('src');
    if (img.complete && img.naturalWidth) { schoolBadgeImg = img; drawSchoolDecal(); }
  }
}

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
  g.fillStyle = '#eeeeee'; g.font = '700 46px Arial, sans-serif';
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

// 触摸屏操作台铭牌（设备名称 / 编号 + 二维码，对应实机照片）
const hmiPlateTex = makeCanvasTex(640, 160, (g, w, h) => {
  g.fillStyle = '#f4f5f6'; g.fillRect(0, 0, w, h);
  g.strokeStyle = '#c3c7cb'; g.lineWidth = 5; g.strokeRect(2, 2, w - 4, h - 4);
  g.fillStyle = '#1f4f9e'; g.font = '700 34px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left'; g.textBaseline = 'middle';
  g.fillText('设备名称：工业机器人综合实训平台', 18, 48);
  g.font = '700 30px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('设备编号：JR-JQRSX-10', 18, 108);
  // 右侧二维码示意
  const qx = 488, qy = 16, qs = 128, n = 21, cell = qs / n;
  g.fillStyle = '#ffffff'; g.fillRect(qx - 6, qy - 6, qs + 12, qs + 12);
  g.fillStyle = '#111418';
  const r = rng(88);
  for (let iy = 0; iy < n; iy++) for (let ix = 0; ix < n; ix++) {
    const finder = (ix < 7 && iy < 7) || (ix >= n - 7 && iy < 7) || (ix < 7 && iy >= n - 7);
    let on;
    if (finder) {
      const lx = ix < 7 ? ix : ix - (n - 7), ly = iy < 7 ? iy : iy - (n - 7);
      const ring = Math.max(Math.abs(lx - 3), Math.abs(ly - 3));
      on = ring !== 2;
    } else on = r() > 0.52;
    if (on) g.fillRect(qx + ix * cell, qy + iy * cell, cell + 0.4, cell + 0.4);
  }
});

// 示教器屏幕画面（静态程序界面）
const pendCanvas = document.createElement('canvas');
pendCanvas.width = 560; pendCanvas.height = 350;
const pendTex = new CanvasTexture(pendCanvas);
pendTex.colorSpace = SRGBColorSpace;
pendTex.anisotropy = 8;
function drawPendant() {
  const g = pendCanvas.getContext('2d'); const w = 560, h = 350;
  g.textBaseline = 'middle';
  // 整体浅灰白底（对应实机示教器屏幕）
  g.fillStyle = '#eceef0'; g.fillRect(0, 0, w, h);
  // 顶栏
  g.fillStyle = '#222631'; g.fillRect(0, 0, w, 30);
  g.fillStyle = '#f0f4f8'; g.font = '600 14px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left';
  g.fillText('≡  MainModule', 12, 15);
  g.fillStyle = '#c8d0df'; g.font = '500 12px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('消息   事件日志', 132, 15);
  g.textAlign = 'right'; g.fillStyle = '#e6eaff'; g.fillText('ROB_1   线性', w - 12, 15);
  // 标签页栏
  g.fillStyle = '#f3f4f5'; g.fillRect(0, 30, w, 26);
  g.fillStyle = '#2f7fd0'; g.fillRect(0, 30, 4, 26);
  g.fillStyle = '#232930'; g.font = '600 13px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left';
  g.fillText('MainModule', 16, 43);
  g.fillStyle = '#7a828a'; g.font = '600 15px Arial, sans-serif'; g.fillText('×', 120, 43); g.fillText('+', 142, 43);
  g.fillStyle = '#c0392b'; g.beginPath(); g.arc(180, 43, 4, 0, 7); g.fill();
  g.fillStyle = '#2b3138'; g.font = '600 13px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('已停止  ·  手动', 192, 43);
  // 代码编辑区（左侧）
  const edW = 382;
  g.fillStyle = '#fbfcfd'; g.fillRect(0, 56, edW, h - 56 - 24);
  const lines = [
    ['102', ''], ['103', 'WaitTime 1;'], ['104', 'set PN_DO_QDZ;!反馈取走'], ['105', ''],
    ['106', '!料台上'], ['107', 'MoveL P32, v300, z50, fine'], ['108', '!料台'], ['109', 'MoveL P33, v50, fine,'],
    ['110', 'Reset PN_DO_JZ;!打开夹爪'], ['111', 'WaitTime 0.5;'], ['112', '!料台上'], ['113', 'MoveL P32, v50, z5, to'],
    ['114', 'Reset PN_DO_KX;'], ['115', 'Reset PN_DO_JZ;!打开夹爪'], ['116', '!料环上'], ['117', 'MoveL P40, v300, z50,'],
    ['118', '!料环'], ['119', 'MoveL P41, v50, fine,'], ['120', 'set PN_DO_JZ;!闭合夹爪'],
  ];
  g.font = '12px Consolas, "Microsoft YaHei", monospace';
  for (let i = 0; i < lines.length; i++) {
    const y = 68 + i * 13.6;
    if (i === 15) { g.fillStyle = '#e8f1fb'; g.fillRect(34, y - 8, edW - 38, 15); }
    g.fillStyle = '#8b949c'; g.textAlign = 'left'; g.fillText(lines[i][0], 6, y);
    g.fillStyle = i === 15 ? '#1b5fae' : '#2c333a';
    g.fillText(lines[i][1], 38, y);
  }
  // 底部标签栏
  g.fillStyle = '#d7dce1'; g.fillRect(0, h - 24, w, 24);
  const tabs = ['Home', '代码', '点动', '校准', '操作'];
  g.font = '600 11px "Microsoft YaHei", Arial, sans-serif';
  for (let i = 0; i < tabs.length; i++) {
    const x = 12 + i * 68;
    if (i === 1) { g.fillStyle = '#f7f8f9'; g.fillRect(x - 6, h - 24, 54, 24); }
    g.fillStyle = i === 1 ? '#1b5fae' : '#46505a'; g.textAlign = 'left'; g.fillText(tabs[i], x, h - 12);
  }
  g.fillStyle = '#5c646c'; g.textAlign = 'right'; g.fillText('05:45', w - 34, h - 12);
  // 右侧控制面板（对应照片中的“控制面板”浮层）
  const px = edW;
  g.fillStyle = '#eef0f2'; g.fillRect(px, 56, w - px, h - 56 - 24);
  g.strokeStyle = '#c3c9cf'; g.lineWidth = 1; g.strokeRect(px + 0.5, 56.5, w - px - 1, h - 56 - 25);
  g.fillStyle = '#2f7fd0'; g.fillRect(px, 56, w - px, 26);
  g.fillStyle = '#ffffff'; g.font = '600 13px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'center';
  g.fillText('控制面板', px + (w - px) / 2, 69);
  // 蓝色右侧图标条
  g.fillStyle = '#2f7fd0'; g.fillRect(w - 22, 82, 22, 118);
  g.fillStyle = '#ffffff'; g.font = '600 9px "Microsoft YaHei", Arial, sans-serif';
  ['控', '微', '执', '视', '信'].forEach((c, i) => g.fillText(c, w - 11, 96 + i * 22));
  const cx = px + 54, cw = w - px - 86;
  g.fillStyle = '#68727c'; g.font = '600 11px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'left';
  g.fillText('模式：手动', cx, 98);
  // 手动 / 自动 小按钮
  g.fillStyle = '#3b8fe0'; g.fillRect(cx, 108, cw / 2 - 2, 18);
  g.fillStyle = '#c9d0d6'; g.fillRect(cx + cw / 2 + 2, 108, cw / 2 - 2, 18);
  g.fillStyle = '#fff'; g.font = '600 10px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'center';
  g.fillText('手动', cx + cw / 4 - 2, 117); g.fillStyle = '#37414a'; g.fillText('自动', cx + cw * 0.75 + 2, 117);
  g.textAlign = 'left'; g.fillStyle = '#68727c'; g.font = '600 11px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('电机：GuardStop', cx, 140);
  g.fillStyle = '#3b8fe0'; g.fillRect(cx, 150, cw / 2 - 2, 20);
  g.fillStyle = '#dfe3e7'; g.fillRect(cx + cw / 2 + 2, 150, cw / 2 - 2, 20);
  g.fillStyle = '#fff'; g.font = '600 10px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'center';
  g.fillText('电机关闭', cx + cw / 4 - 2, 160); g.fillStyle = '#37414a'; g.fillText('电机开启', cx + cw * 0.75 + 2, 160);
  g.textAlign = 'left'; g.fillStyle = '#68727c'; g.fillText('运行速度  0%', cx, 186);
  g.fillStyle = '#c3c9cf'; g.fillRect(cx, 196, cw, 4);
  g.fillStyle = '#3b8fe0'; g.beginPath(); g.arc(cx + 6, 198, 5, 0, 7); g.fill();
  g.fillStyle = '#8a949d'; g.font = '500 9px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('重新启动（程序指针移至 Main）', cx - 30, 222);
  g.fillText('打开电机以启用控制按钮', cx - 24, 242);
  g.fillStyle = '#68727c'; g.font = '600 10px "Microsoft YaHei", Arial, sans-serif';
  g.fillText('☐ 停止', cx - 20, 268); g.fillText('☐ 下一个', cx + 40, 268);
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

// 实训室地砖贴图（600×600 浅灰瓷砖 + 细砖缝）
const tileTex = makeCanvasTex(256, 256, (g, w, h) => {
  g.fillStyle = '#75797d'; g.fillRect(0, 0, w, h);
  const r = rng(41);
  for (let i = 0; i < 900; i++) {
    const v = 108 + Math.floor(r() * 34);
    g.fillStyle = 'rgba(' + v + ',' + (v + 2) + ',' + (v + 3) + ',' + (0.05 + r() * 0.08).toFixed(3) + ')';
    g.fillRect(r() * w, r() * h, 2 + r() * 10, 2 + r() * 10);
  }
  g.strokeStyle = '#55595e'; g.lineWidth = 1.8; g.strokeRect(0, 0, w, h);

}, { repeat: [40, 40], aniso: 8 });

// 在接收表面上计算静态遮蔽，避免透明阴影片浮动或穿出桌沿。
function surfaceLight(material, code) {
  material.customProgramCacheKey = () => code;
  material.onBeforeCompile = (shader) => {
    const varying = 'varying vec3 surfacePoint;\n';
    shader.vertexShader = varying + shader.vertexShader.replace('#include <project_vertex>',
      '#include <project_vertex>\nsurfacePoint = (modelMatrix * vec4(transformed,1.)).xyz;');
    shader.fragmentShader = varying + `
      float footprint(vec2 center, vec2 halfSize, float softness){
        vec2 q = abs(surfacePoint.xz-center)-halfSize;
        return 1.-smoothstep(-softness,softness,max(q.x,q.y));
      }
    ` + shader.fragmentShader.replace('#include <opaque_fragment>', code + '\n#include <opaque_fragment>');
  };
}

// 后墙红底金边锦旗
const bannerTex = makeCanvasTex(256, 392, (g, w, h) => {
  const gr = g.createLinearGradient(0, 0, w, h);
  gr.addColorStop(0, '#5a0c0e'); gr.addColorStop(0.5, '#7a1214'); gr.addColorStop(1, '#4d090b');
  g.fillStyle = gr; g.fillRect(0, 0, w, h);
  g.strokeStyle = '#c69a35'; g.lineWidth = 8; g.strokeRect(10, 10, w - 20, h - 20);
  g.strokeStyle = 'rgba(198,154,53,0.55)'; g.lineWidth = 2; g.strokeRect(20, 20, w - 40, h - 40);
  g.fillStyle = '#d8ae4a';
  const cols = [w * 0.50 - 66, w * 0.50, w * 0.50 + 66];
  for (const cx of cols) for (let i = 0; i < 5; i++) {
    const y = 74 + i * 58;
    g.fillRect(cx - 22, y - 16, 44, 33);
    g.fillStyle = '#7a1214'; g.fillRect(cx - 14, y - 8, 28, 17);
    g.fillStyle = '#d8ae4a';
  }
  // 底部流苏
  for (let x = 16; x < w - 8; x += 12) { g.fillStyle = '#b8892c'; g.fillRect(x, h - 14, 7, 12); }
});

// 后墙宣传栏（白底 + 蓝头 + 图文块）
const boardTex = makeCanvasTex(384, 280, (g, w, h) => {
  g.fillStyle = '#e7e7e3'; g.fillRect(0, 0, w, h);
  g.strokeStyle = '#3b3f44'; g.lineWidth = 8; g.strokeRect(4, 4, w - 8, h - 8);
  g.fillStyle = '#1f4c7e'; g.fillRect(16, 16, w - 32, 42);
  g.fillStyle = '#f2f4f6'; g.font = '700 24px "Microsoft YaHei", Arial, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
  g.fillText('实训室管理制度', w / 2, 38);
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    const x = 24 + c * 112, y = 72 + r * 64;
    g.fillStyle = (r + c) % 3 === 0 ? '#2b5f9e' : '#4d7fb5'; g.fillRect(x, y, 92, 42);
    g.fillStyle = '#cfd6dd'; g.fillRect(x, y + 44, 92, 6);
  }
});

// 拉丝纹理（粗糙度贴图 + 凹凸贴图，条纹沿 U 方向）
function brushedMaps(lo, hi, seed = 15) {
  const c = document.createElement('canvas'); c.width = 512; c.height = 512;
  const g = c.getContext('2d');
  const r = rng(seed);
  const mid = (lo + hi) * 0.5 * 255;
  const span = (hi - lo) * 255;
  g.fillStyle = 'rgb(' + Math.round(mid) + ',' + Math.round(mid) + ',' + Math.round(mid) + ')';
  g.fillRect(0, 0, 512, 512);
  for (let i = 0; i < 4200; i++) {
    const y = r() * 512, x = r() * 512 - 180, len = 40 + r() * 420;
    const v = Math.max(0, Math.min(255, Math.round(mid + (r() - 0.5) * span * 1.15)));
    g.strokeStyle = 'rgba(' + v + ',' + v + ',' + v + ',' + (0.2 + r() * 0.45).toFixed(3) + ')';
    g.lineWidth = 0.6 + r() * 1.6;
    g.beginPath(); g.moveTo(x, y); g.lineTo(x + len, y); g.stroke();
  }
  const t = new CanvasTexture(c);
  t.wrapS = t.wrapT = RepeatWrapping;
  t.anisotropy = 8;
  return { rough: t, bump: t.clone() };
}
const brushStainless = brushedMaps(0.325, 0.37, 13);
brushStainless.bump.needsUpdate = true;
const brushAlu = brushedMaps(0.30, 0.345, 17);
brushAlu.bump.needsUpdate = true;

// ---- 材质 ----
const MAT = {
  white: new MeshPhysicalMaterial({ color: lin(0.90, 0.90, 0.87), roughness: 0.24, metalness: 0.0, clearcoat: 1.0, clearcoatRoughness: 0.035, envMapIntensity: 1.15 }),
  whiteMatte: new MeshStandardMaterial({ color: lin(0.72, 0.72, 0.70), roughness: 0.62, metalness: 0.0 }),
  alu: new MeshStandardMaterial({ color: lin(0.48, 0.51, 0.54), roughness: 0.31, metalness: 0.95, envMapIntensity: 2.0 }),
  aluBright: new MeshStandardMaterial({ color: lin(0.55, 0.57, 0.60), roughness: 0.26, metalness: 1.0, envMapIntensity: 2.3 }),
  aluBrushed: new MeshPhysicalMaterial({ color: lin(0.54, 0.56, 0.58), roughness: 1.0, roughnessMap: brushAlu.rough, metalness: 1.0, bumpMap: brushAlu.bump, bumpScale: 0.0014, anisotropy: 0.5, envMapIntensity: 2.2 }),
  steel: new MeshStandardMaterial({ color: lin(0.50, 0.52, 0.55), roughness: 0.22, metalness: 1.0, envMapIntensity: 2.7 }),
  stainless: new MeshPhysicalMaterial({ color: lin(0.46, 0.48, 0.50), roughness: 1.0, roughnessMap: brushStainless.rough, metalness: 1.0, bumpMap: brushStainless.bump, bumpScale: 0.002, anisotropy: 0.38, envMapIntensity: 2.2 }),
  stainlessFine: new MeshPhysicalMaterial({ color: lin(0.48, 0.50, 0.52), roughness: 1.0, roughnessMap: brushStainless.rough, metalness: 1.0, bumpMap: brushStainless.bump, bumpScale: 0.004, anisotropy: 0.65, envMapIntensity: 2.2 }),
  trayBase: new MeshStandardMaterial({ color: lin(0.52, 0.54, 0.56), roughness: 0.31, metalness: 0.76, envMapIntensity: 2.2 }),
  cabinet: new MeshStandardMaterial({ color: lin(0.54, 0.545, 0.535), roughness: 0.47, metalness: 0.0 }),
  cabinetDoor: new MeshStandardMaterial({ color: lin(0.58, 0.585, 0.575), roughness: 0.47, metalness: 0.0 }),
  cabinetSeam: new MeshStandardMaterial({ color: lin(0.21, 0.23, 0.25), roughness: 0.60, metalness: 0.20 }),
  cabinetLed: new MeshBasicMaterial({ color: 0x33d67f, toneMapped: false }),
  acrylic: new MeshPhysicalMaterial({ color: lin(0.70, 0.85, 1.0), roughness: 0.035, metalness: 0.0, transparent: true, opacity: 0.12, clearcoat: 0.85, clearcoatRoughness: 0.025, envMapIntensity: 1.8, side: FrontSide, depthWrite: false }),
  acrylicEdge: new MeshPhysicalMaterial({ color: lin(0.70, 0.87, 1.0), roughness: 0.05, metalness: 0.0, transparent: true, opacity: 0.38, clearcoat: 0.9, clearcoatRoughness: 0.03, envMapIntensity: 2.4, side: FrontSide, depthWrite: false }),
  cylinderBarrel: new MeshPhysicalMaterial({ color: lin(0.54, 0.56, 0.59), roughness: 0.20, metalness: 1.0, anisotropy: 0.38, envMapIntensity: 2.6 }),
  chrome: new MeshStandardMaterial({ color: lin(0.78, 0.80, 0.83), roughness: 0.04, metalness: 1.0, envMapIntensity: 2.2 }),
  blockMetal: new MeshPhysicalMaterial({ color: lin(0.74, 0.76, 0.78), roughness: 0.21, metalness: 0.94, anisotropy: 0.2, envMapIntensity: 3.0 }),
  dark: new MeshStandardMaterial({ color: lin(0.016, 0.018, 0.021), roughness: 0.52, metalness: 0.35, envMapIntensity: 1.0 }),
  black: new MeshStandardMaterial({ color: lin(0.010, 0.011, 0.013), roughness: 0.60, metalness: 0.10, envMapIntensity: 1.0 }),
  rubber: new MeshStandardMaterial({ color: lin(0.012, 0.012, 0.014), roughness: 0.88, metalness: 0.0 }),
  conduit: new MeshStandardMaterial({ color: lin(0.010, 0.011, 0.013), roughness: 0.33, metalness: 0.0, bumpMap: conduitTex, bumpScale: 0.9, envMapIntensity: 1.0 }),
  greenCable: new MeshStandardMaterial({ color: 0x2aa851, roughness: 0.42, metalness: 0.05 }),
  redCable: new MeshStandardMaterial({ color: 0xc9312b, roughness: 0.45, metalness: 0.05 }),
  blueFitting: new MeshStandardMaterial({ color: 0x2f6fd0, roughness: 0.34, metalness: 0.1 }),
  yellowLine: new MeshStandardMaterial({ color: 0xe3b224, roughness: 0.78, metalness: 0.0 }),
  amber: new MeshStandardMaterial({ color: 0xf2a412, roughness: 0.30, metalness: 0.45, envMapIntensity: 1.1 }),
  beltSide: new MeshStandardMaterial({ color: lin(0.0042, 0.032, 0.018), roughness: 0.63, metalness: 0.0 }),
  beltTop: new MeshStandardMaterial({ color: lin(0.0050, 0.038, 0.021), roughness: 0.61, metalness: 0.0, bumpMap: beltTex, bumpScale: 0.28, envMapIntensity: 0.4 }),
  consoleBody: new MeshStandardMaterial({ color: 0xcbc8c1, roughness: 0.44, metalness: 0.18 }),
  pendBody: new MeshStandardMaterial({ color: 0xd9dadc, roughness: 0.38, metalness: 0.18 }),
  floor: new MeshStandardMaterial({ color: 0xffffff, map: floorTex, roughness: 0.93, metalness: 0.0, envMapIntensity: 0.22 }),
  schoolDecal: new MeshBasicMaterial({ map: schoolDecalTex, transparent: true, depthWrite: false, toneMapped: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  forearmDecal: new MeshBasicMaterial({ map: forearmDecalTex, transparent: true, depthWrite: false, toneMapped: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  mcgsLabel: new MeshBasicMaterial({ map: mcgsTex, transparent: true, depthWrite: false, toneMapped: false }),
  r1Label: new MeshBasicMaterial({ map: r1Tex, toneMapped: false }),
  warningLabel: new MeshBasicMaterial({ map: warningTex, transparent: true, depthWrite: false, toneMapped: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
  hmiScreen: new MeshBasicMaterial({ map: hmiTex, toneMapped: false }),
  pendScreen: new MeshBasicMaterial({ map: pendTex, toneMapped: false }),
  greenBtn: new MeshPhysicalMaterial({ color: 0x1b9440, emissive: 0x073d1a, emissiveIntensity: 0.16, roughness: 0.32, metalness: 0.1, clearcoat: 0.45, clearcoatRoughness: 0.08 }),
  redBtn: new MeshPhysicalMaterial({ color: 0xc42e27, emissive: 0x4a0d09, emissiveIntensity: 0.14, roughness: 0.32, metalness: 0.1, clearcoat: 0.45, clearcoatRoughness: 0.08 }),
  estopRed: new MeshPhysicalMaterial({ color: 0xe02b2b, roughness: 0.30, metalness: 0.05, clearcoat: 0.4, clearcoatRoughness: 0.1 }),
  estopYellow: new MeshStandardMaterial({ color: 0xf2c21f, roughness: 0.50, metalness: 0.02 }),
  sensorBody: new MeshStandardMaterial({ color: 0x1a1c20, roughness: 0.50, metalness: 0.3 }),
  reflector: new MeshStandardMaterial({ color: 0xf2f4f6, roughness: 0.25, metalness: 0.1, emissive: 0x222222, emissiveIntensity: 0.15 }),
  ringLight: new MeshStandardMaterial({ color: 0xf0f3f6, emissive: 0xbfd4e8, emissiveIntensity: 0.35, roughness: 0.4, metalness: 0.1 }),
  ringLed: new MeshBasicMaterial({ color: 0xeaf4ff, toneMapped: false }),
};
// 给材质命名（便于检查与 GLB/Blender 导出识别）
for (const k of Object.keys(MAT)) { if (MAT[k] && MAT[k].isMaterial) MAT[k].name = k; }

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
  const m = new Mesh(new RoundedBoxGeometry(w, h, d, 3, r), mat);
  m.position.set(x, y, z);
  m.castShadow = true; m.receiveShadow = true;
  parent.add(m);
  return m;
}
function cyl(parent, rTop, rBot, h, mat, x = 0, y = 0, z = 0, opts = {}) {
  let seg = opts.seg || 28;
  if (seg > 12) seg = Math.max(12, Math.round(seg * 0.72));
  const g = new CylinderGeometry(rTop, rBot, h, seg, 1, false);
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
  const m = new Mesh(new TubeGeometry(curve, Math.min(seg, 28), radius, Math.min(radial, 8), false), mat);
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

// ---------- 实训室环境（与 Blender 渲染同一套房间：地砖、白墙、窗、锦旗、宣传栏、顶灯、背景台） ----------
// 放在独立的 scene 子节点 room 中（不属于 world，GLB 导出时跳过，Blender 端使用自己的房间）
{
  const room = new Group(); room.name = 'room'; scene.add(room);
  const mat = (color, rough = 0.88, metal = 0.0, extra = {}) => new MeshStandardMaterial({ color, roughness: rough, metalness: metal, ...extra });
  const add = (m) => { room.add(m); return m; };
  // 地面：浅灰瓷砖（0.6 m 砖），略反光
  const tileMat = new MeshStandardMaterial({ map: tileTex, roughness: 0.38, metalness: 0.0, envMapIntensity: 0.6 });
  surfaceLight(tileMat, `
    float shade = footprint(vec2(0.),vec2(1.03,.56),.29);
    float windowLight = smoothstep(-3.8,2.8,surfacePoint.x);
    outgoingLight *= (.44+.48*windowLight)*(1.-.73*shade)*vec3(.92,.98,1.);
  `);
  const floor = new Mesh(new PlaneGeometry(24, 24), tileMat);
  floor.rotation.x = -Math.PI / 2; floor.position.set(0, 0, 0.4); floor.receiveShadow = true; floor.userData.keepShadow = true; add(floor);

  // 墙体
  const wallMat = mat(0xa8a49e, 0.88);
  const wallSide = mat(0x92908c, 0.88);
  const ceilMat = mat(0x9a9b9c, 0.9);
  const baseMat = mat(0x777a7c, 0.6);
  for (const wall of [wallMat, wallSide]) surfaceLight(wall, `
    float daylight = 1.-smoothstep(.3,5.7,length((surfacePoint.xy-vec2(1.75,1.7))*vec2(.95,1.35)));
    outgoingLight *= (.54+.86*daylight)*(.65+.35*smoothstep(0.,.68,surfacePoint.y));
  `);
  const BZ = -2.86;
  box(room, 5.25, 3.2, 0.12, wallMat, -2.375, 1.6, BZ).receiveShadow = true;
  box(room, 1.25, 3.2, 0.12, wallMat, 4.375, 1.6, BZ).receiveShadow = true;
  box(room, 3.5, 1.05, 0.12, wallMat, 2.0, 0.525, BZ).receiveShadow = true;
  box(room, 3.5, 0.75, 0.12, wallMat, 2.0, 2.825, BZ).receiveShadow = true;
  box(room, 0.12, 3.2, 9.1, wallSide, -5.0, 1.6, 1.6);
  box(room, 0.12, 3.2, 9.1, wallSide, 5.0, 1.6, 1.6);
  box(room, 10.0, 0.1, 9.1, ceilMat, 0.0, 3.25, 1.6);
  box(room, 10.0, 0.10, 0.02, baseMat, 0, 0.05, -2.79);
  box(room, 0.02, 0.10, 8.0, baseMat, -4.93, 0.05, -1.2);
  box(room, 0.02, 0.10, 8.0, baseMat, 4.93, 0.05, -1.2);

  // 后墙窗（x 0.25..3.75, y 1.05..2.45）：冷白天空 + 铝框
  const WX0 = 0.25, WX1 = 3.75, WY0 = 1.05, WY1 = 2.45;
  const sky = new Mesh(new PlaneGeometry(WX1 - WX0, WY1 - WY0), new MeshBasicMaterial({ color: lin(2.35, 2.75, 3.25) }));
  sky.position.set((WX0 + WX1) / 2, (WY0 + WY1) / 2, -2.795);
  sky.userData.noAO = true; add(sky);
  const frameMat = mat(0x9da0a3, 0.45, 0.2);
  const fr = 0.055;
  box(room, WX1 - WX0 + 0.1, fr, 0.10, frameMat, (WX0 + WX1) / 2, WY1 + fr / 2, -2.77);
  box(room, WX1 - WX0 + 0.1, fr, 0.12, frameMat, (WX0 + WX1) / 2, WY0 - fr / 2, -2.77);
  box(room, fr, WY1 - WY0 + fr * 2, 0.10, frameMat, WX0 - fr / 2, (WY0 + WY1) / 2, -2.77);
  box(room, fr, WY1 - WY0 + fr * 2, 0.10, frameMat, WX1 + fr / 2, (WY0 + WY1) / 2, -2.77);
  box(room, 0.045, WY1 - WY0, 0.08, frameMat, WX0 + (WX1 - WX0) * 0.34, (WY0 + WY1) / 2, -2.76);
  box(room, 0.045, WY1 - WY0, 0.08, frameMat, WX0 + (WX1 - WX0) * 0.67, (WY0 + WY1) / 2, -2.76);
  box(room, WX1 - WX0, 0.045, 0.08, frameMat, (WX0 + WX1) / 2, WY0 + (WY1 - WY0) * 0.55, -2.76);

  // 顶部嵌入式灯盘（发光）
  const panelFrame = mat(0xb9babb, 0.5);
  const panelLit = new MeshBasicMaterial({ color: lin(2.0, 2.1, 2.2), toneMapped: true });
  for (const px of [-1.6, 0.6, 2.8]) for (const pz of [2.4, 0.2, -1.8]) {
    box(room, 0.66, 0.025, 0.66, panelFrame, px, 3.185, pz);
    const lit = new Mesh(new BoxGeometry(0.58, 0.02, 0.58), panelLit);
    lit.position.set(px, 3.175, pz); lit.userData.noAO = true; room.add(lit);
  }

  // 后墙左侧红色锦旗（画布贴图）+ 旗杆
  const banner = new Mesh(new PlaneGeometry(0.95, 1.46), new MeshStandardMaterial({ map: bannerTex, roughness: 0.85, metalness: 0.0 }));
  banner.position.set(-2.40, 1.98, -2.72); banner.receiveShadow = true; add(banner);
  const goldMat = mat(0xa87a22, 0.42, 0.75);
  box(room, 1.09, 0.045, 0.045, goldMat, -2.40, 2.73, -2.72);

  // 后墙宣传栏 ×2
  const frameDark = mat(0x2f3236, 0.45, 0.35);
  const boardMat = new MeshStandardMaterial({ map: boardTex, roughness: 0.55, metalness: 0.0 });
  for (const bx of [-1.33, -0.30]) {
    box(room, 0.94, 0.70, 0.03, frameDark, bx, 1.92, -2.755);
    const bd = new Mesh(new PlaneGeometry(0.88, 0.64), boardMat);
    bd.position.set(bx, 1.92, -2.737); bd.receiveShadow = true; add(bd);
  }

  // 左侧墙面白板
  const wb = new Mesh(new PlaneGeometry(2.2, 1.15), mat(0xb9c2c8, 0.30, 0.1));
  wb.position.set(-4.905, 1.65, -0.4); wb.rotation.y = Math.PI / 2; add(wb);
  box(room, 0.03, 1.21, 2.26, mat(0x5c6064, 0.5, 0.2), -4.93, 1.65, -0.4);

  // 背景第二台实训台（虚化纵深）
  box(room, 10, 3.2, .1, wallSide, 0, 1.60, 6.1);
  const bgCab = mat(0xa2a29f, 0.5);
  const bgTop = mat(0x8f9396, 0.35, 0.9);
  const bgUnit = mat(0x24272b, 0.45, 0.2);
  box(room, 1.25, 0.72, 0.62, bgCab, -3.35, 0.36, -1.85);
  box(room, 1.31, 0.04, 0.68, bgTop, -3.35, 0.74, -1.85);
  for (let i = 0; i < 4; i++) box(room, 0.14 + i * 0.02, 0.08 + i * 0.012, 0.12, bgUnit, -3.82 + i * 0.30, 0.80 + i * 0.006, -1.80);
  box(room, 0.26, 0.20, 0.02, bgUnit, -3.22, 0.98, -2.08);
  const bgScr = new Mesh(new PlaneGeometry(0.21, 0.15), new MeshBasicMaterial({ color: lin(0.35, 0.55, 0.95) }));
  bgScr.position.set(-3.22, 0.985, -2.065); bgScr.userData.noAO = true; add(bgScr);
}

// ---------- 拉丝不锈钢台面 + 空心柜体（柜门可开合、柜脚、通风孔）+ 柜内电气与接线 ----------
const cabTagTex = makeCanvasTex(256, 128, (gc, w, h) => {
  gc.fillStyle = '#f2f3f4'; gc.fillRect(0, 0, w, h);
  gc.strokeStyle = '#9aa0a6'; gc.lineWidth = 4; gc.strokeRect(2, 2, w - 4, h - 4);
  gc.fillStyle = '#2b3036'; gc.font = '700 20px "Microsoft YaHei", Arial, sans-serif'; gc.textAlign = 'center'; gc.textBaseline = 'middle';
  gc.fillText('工业机器人综合实训平台', w / 2, 38);
  gc.font = '700 18px Arial, sans-serif'; gc.fillText('设备编号：JR-JQRSX-10', w / 2, 72);
  gc.fillStyle = '#7a8087'; gc.font = '600 13px Arial, sans-serif'; gc.fillText('电气控制柜 · CONTROL CABINET', w / 2, 102);
});
const DOORS = {
  L: { group: null, k: 0, target: 0, from: 0, t: 0, dur: 0.85, pivot: -1.92, pick: [] },
  R: { group: null, k: 0, target: 0, from: 0, t: 0, dur: 0.85, pivot: 1.92, pick: [] },
  light: null,
};
function stepDoors(dtReal) {
  for (const key of ['L', 'R']) {
    const d = DOORS[key];
    if (!d || !d.group) continue;
    if (Math.abs(d.k - d.target) > 1e-5) {
      d.t += dtReal;
      const kk = Math.min(d.t / d.dur, 1);
      d.k = d.from + (d.target - d.from) * ease(kk);
      if (kk >= 1) d.k = d.target;
      d.group.rotation.y = d.k * d.pivot;
    }
  }
  DOORS.interior.visible = DOORS.L.k > 0 || DOORS.R.k > 0;
  if (DOORS.light) DOORS.light.intensity = 0.95 * Math.max(DOORS.L.k || 0, DOORS.R.k || 0);
}
function toggleDoors(which) {
  let open;
  if (which === 'L' || which === 'R') {
    const d = DOORS[which];
    open = d.target < 0.5 ? 1 : 0;
    d.from = d.k; d.target = open; d.t = 0;
  } else {
    open = (DOORS.L.target > 0.5 || DOORS.R.target > 0.5 || DOORS.L.k > 0.5 || DOORS.R.k > 0.5) ? 0 : 1;
    for (const key of ['L', 'R']) { const d = DOORS[key]; d.from = d.k; d.target = open; d.t = 0; }
  }
  showToast(open ? '柜门已打开 — 可查看柜内器件与接线' : '柜门已关闭');
  uiDirty = true;
}

{
  const g = new Group(); g.name = 'bench'; world.add(g);
  const TW = CONFIG.table.width, TD = CONFIG.table.depth, TY = TABLE_Y;
  // 整块拉丝不锈钢台面（厚 0.045，上表面 = TY）
  // 近场反射按视线投到台面上方的支撑结构，粗糙面随距离扩散。
  const satin = `
    vec3 nWorld = inverseTransformDirection(normal,viewMatrix);
    vec3 ray = reflect(normalize(surfacePoint-cameraPosition),nWorld);
    vec3 strip = surfacePoint + ray * (1.9/max(.22,ray.y));
    float sheen = 1.-smoothstep(.08,.84,abs(strip.x+.32*strip.z+1.82));
    float edge = 1.-smoothstep(.0,.47,abs(strip.x-.62*strip.z-1.05));
    outgoingLight = outgoingLight*.76 + vec3(.135,.15,.17)*(.56+sheen*2.9+edge*1.5);
  `;
  surfaceLight(MAT.aluBrushed, satin);
  surfaceLight(MAT.trayBase, satin);
  surfaceLight(MAT.alu, satin);
  surfaceLight(MAT.aluBright, satin);
  surfaceLight(MAT.stainless, satin + `
    if (surfacePoint.y > ${(TY - .0001).toFixed(5)}) {
      float shade = .78*footprint(vec2(0.),vec2(.147),.073)
        +.73*footprint(vec2(-.44,0.),vec2(.156,.493),.074)
        +.62*footprint(vec2(-.81,-.20),vec2(.205,.215),.075)
        +.64*footprint(vec2(.44,.10),vec2(.19),.081)
        +.63*footprint(vec2(.86,-.20),vec2(.15,.17),.07)
        +.61*footprint(vec2(.843,.36),vec2(.19,.15),.054)
        +.67*footprint(vec2(-.86,.40),vec2(.125,.106),.05)
        +.65*footprint(vec2(-.16,.31),vec2(.088,.084),.038)
        +.65*footprint(vec2(.10,.43),vec2(.087,.068),.035);
      vec2 hit = surfacePoint.xz + ray.xz*.082/max(.25,ray.y);
      float base = 1.-smoothstep(.11,.21,length(hit));
      vec2 posts = abs(abs(hit-vec2(.44,.1))-.15);
      float legs = 1.-smoothstep(.005,.068,max(posts.x,posts.y));
      outgoingLight *= (1.-min(.9,shade))*(1.-.56*base-.64*legs);
    }
  `);
  box(g, TW, 0.045, TD, MAT.stainless, 0, TY - 0.0225, 0);
  // 台面下沿薄铝包边
  box(g, TW - 0.006, 0.012, TD - 0.006, MAT.alu, 0, TY - 0.051, 0);

  // ================= 柜体（空心钣金壳体） =================
  const cabW = TW - 0.12, cabD = TD - 0.10;       // 1.98 × 1.00
  const cabTop = TY - 0.057;                       // 0.703
  const cabBot = 0.058;
  const cabH = cabTop - cabBot;
  const midY = cabBot + cabH / 2;                  // 0.3805
  const wallT = 0.014;
  const inX = cabW / 2 - wallT;
  const inZ = cabD / 2 - wallT;

  // 柜脚（4 个：橡胶垫 + 螺杆 + 六角螺母）
  for (const sx of [-0.88, 0.88]) for (const sz of [-0.40, 0.40]) {
    cyl(g, 0.040, 0.044, 0.018, MAT.rubber, sx, 0.009, sz, { seg: 24 });
    cyl(g, 0.010, 0.010, 0.052, MAT.steel, sx, 0.042, sz, { seg: 14 });
    cyl(g, 0.018, 0.018, 0.014, MAT.steel, sx, 0.058, sz, { seg: 6 });
  }
  // 壳体板件
  box(g, cabW, cabH, wallT, MAT.cabinet, 0, midY, -cabD / 2 + wallT / 2);              // 背板
  box(g, wallT, cabH, cabD, MAT.cabinet, -cabW / 2 + wallT / 2, midY, 0);             // 左侧板
  box(g, wallT, cabH, cabD, MAT.cabinet, cabW / 2 - wallT / 2, midY, 0);              // 右侧板
  box(g, cabW, wallT, cabD, MAT.cabinet, 0, cabTop - wallT / 2, 0);                    // 顶板
  box(g, cabW, wallT, cabD, MAT.cabinet, 0, cabBot + wallT / 2, 0);                    // 底板
  // 前框（门框条）
  const frameZ = cabD / 2 - 0.006;
  box(g, cabW, 0.026, 0.016, MAT.cabinet, 0, cabTop - 0.013, frameZ);
  box(g, cabW, 0.026, 0.016, MAT.cabinet, 0, cabBot + 0.013, frameZ);
  box(g, 0.030, cabH - 0.05, 0.016, MAT.cabinet, -cabW / 2 + 0.015, midY, frameZ);
  box(g, 0.030, cabH - 0.05, 0.016, MAT.cabinet, cabW / 2 - 0.015, midY, frameZ);
  box(g, 0.010, cabH - 0.05, 0.010, MAT.cabinetSeam, 0, midY, cabD / 2 - 0.012);      // 中缝密封条
  // 底部绿色 LED 灯带（右前下沿）
  const led = box(g, 0.004, 0.008, 0.70, MAT.cabinetLed, cabW / 2 + 0.002, cabBot + 0.024, 0.04);
  led.castShadow = false; led.receiveShadow = false; led.userData.noAO = true;
  // 右侧板检修门 + 百叶通风孔
  {
    const sx = cabW / 2 + 0.007;
    box(g, 0.012, cabH - 0.12, cabD - 0.16, MAT.cabinetDoor, sx, midY, 0);
    box(g, 0.016, 0.085, 0.02, MAT.dark, sx + 0.008, midY, -cabD * 0.26);
    cyl(g, 0.010, 0.010, 0.008, MAT.steel, sx + 0.014, midY + 0.028, -cabD * 0.26, { axis: 'x', seg: 16 });
    for (const dz of [-0.30, -0.12]) for (let r = 0; r < 5; r++) {
      box(g, 0.004, 0.007, 0.15, MAT.dark, sx + 0.0065, cabBot + 0.10 + r * 0.018, dz);
    }
  }
  // 左侧板百叶通风孔
  for (const dz of [-0.28, 0.10]) for (let r = 0; r < 5; r++) {
    box(g, 0.004, 0.007, 0.15, MAT.dark, -cabW / 2 - 0.001, cabBot + 0.10 + r * 0.018, dz);
  }

  // ================= 柜门（左右对开、可点击/按钮开合） =================
  {
    const doorW = cabW / 2 - 0.018;      // 0.972
    const doorH = cabH - 0.034;          // 0.611
    const hingeZ = cabD / 2 + 0.004;
    const mkDoor = (key) => {
      const side = key === 'L' ? -1 : 1;
      const grp = new Group();
      grp.position.set(side * (cabW / 2 - 0.010), midY, hingeZ);
      grp.userData.doorKey = key;
      g.add(grp);
      const leaf = new Mesh(new BoxGeometry(doorW, doorH, 0.016), MAT.cabinetDoor);
      leaf.position.set(-side * doorW / 2, 0, 0.008);
      leaf.castShadow = true; leaf.receiveShadow = true;
      leaf.userData.doorKey = key;
      grp.add(leaf);
      // 门内密封条边（关门时形成门缝）
      const gasket = new Mesh(new BoxGeometry(doorW + 0.004, doorH + 0.004, 0.004), MAT.cabinetSeam);
      gasket.position.set(-side * doorW / 2, 0, 0.0005);
      gasket.userData.doorKey = key;
      grp.add(gasket);
      // 门板内凸台（浅浮雕）
      const inset = new Mesh(new BoxGeometry(doorW - 0.10, doorH - 0.10, 0.006), MAT.cabinetDoor);
      inset.position.set(-side * doorW / 2, 0, 0.0195);
      inset.castShadow = false; inset.userData.doorKey = key;
      grp.add(inset);
      // 凸台边缝（细线）
      const icx = -side * doorW / 2, iw = (doorW - 0.10) / 2, ih = (doorH - 0.10) / 2;
      for (const [bw, bh, bx, by] of [[iw * 2 + 0.004, 0.0035, 0, ih], [iw * 2 + 0.004, 0.0035, 0, -ih], [0.0035, ih * 2, iw, 0], [0.0035, ih * 2, -iw, 0]]) {
        const st = new Mesh(new BoxGeometry(bw, bh, 0.003), MAT.cabinetSeam);
        st.position.set(icx + bx, by, 0.0232);
        st.userData.doorKey = key;
        grp.add(st);
      }
      // 门把手 + 锁（靠近中缝一侧）
      const hx = -side * (doorW - 0.055);
      const plate = new Mesh(new BoxGeometry(0.052, 0.21, 0.006), MAT.dark);
      plate.position.set(hx, 0.0, 0.0235); plate.userData.doorKey = key; grp.add(plate);
      const handle = new Mesh(new RoundedBoxGeometry(0.026, 0.13, 0.024, 2, 0.008), MAT.black);
      handle.position.set(hx, 0.015, 0.036); handle.castShadow = true; handle.userData.doorKey = key; grp.add(handle);
      const lock = new Mesh(new CylinderGeometry(0.010, 0.010, 0.012, 16), MAT.steel);
      lock.rotation.x = Math.PI / 2; lock.position.set(hx, 0.085, 0.030); lock.userData.doorKey = key; grp.add(lock);
      const keySlot = new Mesh(new BoxGeometry(0.002, 0.010, 0.004), MAT.black);
      keySlot.position.set(hx, 0.085, 0.037); keySlot.userData.doorKey = key; grp.add(keySlot);
      // 铰链（3 个）
      const hgx = -side * 0.004;
      for (const hy of [-0.245, 0, 0.245]) {
        const hb = new Mesh(new BoxGeometry(0.020, 0.062, 0.026), MAT.dark);
        hb.position.set(hgx, hy, 0.006); hb.userData.doorKey = key; grp.add(hb);
        const hp = new Mesh(new CylinderGeometry(0.0055, 0.0055, 0.072, 12), MAT.steel);
        hp.position.set(hgx, hy, 0.020); hp.userData.doorKey = key; grp.add(hp);
      }
      // 百叶通风孔（门下部两组 × 5 条）
      for (const vx of [-side * (doorW * 0.28), -side * (doorW * 0.70)]) {
        for (let r = 0; r < 5; r++) {
          const slot = new Mesh(new BoxGeometry(0.15, 0.007, 0.003), MAT.dark);
          slot.position.set(vx, -doorH / 2 + 0.075 + r * 0.019, 0.0232);
          slot.userData.doorKey = key;
          grp.add(slot);
        }
      }
      // 门内加强筋（打开后可见内侧面）
      for (const ry of [-0.16, 0.16]) {
        const rib = new Mesh(new BoxGeometry(doorW - 0.14, 0.028, 0.012), MAT.cabinet);
        rib.position.set(-side * doorW / 2, ry, -0.006);
        rib.userData.doorKey = key;
        grp.add(rib);
      }
      // 铭牌贴（门内上方）
      const tag = new Mesh(new PlaneGeometry(0.11, 0.055), new MeshBasicMaterial({ map: cabTagTex, transparent: true }));
      tag.position.set(-side * doorW * 0.5, doorH / 2 - 0.075, 0.0232);
      tag.userData.doorKey = key;
      tag.userData.noAO = true;
      grp.add(tag);
      grp.traverse((o) => { if (o.isMesh) o.userData.doorKey = key; });
      DOORS[key].group = grp;
      DOORS[key].pick = grp;
      return grp;
    };
    mkDoor('L'); mkDoor('R');
    // 柜内照明（开门时亮起）
    DOORS.light = new PointLight(0xfff1df, 0, 2.6, 1.9);
    DOORS.light.position.set(0, 0.60, 0.26);
    g.add(DOORS.light);
  }

  // 台面周边沉头螺钉
  for (const sx of [-0.96, -0.48, 0, 0.48, 0.96]) for (const sz of [-0.51, 0.51]) addScrew(g, sx, TY, sz, 0, 1, 0, 1.15);
  for (const sz of [-0.25, 0.25]) for (const sx of [-1.01, 1.01]) addScrew(g, sx, TY, sz, 0, 1, 0, 1.15);

  // ================= 柜内：安装板 / 线槽 / 导轨 / 器件 / 接线 =================
  const interior = new Group();
  interior.name = 'electrical';
  interior.visible = false;
  DOORS.interior = interior;
  g.add(interior);
  {
  const g = interior;
  const CM = {
    inner: new MeshStandardMaterial({ color: 0xb9bbb7, roughness: 0.62, metalness: 0.14 }),
    plate: new MeshStandardMaterial({ color: 0xb0b2ae, roughness: 0.58, metalness: 0.26 }),
    duct: new MeshStandardMaterial({ color: 0xb2b3af, roughness: 0.55, metalness: 0.12 }),
    slot: new MeshStandardMaterial({ color: 0x23262a, roughness: 0.82, metalness: 0.1 }),
    rail: new MeshStandardMaterial({ color: 0xb9bec4, roughness: 0.32, metalness: 0.85, envMapIntensity: 1.5 }),
    breakerWhite: new MeshStandardMaterial({ color: 0xe8eaec, roughness: 0.45, metalness: 0.05 }),
    breakerBlue: new MeshStandardMaterial({ color: 0x1f5fae, roughness: 0.4, metalness: 0.1 }),
    meterBlack: new MeshStandardMaterial({ color: 0x181a1d, roughness: 0.5, metalness: 0.25 }),
    meterGreen: new MeshStandardMaterial({ color: 0x4f9c59, roughness: 0.45, metalness: 0.1 }),
    deviceGrey: new MeshStandardMaterial({ color: 0x8d9399, roughness: 0.42, metalness: 0.4 }),
    vfdDark: new MeshStandardMaterial({ color: 0x3a3e42, roughness: 0.52, metalness: 0.25 }),
    psuMetal: new MeshStandardMaterial({ color: 0xa9b1b4, roughness: 0.35, metalness: 0.62 }),
    psuTeal: new MeshStandardMaterial({ color: 0x2f8e9b, roughness: 0.45, metalness: 0.25 }),
    plcGrey: new MeshStandardMaterial({ color: 0x7d8288, roughness: 0.48, metalness: 0.22 }),
    termGrey: new MeshStandardMaterial({ color: 0xbfc2c5, roughness: 0.55, metalness: 0.15 }),
    termBlack: new MeshStandardMaterial({ color: 0x1d1f22, roughness: 0.6, metalness: 0.2 }),
    relayGrey: new MeshStandardMaterial({ color: 0xd7d9dc, roughness: 0.5, metalness: 0.06 }),
    relayBlue: new MeshStandardMaterial({ color: 0x2b62ad, roughness: 0.45, metalness: 0.08 }),
    clearCover: new MeshPhysicalMaterial({ color: 0xaad4e8, roughness: 0.06, transparent: true, opacity: 0.36, clearcoat: 1, depthWrite: false }),
    plug: new MeshStandardMaterial({ color: 0x1a1d21, roughness: 0.6, metalness: 0.15 }),
  };
  const WM = {
    red: new MeshStandardMaterial({ color: 0xb02f26, roughness: 0.55 }),
    black: new MeshStandardMaterial({ color: 0x17191c, roughness: 0.6 }),
    blue: new MeshStandardMaterial({ color: 0x2456b0, roughness: 0.55 }),
    brown: new MeshStandardMaterial({ color: 0x7c4a2c, roughness: 0.58 }),
    white: new MeshStandardMaterial({ color: 0xdededa, roughness: 0.55 }),
    green: new MeshStandardMaterial({ color: 0x2aa155, roughness: 0.5 }),
    pe: new MeshStandardMaterial({ color: 0xb6c934, roughness: 0.55 }),
    grey: new MeshStandardMaterial({ color: 0x8e9398, roughness: 0.55 }),
  };
  for (const k of Object.keys(CM)) CM[k].name = 'cm_' + k;
  for (const k of Object.keys(WM)) WM[k].name = 'wm_' + k;

  // ---- 安装背板（浅灰钣金，靠前安装，便于开门看到器件） ----
  const SUB_Z = -0.10;                          // 安装板正面
  box(g, 1.94, 0.618, 0.012, CM.plate, 0, 0.379, SUB_Z - 0.006);
  for (const sx of [-0.92, -0.46, 0, 0.46, 0.92]) for (const sy of [0.088, 0.67]) addScrew(g, sx, sy, SUB_Z, 0, 0, 1, 0.8);

  // ---- 线槽（带槽孔） ----
  const DUCT_Z = SUB_Z + 0.031;
  const DUCT_FRONT = SUB_Z + 0.062;
  const slotMats = [];
  function duct(cx, cy, w, h, vertical = false) {
    box(g, w, h, 0.062, CM.duct, cx, cy, DUCT_Z);
    const step = 0.046;
    if (!vertical) {
      const n = Math.floor((w - 0.04) / step);
      const start = cx - (n - 1) * step / 2;
      for (let i = 0; i < n; i++) slotMats.push(new Matrix4().compose(new Vector3(start + i * step, cy, DUCT_FRONT + 0.0014), new Quaternion(), new Vector3(0.013, Math.min(0.030, h - 0.016), 0.003)));
    } else {
      const n = Math.floor((h - 0.04) / step);
      const start = cy - (n - 1) * step / 2;
      for (let i = 0; i < n; i++) slotMats.push(new Matrix4().compose(new Vector3(cx, start + i * step, DUCT_FRONT + 0.0014), new Quaternion(), new Vector3(Math.min(0.028, w - 0.016), 0.013, 0.003)));
    }
  }
  duct(0, 0.655, 1.905, 0.048);
  duct(0, 0.420, 1.905, 0.044);
  duct(0, 0.102, 1.905, 0.048);
  duct(-0.932, 0.3785, 0.046, 0.601, true);
  duct(0.932, 0.3785, 0.046, 0.601, true);
  {
    const im = new InstancedMesh(new BoxGeometry(1, 1, 1), CM.slot, slotMats.length);
    slotMats.forEach((m, i) => im.setMatrixAt(i, m));
    im.name = 'ductSlots'; im.castShadow = false; im.receiveShadow = false;
    g.add(im);
  }

  // ---- DIN 导轨 ----
  function dinRail(x0, x1, y) {
    box(g, x1 - x0, 0.035, 0.010, CM.rail, (x0 + x1) / 2, y, SUB_Z + 0.005);
    for (let x = x0 + 0.07; x < x1 - 0.02; x += 0.17) box(g, 0.026, 0.010, 0.002, CM.slot, x, y, SUB_Z + 0.0115);
  }
  dinRail(-0.885, 0.62, 0.525);
  dinRail(-0.885, 0.52, 0.255);
  dinRail(-0.02, 0.50, 0.352);

  // ---- 设备正面贴图（Canvas） ----
  function frontMat(tex) { return new MeshBasicMaterial({ map: tex }); }
  function devFront(w, h, x, y, z, tex) {
    const m = new Mesh(new PlaneGeometry(w, h), frontMat(tex));
    m.position.set(x, y, z); g.add(m); return m;
  }
  const DB = SUB_Z + 0.010;                     // 器件背面 Z（贴在导轨正面）
  const devBox = (x, y, w, h, d, mat) => box(g, w, h, d, mat, x, y, DB + d / 2);

  function drawBreakerTex(model, rating) {
    return makeCanvasTex(128, 256, (gc, w, h) => {
      gc.fillStyle = '#eef0f2'; gc.fillRect(0, 0, w, h);
      gc.fillStyle = '#1f5fae'; gc.fillRect(0, 0, w, 40);
      gc.fillStyle = '#ffffff'; gc.font = '700 24px Arial, sans-serif'; gc.textAlign = 'center'; gc.textBaseline = 'middle';
      gc.fillText('CHNT', w / 2, 21);
      const parts = model.split(' ');
      gc.fillStyle = '#2b3035'; gc.font = '700 22px Arial, sans-serif';
      gc.fillText(parts[0], w / 2, 62);
      gc.fillText(parts[1] || '', w / 2, 86);
      gc.fillStyle = '#6a7076'; gc.font = '600 12px Arial, sans-serif';
      gc.fillText(rating, w / 2, 108);
      gc.fillStyle = '#9aa0a4';
      for (const cx of [w * 0.28, w * 0.72]) { gc.beginPath(); gc.arc(cx, 228, 8, 0, 7); gc.fill(); }
      gc.fillStyle = '#a9aeb3'; gc.font = '700 11px Arial, sans-serif'; gc.fillText('I·ON', w / 2 - 20, 142); gc.fillText('O·OFF', w / 2 + 20, 142);
      gc.strokeStyle = '#c3c6c9'; gc.lineWidth = 2; gc.strokeRect(2, 2, w - 4, h - 4);
    });
  }
  const meterTex = makeCanvasTex(256, 256, (gc, w, h) => {
    gc.fillStyle = '#15171a'; gc.fillRect(0, 0, w, h);
    gc.fillStyle = '#ff2d20'; gc.font = '900 84px Consolas, monospace'; gc.textAlign = 'center'; gc.textBaseline = 'middle';
    gc.fillText('103', w / 2, 62);
    gc.fillStyle = '#e8e8e8'; gc.font = '600 13px Arial, sans-serif'; gc.fillText('B   S   P', w / 2, 114);
    gc.fillStyle = '#48e07a'; gc.beginPath(); gc.arc(74, 114, 5, 0, 7); gc.fill();
    for (let i = 0; i < 4; i++) {
      gc.beginPath(); gc.arc(50 + i * 52, 156, 12, 0, 7); gc.fillStyle = '#2a2d31'; gc.fill(); gc.strokeStyle = '#5a5e63'; gc.lineWidth = 2; gc.stroke();
    }
    gc.fillStyle = '#c9ced3'; gc.font = '600 14px Arial, sans-serif'; gc.fillText('CH1    CH2    CH3    CH4', w / 2, 184);
    gc.fillStyle = '#8d949b'; gc.font = '600 12px Arial, sans-serif'; gc.fillText('24V+  TR1  TR2  TR3  TR4  COM', w / 2, 210);
    gc.fillStyle = '#1f5fae'; gc.fillRect(92, 222, 72, 24);
    gc.fillStyle = '#e8eef5'; gc.font = '600 13px Arial, sans-serif'; gc.fillText('RS232', 128, 235);
  });
  const vfdTex = makeCanvasTex(160, 256, (gc, w, h) => {
    gc.fillStyle = '#383c40'; gc.fillRect(0, 0, w, h);
    gc.fillStyle = '#e9eef2'; gc.font = '700 15px Arial, sans-serif'; gc.textAlign = 'left'; gc.textBaseline = 'middle';
    gc.fillText('SIEMENS', 10, 16);
    gc.fillStyle = '#c9d2d8'; gc.font = '600 12px Arial, sans-serif'; gc.textAlign = 'right'; gc.fillText('SINAMICS V20', w - 8, 34);
    gc.fillStyle = '#b7c6a0'; gc.fillRect(14, 50, w - 28, 44);
    gc.fillStyle = '#2c3326'; gc.font = '700 34px Consolas, monospace'; gc.textAlign = 'center'; gc.fillText('30.00', w / 2, 73);
    // 按钮排
    const btn = (x, col, txt) => { gc.fillStyle = col; gc.fillRect(x, 112, 28, 24); gc.fillStyle = '#fff'; gc.font = '700 14px Arial'; gc.textAlign = 'center'; gc.fillText(txt, x + 14, 125); };
    btn(12, '#c0392b', 'O'); btn(46, '#2f8f4e', 'I'); btn(80, '#8d949b', 'M'); btn(114, '#5a6067', 'OK');
    // 黄色警示
    gc.fillStyle = '#f2c21f'; gc.beginPath(); gc.moveTo(26, 186); gc.lineTo(40, 210); gc.lineTo(12, 210); gc.closePath(); gc.fill();
    gc.fillStyle = '#1c1c1c'; gc.font = '900 16px Arial'; gc.textAlign = 'center'; gc.fillText('!', 26, 203);
    gc.fillStyle = '#e8edf0'; gc.font = '700 12px Arial'; gc.textAlign = 'left'; gc.fillText('DANGER', 48, 186);
    gc.fillStyle = '#9aa2a8'; gc.font = '500 9px Arial'; gc.fillText('RISK OF ELECTRIC SHOCK', 48, 199); gc.fillText('HAZARDOUS VOLTAGE', 48, 210);
    gc.fillStyle = '#1c1f22'; gc.fillRect(8, 232, w - 16, 20);
    for (let i = 0; i < 6; i++) { gc.fillStyle = '#b8bdc2'; gc.fillRect(14 + i * 23, 236, 12, 12); }
  });
  const psuTex = makeCanvasTex(144, 256, (gc, w, h) => {
    gc.fillStyle = '#aeb4b6'; gc.fillRect(0, 0, w, h);
    gc.fillStyle = '#2f8e9b'; gc.fillRect(0, 0, w, 196);
    gc.fillStyle = '#c9302c'; gc.fillRect(12, 16, 44, 22);
    gc.fillStyle = '#ffffff'; gc.font = '900 16px Arial'; gc.textAlign = 'center'; gc.textBaseline = 'middle'; gc.fillText('MW', 34, 28);
    gc.fillStyle = '#ffffff'; gc.font = '700 13px Arial'; gc.textAlign = 'left'; gc.fillText('MEAN WELL', 12, 52);
    gc.font = '700 15px Arial'; gc.fillText('EDR-120-24', 12, 78);
    gc.font = '600 10px Arial'; gc.fillStyle = '#dfecec';
    gc.fillText('INPUT 100-240VAC 2.6A', 12, 100); gc.fillText('OUTPUT 24V 5A', 12, 114);
    gc.fillText('DIN RAIL POWER SUPPLY', 12, 128);
    gc.fillStyle = '#48e07a'; gc.beginPath(); gc.arc(120, 150, 5, 0, 7); gc.fill();
    gc.fillStyle = '#e8f0f0'; gc.font = '600 9px Arial'; gc.fillText('DC OK', 110, 166);
    gc.fillStyle = '#d8dee0'; gc.fillRect(0, 196, w, 60);
    for (let i = 0; i < 4; i++) { gc.fillStyle = '#5a6064'; gc.beginPath(); gc.arc(26 + i * 30, 212, 7, 0, 7); gc.fill(); }
    for (let i = 0; i < 3; i++) { gc.fillStyle = '#5a6064'; gc.beginPath(); gc.arc(34 + i * 36, 240, 7, 0, 7); gc.fill(); }
  });
  const switchTex = makeCanvasTex(220, 256, (gc, w, h) => {
    gc.fillStyle = '#8e959b'; gc.fillRect(0, 0, w, h);
    gc.fillStyle = '#e8edf2'; gc.font = '700 26px Arial'; gc.textAlign = 'left'; gc.textBaseline = 'middle'; gc.fillText('TP-LINK', 12, 28);
    gc.font = '600 11px Arial'; gc.fillStyle = '#c9d2d9'; gc.fillText('TL-SG2008 工业级', 12, 48);
    for (let i = 0; i < 4; i++) { gc.fillStyle = i < 2 ? '#48e07a' : '#2a2f34'; gc.beginPath(); gc.arc(20, 72 + i * 22, 5, 0, 7); gc.fill(); }
    for (let r = 0; r < 2; r++) for (let c = 0; c < 4; c++) {
      gc.fillStyle = '#1a1d20'; gc.fillRect(48 + c * 38, 70 + r * 44, 28, 26);
      gc.strokeStyle = '#5b6268'; gc.lineWidth = 2; gc.strokeRect(48 + c * 38, 70 + r * 44, 28, 26);
    }
    gc.fillStyle = '#c9d2d9'; gc.font = '600 10px Arial'; gc.textAlign = 'center';
    for (let c = 0; c < 8; c++) gc.fillText(String(c + 1), 62 + (c % 4) * 38, 152 + Math.floor(c / 4) * 44);
  });
  const plcTex = makeCanvasTex(360, 210, (gc, w, h) => {
    gc.fillStyle = '#7d8389'; gc.fillRect(0, 0, w, h);
    gc.fillStyle = '#159a8a'; gc.fillRect(10, 10, 78, 20);
    gc.fillStyle = '#ffffff'; gc.font = '700 15px Arial'; gc.textAlign = 'left'; gc.textBaseline = 'middle'; gc.fillText('SIEMENS', 14, 20);
    gc.fillStyle = '#e6ebef'; gc.font = '600 15px Arial'; gc.textAlign = 'right'; gc.fillText('SIMATIC', w - 12, 22); gc.font = '700 15px Arial'; gc.fillText('S7-1200 G2', w - 12, 42);
    gc.fillStyle = '#d4dbe0'; gc.font = '600 12px Arial'; gc.textAlign = 'left'; gc.fillText('CPU 1214C', 12, 182); gc.fillText('DC/DC/DC', 12, 197);
    // LED 矩阵
    const ledGrid = (ox, oy, cols, rows, label) => {
      gc.fillStyle = '#cfd6dc'; gc.font = '600 10px Arial'; gc.textAlign = 'left'; gc.fillText(label, ox, oy - 12);
      for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) {
        gc.fillStyle = (r < 2 && c < 3) ? '#8fe36e' : '#3d444a';
        gc.fillRect(ox + c * 13, oy + r * 14, 7, 8);
      }
      gc.fillStyle = '#b9c1c8'; gc.font = '600 8px Arial';
      for (let r = 0; r < rows; r++) gc.fillText(String(r), ox - 10, oy + r * 14 + 4);
      for (let c = 0; c < cols; c++) gc.fillText(String.fromCharCode(97 + (c >> 1)), ox + c * 13 + 1, oy + rows * 14 + 8);
    };
    ledGrid(40, 80, 8, 4, 'DI a');
    ledGrid(160, 80, 8, 4, 'DQ a');
    ledGrid(282, 80, 6, 4, 'DI b');
    gc.fillStyle = '#e8edf2'; gc.font = '700 13px Arial'; gc.textAlign = 'left'; gc.fillText('RUN / STOP', 40, 150); gc.fillText('DIAG', 282, 62);
    gc.strokeStyle = '#5b6167'; gc.lineWidth = 2; gc.strokeRect(1, 1, w - 2, h - 2);
  });
  const relayTex = makeCanvasTex(96, 200, (gc, w, h) => {
    gc.fillStyle = '#d9dbde'; gc.fillRect(0, 0, w, h);
    gc.fillStyle = '#2b62ad'; gc.fillRect(0, 0, w, 42);
    gc.fillStyle = '#ffffff'; gc.font = '700 20px Arial'; gc.textAlign = 'center'; gc.textBaseline = 'middle'; gc.fillText('CHNT', w / 2, 22);
    gc.fillStyle = '#333'; gc.font = '700 15px Arial'; gc.fillText('MY2N-J', w / 2, 62);
    gc.fillStyle = '#666'; gc.font = '600 11px Arial'; gc.fillText('DC24V', w / 2, 82);
    gc.fillStyle = '#48c878'; gc.beginPath(); gc.arc(w / 2, 112, 6, 0, 7); gc.fill();
    gc.strokeStyle = '#b5b9bd'; gc.lineWidth = 2; gc.strokeRect(2, 2, w - 4, h - 4);
  });
  const termGreyTex = makeCanvasTex(64, 128, (gc, w, h) => {
    gc.fillStyle = '#c3c6c9'; gc.fillRect(0, 0, w, h);
    gc.fillStyle = '#7d8287'; gc.fillRect(0, 60, w, 8);
    gc.fillStyle = '#8f959a'; gc.beginPath(); gc.arc(w / 2, 32, 13, 0, 7); gc.fill();
    gc.fillStyle = '#2b2f33'; gc.beginPath(); gc.arc(w / 2, 32, 5, 0, 7); gc.fill();
    gc.fillStyle = '#8f959a'; gc.beginPath(); gc.arc(w / 2, 98, 13, 0, 7); gc.fill();
    gc.fillStyle = '#2b2f33'; gc.beginPath(); gc.arc(w / 2, 98, 5, 0, 7); gc.fill();
  });
  const termBlackTex = makeCanvasTex(96, 110, (gc, w, h) => {
    gc.fillStyle = '#1c1e21'; gc.fillRect(0, 0, w, h);
    gc.fillStyle = '#9aa0a6'; gc.beginPath(); gc.arc(w / 2, 28, 14, 0, 7); gc.fill();
    gc.fillStyle = '#25282c'; gc.beginPath(); gc.arc(w / 2, 28, 6, 0, 7); gc.fill();
    gc.fillStyle = '#9aa0a6'; gc.beginPath(); gc.arc(w / 2, 82, 14, 0, 7); gc.fill();
    gc.fillStyle = '#25282c'; gc.beginPath(); gc.arc(w / 2, 82, 6, 0, 7); gc.fill();
    gc.fillStyle = '#e7e7e4'; gc.fillRect(10, 52, w - 20, 14);
  });

  // ---- 导线 / 白色线号管 收集器（按颜色合并成少量网格） ----
  const wireGeos = new Map();
  const ferruleMats = [];
  function addWire(pts, colorKey, radius = 0.0022) {
    const curve = new CatmullRomCurve3(pts.map((p) => new Vector3(p[0], p[1], p[2])));
    const geo = new TubeGeometry(curve, 18, radius, 6, false);
    if (!wireGeos.has(colorKey)) wireGeos.set(colorKey, []);
    wireGeos.get(colorKey).push(geo);
  }
  function addFerrule(x, y, z) {
    ferruleMats.push(new Matrix4().compose(new Vector3(x, y, z), new Quaternion(), new Vector3(1, 1, 1)));
  }
  // 从端子竖直段弯入线槽正面 (-0.052)
  function wireToDuct(x, yTerm, zTerm, dir, colorKey, ductY, dx = 0, radius = 0.0022, ferrule = true) {
    const s = dir;                                    // +1 向上，-1 向下
    addWire([
      [x, yTerm, zTerm],
      [x + dx * 0.3, yTerm + s * 0.016, zTerm + 0.006],
      [x + dx * 0.7, yTerm + s * 0.034, zTerm - 0.012],
      [x + dx, ductY, -0.053],
    ], colorKey, radius);
    if (ferrule) addFerrule(x + dx * 0.1, yTerm + s * 0.012, zTerm + 0.004);
  }

  // ============ 上排：断路器 ============
  const brkDefs = [
    { x: -0.833, w: 0.050, model: 'OUVT-X1', rating: 'Uc:230V~', top: ['red', 'black'], bot: ['red', 'black'] },
    { x: -0.756, w: 0.096, model: 'NXB-63 C20', rating: '400V~ 50Hz', top: ['black', 'red'], bot: ['brown', 'blue'] },
    { x: -0.656, w: 0.096, model: 'NXB-63 C16', rating: '400V~ 50Hz', top: ['red', 'black'], bot: ['blue', 'brown'] },
    { x: -0.581, w: 0.050, model: 'NXB-63 C10', rating: '230V~', top: ['red', 'black'], bot: ['red', 'blue'] },
    { x: -0.504, w: 0.096, model: 'NXBLE-32 C10', rating: '230V~ 30mA', top: ['red', 'black'], bot: ['blue', 'pe'] },
  ];
  for (const b of brkDefs) {
    const d = 0.068, frontZ = DB + d;
    devBox(b.x, 0.525, b.w, 0.088, d, CM.breakerWhite);
    devFront(b.w - 0.004, 0.084, b.x, 0.525, frontZ + 0.0012, drawBreakerTex(b.model, b.rating));
    box(g, b.w > 0.06 ? 0.046 : 0.020, 0.028, 0.016, CM.breakerBlue, b.x, 0.505, frontZ + 0.008);
    const offs = b.w > 0.06 ? [-0.022, 0.022] : [-0.011, 0.011];
    for (let i = 0; i < 2; i++) {
      const tx = b.x + offs[i], zt = DB + 0.036;
      wireToDuct(tx, 0.569, zt, +1, b.top[i], 0.647, (i ? 1 : -1) * 0.004, 0.0023);
      wireToDuct(tx, 0.481, zt, -1, b.bot[i], 0.432, (i ? -1 : 1) * 0.004, 0.0023);
    }
  }

  // ============ 上排：黑色数显表 ============
  {
    const cx = -0.385, cy = 0.525, w = 0.14, h = 0.14, d = 0.088, frontZ = DB + d;
    devBox(cx, cy, w, h, d, CM.meterBlack);
    devFront(w - 0.006, h - 0.006, cx, cy, frontZ + 0.0012, meterTex);
    // 底部绿色接线端子
    box(g, 0.072, 0.016, 0.022, CM.meterGreen, cx - 0.02, 0.451, frontZ - 0.002);
    const cols = ['brown', 'red', 'blue', 'black'];
    for (let i = 0; i < 4; i++) {
      const tx = cx - 0.045 + i * 0.016;
      wireToDuct(tx, 0.443, DB + d - 0.008, -1, cols[i], 0.432, 0.004 * (i - 1.5), 0.0019);
    }
    // RS232 插头 + 灰色通讯线
    box(g, 0.022, 0.016, 0.016, CM.plug, cx + 0.038, 0.512, frontZ + 0.008);
    addWire([[cx + 0.044, 0.512, frontZ + 0.014], [cx + 0.055, 0.503, frontZ + 0.034], [cx + 0.066, 0.470, 0.008], [cx + 0.075, 0.430, -0.053]], 'grey', 0.0038);
    // 顶部两线进上排线槽
    wireToDuct(cx - 0.03, 0.597, DB + 0.04, +1, 'red', 0.647, -0.004, 0.002);
    wireToDuct(cx + 0.03, 0.597, DB + 0.04, +1, 'black', 0.647, 0.004, 0.002);
  }

  // ============ 上排：透明继电器模块 ============
  {
    const cx = -0.267, cy = 0.525, w = 0.06, h = 0.085;
    box(g, w, 0.026, 0.05, CM.breakerWhite, cx, cy - 0.029, DB + 0.028);
    const cover = box(g, w - 0.004, h * 0.78, 0.038, CM.clearCover, cx, cy + 0.012, DB + 0.055);
    cover.castShadow = false; cover.userData.noAO = true;
    box(g, 0.022, 0.026, 0.012, CM.breakerBlue, cx - 0.008, cy + 0.012, DB + 0.042);
    box(g, 0.012, 0.030, 0.010, CM.breakerWhite, cx + 0.014, cy + 0.012, DB + 0.040);
    wireToDuct(cx - 0.014, 0.568, DB + 0.04, +1, 'red', 0.647, -0.004, 0.0019);
    wireToDuct(cx + 0.014, 0.568, DB + 0.04, +1, 'black', 0.647, 0.004, 0.0019);
    wireToDuct(cx - 0.014, 0.482, DB + 0.04, -1, 'blue', 0.432, -0.004, 0.0019);
    wireToDuct(cx + 0.014, 0.482, DB + 0.04, -1, 'blue', 0.432, 0.006, 0.0019);
  }

  // ============ 上排：灰色端子排（30 位 + 上下接线） ============
  {
    const n = 30, pitch = 0.026, x0 = -0.20 + pitch / 2, y = 0.525;
    const bodyGeo = new BoxGeometry(0.022, 0.054, 0.054);
    const bodies = new InstancedMesh(bodyGeo, CM.termGrey, n);
    const faces = new InstancedMesh(new PlaneGeometry(0.022, 0.054), frontMat(termGreyTex), n);
    for (let i = 0; i < n; i++) {
      const x = x0 + i * pitch;
      bodies.setMatrixAt(i, new Matrix4().makeTranslation(x, y, DB + 0.027));
      faces.setMatrixAt(i, new Matrix4().makeTranslation(x, y, DB + 0.054 + 0.001));
    }
    bodies.name = 'termStrip'; g.add(bodies); g.add(faces);
    const topCols = ['brown', 'red', 'black', 'brown', 'red', 'black', 'brown', 'red', 'brown', 'red', 'black', 'blue', 'white', 'brown', 'red', 'black', 'brown', 'red', 'brown', 'red', 'black', 'brown', 'red', 'blue', 'white', 'brown', 'red', 'black', 'brown', 'red'];
    const botCols = ['brown', 'blue', 'brown', 'red', 'blue', 'brown', 'red', 'blue', 'blue', 'blue', 'brown', 'blue', 'blue', 'blue', 'blue', 'blue', 'blue', 'blue', 'brown', 'blue', 'blue', 'blue', 'blue', 'blue', 'blue', 'blue', 'blue', 'brown', 'blue', 'blue'];
    for (let i = 0; i < n; i++) {
      const x = x0 + i * pitch, zt = DB + 0.03;
      wireToDuct(x, 0.552, zt, +1, topCols[i], 0.648, ((i % 3) - 1) * 0.004, 0.0016);
      wireToDuct(x, 0.498, zt, -1, botCols[i], 0.432, (((i + 1) % 3) - 1) * 0.004, 0.0016);
    }
  }

  // ============ 下排：SINAMICS V20 变频器 ============
  {
    const cx = -0.795, cy = 0.2675, w = 0.16, h = 0.225, d = 0.155, frontZ = DB + d;
    devBox(cx, cy, w, h, d, CM.vfdDark);
    devFront(w - 0.012, h - 0.012, cx, cy, frontZ + 0.0012, vfdTex);
    // 顶部 2 根进线
    wireToDuct(cx - 0.03, 0.380, DB + 0.05, +1, 'red', 0.418, -0.005, 0.0024);
    wireToDuct(cx + 0.03, 0.380, DB + 0.05, +1, 'black', 0.418, 0.005, 0.0024);
    // 底部 5 根出线
    const cols = ['red', 'black', 'blue', 'brown', 'pe'];
    for (let i = 0; i < 5; i++) {
      const tx = cx - 0.05 + i * 0.025;
      wireToDuct(tx, 0.155, DB + 0.05, -1, cols[i], 0.104, (i - 2) * 0.006, 0.0022);
    }
  }

  // ============ 下排：明纬 EDR-120-24 开关电源 ============
  {
    const cx = -0.6375, cy = 0.258, w = 0.105, h = 0.185, d = 0.135, frontZ = DB + d;
    devBox(cx, cy, w, h, d, CM.psuMetal);
    devFront(w - 0.008, h - 0.008, cx, cy, frontZ + 0.0012, psuTex);
    // 顶部绿色端子排 + 4 线（V- V- V+ V+）
    box(g, 0.085, 0.018, 0.024, CM.meterGreen, cx, 0.356, DB + 0.06);
    const topCols = ['blue', 'blue', 'red', 'red'];
    for (let i = 0; i < 4; i++) {
      const tx = cx - 0.0315 + i * 0.021;
      wireToDuct(tx, 0.364, DB + 0.06, +1, topCols[i], 0.418, (i - 1.5) * 0.004, 0.002);
    }
    // 底部 L N PE 端子
    const botCols = ['brown', 'blue', 'pe'];
    for (let i = 0; i < 3; i++) {
      const tx = cx - 0.026 + i * 0.026;
      wireToDuct(tx, 0.161, DB + 0.06, -1, botCols[i], 0.104, (i - 1) * 0.005, 0.0022);
    }
  }

  // ============ 下排：TP-LINK TL-SG2008 交换机 + 绿色网线 ============
  {
    const cx = -0.5075, cy = 0.262, w = 0.095, h = 0.135, d = 0.115, frontZ = DB + d;
    devBox(cx, cy, w, h, d, CM.deviceGrey);
    devFront(w - 0.006, h - 0.006, cx, cy, frontZ + 0.0012, switchTex);
    // 网口插头（3 个）
    for (const [px, py, col] of [[-0.02, 0.028, 'green'], [-0.02, -0.012, 'green'], [0.012, 0.028, 'grey']]) {
      box(g, 0.016, 0.013, 0.022, CM.plug, cx + px - 0.008, cy + py - 0.008, frontZ + 0.011);
    }
    // 绿色网线 1：交换机 → 底部线槽
    addWire([[cx - 0.028, cy + 0.02, frontZ + 0.02], [cx - 0.022, cy + 0.005, 0.085], [cx - 0.008, 0.155, 0.075], [cx + 0.004, 0.104, -0.053]], 'green', 0.0036);
    // 绿色网线 2：交换机 → PLC 顶部网口
    addWire([[cx - 0.028, cy - 0.02, frontZ + 0.02], [cx - 0.01, cy - 0.045, 0.075], [cx + 0.06, 0.30, 0.06], [-0.42, 0.345, 0.03], [-0.415, 0.35, -0.01]], 'green', 0.0036);
    // 灰色网线：交换机 → 底部线槽
    addWire([[cx + 0.004, cy + 0.02, frontZ + 0.02], [cx + 0.018, 0.18, 0.07], [cx + 0.03, 0.135, 0.015], [cx + 0.034, 0.104, -0.053]], 'grey', 0.0036);
  }

  // ============ 下排：SIEMENS S7-1200 G2 CPU 1214C ============
  {
    const cx = -0.295, cy = 0.265, w = 0.27, h = 0.16, d = 0.118, frontZ = DB + d;
    devBox(cx, cy, w, h, d, CM.plcGrey);
    devFront(w - 0.008, h - 0.008, cx, cy, frontZ + 0.0012, plcTex);
    // 顶部蓝色线束（10 根）进中排线槽
    for (let i = 0; i < 10; i++) {
      const tx = cx - 0.115 + i * 0.025;
      const col = (i === 4 || i === 9) ? 'white' : 'blue';
      wireToDuct(tx, 0.346, DB + 0.05, +1, col, 0.415, (i - 4.5) * 0.0035, 0.0018);
    }
    // 底部出线（6 根）进下线槽
    const bcols = ['blue', 'brown', 'blue', 'red', 'blue', 'brown'];
    for (let i = 0; i < 6; i++) {
      const tx = cx - 0.10 + i * 0.04;
      wireToDuct(tx, 0.185, DB + 0.045, -1, bcols[i], 0.104, (i - 2.5) * 0.007, 0.002);
    }
    // 顶部 Pro。fiNet 网口（绿色网线已从交换机接入）
    box(g, 0.024, 0.018, 0.01, CM.plug, cx - 0.12, 0.347, DB + 0.028);
  }

  // ============ 下排：CHNT 中间继电器 ×8 + 上方黑色端子排 ×10 ============
  {
    // 黑色端子排
    const nb = 10, pitchB = 0.05, bx0 = 0.025, by = 0.352;
    const bBodies = new InstancedMesh(new BoxGeometry(0.042, 0.046, 0.062), CM.termBlack, nb);
    const bFaces = new InstancedMesh(new PlaneGeometry(0.042, 0.046), frontMat(termBlackTex), nb);
    for (let i = 0; i < nb; i++) {
      const x = bx0 + i * pitchB;
      bBodies.setMatrixAt(i, new Matrix4().makeTranslation(x, by, DB + 0.031));
      bFaces.setMatrixAt(i, new Matrix4().makeTranslation(x, by, DB + 0.062 + 0.001));
    }
    bBodies.name = 'blackTerminals'; g.add(bBodies); g.add(bFaces);

    // 继电器 ×8
    const nr = 8, pitchR = 0.06, rx0 = 0.024, ry = 0.255;
    for (let i = 0; i < nr; i++) {
      const x = rx0 + i * pitchR, d = 0.072, frontZ = DB + d;
      devBox(x, ry, 0.048, 0.10, d, CM.relayGrey);
      devFront(0.044, 0.096, x, ry, frontZ + 0.0012, relayTex);
      // 继电器底座（略突出的蓝灰座）
      box(g, 0.05, 0.022, 0.04, CM.relayBlue, x, ry - 0.042, DB + 0.02);
      // 底部 2 根蓝色线进下线槽
      wireToDuct(x - 0.013, 0.205, DB + 0.04, -1, 'blue', 0.104, -0.006, 0.0017);
      wireToDuct(x + 0.013, 0.205, DB + 0.04, -1, 'blue', 0.104, 0.006, 0.0017);
    }
    // 黑色端子上下接线
    for (let i = 0; i < nb; i++) {
      const x = bx0 + i * pitchB;
      const tcol = i % 3 === 0 ? 'red' : 'brown';
      wireToDuct(x, 0.376, DB + 0.03, +1, tcol, 0.418, (i % 2 ? 1 : -1) * 0.005, 0.0019);
      // 下方 → 继电器顶部（一一错位捆扎）
      const ri = Math.min(nr - 1, Math.floor(i * nr / nb));
      const rx = rx0 + ri * pitchR + (i % 2 ? 0.012 : -0.012);
      addWire([
        [x, 0.329, DB + 0.03],
        [x, 0.318, DB + 0.02],
        [rx, 0.313, DB + 0.03],
        [rx, 0.305, DB + 0.05],
      ], tcol, 0.0019);
      addFerrule(x, 0.325, DB + 0.035);
    }
  }

  // ============ 左侧竖向粗电源电缆（红/黑）+ 黄绿接地线 ============
  {
    const wires = [['red', -0.900, 0.0042], ['black', -0.890, 0.0042], ['red', -0.880, 0.0042], ['black', -0.870, 0.0042]];
    for (const [col, x, r] of wires) {
      addWire([[x, 0.118, -0.062], [x - 0.002, 0.28, -0.057], [x + 0.002, 0.48, -0.057], [x, 0.642, -0.058]], col, r);
    }
    addWire([[-0.863, 0.12, -0.056], [-0.861, 0.30, -0.052], [-0.864, 0.50, -0.052], [-0.861, 0.64, -0.058]], 'pe', 0.0024);
  }

  // ---- 合并导线（每种颜色 1 个网格）并生成线号管实例 ----
  for (const [colKey, geos] of wireGeos) {
    const merged = mergeGeometries(geos, false);
    for (const gg of geos) gg.dispose();
    if (!merged) continue;
    const wm = new Mesh(merged, WM[colKey]);
    wm.name = 'wires_' + colKey;
    wm.castShadow = false; wm.receiveShadow = false;
    g.add(wm);
  }
  {
    const sleeveGeo = new CylinderGeometry(0.0029, 0.0029, 0.014, 10);
    const sleeves = new InstancedMesh(sleeveGeo, WM.white, ferruleMats.length);
    const ringGeo = new CylinderGeometry(0.0030, 0.0030, 0.0038, 10);
    const rings = new InstancedMesh(ringGeo, WM.black, ferruleMats.length);
    ferruleMats.forEach((m, i) => { sleeves.setMatrixAt(i, m); rings.setMatrixAt(i, m); });
    sleeves.name = 'ferrules'; rings.name = 'ferruleMarks';
    sleeves.castShadow = false; rings.castShadow = false;
    g.add(sleeves, rings);
  }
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

  // 照片 67 / 88：端部有收口的导板，后段为阶梯侧挡。
  function guidePlate(points, z) {
    const contour = new Shape(points.map(([x,d])=>new Vector2(x,-d)));
    const geometry = new ExtrudeGeometry(contour,{
      depth:.005,bevelEnabled:true,bevelThickness:.0006,bevelSize:.0006,bevelSegments:2
    });
    const plate = new Mesh(geometry,MAT.aluBrushed);
    plate.rotation.x=-Math.PI/2;
    plate.position.set(cx,.8876,z);
    plate.castShadow=plate.receiveShadow=true;
    g.add(plate);
  }
  guidePlate([[-.157,-.062],[-.052,-.062],[-.052,-.045],[-.043,-.039],
    [-.043,.009],[-.021,.047],[-.015,.052],[-.008,.055],[.008,.055],[.015,.052],
    [.021,.047],[.043,.009],[.043,-.039],[.052,-.045],[.052,-.062],
    [.157,-.062],[.157,.088],[-.157,.088]],CV.pickZ);
  for (const dx of [-.144,.144]) for (const dz of [-.045,.072])
    addScrew(g,cx+dx,.8932,CV.pickZ+dz,0,1,0,.82);
  guidePlate([[.158,-.376],[.158,.016],[.088,.016],[.088,-.11],
    [.078,-.11],[.078,-.25],[.068,-.25],[.068,-.376]],0);
  for (const z of [-.358,-.19,-.001]) addScrew(g,cx+.146,.8932,z,0,1,0,.82);


  // 侧梁上的两组对射光电传感器（黑色探头 + 白色反光板 + 红色信号线，走向与实机一致）
  for (const sz of [0.21, 0.072]) {
    // 右侧探头
    box(g, 0.022, 0.036, 0.05, MAT.sensorBody, cx + 0.15, 0.906, sz);
    cyl(g, 0.0075, 0.0075, 0.01, MAT.dark, cx + 0.137, 0.906, sz, { axis: 'x', seg: 16 });
    box(g, 0.03, 0.012, 0.06, MAT.aluBright, cx + 0.15, 0.889, sz);
    // 左侧白色圆形反光片 + 支架
    const ref = cyl(g, 0.015, 0.015, 0.008, MAT.reflector, cx - 0.148, 0.906, sz, { axis: 'x', seg: 20 });
    box(g, 0.02, 0.012, 0.045, MAT.aluBright, cx - 0.15, 0.889, sz);
    // 红色信号线：探头 → 侧梁外侧线卡（不悬空）
    box(g, 0.01, 0.016, 0.016, MAT.dark, cx + 0.161, 0.848, sz - 0.018);
    tube(g, [
      [cx + 0.160, 0.893, sz + 0.012],
      [cx + 0.170, 0.878, sz + 0.004],
      [cx + 0.165, 0.858, sz - 0.012],
      [cx + 0.161, 0.850, sz - 0.018],
    ], 0.0023, MAT.redCable, 20, 6);
  }

  // 后上方：视觉相机立柱（铝型材 + 相机 + 镜头 + 环形光源 + 线缆）
  const postX = -0.66, postZ = -0.44;
  addExtrusion(g, 0.84, postX, TABLE_Y + 0.42, postZ, 'y', 0.04);
  box(g, 0.07, 0.01, 0.07, MAT.aluBrushed, postX, TABLE_Y + 0.005, postZ);
  for (const sp of [[-0.025, -0.025], [0.025, -0.025], [-0.025, 0.025], [0.025, 0.025]]) addScrew(g, postX + sp[0], TABLE_Y + 0.01, postZ + sp[1], 0, 1, 0, 0.7);
  addExtrusion(g, 0.24, postX + 0.12, 1.56, postZ, 'x', 0.04);
  box(g, 0.012, 0.046, 0.046, MAT.dark, postX + 0.244, 1.56, postZ);
  // 相机（白色圆盘形工业相机 + 黑色镜头，垂直向下）
  const camX = CV.x, camY = 1.50;
  // 白色圆形相机罩（对应实机照片 8b78 的白色圆盘机身）
  cyl(g, 0.044, 0.044, 0.044, MAT.white, camX, camY + 0.020, postZ, { seg: 36 });
  cyl(g, 0.046, 0.046, 0.006, MAT.aluBright, camX, camY - 0.004, postZ, { seg: 36 });
  for (let i = 0; i < 4; i++) {
    const a2 = Math.PI / 4 + i * Math.PI / 2;
    addScrew(g, camX + Math.cos(a2) * 0.036, camY - 0.007, postZ + Math.sin(a2) * 0.036, 0, -1, 0, 0.5);
  }
  // 黑色镜头组
  cyl(g, 0.024, 0.027, 0.020, MAT.black, camX, camY - 0.016, postZ, { seg: 30 });
  cyl(g, 0.017, 0.019, 0.014, MAT.dark, camX, camY - 0.029, postZ, { seg: 28 });
  cyl(g, 0.010, 0.010, 0.004, MAT.chrome, camX, camY - 0.036, postZ, { seg: 22 });
  // 环形光源 + 8 颗 LED（贴在镜头外围）
  const ring = new Mesh(new TorusGeometry(0.035, 0.0038, 10, 36), MAT.ringLight);
  ring.rotation.x = Math.PI / 2; ring.position.set(camX, camY - 0.026, postZ); ring.castShadow = true; g.add(ring);
  for (let i = 0; i < 8; i++) {
    const a2 = i / 8 * Math.PI * 2;
    const rl = new Mesh(new SphereGeometry(0.0032, 10, 8), MAT.ringLed);
    rl.position.set(camX + Math.cos(a2) * 0.031, camY - 0.030, postZ + Math.sin(a2) * 0.031);
    g.add(rl);
  }
  // 相机连接支架（横臂到相机）
  box(g, 0.05, 0.034, 0.07, MAT.aluBrushed, camX, 1.558, postZ - 0.004);
  // 绿色线缆：从相机顶部绕到立柱
  cyl(g, 0.008, 0.010, 0.016, MAT.dark, camX + 0.012, camY + 0.049, postZ, { seg: 14 });
  tube(g, [
    [camX + 0.012, camY + 0.056, postZ], [camX - 0.035, camY + 0.115, postZ - 0.005],
    [postX + 0.135, 1.635, postZ], [postX + 0.05, 1.56, postZ + 0.005], [postX, 1.50, postZ + 0.02],
  ], 0.006, MAT.greenCable, 32, 8);
  // 黑色电源线
  tube(g, [
    [camX - 0.022, camY + 0.042, postZ + 0.012], [postX + 0.16, 1.61, postZ + 0.02], [postX + 0.03, 1.52, postZ + 0.03], [postX, 1.42, postZ + 0.035],
  ], 0.0035, MAT.rubber, 24, 6);
  // 立柱上小接线盒
  box(g, 0.045, 0.07, 0.028, MAT.dark, postX + 0.01, 1.40, postZ + 0.03);

}
// ---------- 推料机构：三筒上料 + 三推料气缸（传送带左侧的抬高铝台面） ----------
const FEEDER = {
  x: CONFIG.feeder.x,
  zs: CONFIG.feeder.zs,
  deckTop: CONFIG.feeder.deckTop,
  baseY: CONFIG.feeder.deckTop + H / 2,
  slot: H + 0.0003,
  max: CONFIG.feeder.max,
  endX: CV.x,
  stroke: 0.212,
  rodLen: 0.292,
  rodRestX: -0.828,
  barrelY: 0.908,
  tubeH: 0.25, tubeW: 0.072, tubeT: 0.004,
  stations: {},
};
function feederBlockY(x) {
  x -= .031; // 尾沿离开斜坡后才落至皮带平面
  if (x <= -0.545) return FEEDER.deckTop + H / 2;
  if (x >= -0.49) return BELT_TOP + H / 2;
  const k = (x + 0.545) / 0.055;
  return lerp(0.895, 0.878, k) + H / 2;
}
{
  const fg = new Group(); fg.name = 'feeder'; world.add(fg);
  const DECK_Y = FEEDER.deckTop;                                   // 0.895
  const DECK_X0 = -1.005, DECK_X1 = -0.612, DECK_Z0 = -0.40, DECK_Z1 = 0.02;
  const dW = DECK_X1 - DECK_X0, dD = DECK_Z1 - DECK_Z0;
  const dCx = (DECK_X0 + DECK_X1) / 2, dCz = (DECK_Z0 + DECK_Z1) / 2;
  // 抬高的拉丝铝台面板（厚度 0.012，顶面 0.895）
  const deck = box(fg, dW, 0.012, dD, MAT.aluBrushed, dCx, DECK_Y - 0.006, dCz);
  for (const bx of [DECK_X0 + 0.03, DECK_X1 - 0.035]) for (const bz of [DECK_Z0 + 0.03, dCz - 0.04, DECK_Z1 - 0.03]) {
    addScrew(fg, bx, DECK_Y, bz, 0, 1, 0, 0.7);
  }
  // 40×40 铝型材支腿（从原台面 0.76 升到台面板底 0.883）
  const legH = 0.883 - TABLE_Y;
  for (const lx of [-0.975, -0.645]) for (const lz of [-0.375, -0.005]) {
    const leg = addExtrusion(fg, legH, lx, TABLE_Y + legH / 2, lz, 'y', 0.04);
    for (const fx of [-0.014, 0.014]) cyl(fg, 0.004, 0.004, 0.006, MAT.steel, lx + fx, TABLE_Y + 0.003, lz + 0.015, { seg: 10 });
  }

  for (const type of TYPES) {
    const zi = FEEDER.zs[type];
    const sg = new Group(); sg.position.set(FEEDER.x, 0, zi); fg.add(sg);
    FEEDER.stations[type] = { type, z: zi, rod: null };

    // ---- 滑槽：过桥板（跨过皮带侧梁）+ 下坡板 ----
    const bridge = box(fg, 0.092, 0.008, 0.066, MAT.aluBrushed, -0.590, DECK_Y - 0.004, zi);
    const ramp = box(fg, 0.064, 0.004, 0.066, MAT.aluBrushed, -0.515, 0.8838, zi, 0, 0, -0.275);
    // 两侧导向条（限制料块沿 X 直线滑出）
    for (const sz of [-1, 1]) {
      const rail = box(fg, 0.165, 0.010, 0.006, MAT.aluBright, -0.6315, DECK_Y + 0.005, zi + sz * 0.035);
    }

    // ---- 透明料筒（-X 进推杆，+X 出料；底部留出推料口） ----
    const TW = FEEDER.tubeW, TT = FEEDER.tubeT, TH = FEEDER.tubeH, HX = TW / 2;
    const tubeBase = DECK_Y;
    const yCut = H + 0.008;                    // 底部开口高度（一块料高 + 间隙）
    const wall = (w, h, d, x, y, z, mat, ex, ey, ez) => {
      const m = box(sg, w, h, d, mat, x, y, z);
      m.castShadow = false; m.receiveShadow = false; m.userData.noAO = true;
      m.renderOrder = mat === MAT.acrylic ? 2 : 3;
      return m;
    };
    if (type === 'round') {
      // 圆料管留底部进出料口，上沿为空心切口。
      const profile = [[.031,yCut],[.034,yCut],[.034,TH],[.031,TH],[.031,yCut]]
        .map(([r,y])=>new Vector2(r,tubeBase+y));
      const barrel = new Mesh(new LatheGeometry(profile,48),MAT.acrylic);
      barrel.renderOrder=2;sg.add(barrel);
      for(const y of [yCut,TH]){
        const ring = new Mesh(new TorusGeometry(.0325,.0016,8,48),MAT.acrylicEdge);
        ring.rotation.x=Math.PI/2;ring.position.y=tubeBase+y;ring.renderOrder=3;sg.add(ring);
      }
      for(const sign of [-1,1]) box(sg,.074,yCut,.006,MAT.alu,0,tubeBase+yCut/2,sign*.033);
    } else {

    // 两侧整墙（±Z）
    wall(TW, TH, TT, 0, tubeBase + TH / 2, HX - TT / 2, MAT.acrylic, 0, 0.04, 0.085);
    wall(TW, TH, TT, 0, tubeBase + TH / 2, -HX + TT / 2, MAT.acrylic, 0, 0.04, -0.085);
    // 进料/出料侧（±X）底部开口：从一块料高之上开始
    wall(TT, TH - yCut, TW, -HX + TT / 2, tubeBase + yCut + (TH - yCut) / 2, 0, MAT.acrylic, -0.09, 0.04, 0);
    wall(TT, TH - yCut, TW, HX - TT / 2, tubeBase + yCut + (TH - yCut) / 2, 0, MAT.acrylic, 0.09, 0.04, 0);
    // 玻璃棱边 + 顶口边框（折射高光）
    for (const ex of [-1, 1]) for (const ez of [-1, 1]) {
      wall(0.005, TH, 0.005, ex * (HX - 0.0025), tubeBase + TH / 2, ez * (HX - 0.0025), MAT.acrylicEdge, ex * 0.09, 0.03, ez * 0.09);
    }
    wall(TW, 0.005, 0.005, 0, tubeBase + TH - 0.0025, HX - 0.0025, MAT.acrylicEdge, 0, 0.075, 0.095);
    wall(TW, 0.005, 0.005, 0, tubeBase + TH - 0.0025, -HX + 0.0025, MAT.acrylicEdge, 0, 0.075, -0.095);
    wall(0.005, 0.005, TW, HX - 0.0025, tubeBase + TH - 0.0025, 0, MAT.acrylicEdge, 0.095, 0.075, 0);
    wall(0.005, 0.005, TW, -HX + 0.0025, tubeBase + TH - 0.0025, 0, MAT.acrylicEdge, -0.095, 0.075, 0);
    }
    // 料筒底座固定条（±Z 两侧，带螺钉）
    for (const sz of [-1, 1]) {
      const foot = box(sg, 0.105, 0.008, 0.016, MAT.alu, 0, tubeBase + 0.004, sz * (HX + 0.012));
      for (const fx of [-0.036, 0.036]) addScrew(sg, fx, tubeBase + 0.008, sz * (HX + 0.012), 0, 1, 0, 0.62);
    }

    // ---- 推料气缸（缸体 + 端盖 + 拉杆 + 活塞杆 + 管卡 + 快插接头 + 蓝色气管） ----
    const barrel = cyl(sg, 0.013, 0.013, 0.30, MAT.cylinderBarrel, -0.198, FEEDER.barrelY, 0, { axis: 'x', seg: 30 });
    const capF = cyl(sg, 0.0148, 0.0148, 0.012, MAT.alu, -0.042, FEEDER.barrelY, 0, { axis: 'x', seg: 30 });
    const capB = cyl(sg, 0.0148, 0.0148, 0.012, MAT.alu, -0.354, FEEDER.barrelY, 0, { axis: 'x', seg: 30 });
    const gland = cyl(sg, 0.0095, 0.0095, 0.012, MAT.steel, -0.032, FEEDER.barrelY, 0, { axis: 'x', seg: 22 });
    for (const ty of [-0.017, 0.017]) {
      const tie = cyl(sg, 0.0022, 0.0022, 0.315, MAT.steel, -0.198, FEEDER.barrelY + ty, 0, { axis: 'x', seg: 8 });
    }
    const rod = cyl(sg, 0.0055, 0.0055, FEEDER.rodLen, MAT.chrome, -0.176, FEEDER.barrelY, 0, { axis: 'x', seg: 18 });
    FEEDER.stations[type].rod = rod;
    // 两个管卡（铝座 + 螺钉）
    for (const sx of [-0.298, -0.098]) {
      const saddle = box(sg, 0.03, 0.018, 0.05, MAT.alu, sx, FEEDER.barrelY - 0.006, 0);
      for (const fz of [-0.016, 0.016]) addScrew(sg, sx, FEEDER.barrelY + 0.003, fz, 0, 1, 0, 0.58);
    }
    // 快插接头（白色 + 蓝色释放环）+ 两条蓝色气管 + 汇流块
    const man = box(fg, 0.036, 0.016, 0.034, MAT.alu, FEEDER.x - 0.075, DECK_Y + 0.008, zi + 0.062);
    for (const side of [0, 1]) {
      const wx = side === 0 ? -0.955 : -0.745;
      const fit = cyl(sg, 0.006, 0.006, 0.026, MAT.consoleBody, wx - FEEDER.x, FEEDER.barrelY + 0.020, 0, { seg: 14 });
      const ring = cyl(sg, 0.0072, 0.0072, 0.005, MAT.blueFitting, wx - FEEDER.x, FEEDER.barrelY + 0.031, 0, { seg: 14 });
      const mx = FEEDER.x - 0.075 + (side ? 0.012 : -0.012);
      // 汇流块上的白色快插接头 + 蓝色释放环（对应实拍气管接头）
      cyl(fg, 0.0058, 0.0058, 0.012, MAT.consoleBody, mx, DECK_Y + 0.022, zi + 0.062, { seg: 14 });
      cyl(fg, 0.0068, 0.0068, 0.004, MAT.blueFitting, mx, DECK_Y + 0.029, zi + 0.062, { seg: 14 });
      const air = tube(fg, [
        [wx, FEEDER.barrelY + 0.034, zi],
        [wx - 0.006, FEEDER.barrelY + 0.070, zi + 0.022],
        [wx + (mx - wx) * 0.55, DECK_Y + 0.058, zi + 0.052],
        [mx, DECK_Y + 0.040, zi + 0.062],
        [mx, DECK_Y + 0.031, zi + 0.062],
      ], 0.0026, side ? MAT.consoleBody : MAT.blueFitting, 24, 6);
    }
  }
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
    const boxCable = tube(robot, [[bx - 0.018, by + 0.02, bz + 0.10], [bx - 0.02, 0.045, bz + 0.112], [bx - 0.035, 0.005, bz + 0.10]], 0.009, MAT.rubber, 20, 10);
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
  const conduit1 = tube(j1, [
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
  const conduit2 = tube(j2, [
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
  const conduit3 = tube(j3, [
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
    const fm = new Mesh(new RoundedBoxGeometry(0.013, 0.035, 0.038, 2, 0.0035), MAT.steel);
    fm.position.set(0, 0.0685, 0);
    fm.castShadow = true; fm.receiveShadow = true;
    f.add(fm);
    const pad = new Mesh(new BoxGeometry(0.0075, 0.023, 0.036), MAT.rubber);
    pad.position.set(-side * 0.01025, 0.0735, 0);   // 内侧橡胶垫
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
function graspOffset() {
  const type = M.part?.shape || M.lastShape;
  return FINGER_PAD_INNER + (type === 'hex' ? .031*Math.cos(Math.PI/6) : type === 'square' ? .026 : R_PUCK);
}
function applyGripper() {
  const off = lerp(FINGER_OPEN, graspOffset(), M.gripper);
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
  g.position.set(.843,TABLE_Y,.36);
  world.add(g);
  // 照片 82 的折弯钣金斜箱。上下边高度从面板下表面计算。
  const panel = new Group();
  panel.position.set(0,.128,0);
  panel.rotation.x = -1.12;
  g.add(panel);
  HMI.panel = panel;
  const body = rbox(panel,.382,.31,.04,.004,MAT.consoleBody);
  const side = new Shape();
  const back = panel.localToWorld(new Vector3(0,.151,-.02)).sub(g.position);
  const front = panel.localToWorld(new Vector3(0,-.151,-.02)).sub(g.position);
  side.moveTo(-front.z,0);side.lineTo(-front.z,front.y);
  side.lineTo(-back.z,back.y);side.lineTo(-back.z,0);side.closePath();
  const casing = new Mesh(new ExtrudeGeometry(side,{depth:.374,bevelEnabled:false}),MAT.consoleBody);
  casing.rotation.y=Math.PI/2;casing.position.x=-.187;
  casing.castShadow=casing.receiveShadow=true;g.add(casing);
  addScrew(panel,-.18,0,.02,0,0,1,.75);
  const bezel = new MeshStandardMaterial({color:0x98999c,roughness:.36,metalness:.45});
  rbox(panel,.256,.192,.011,.004,MAT.aluBright,-.042,0,.0255);
  rbox(panel,.241,.183,.003,.002,bezel,-.042,0,.0325);
  const mcgs = new Mesh(new PlaneGeometry(.045,.01125), MAT.mcgsLabel);
  mcgs.position.set(-.13,.078,.0342);panel.add(mcgs);
  box(panel,.228,.145,.003,MAT.black,-.042,0,.0355);
  const screen = new Mesh(new PlaneGeometry(.216,.136),MAT.hmiScreen);
  screen.position.set(-.042,0,.0372);


  screen.userData.noAO = true;
  screen.userData.action = 'screen';
  panel.add(screen);
  HMI.screen = screen;
  HMI.interactive.push(screen);

  // 右侧按钮列：绿(启动) 红(停止) 黑色旋钮(自动/手动) 红色急停蘑菇头
  const bx = .14;
  const mkButton = (y, mat, action, radius = 0.0175) => {
    const grp = new Group(); grp.position.set(bx, y, 0.02); grp.userData.action = action; panel.add(grp);
    const ring = new Mesh(new CylinderGeometry(0.021, 0.022, 0.007, 32), MAT.chrome);
    ring.rotation.x = Math.PI / 2; ring.position.z = 0.0035; grp.add(ring);
    const cap = new Mesh(new CylinderGeometry(radius, radius, 0.015, 26), mat);
    cap.rotation.x = Math.PI / 2; cap.position.z = 0.012; grp.add(cap);
    grp.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    HMI.interactive.push(grp);
    return grp;
  };
  HMI.btnGreen = mkButton(.102, MAT.greenBtn, 'start');
  HMI.btnRed = mkButton(.036, MAT.redBtn, 'stop');
  // 黑色选择旋钮（自动 / 手动）
  {
    const grp = new Group(); grp.position.set(bx, -.031, 0.02); grp.userData.action = 'mode'; panel.add(grp);
    const ring = new Mesh(new CylinderGeometry(0.022, 0.022, 0.007, 26), MAT.dark);
    ring.rotation.x = Math.PI / 2; ring.position.z = 0.0035; grp.add(ring);
    const knob = new Mesh(new CylinderGeometry(0.012, 0.014, 0.022, 20), MAT.black);
    knob.rotation.x = Math.PI / 2; knob.position.z = 0.015; grp.add(knob);
    const tick = new Mesh(new BoxGeometry(0.003, 0.014, 0.003), MAT.consoleBody);
    tick.position.set(0, 0.007, 0.0272); tick.rotation.z = 0.5; grp.add(tick);
    grp.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    rbox(grp,.010,.037,.012,.003,MAT.black,0,-.006,.020).rotation.z=.5;
    HMI.knob = grp;
    HMI.interactive.push(grp);
  }
  // 红色急停蘑菇头（按下时沿面板法线缩进）
  {
    const grp = new Group(); grp.position.set(bx, -.102, 0.02); grp.userData.action = 'estop'; panel.add(grp);
    const base = new Mesh(new CylinderGeometry(.021, .022, .008, 32), MAT.chrome);
    base.rotation.x = Math.PI / 2; base.position.z = 0.004; grp.add(base);
    const cap = new Group(); grp.add(cap);
    const stem = new Mesh(new CylinderGeometry(0.011, 0.013, 0.016, 20), MAT.estopRed);
    stem.rotation.x = Math.PI / 2; stem.position.z = 0.016; cap.add(stem);
    const head = new Mesh(new CylinderGeometry(0.023, 0.021, 0.016, 28), MAT.estopRed);
    head.rotation.x = Math.PI / 2; head.position.z = 0.030; cap.add(head);
    const dome = new Mesh(new SphereGeometry(0.023, 24, 12, 0, Math.PI * 2, 0, Math.PI / 2), MAT.estopRed);
    dome.rotation.x = Math.PI / 2; dome.position.z = 0.038; dome.scale.set(1, 0.14, 1); cap.add(dome);
    HMI.estopCap = cap;
    grp.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    HMI.interactive.push(grp);
  }

  // 屏幕下方的小状态指示灯
  HMI.panelLedMat = new MeshBasicMaterial({ color: 0x2c6e46 });
  const pled = new Mesh(new SphereGeometry(0.006, 12, 10), HMI.panelLedMat);
  pled.position.set(-.149, -.083, .033);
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
  g.rotation.y = 0.18;
  world.add(g);
  // 底座 + 支撑立柱（示教器斜靠）
  box(g, 0.20, 0.012, 0.15, MAT.aluBrushed, 0, 0.006, 0);
  for (const sx of [-0.085, 0.085]) for (const sz of [-0.06, 0.06]) addScrew(g, sx, 0.012, sz, 0, 1, 0, 0.8);
  addExtrusion(g, 0.15, 0, 0.087, -0.069, 'y', 0.03);
  box(g, 0.15, 0.03, 0.02, MAT.alu, 0, 0.027, 0.058);

  const pg = new Group();
  pg.position.set(0, 0.122, 0.005);
  pg.rotation.x = -0.72;
  g.add(pg);
  // 参照实机正面：左侧大屏，右侧一体式键盘，摇杆上下分别有防误触护弓。
  rbox(pg,.324,.192,.04,.016,MAT.pendBody);
  rbox(pg,.213,.168,.008,.005,MAT.black,-.022,0,.021);
  const scr = new Mesh(new PlaneGeometry(.194,.141), MAT.pendScreen);
  scr.position.set(-.022,0,.0255); scr.userData.noAO = true; pg.add(scr);
  const rail = new MeshStandardMaterial({color:0x494c50,roughness:.38});
  for (const sign of [-1,1]) rbox(pg,.122,.009,.03,.003,rail,0,sign*.098,-.002);
  rbox(pg,.069,.171,.008,.004,MAT.black,.122,0,.021);
  const keyTex = makeCanvasTex(384,924,(ctx,w,h)=>{
    ctx.fillStyle='#16181e';ctx.fillRect(0,0,w,h);
    const symbols=['I/O','↙','⇅','−','▤','≡','☰','▶','☷','◀','■','▶'];
    ctx.textAlign='center';ctx.textBaseline='middle';ctx.font='bold 52px Arial';
    ctx.strokeStyle=ctx.fillStyle='#e0e2de';ctx.lineWidth=4;
    for(let i=0;i<12;i++){
      const x=66+126*(i%3),y=[52,141,h-141,h-52][Math.floor(i/3)];
      ctx.beginPath();ctx.roundRect(x-48,y-34,96,68,14);ctx.stroke();
      ctx.fillText(symbols[i],x,y,80);
    }
  });
  const keys = new Mesh(new PlaneGeometry(.066,.166),new MeshBasicMaterial({map:keyTex}));
  keys.position.set(.122,0,.0253);pg.add(keys);
  const stickX=.122;
  cyl(pg,.026,.027,.005,MAT.pendBody,stickX,0,.028,{axis:'z',seg:36});
  for (let i=0;i<4;i++) cyl(pg,.021-i*.0025,.023-i*.0025,.004,MAT.rubber,stickX,0,.032+i*.004,{axis:'z',seg:28});
  cyl(pg,.012,.009,.017,MAT.black,stickX,0,.055,{axis:'z',seg:28});
  for (const radius of [.004,.008,.011]) {
    const ridge = new Mesh(new TorusGeometry(radius,.001,6,24),rail);
    ridge.position.set(stickX,0,.063); pg.add(ridge);
  }
  for (const sign of [-1,1]){
    tube(pg,[[-.028,.018,.028],[-.014,.036,.038],[.014,.044,.041],[.027,.035,.036],[.027,.021,.027]]
      .map(([x,y,z])=>[stickX+x,sign*y,z]),.0055,MAT.black,24,8);
    for (const x of [-.028,.027]) addScrew(pg,stickX+x,sign*.014,.0255,0,0,1,.43);
  }
  // 急停朝向操作者。
  cyl(pg,.020,.021,.005,MAT.estopYellow,-.142,0,.022,{axis:'z',seg:32});
  cyl(pg,.012,.011,.012,MAT.estopRed,-.142,0,.030,{axis:'z',seg:24});
  cyl(pg,.018,.016,.011,MAT.estopRed,-.142,0,.041,{axis:'z',seg:36});
  const rim = new Mesh(new TorusGeometry(.015,.0013,6,32),MAT.estopRed);
  rim.position.set(-.142,0,.046);pg.add(rim);
  const label = new Mesh(new PlaneGeometry(.092,.024),new MeshBasicMaterial({map:hmiPlateTex}));
  label.rotation.x=-Math.PI/2;label.position.set(0,.0125,.062);g.add(label);
  tube(g,[[.075,.114,-.016],[.118,.074,-.043],[.144,.028,-.101],[.142,.01,-.139]],.005,MAT.redCable,24,8);
  cyl(g,.011,.012,.008,MAT.black,.142,.004,-.139,{seg:20});


}

// 生成所有静态螺钉实例 + 示教器屏幕
buildScrews();
drawPendant();

/* =====================================================================
   静态网格合并（按材质合并，大幅减少 draw call；保留动态与可点击对象）
   ===================================================================== */
function mergeStaticGroup(root, opts = {}) {
  if (!root) return null;
  const stopGroups = opts.stopGroups || new Set();
  const skipMeshes = opts.skipMeshes || new Set();
  root.updateMatrixWorld(true);
  const rootInv = new Matrix4().copy(root.matrixWorld).invert();
  const buckets = new Map();
  let before = 0;
  root.traverse((o) => {
    if (!o.isMesh || o.isInstancedMesh) return;
    if (Array.isArray(o.material) || !o.material) return;
    const isGlass = (o.material === MAT.acrylic || o.material === MAT.acrylicEdge);
    if ((o.material.transparent || (o.material.transmission || 0) > 0) && !isGlass) return;
    if (skipMeshes.has(o)) return;
    for (let p = o; p && p !== root; p = p.parent) { if (stopGroups.has(p)) return; }
    let g = o.geometry.index ? o.geometry.toNonIndexed() : o.geometry.clone();
    if (!g.attributes.uv || !g.attributes.position || !g.attributes.normal) return;
    g.applyMatrix4(new Matrix4().multiplyMatrices(rootInv, o.matrixWorld));
    const ro = o.renderOrder || 0;
    let byMat = buckets.get(o.material);
    if (!byMat) { byMat = new Map(); buckets.set(o.material, byMat); }
    let b = byMat.get(ro);
    if (!b) { b = { mat: o.material, ro, geos: [], remove: [], cast: false, recv: false }; byMat.set(ro, b); }
    b.geos.push(g); b.remove.push(o);
    if (!isGlass) { b.cast = b.cast || o.castShadow; }
    b.recv = b.recv || o.receiveShadow;
    before++;
  });
  let after = 0;
  for (const [material, byMat] of buckets) {
    for (const [ro, b] of byMat) {
      let merged = null;
      try { merged = b.geos.length === 1 ? b.geos[0] : mergeGeometries(b.geos, false); } catch (e) { merged = null; }
      if (!merged) { continue; }
      for (const o of b.remove) o.parent.remove(o);
      const mesh = new Mesh(merged, material);
      if (material === MAT.acrylic || material === MAT.acrylicEdge) {
        mesh.castShadow = false; mesh.receiveShadow = false; mesh.renderOrder = ro; mesh.userData.noAO = true;
      } else {
        // 很小的合并件不投影（省阴影通道开销）
        merged.computeBoundingBox();
        const bb = merged.boundingBox;
        const small = Math.max(bb.max.x - bb.min.x, bb.max.y - bb.min.y, bb.max.z - bb.min.z) < 0.11;
        mesh.castShadow = b.cast && !small; mesh.receiveShadow = b.recv;
        if (opts.noCast) mesh.castShadow = false;
      }
      mesh.name = 'static_' + (material.name || 'mat');
      root.add(mesh);
      after++;
    }
  }
  return { before, after };
}
function optimizeScene() {
  const stats = [];
  const run = (label, root, opts) => { const r = mergeStaticGroup(root, opts); if (r) stats.push([label, r.before, r.after]); };
  const roomG = scene.getObjectByName('room');
  if (roomG) roomG.traverse((o) => { if (o.isMesh) { o.castShadow = false; o.receiveShadow = !!o.userData.keepShadow; } });
  run('room', roomG, { noCast: true });
  const bench = world.getObjectByName('bench');
  run('bench', bench, { stopGroups: new Set([DOORS.L.group, DOORS.R.group, DOORS.interior]) });
  run('electrical', DOORS.interior);
  run('doorL', DOORS.L.group); run('doorR', DOORS.R.group);
  run('conveyor', world.getObjectByName('conveyor'), { skipMeshes: new Set([...(function () { const arr = []; world.getObjectByName('conveyor').traverse((o) => { if (o.isMesh && o.material === sensorLedMat) arr.push(o); }); return arr; })()]) });
  const rods = new Set(TYPES.map((t) => FEEDER.stations[t] && FEEDER.stations[t].rod).filter(Boolean));
  run('feeder', world.getObjectByName('feeder'), { skipMeshes: rods });
  run('tray', world.getObjectByName('tray'));
  run('worktable', world.getObjectByName('worktable'));
  run('toolstand', world.getObjectByName('toolstand'));
  run('slide', world.getObjectByName('slide'));
  run('pendant', world.getObjectByName('pendant'));
  run('hmi', world.getObjectByName('hmi'), { stopGroups: new Set(HMI.interactive) });
  const jointSet = new Set([RJ.j1, RJ.j2, RJ.j3, RJ.j4, RJ.j5, RJ.j6, RJ.fingerL, RJ.fingerR]);
  run('robot_base', robot, { stopGroups: jointSet });
  for (const k of ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']) run('robot_' + k, RJ[k], { stopGroups: jointSet });
  let tb = 0, ta = 0;
  for (const s of stats) { tb += s[1]; ta += s[2]; }
  console.log('[optimize] merged static meshes:', stats.map((s) => s[0] + ' ' + s[1] + '→' + s[2]).join(', '), '| total', tb, '→', ta);
}
optimizeScene();



// ---------- 三种料块：圆形 / 方形 / 六边形（金属光泽） ----------
function makeBlockGeos() {
  const r = R_PUCK, h = H;
  const b = Math.min(0.0022, h * 0.08), boreR = r * 0.42, boreD = h * 0.28;
  const pts = [
    [0, -h / 2], [r - b, -h / 2], [r, -h / 2 + b], [r, h / 2 - b], [r - b, h / 2],
    [boreR, h / 2], [boreR, h / 2 - boreD], [0.0001, h / 2 - boreD],
  ].map(([x, y]) => new Vector2(x, y));
  const round = new LatheGeometry(pts, 44);
  round.computeVertexNormals();
  // 方形：倒角方块 52×52×44
  const square = new RoundedBoxGeometry(0.052, h, 0.052, 2, 0.003);
  // 六边形：对边朝 ±X（夹爪夹持面），对角 62mm
  const hex = new CylinderGeometry(0.031, 0.031, h, 6);
  // CylinderGeometry 默认顶点在 Z 轴，对边正对指垫。
  return { round, square, hex };
}
const blockGeos = makeBlockGeos();
const partMat = MAT.blockMetal;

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
  part: null,              // { mesh, shape, state: 'belt' | 'held', z }
  placed: [],              // 已码放到料盘的工件 Mesh
  released: false,
  manualDirty: false,
  selType: 'round',        // 当前选择的料型（圆 / 方 / 六边形）
  tubes: { round: { blocks: [] }, square: { blocks: [] }, hex: { blocks: [] } },
  push: null,              // 当前推料动画 { type, source, phase, t, ext, mesh, z }
};
let uiDirty = true;

/* =====================================================================
   料筒 / 推料气缸 / 柜门 逻辑
   ===================================================================== */
function addBlock(type, animate = true) {
  const tube = M.tubes[type];
  if (!tube) return false;
  if (tube.blocks.length >= FEEDER.max) {
    if (animate) showToast(TYPE_CN[type] + '料筒已满（最多 ' + FEEDER.max + ' 块）');
    return false;
  }
  const mesh = new Mesh(blockGeos[type], partMat);
  mesh.castShadow = true; mesh.receiveShadow = true;
  const zi = FEEDER.zs[type];
  const idx = tube.blocks.length;
  const targetY = FEEDER.baseY + idx * FEEDER.slot;
  const startY = FEEDER.deckTop + FEEDER.tubeH + H / 2 + 0.055;      // 从筒口上方落入
  const extra = animate ? Math.max(0, startY - targetY) : 0;
  const blk = { mesh, extra, fall: null, pendingDrop: false };
  if (animate && extra > 0) blk.fall = { from: extra, t: 0, dur: CONFIG.feeder.addDrop };
  mesh.position.set(FEEDER.x, targetY + extra, zi);
  scene.add(mesh);
  tube.blocks.push(blk);
  uiDirty = true;
  return true;
}
function refillTubes() {
  for (const type of TYPES) {
    for (const b of M.tubes[type].blocks) { if (b.mesh.parent) b.mesh.parent.remove(b.mesh); }
    M.tubes[type].blocks = [];
  }
  for (const type of TYPES) for (let i = 0; i < 4; i++) addBlock(type, false);
}
function setRodExt(type, ext) {
  const st = FEEDER.stations[type];
  if (st && st.rod) st.rod.position.x = (FEEDER.rodRestX - FEEDER.x) + ext * FEEDER.stroke;
}
function clearPush() {
  if (M.push) {
    const m = M.push.mesh;
    if (m && m.parent) m.parent.remove(m);
    M.push = null;
  }
  for (const type of TYPES) setRodExt(type, 0);
}
function beginPush(type, source) {
  if (M.estop) { showToast('急停中 — 请先复位'); return false; }
  if (M.push) { showToast('推料进行中，请稍候…'); return false; }
  const tube = M.tubes[type];
  if (!tube || tube.blocks.length === 0) {
    showToast('料筒空了 — 请先点击「放' + TYPE_CN[type] + '」补料');
    uiDirty = true;
    return false;
  }
  if (M.part) {
    showToast(M.part.state === 'belt' ? '皮带上已有料块，请等待当前工件完成' : '机器人正在处理工件，请稍候');
    return false;
  }
  const blk = tube.blocks.shift();
  const mesh = blk.mesh;
  blk.fall = null;
  mesh.position.set(FEEDER.x, FEEDER.baseY, FEEDER.zs[type]);
  mesh.quaternion.identity();
  // 上面的料块先保持原视觉位置；等推杆缩回时再逐块下落一格
  for (const b of tube.blocks) {
    b.extra = (b.extra || 0) + FEEDER.slot;
    b.fall = null;
    b.pendingDrop = true;
  }
  M.push = { type, source, phase: 0, t: 0, ext: 0, mesh, z: FEEDER.zs[type] };
  setRodExt(type, 0);
  uiDirty = true;
  return true;
}
function onAddBlock(type) {
  if (M.estop) { showToast('急停中 — 请先复位'); return; }
  M.selType = type;
  if (addBlock(type, true)) {
    const n = M.tubes[type].blocks.length;
    showToast('放入' + TYPE_CN[type] + '料块（筒内 ' + n + '/' + FEEDER.max + '）');
  }
  uiDirty = true;
  syncUI();
}
function onPush() {
  if (M.estop) { showToast('急停中 — 请先复位'); return; }
  const type = M.selType;
  if (beginPush(type, 'manual')) showToast('推料：推出' + TYPE_CN[type] + '料块');
  uiDirty = true;
  syncUI();
}

/* ---- 推料气缸 / 料块下落 / 柜门开合动画（每帧推进） ---- */
function stepAnimations(dtReal) {
  stepDoors(dtReal);
  if (M.estop) return;
  const T = CONFIG.feeder;
  const paused = !!(M.push && M.push.source === 'auto' && M.started && !M.running && M.mode === 'auto');
  const dt = dtReal * ((M.running && M.mode === 'auto') ? M.speed : 1);

  // 推料气缸：伸出 → 保持 → 缩回
  if (M.push && !paused) {
    const P = M.push;
    P.t += dt;
    let ext = 0;
    if (P.phase === 0) {
      const k = Math.min(P.t / T.extend, 1);
      ext = ease(k);
      const x = FEEDER.x + (FEEDER.endX - FEEDER.x) * ext;
      P.mesh.position.set(x, feederBlockY(x), P.z);
      if (k >= 1) { P.phase = 1; P.t = 0; }
    } else if (P.phase === 1) {
      ext = 1;
      P.mesh.position.set(FEEDER.endX, feederBlockY(FEEDER.endX), P.z);
      if (P.t >= T.hold) {
        P.phase = 2; P.t = 0;
        M.part = { mesh: P.mesh, shape: P.type, state: 'belt', z: P.z };

        uiDirty = true;
      }
    } else {
      const k = Math.min(P.t / T.retract, 1);
      ext = 1 - ease(k);
      if (k >= 1) {
        ext = 0; M.push = null;
        // 等活塞杆完全退回，避免上层料块穿杆。
        for (const b of M.tubes[P.type].blocks) {
          if (b.pendingDrop) { b.pendingDrop=false; b.fall={ from:b.extra, t:0, dur:T.drop }; }
        }
      }
    }
    P.ext = ext;
    setRodExt(P.type, ext);
  }

  // 料筒内料块下落 / 新放入料块从筒口落入
  for (const type of TYPES) {
    const tube = M.tubes[type];
    for (let i = 0; i < tube.blocks.length; i++) {
      const b = tube.blocks[i];
      if (b.fall) {
        b.fall.t += dt;
        const k = Math.min(b.fall.t / b.fall.dur, 1);
        b.extra = b.fall.from * (1 - k * k);
        if (k >= 1) { b.extra = 0; b.fall = null; }
      }
      b.mesh.position.set(FEEDER.x, FEEDER.baseY + i * FEEDER.slot + (b.extra || 0), FEEDER.zs[type]);
      b.mesh.quaternion.identity();
    }
  }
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
  M.lastShape = M.part.shape;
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
      M.beltOn = false;
      if (M.push) break;                                     // 推料气缸动作中，等料块落到皮带
      if (!M.part) {
        if (!beginPush(M.selType, 'auto')) {                 // 料筒空了：暂停，等补料后重新启动
          M.running = false;
          uiDirty = true;
          break;
        }
        break;                                               // 开始自动推料
      }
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
      const inner = lerp(FINGER_OPEN, graspOffset(), M.gripper) - FINGER_PAD_INNER;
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
  clearPush();
  clearTray();
  M.selType = 'round';
  refillTubes();
  const from = M.angles.slice(), gripFrom = M.gripper;
  M.lastShape = null;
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
  for (let i = 0; i < 6; i++) {
    const lbl = M.angles[i].toFixed(1) + '°';
    if (jointRows[i].label.textContent !== lbl) jointRows[i].label.textContent = lbl;
    if (document.activeElement !== jointRows[i].slider) {
      const v = Math.round(M.angles[i] * 2) / 2;
      if (parseFloat(jointRows[i].slider.value) !== v) jointRows[i].slider.value = v;
    }
  }

  // 柜门按钮
  const doorsOpen = DOORS.L.target > 0.5 || DOORS.R.target > 0.5;
  if (uiCache.doorsOpen !== doorsOpen) {
    uiCache.doorsOpen = doorsOpen;
    $('btnDoors').classList.toggle('on', doorsOpen);
    $('btnDoors').textContent = doorsOpen ? '🚪 关闭柜门' : '🚪 打开柜门';
  }

  // 料筒按钮计数 / 当前料型
  if (uiCache.selType !== M.selType) {
    uiCache.selType = M.selType;
    $('selTypeHint').textContent = '当前料型：' + TYPE_CN[M.selType];
    document.querySelectorAll('.fbtn[data-add]').forEach((b) => b.classList.toggle('sel', b.dataset.add === M.selType));
  }
  for (const type of TYPES) {
    const n = M.tubes[type].blocks.length;
    const k = 'tubeCnt:' + type;
    if (uiCache[k] !== n) {
      uiCache[k] = n;
      const el = document.querySelector('.fbtn[data-add="' + type + '"] .cnt');
      if (el) el.textContent = n;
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
  // 环绕至面板背面时不能隔着外壳按按钮。
  const normal = new Vector3(0,0,1).transformDirection(HMI.panel.matrixWorld);
  if (raycaster.ray.direction.dot(normal) >= 0) return null;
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
/* 柜门点击拾取：点柜门可单独开/合该扇门 */
function pickDoor(ev) {
  const roots = [];
  for (const key of ['L', 'R']) if (DOORS[key].group) { DOORS[key].group.updateWorldMatrix(true, true); roots.push(DOORS[key].group); }
  const rect = canvas.getBoundingClientRect();
  _ndc.set(((ev.clientX - rect.left) / rect.width) * 2 - 1, -((ev.clientY - rect.top) / rect.height) * 2 + 1);
  raycaster.setFromCamera(_ndc, camera);
  const hits = raycaster.intersectObjects(roots, true);
  if (!hits.length) return null;
  let o = hits[0].object, key = null;
  while (o && !key) { key = (o.userData && o.userData.doorKey) || null; o = o.parent; }
  return key;
}
let hmiDown = null;
let doorDown = null;
canvas.addEventListener('pointerdown', (ev) => {
  if (ev.button !== 0) return;
  const hit = pickHMI(ev);
  if (hit && (hit.action || hit.onScreen)) {
    ev.stopPropagation();
    ev.preventDefault();
    hmiDown = { x: ev.clientX, y: ev.clientY, action: hit.action };
    controls.enabled = false;
    return;
  }
  const dk = pickDoor(ev);
  if (dk) {
    ev.stopPropagation();
    ev.preventDefault();
    doorDown = { x: ev.clientX, y: ev.clientY, key: dk };
    controls.enabled = false;
  }
}, { capture: true });
canvas.addEventListener('pointermove', (ev) => {
  if (hmiDown || doorDown) return;
  const hit = pickHMI(ev);
  const hover = hit ? hit.hover : null;
  if (hover !== HMI.hover) { HMI.hover = hover; uiDirty = true; }
  const dk = (!hit || (!hit.action && !hit.onScreen)) ? pickDoor(ev) : null;
  canvas.style.cursor = (hit && (hit.action || hit.onScreen)) || dk ? 'pointer' : 'grab';
});
function hmiPointerEnd(ev, fire) {
  if (hmiDown) {
    const info = hmiDown; hmiDown = null;
    controls.enabled = true;
    const moved = Math.hypot(ev.clientX - info.x, ev.clientY - info.y);
    if (fire && !moved && info.action) triggerHMI(info.action);
    return;
  }
  if (doorDown) {
    const info = doorDown; doorDown = null;
    controls.enabled = true;
    const moved = Math.hypot(ev.clientX - info.x, ev.clientY - info.y);
    if (fire && !moved) toggleDoors(info.key);
  }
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
document.querySelectorAll('.fbtn[data-add]').forEach((b) => {
  b.addEventListener('click', () => onAddBlock(b.dataset.add));
});
document.getElementById('btnPush').addEventListener('click', onPush);
document.getElementById('btnDoors').addEventListener('click', () => toggleDoors());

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
      M.part.mesh.rotateX(Math.PI); // 夹爪朝下，工件的孔仍朝上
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
    stepAnimations(dtReal);
    updateVisuals();
    controls.update();
    clampView();
    syncUI();
    renderScene();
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
  CONFIG, M, POCKETS, HOME_POSE, PICK_POSE, PICK_ABOVE_POSE, FEEDER, TYPES, TYPE_CN, DOORS, toggleDoors,
  solveIK, setJointAngles, resetAll, setMode, onStart, onPause, onStop, toggleEstop, triggerHMI, HMI, pickHMI,
  onAddBlock, onPush, beginPush, camera, controls, scene, renderer, RJ, composer, keyLight, composerTarget, setQuality,
  // 调试 / 自动化测试用：按固定步长推进仿真并立刻渲染一帧
  advance(seconds, dt = 1 / 60) {
    let t = 0;
    while (t < seconds - 1e-9) {
      const d = Math.min(dt, seconds - t);
      updateMachine(d);
      stepAnimations(d);
      updateVisuals();
      t += d;
    }
    controls.update();
    clampView();
    syncUI();
  },
  renderNow() {
    updateVisuals();
    controls.update();
    clampView();
    syncUI();
    renderScene();
  },
};
requestAnimationFrame(frame);

})();
