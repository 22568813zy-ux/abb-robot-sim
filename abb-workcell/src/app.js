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

  // 视觉工位与推料台共用皮带的坐标系，+Z 指向抓取端。
  vision: {postX:-.676, z:.024, armY:1.50, ringY:1.394},

  feeder: {                       // 三筒上料 + 推料气缸（传送带左侧，向 +X 推到皮带中心线）
    x: -0.568,                    // 料筒 / 活塞杆中心线 X
    zs: { round: -0.376, square: -0.260, hex: -0.144 }, // 圆 / 方 / 六边形 三个工位的 Z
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
// 拖动事件累积位移，每帧只积分一次，阻尼随时间而非事件频率变化。
class WorkcellControls extends OrbitControls {
  update(dt) {
    if(this.gesture && dt===undefined && !TEST)return false;
    if(dt!==undefined)this.dampingFactor=1-Math.exp(-15*Math.min(dt,.05));
    return super.update(dt);
  }
}
const controls = new WorkcellControls(camera, canvas);
controls.addEventListener('start',()=>{controls.gesture=true;});
controls.addEventListener('end',()=>{controls.gesture=false;});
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
  if(inspection){
    const t=controls.target, left=inspection.view==='left';
    t.x=MathUtils.clamp(t.x,left?-.9:.125,left?-.14:.84);
    t.y=MathUtils.clamp(t.y,.12,.64);t.z=left?.31:.14;
    camera.position.z=Math.max(camera.position.z,left?.56:.345);
    camera.lookAt(t);return;
  }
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
  if(inspection){inspectBay(inspection.view);return;}
  camera.fov=fitFov(camera.aspect);camera.updateProjectionMatrix();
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

// 保持 4× 多重采样和半浮点高光。场景只写一个颜色缓冲，房间的相机距离
// 编在其 alpha 中（机台不透明像素为 1）。不用再解析、读取单独的深度纹理。
const composerTarget = new WebGLRenderTarget(1, 1, { type: HalfFloatType, samples: 4 });
composerTarget.resolveDepthBuffer = false;
const composer = new EffectComposer(renderer, composerTarget);
composer.addPass(new RenderPass(scene, camera));
const output = new OutputPass();
composer.addPass(output);
output.needsSwap = false;
const lens = output.uniforms;
Object.assign(lens, { pixel: { value: new Vector2() }, focal: { value: 1 } });
output.material.fragmentShader = output.material.fragmentShader
  .replace('void main() {', `
    uniform vec2 pixel;
    uniform float focal;
    vec3 photograph() {
      vec4 src = texture2D(tDiffuse, vUv);
      vec2 offset = vUv - .5;
      vec3 center = src.rgb;
      float depth = src.a*64.;
      // 机台、机械臂和文字全程在焦内。多重采样边缘保留原始覆盖率。
      float blur = src.a < .24 ? smoothstep(.25,1.55,depth-focal) : 0.;
      if (blur > .001) {
        vec3 sum = center, glow = vec3(0.);
        float weight = 1.;
        vec2 ray = vec2(1.,0.);
        for (int i=0; i<12; i++) {
          ray = mat2(-.73737,.67549,-.67549,-.73737)*ray;
          vec2 uv = vUv + ray*pixel*(1.2+blur*3.5)*sqrt((float(i)+.5)/12.);
          vec4 c = texture2D(tDiffuse,uv);
          float keep = 1.-smoothstep(.07,.24,abs(c.a-src.a)/max(src.a,.001));
          sum += c.rgb*keep;
          weight += keep;
          glow += clamp(c.rgb-1.08,0.,3.)*keep;
        }
        center = mix(center,sum/weight,blur*.96) + .105*glow/weight;
      } else {
        // 焦内只需一个像素半径，四向采样同时用于高光扩散与限幅细节增强。
        vec3 l = texture2D(tDiffuse,vUv-vec2(pixel.x,0.)).rgb;
        vec3 r = texture2D(tDiffuse,vUv+vec2(pixel.x,0.)).rgb;
        vec3 u = texture2D(tDiffuse,vUv-vec2(0.,pixel.y)).rgb;
        vec3 d = texture2D(tDiffuse,vUv+vec2(0.,pixel.y)).rgb;
        vec3 detail = center-.25*(l+r+u+d);
        center += clamp(detail*.19,-.045*center,vec3(.025));
        center += .024*(clamp(l-1.08,0.,3.)+clamp(r-1.08,0.,3.)+
                        clamp(u-1.08,0.,3.)+clamp(d-1.08,0.,3.));
      }
      float light = smoothstep(.04,1.2,dot(center,vec3(.213,.715,.072)));
      center = center*mix(vec3(.96,1.,1.065),vec3(1.035,1.,.97),light)+.009;
      return center*(1.-.23*smoothstep(.06,.50,dot(offset,offset)));
    }
    void main() {`)
  .replace('texture2D( tDiffuse, vUv )', 'vec4(photograph(),1.)');

// 灯光和环境贴图固定，平面上的标准材质只随法线、视线方向、底色和阴影变化。
// 用同一套 three 标准材质生成半球方向查找表，保留视角相关反光。
// 每个方向都计算一次纯黑和纯白的响应，运行时按原纹理线性还原漫反射。
function cachePlanarLight(floor, walls) {
  const size=256;
  const lut=new WebGLRenderTarget(4*size,7*size,{type:HalfFloatType,depthBuffer:false});
  const studio=new Scene(), view=new PerspectiveCamera();
  studio.environment=scene.environment;
  studio.environmentIntensity=scene.environmentIntensity;
  const sun=keyLight.clone();
  sun.castShadow=false;
  for(const light of [sun,fillLight.clone(),bounceLight.clone(),hemi.clone()]){
    studio.add(light);
    if(light.target)studio.add(light.target);
  }
  const plate=new Mesh(new PlaneGeometry(2,2),new MeshStandardMaterial());
  plate.frustumCulled=false;
  studio.add(plate);
  const m=plate.material;
  m.onBeforeCompile = shader=>{
    shader.vertexShader=shader.vertexShader.replace('#include <project_vertex>',
      'vec4 mvPosition=vec4(position.xy,-1.,1.); gl_Position=vec4(position.xy,0.,1.);');
    shader.fragmentShader=shader.fragmentShader.replace('#include <normal_fragment_begin>',`
      vec2 tile=gl_FragCoord.xy/256.;
      float row=floor(tile.y);
      vec2 p=(fract(tile)-.5)*2.04;
      vec3 axis=row<.5?vec3(0,1,0):row<1.5?vec3(0,0,1):row<2.5?vec3(0,0,-1):
        row<3.5?vec3(1,0,0):row<4.5?vec3(-1,0,0):row<5.5?vec3(0,1,0):vec3(0,-1,0);
      vec3 normal=axis, nonPerturbedNormal=axis;
      vec3 u=abs(axis.x)>.5?vec3(0,0,1):vec3(1,0,0);
      vec3 ray=axis*(1.-dot(p,p))+2.*(u*p.x+cross(axis,u)*p.y);
      float faceDirection=1.;
      diffuseColor.rgb=vec3(mod(floor(tile.x),2.));
      roughnessFactor=row<.5?.38:.88;
      #define vViewPosition ray
    `);
  };
  const prev=renderer.getRenderTarget();
  renderer.setRenderTarget(lut);
  renderer.setScissorTest(true);
  for (const lit of [true,false]) {
    sun.visible=lit;
    const left=lit?0:2*size;
    renderer.setScissor(left,0,2*size,7*size);
    renderer.render(studio,view);
  }
  renderer.setScissorTest(false);
  renderer.setRenderTarget(prev);
  plate.geometry.dispose();
  m.dispose();
  for(const material of [floor,...walls]) {
    const ground=material===floor, compile=material.onBeforeCompile, key=material.customProgramCacheKey();
    material.customProgramCacheKey=()=>key+(ground?'ground':'wall');
    material.onBeforeCompile=function(shader,gl){
      compile.call(this,shader,gl);
      shader.uniforms.lightTable={value:lut.texture};
      const src=shader.fragmentShader;
      const i=src.indexOf('#include <lights_physical_fragment>'), j=src.indexOf('#ifdef USE_SHEEN',i);
      shader.fragmentShader='uniform sampler2D lightTable;\n'+src.slice(0,i).replace('void main() {',
        '#include <shadowmask_pars_fragment>\nvoid main() {')+`
        vec3 n=inverseTransformDirection(normal,viewMatrix);
        vec3 v=normalize(cameraPosition-surfacePoint);
        vec3 u=abs(n.x)>.5?vec3(0,0,1):vec3(1,0,0);
        float row=${ground?'0.':'n.z>.5?1.:n.z<-.5?2.:n.x>.5?3.:n.x<-.5?4.:n.y>.5?5.:6.'};
        vec2 q=vec2(dot(v,u),dot(v,cross(n,u)))/(1.+max(0.,dot(v,n)));
        vec2 coord=(q/2.04+vec2(.5,row+.5))/vec2(4.,7.);
        vec3 outgoingLight=mix(texture2D(lightTable,coord).rgb,
          texture2D(lightTable,coord+vec2(.25,0.)).rgb,diffuseColor.rgb);
        ${ground?`
          float visibility=getShadowMask();
          if(visibility<1.){
            vec3 indirect=mix(texture2D(lightTable,coord+vec2(.5,0.)).rgb,
              texture2D(lightTable,coord+vec2(.75,0.)).rgb,diffuseColor.rgb);
            outgoingLight=mix(indirect,outgoingLight,visibility);
          }`:''}
      `+src.slice(j);
    };
  }
}



function configureBackdrop(room) {
  // 先绘制实体，利用深度测试跳过被设备遮住的墙面、地面着色。
  room.renderOrder = 10;
  const seen = new Set();
  room.traverse(o => {
    if (!o.isMesh || o.material.transparent || seen.has(o.material)) return;
    const m = o.material, compile = m.onBeforeCompile, key = m.customProgramCacheKey();
    if (o.userData.keepShadow || m.map===tileTex) o.renderOrder=100;
    else if(m.roughness===.88) o.renderOrder=90;
    seen.add(m);
    m.customProgramCacheKey = () => 'room-depth/' + key;
    m.onBeforeCompile = function(shader, gl) {
      compile.call(this,shader,gl);
      shader.fragmentShader = shader.fragmentShader.replace('#include <opaque_fragment>',
        '#include <opaque_fragment>\n gl_FragColor.a = min(.23, .015625 / gl_FragCoord.w);');
    };
  });
}


function resize() {
  camera.aspect = innerWidth / innerHeight;
  camera.fov = document.body.classList.contains("inspecting") ? fitFov(camera.aspect,30,1.46) : fitFov(camera.aspect);
  camera.updateProjectionMatrix();
  frameState = '';
  renderer.setPixelRatio(pixelRatio);
  renderer.setSize(innerWidth, innerHeight, false);
  composer.setPixelRatio(pixelRatio);
  composer.setSize(innerWidth, innerHeight);
  lens.pixel.value.set(1/composer.readBuffer.width,1/composer.readBuffer.height);
}
addEventListener('resize', resize);
let shadowState = '', frameState = '';
renderer.shadowMap.autoUpdate = false;
function renderScene(force = true) {
  // 光源与机台都不随观察者转动。仅在投影物变化时更新深度图。
  const state = [quality, DOORS.L.k, DOORS.R.k, M.gripper, ...M.angles,
    M.part?.z, M.part?.state, M.push?.type, M.push?.ext, M.placed.length, M.estop,
    ...TYPES.map(t => M.tubes[t].blocks.map(b => b.mesh.position.y).join(','))].join('/');
  if (state !== shadowState) renderer.shadowMap.needsUpdate = true;
  shadowState = state;
  // 静止时不重复提交相同的画面。相机、屏幕、门、工件或画布变化仍会立即重绘。
  const signature=[state, schoolDecalTex.version, pendTex.version, camera.fov, canvas.width, canvas.height, hmiTex.version,
    M.mode, M.running, M.started, M.beltScroll, M.part?.shape, M.selType,
    ...camera.position.toArray().map(x=>x.toFixed(7)),
    ...controls.target.toArray().map(x=>x.toFixed(7))].join('/');
  if(!force && frameState===signature)return;
  frameState=signature;
  lens.focal.value = camera.position.distanceTo(controls.target);
  composer.render();
}

// 画质只在显式指定时更改。拖动、缩放和静止均走相同的渲染路径。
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
const conduitTex = makeCanvasTex(64, 8, (g,w,h) => {
  for (let i=0;i<w;i++) {
    const light = 128 + Math.round(110*Math.cos(2*Math.PI*i/w));
    g.fillStyle = 'rgb('+light+','+light+','+light+')';
    g.fillRect(i,0,1,h);
  }
}, { repeat:[1,1] });
conduitTex.colorSpace = LIB.NoColorSpace;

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
  conduit: new MeshStandardMaterial({ color: lin(0.018, 0.020, 0.024), roughness: 0.36, metalness: 0.0, map: conduitTex, bumpMap: conduitTex, bumpScale: 0.002, envMapIntensity: 1.0 }),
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
  cachePlanarLight(tileMat,[wallMat,wallSide]);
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
// 近看柜内时，视线局限在打开的门框内，退出后恢复原相机。
let inspection = null;
function inspectBay(which) {
  if(!inspection && which!=='exit' && M.running)onStop();
  const bar = document.getElementById('bayViews');
  if(which==='exit'){
    if(!inspection)return;
    camera.position.copy(inspection.camera);controls.target.copy(inspection.target);
    controls.minDistance=1.18;controls.maxDistance=6.2;
    controls.minPolarAngle=.12;controls.maxPolarAngle=1.48;
    controls.minAzimuthAngle=-Infinity;controls.maxAzimuthAngle=Infinity;
    camera.fov=inspection.fov;camera.updateProjectionMatrix();
    inspection=null;document.body.classList.remove('inspecting');bar.hidden=true;
    controls.update();return;
  }
  if(!inspection){
    inspection={camera:camera.position.clone(),target:controls.target.clone(),fov:camera.fov};
    if(!DOORS.L.target)toggleDoors('L');
    if(!DOORS.R.target)toggleDoors('R');
    document.body.classList.add('inspecting');bar.hidden=false;
  }
  inspection.view=which;
  const [x,y,z,d,dx,dy]={
    main:[.483,.371,.14,.850,-.099,.164],upper:[.45,.518,.14,.690,.032,.060],
    lower:[.478,.289,.14,.670,-.059,.16],left:[-.456,.368,.31,1.265,.087,.283]
  }[which];
  controls.minDistance=.24;controls.maxDistance=2.3;
  controls.minPolarAngle=which==='left' ? .82 : 1.23;controls.maxPolarAngle=1.83;
  controls.minAzimuthAngle=-.42;controls.maxAzimuthAngle=.42;
  controls.target.set(x,y,z);camera.position.set(x+dx,y+dy,z+d);
  camera.fov=fitFov( camera.aspect, 30, 1.46 );camera.updateProjectionMatrix();
  controls.update();
  bar.querySelectorAll('button').forEach(btn=>btn.classList.toggle('selected',btn.dataset.bay===which));
}
document.getElementById('btnInspect').onclick=()=>inspectBay('main');
document.getElementById('bayViews').onclick=e=>{if(e.target.dataset.bay)inspectBay(e.target.dataset.bay);};
addEventListener('keydown',e=>{if(e.key==='Escape')inspectBay('exit');});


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
  if (DOORS.light) DOORS.light.intensity = 0.72 * Math.max(DOORS.L.k || 0, DOORS.R.k || 0);
}
function toggleDoors(which) {
  if(inspection && (which ? DOORS[which].target : true)) inspectBay('exit');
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
        +.62*footprint(vec2(-.717,-.260),vec2(.12,.19),.062)
        +.54*footprint(vec2(-.676,.024),vec2(.041,.054),.038)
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
  // 左柜背门通常关闭。保留实体背板，柜内表面随离门深度和边缘距离衰减。
  const innerFinish=MAT.cabinet.clone();
  surfaceLight(innerFinish,`
    vec3 p=surfacePoint;
    float left=1.-smoothstep(-.045,.21,p.x);
    float side=.60+.40*smoothstep(-.97,-.72,p.x);
    float depthLight=.21+.79*smoothstep(-.41,.56,p.z);
    float ground=1.-smoothstep(.072,.095,p.y);
    float cover=1.-.76*smoothstep(.54,.69,p.y);
    float indirect=depthLight*side*cover;
    float nearBox=1.-smoothstep(.0,.14,length(max(abs(p.xz-vec2(-.611,.309))-vec2(.301,.081),0.)));
    float shade=mix(indirect,.90-.55*nearBox,ground);
    float interior=step(-.978,p.x)*step(-.487,p.z)*step(.071,p.y)*step(p.y,.69);
    outgoingLight*=mix(vec3(1.),shade*vec3(1.02,1.,.96),left*interior);
  `);
  // 壳体板件
  box(g, cabW, cabH, wallT, innerFinish, 0, midY, -cabD / 2 + wallT / 2);              // 背板
  box(g, wallT, cabH, cabD, innerFinish, -cabW / 2 + wallT / 2, midY, 0);             // 左侧板
  box(g, wallT, cabH, cabD, innerFinish, cabW / 2 - wallT / 2, midY, 0);              // 右侧板
  box(g, cabW, wallT, cabD, innerFinish, 0, cabTop - wallT / 2, 0);                    // 顶板
  box(g, cabW, wallT, cabD, innerFinish, 0, cabBot + wallT / 2, 0);                    // 底板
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
    DOORS.light.position.set(.343,.58,.68);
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
  // 照片 65、66、78–81、90。坐标按安装板左上角计，X 向右，Y 向下，Z 朝门。
  const g = new Group();
  g.position.set(.128,.655,.035); g.scale.setScalar(.001);
  interior.add(g);
  const paint=(color,roughness=.52,metalness=.15)=>new MeshStandardMaterial({color,roughness,metalness});
  const cream=paint(0xc1bfb1), steel=paint(0x858682,.42,.54), zinc=paint(0xada28e,.45,.45);
  const ivory=paint(0xd6d5cf), dark=paint(0x22232a), grey=paint(0x555860);
  const blue=paint(0x134b9c), black=paint(0x0c0e13), plastic=paint(0x838d9b);
  const green=paint(0x5a865b), glass=paint(0x9e9f9f,.23,.35);
  const B=(x,y,z,w,h,d,m)=>box(g,w,h,d,m,x,-y,z);
  const Rb=(x,y,z,w,h,d,r,m)=>rbox(g,w,h,d,r,m,x,-y,z);
  const C=(x,y,z,r,d,m,axis='z')=>cyl(g,r,r,d,m,x,-y,z,{axis,seg:16});
  function screw(x,y,z,r=2.8) {
    C(x,y,z,r,1.3,MAT.steel); B(x,y,z+.75,1.4*r,.8,.32,black); B(x,y,z+.76,.8,1.4*r,.32,black);
  }
  // 独立器件的正面使用实拍投影纹理。背壳、端子和接头各自有真实深度。
  const source = document.getElementById('cabinetAtlas');
  const atlas = new LIB.Texture(source);
  atlas.colorSpace=SRGBColorSpace; atlas.anisotropy=8;
  if(source.complete) atlas.needsUpdate=true;
  else source.addEventListener('load',()=>{atlas.needsUpdate=true;},{once:true});
  const print = new MeshBasicMaterial({map:atlas,color:lin(1.24,1.24,1.24)});
  function face(x,y,z,w,h,uv,mat=print){
    const geom=new PlaneGeometry(w,h);
    if(uv){
      const [u,v,a,b]=uv, attr=geom.attributes.uv;
      for(let i=0;i<4;i++) attr.setXY(i,(u+attr.getX(i)*a)/1536,1-(v+(1-attr.getY(i))*b)/1024);
    }
    const f=new Mesh(geom,mat); f.position.set(x,-y,z);g.add(f);return f;
  }
  const wireMats={};
  for (const [k,v] of Object.entries({N:0x14151b,L:0x921e24,B:0x074ca5,T:0x834535,G:0x39962e,S:0xb0b1b2,Y:0xe9c12f,W:0xe7e6df}))
    wireMats[k]=paint(v,.36,.08);
  function cable(key,r,pts) {
    const c=backing.image.getContext('2d');
    c.save();
    c.strokeStyle='rgba(25,19,18,.14)';c.lineWidth=r*2.4;
    c.shadowColor='rgba(15,14,17,.68)';c.shadowBlur=10;c.beginPath();
    for(const [x,y,z] of pts)c.lineTo(x+z*.055,y+z*.13);
    c.stroke();c.restore();
    const path=new CatmullRomCurve3(pts.map(([x,y,z])=>new Vector3(x,-y,z)));
    const m=new Mesh(new TubeGeometry(path,Math.max(8,pts.length*3),r,r>3?9:6,false),wireMats[key]);
    g.add(m);
  }
  const ids=['N','L','N11','L11','N13','N24','24','0.0','0.1','0.2','0.3','0.4','0.5','0.6','0.7','1.0','1.1','1.2','1.3'];
  const letters=new MeshBasicMaterial({map:makeCanvasTex(1024,64,(ctx,w,h)=>{
    ctx.fillStyle='#ebeae3';ctx.fillRect(0,0,w,h);ctx.fillStyle='#20212b';ctx.textAlign='center';
    ctx.font='bold 24px Arial';ids.forEach((id,i)=>ctx.fillText(id,(i+.5)*w/ids.length,40));
  })});
  function tag(x,y,z,i,r=2.35){
    C(x,y,z,r,15,ivory,'y');
    if(i<0 || i>=ids.length) return;
    const label=face(x,y,z+r+.08,8,3.7,null,letters);
    label.rotation.z=-Math.PI/2;
    const uv=label.geometry.attributes.uv;
    for(let j=0;j<4;j++)uv.setX(j,(i+uv.getX(j))/ids.length);
  }
  // 导线按各自入口落在有开口的线槽里。线槽盖后不虚构接线关系。
  const slot=x=>46+Math.round((x-46)/22)*22;
  function lead(x,y,z,dir,key,endX,endY,id,bend=0,r=1.38,depth=30){
    const q=slot(endX), sy=y+dir*(id==null?8:16);
    const mid=(sy+endY)/2;
    cable(key,r,[[x,y,z],[x,sy,z],[x*.63+q*.37+bend,mid,(z+depth)/2+7],[q,endY-dir*4,depth],[q,endY+dir*6,depth]]);
    if(id!=null)tag(x,y+dir*7.6,z,id,r+.85);
  }
  const backing=makeCanvasTex(1024,768,(c,w,h)=>{
    const rand=rng(83);
    const bg=c.createLinearGradient(0,0,w,h);
    bg.addColorStop(0,'#77736c');bg.addColorStop(.48,'#d0cec8');bg.addColorStop(1,'#a6a399');
    c.fillStyle=bg;c.fillRect(0,0,w,h);
    for(let i=0;i<65000;i++){c.fillStyle=rand()>.5?'#ffffff17':'#00000015';c.fillRect(rand()*w,rand()*h,1.6,1.5);}
    c.scale(w/700,h/520);
    c.shadowColor='rgba(17,13,11,.78)';c.shadowBlur=24;c.shadowOffsetY=8;c.fillStyle='#514f4a';
    for(const area of [[0,0,700,42],[0,221,700,43],[0,460,700,52],[0,0,35,520],[661,0,39,520],
      [35,86,276,103],[313,113,248,42],[84,297,77,137],[200,302,215,135],[420,321,183,62]])c.fillRect(...area);
  });
  backing.image.getContext("2d").setTransform(1024/700,0,0,768/520,0,0);
  B(350,260,-5,700,520,9,steel);
  face(350,260,0,700,520,null,new MeshStandardMaterial({map:backing,roughness:.57,metalness:.18}));
  // 正面是连续盖板，开槽梳齿在上下侧壁和左右侧壁。
  for(const cy of [22,243,485]){
    Rb(350,cy,67,630,44,4,1.6,cream);
    B(350,cy,3,630,43,5,grey);
    for(const side of [-21,21]){
      for(let i=0;i<28;i++)B(57+i*22,cy+side,34,12,2,62,cream);
      B(350,cy+side,62,630,2,6,cream);
      B(350,cy+side,7,630,2,5,cream);
    }
    for(let n=0;n<4;n++)B(350,cy+8-n*5,26+n*7,620,4,4,wireMats[['T','B','B','N'][n]]);
  }
  for(const x of [18,682]){
    B(x,254,67,36,508,5,cream);
    for(const side of [-17,17]){
      for(let i=0;i<24;i++)B(x+side,10+i*21,34,2,12,61,cream);
      B(x+side,254,62,2,508,6,cream);
    }
    for(let n=0;n<4;n++)B(x+n*3-5,254,20+n*8,5,500,6,wireMats[['N','L','B','G'][n]]);
  }
  for(const y of [134,352]){
    B(342,y,6,602,32,6,zinc);
    for(const dy of [-15,15])B(342,y+dy,12,602,3,9,zinc);
    for(let x=55;x<644;x+=17) B(x,y,9.1,10,4,1,grey);
    screw(613,y,10,4);
  }
  // 上排：断路器组、四通道数显表、分线块与双排端子。
  for(let i=0;i<8;i++){
    const x=47+i*25;
    B(x,130,38,24.6,101,57,ivory);
    B(x,130,73,24.6,63,19,ivory);
    const u=10+i*99.4;
    face(x,89,66.65,24.6,19,[u,10,99,69]);
    face(x,130,82.65,24.6,63,[u,79,99,223]);
    face(x,171,66.65,24.6,19,[u,302,99,70]);
    if(i<7){
      Rb(x,141,85,14,14,6,1.6,blue);
      B(x,135,90,24.8,6,6,blue);
    }
    if(i>0 && i<7){
      const row=i-1;
      lead(x,79,48,-1,row%2?'L':'N',x-8,44,[0,1,2,3,2,3][row],-3,2.0);
      lead(x-5,181,47,1,['N','L','B','L','N','L'][row],x-4,221,-1,2,1.9);
    }
  }
  B(215,190,49,60,19,34,ivory);
  for(const x of [226,238])lead(x,199,48,1,x===226?'B':'T',236,221,4,-2);
  cable('Y',1.8,[[111,216,32],[112,215,57],[113,223,70],[115,232,73]]);
  Rb(280,132,54,68,122,89,4,dark);
  face(280,132,98.65,65,117,[824,12,334,500]);
  B(319,125,58,10,81,54,black);
  face(319,116,85.25,9,38,[1221,651,126,232]);
  const redGlow=makeCanvasTex(128,128,(ctx)=>{
    const halo=ctx.createRadialGradient(64,64,3,64,64,64);
    halo.addColorStop(0,'rgba(255,48,21,.5)');halo.addColorStop(1,'rgba(255,24,5,0)');
    ctx.fillStyle=halo;ctx.fillRect(0,0,128,128);
  });
  face(276,104,100,78,54,null,new MeshBasicMaterial({map:redGlow,blending:LIB.AdditiveBlending,transparent:true,depthWrite:false}));
  for(const x of [284,299])lead(x,71,69,-1,'N',x+5,44,null,-2,1.9);
  for(let i=0;i<4;i++){
    const x=262+i*2;
    cable(i%2?'B':'T',1.38,[[x,164,99],[x,184,103],[x-5,196,100],[x-13,212,63],[244+i*2,225,36]]);
  }
  B(260,195,101,14,3,6,black);
  cable('N',2.2,[[306,104,99],[315,114,105],[322,172,96],[316,191,70],[290,205,49],[288,227,34]]);
  lead(310,191,55,1,'N',310,221,null,-3,2.1);
  B(362,134,34,74,53,46,ivory);face(362,134,57.1,74,53,[837,533,369,200]);
  for(let i=0;i<14;i++){
    const x=329+i*5;
    lead(x,160,44,1,i<7?'T':'B',x-[6,9,16,19,18,12,5,17,4,9,13,17,8,5][i],221,-1,[-5,-1,3,-4][i%4],1.42,22+7*(i%4));
  }
  for(let i=0;i<24;i++){
    const x=403+i*7.2;
    B(x,134,31,7.05,42,40,plastic);
    face(x,134,51.2,7.08,42,[8+i*25,393,25,106]);
    if(i<19)lead(x,113,38,-1,i<4?'T':i===16?'W':i===17?'Y':i===18?'B':i%3?'N':'T',x+(i<5?-11:i>15?16:0),44,-1,(i%5-2)*3,1.12,16+i%4*8);
    if(i<20)lead(x,155,39,1,'B',x-[8,14,13,18,24,20,23,15,19,27,24,27,29,24,31,36,35,30,35,32][i],221,-1,[5,1,7,-2,1,-4,-3,0][i%8],1.45,15+i%5*9);
  }

  // 下排：V20、导轨电源、工业交换机、S7-1200 G2、继电器。
  function vents(x,y,z,n,m){
    for(let i=0;i<n;i++)for(let j=0;j<m;j++)B(x+i*6,y,z+j*7,4,.55,5,black);
  }
  const vfdStart=g.children.length;
  Rb(123,360,68,86,143,115,2,dark);
  B(123,366,137,84,117,27,dark);
  face(123,366,150.6,83,116,[517,532,298,442]);
  vents(99,288,55,10,10);
  B(123,302,111,52,19,31,black);
  for(const x of [114,128])C(x,301,127,4,2,black);
  for(const device of g.children.slice(vfdStart)){device.position.x+=19;device.position.y+=10;}
  for(const x of [133,147])cable("W",2.4,[[x,284,98],[x,274,89],[x,264,55],[x,251,36]]);
  for(let i=0;i<4;i++){
    const x=[143,152,168,176][i];
    lead(x,410,144,1,i%2?'B':'T',x-7,463,[-1,5,-1,5][i],i-3,1.76,32+i*7);
  }
  B(225,363,82,48,132,144,steel);
  vents(208,297,61,7,10);
  face(225,363,154.25,48,132,[1177,10,186,496]);
  cable('B',1.48,[[220,297,138],[225,286,92],[224,275,61],[213,270,55],[199,275,60],[201,282,64],[213,278,61],[219,260,34]]);
  for(let i=0;i<4;i++){
    const x=210+i*10;
    if(i!==1)lead(x,298,139,-1,i<2?'B':'T',x+(i<2?-25:19),265,i<2?5:6,i<2?-5:4,1.7);
    if(i<3)lead(x+6,429,141,1,i===0?'G':i===1?'B':'T',x,463,null,1,1.7);
  }
  tag(220,291,135,5);
  B(272,361,76,44,139,130,steel);
  B(272,361,141,40,136,4,ivory);B(272,361,144,34,132,2,dark);
  face(272,305,145.2,31,18,[1221,531,154,94]);
  B(268,288,58,19,10,20,green);
  for(let i=0;i<7;i++){
    const y=318+i*16;
    B(269,y,146,18,13,3,steel);B(269,y,148,15,10,2,black);
    B(282,y-3,146,2,2,1,i<3?MAT.greenBtn:grey);
    if([0,1,2,6].includes(i)){
      B(269,y,155,13,10,15,i===0?plastic:black);
      B(269,y,166,10,8,10,i===0?grey:black);
    }
  }
  B(354,360,75,119,131,130,plastic);
  for(const [x,w,u,a] of [[338,86,9,361],[397,31,370,128]]){
    for(const [y,h,v,b] of [[314,37,532,131],[362,57,663,209],[408,34,872,132]]){
      Rb(x,y,142,w,h,8,1.1,plastic);
      face(x,y,146.12,w-.35,h-.4,[u,v,a,b]);
    }
  }
  B(358,295,93,108,9,66,dark);vents(313,290,68,16,7);
  B(310,286,104,17,10,21,green);
  cable('G',3.8,[[310,283,103],[311,273,96],[317,264,55],[320,251,36]]);
  for(let i=0;i<10;i++){
    const x=343+4*i;
    cable(i===7?'T':'B',1.65,[[x,296,118],[x+1,287,123],[x-4,272,86],[x-8,262,52],[x-13,249,35]]);
  }
  for(let i=0;i<4;i++)lead(388+i*5,294,97,-1,i%2?'N':'L',375+i*6,265,-1,-2,1.92);
  for(let i=0;i<9;i++)lead(312+i*10,429,92,1,i%2?'T':'B',310+i*10,463,null,4);
  // 实拍中九只透明继电器共用一排黑色底座。
  for(let i=0;i<9;i++){
    const x=428+i*22;
    B(x,353,33,21.7,79,46,black);
    B(x,347,65,20.8,42,25,dark);
    for(const dir of [-1,1]){
      B(x,354+dir*31,57,20,16,7,dark);
      for(const dx of [-5,5])screw(x+dx,354+dir*31,61);
    }
    Rb(x,354,92,21.4,36,36,1.5,glass);
    B(x,336,92,15,1.3,27,plastic);
    face(x,354,110.25,20,31,[1377,9,144,106]);
    lead(x+3,320,57,-1,'T',x+[4,5,7,11,16,14,19,13,-7][i],265,-1,[-3,-1,2,1,-2,0,-2,3,-2][i],1.4);
    for(let k=0;k<4;k++){
      const xx=x-7+k*4.6;
      lead(xx,386,59,1,k===1?'B':k===3?'S':'T',xx-[[8,23,10],[13,16,6],[12,28,6],[4,27,9],[11,20,16],[13,26,9],[13,25,-5],[16,25,15],[5,14,9]][i][k%3],463,-1,[-4,2,7,-5,0,6,4,-3,-2][(i+k*2)%9],1.39,15+k*11);
    }
  }
  // 柜底明线。坐标根据 65/66 号全景和 80/81 号近景逐段核对。
  cable('G',4,[[269,414,171],[269,454,183],[255,480,161],[244,482,113],[244,466,58],[244,447,26]]);
  cable('G',4.2,[[269,334,171],[271,356,190],[283,459,211],[266,532,235],[215,574,240],[43,577,180],[-187,577,115],[-290,499,61],[-361,446,73],[-433,436,80],[-506,451,86]]);
  cable('G',4.3,[[269,350,171],[269,372,195],[273,481,233],[249,568,280],[124,577,275],[30,577,228],[209,577,202],[581,577,140],[770,541,95],[807,242,75],[801,-33,45]]);
  cable('S',3.4,[[269,318,171],[274,342,204],[298,468,242],[289,548,286],[250,576,324],[95,574,308],[-48,547,240],[-180,358,65],[-276,317,43],[-442,283,54],[-548,279,145]]);
  for(let i=0;i<8;i++){
    const x=-5-i*5;
    cable(['L','N','G','N'][i%4],2.25,[[-545,489,102+i*3],[-369,547,124+i*4],[-258,559,145+i*4],[-150,575,102+i*5],[x-22,578,50+i*5],[x,529,46],[x-9,407,24+i*6],[x+6,240,25+i*5],[x,34,27],[x+36,-14,24],[-143,-19,50+i*7],[-379,-19,60+i*9],[-638,-23,70+i*9],[-800,-38,72+i*8]]);
  }
  // 左柜控制器。以 65 号正面、76/77 号顶部为准，单位 mm。
  // 原点为面板左下角。x 向右，h 向上，d 从门侧往柜内。
  const width=602, height=396, depth=162;
  const P=(x,h,d)=>new Vector3(-1040+x,h-583,355-d);
  const slab=(x,h,d,w,t,l,m,r=0)=>r
    ? Rb(x-1040,583-h,355-d,w,t,l,r,m)
    : B(x-1040,583-h,355-d,w,t,l,m);
  const pin=(x,h,d,r,l,m,axis='y',seg=20)=>
    cyl(g,r,r,l,m,x-1040,h-583,355-d,{axis,seg});
  const alloy=paint(0xc1c1ba,.38,.55), bright=paint(0xd3d1c3,.26,.68);
  const nickel=paint(0xbeb59d,.28,.70), warm=paint(0xcdc4b1,.43,.43);
  const vinyl=paint(0x101117,.35,.05), charcoal=paint(0x27292e,.46,.13);
  const orange=paint(0xf5a13d,.5,.02), leaf=paint(0x87b865,.52,.04);
  const redLead=paint(0xb83440,.45,.04), greyLead=paint(0xa9a8ac,.48,.04);
  const markWhite=paint(0xe7e7e5,.47,.02);
  function fastener(x,h,d,r=4,top=false){
    const a=top?'y':'z';
    pin(x,h,d,r*1.14,.7,steel,a);
    pin(x,h+(top?.45:0),d-(top?0:.45),r,1.25,bright,a);
    for(const flip of [true,false]){
      const len=flip?1.28*r:.25*r,wide=flip?.25*r:1.28*r;
      slab(x,h+(top?1.14:0),d-(top?0:1.14),len,top?.16:wide,top?wide:.16,dark);
    }
  }
  // 机身和可拆前盖分件。细密锌花和横向拉丝都附着于金属面。
  const grain=makeCanvasTex(1024,768,(c,w,h)=>{
    const r=rng(6576), data=c.createImageData(w,h);
    for(let j=0;j<h;j++){
      const row=(r()-.5)*6;
      for(let i=0;i<w;i++){
        const n=4*(j*w+i), tone=196+row+(r()+r()-1)*14;
        data.data.set([tone,tone+2,tone+4,255],n);
      }
    }
    c.putImageData(data,0,0);
  });
  const panelSteel=new MeshStandardMaterial({map:grain,roughness:.48,metalness:.6,envMapIntensity:1.5});
  surfaceLight(panelSteel,`
    vec3 v=normalize(cameraPosition-surfacePoint);
    vec2 uv=(surfacePoint.xy-vec2(-.912,.072))/vec2(.602,.396);
    float sheen=exp(-pow(abs(uv.y-.39-.26*uv.x+.26*v.y)*2.4,2.));
    float edges=smoothstep(-.04,.29,uv.x)*smoothstep(-.05,.26,uv.y);
    float rim=1.-smoothstep(.0,.009,min(uv.x,1.-uv.x));
    vec3 silver=vec3(.90,.94,1.)*(.11+.42*sheen+.11*edges+.07*rim);
    float baseShade=.55+.45*smoothstep(.03,.38,uv.y);
    float sideShade=.67+.33*smoothstep(-.05,.28,uv.x);
    float band=exp(-pow(abs(uv.y-.72+v.y*.31)*2.8,2.));
    outgoingLight=(outgoingLight*.69+silver*diffuseColor.rgb+vec3(.15,.16,.16)*band)*baseShade*sideShade;
  `);
  const lid=paint(0xb6b7b8,.41,.56);
  surfaceLight(lid,`
    vec2 local=vec2(surfacePoint.x+.912,.39-surfacePoint.z);
    float occlusion=.62*(1.-smoothstep(.052,.103,length(local-vec2(.215,.082))))
      +.55*(1.-smoothstep(.026,.078,length(local-vec2(.111,.056))))
      +.62*(1.-smoothstep(.024,.068,length(local-vec2(.567,.066))));
    outgoingLight=(outgoingLight+vec3(.15,.148,.14))*(1.-min(occlusion,.68));
  `);
  slab(width/2,height/2,depth/2+1.6,width-1,height-1,depth-3.2,lid,3);
  slab(width/2,height/2,3.25,width-2,height-2,1,charcoal);
  slab(width/2,height/2,1.5,width,height,3,panelSteel,1.25);
  for(const x of [10,width-10])for(const h of [10,190,374])fastener(x,h,-.2,4.1);
  for(const h of [53,214,291,360])pin(width-11,h,-.3,2.15,.7,steel,'z');
  fastener(305,390,-.18,3.7);

  // 从实拍逐张校正标签透视。标签在实机上倒装，纹理保留拍摄时的方向。
  const original=document.getElementById('driveAtlas');
  const ink=new LIB.Texture(original);
  ink.colorSpace=SRGBColorSpace;ink.anisotropy=8;
  const refresh=()=>{ink.needsUpdate=true;frameState='';};
  if(original.complete)refresh();else original.addEventListener('load',refresh,{once:true});
  const labelMat=new MeshBasicMaterial({map:ink,alphaTest:.45,color:lin(1.22,1.22,1.22)});
  function sticker(x,h,d,w,t,u,v,sw,sh,top=false){
    const f=face(x-1040,583-h,355-d,w,t,null,labelMat);
    const uv=f.geometry.attributes.uv;
    for(let i=0;i<4;i++)uv.setXY(i,(u+uv.getX(i)*sw)/1024,1-(v+(1-uv.getY(i))*sh)/512);
    if(top)f.rotation.x=-Math.PI/2;
    return f;
  }
  sticker(72,286,-.36,75,51,8,8,148,96);
  sticker(94,192,-.36,120,108,170,8,234,213);
  sticker(94,81,-.36,120,101,420,8,245,207);
  sticker(209,114,-.36,93,18,8,128,150,39);
  sticker(214,63,-.36,99,81,688,8,204,157);
  sticker(55,15,-.36,39,18,8,192,110,52);
  sticker(298,53,-.36,34,64,906,8,92,168);
  sticker(344,47,-.36,54,53,687,189,150,150);
  const title=sticker(405,height+.22,79,179,39,8,280,394,54,true);
  title.material=lid.clone();
  title.material.map=ink;
  title.material.onBeforeCompile=shader=>{
    shader.fragmentShader=shader.fragmentShader.replace('#include <map_fragment>',`
      float inkDensity=1.-smoothstep(.015,.085,texture2D(map,vMapUv).g);
      diffuseColor.rgb*=1.-.87*inkDensity;
    `);
  };

  // 以顶盖为零高度布置全部插座、紧固件和出线护套。
  const cap=(x,h,d,w,t,l,m,r=0)=>slab(x,height+h,d,w,t,l,m,r);
  const post=(x,h,d,r,l,m,axis,seg)=>pin(x,height+h,d,r,l,m,axis,seg);
  function loom(mat,r,points,segments=42,sides=10){
    const path=new CatmullRomCurve3(points.map(v=>P(...v)));
    const mesh=new Mesh(new TubeGeometry(path,segments,r,sides,false),mat);
    mesh.receiveShadow=true;g.add(mesh);
    return path;
  }
  // 绿色双排弹簧端子、后排蓝色跳线和相邻金属 D 形插头。
  cap(96,2,37,86,4,33,charcoal);
  cap(96,10,37,79,16,29,leaf,1.7);
  sticker(96,height+6,22.25,78,4.5,8,375,395,23);
  cap(38,1,39,13,2,20,black);
  cap(80,7,96,66,14,19,charcoal);
  for(let i=0;i<16;i++){
    const x=59+i*4.94;
    for(const d of [29,42]){
      cap(x,18.9,d,4.3,3.2,5.8,orange);
      cap(x,18.1,d+4.4,3.1,.45,2.1,dark);
    }
    const a=50+i*4;
    cap(a,14.5,90,3.1,2.5,3.2,orange);
    post(a,17,96,1.55,6,ivory,'y',8);
    const lift=height+22+(i%4)*2.0;
    loom(wireMats.B,1.06,[[a,height+19,96],[a-1,lift,99],
      [a-6,lift+3,107],[a-10,lift-3,110],[Math.max(49,a-11),height+10,104]],14,6);
  }
  cap(143,3,97,55,6,26,charcoal,2);
  cap(143,19,96,48,30,20,nickel,3);
  cap(143,35,96,34,11,18,nickel,4);
  sticker(143,height+19,85.7,46,28,420,354,198,140);
  for(const y of [8,14,19])cap(143,y,85.4,36,.8,.8,bright);
  fastener(155,height+26,85,2.4);
  for(const x of [124,162]){
    post(x,38,96,2.8,12,bright);
    post(x,45,96,3.3,10,black);
  }
  post(143,42,96,9,6,nickel);
  // 四角固定板、矩形重载插头、转轴和两侧压紧锁扣。
  cap(219,1.8,79,129,3.6,145,alloy,1.2);
  for(const x of [163,275])for(const z of [16,138])fastener(x,height+3.7,z,4.8,true);
  cap(219,6.4,100,119,6,89,bright,2);
  for(const x of [168,270])for(const z of [62,138])fastener(x,height+9.7,z,4.3,true);
  cap(219,23,100,94,31,75,alloy,4);
  cap(219,36,100,96,4,77,steel,1);
  cap(219,49,100,98,23,78,warm,4);
  cap(219,89,100,86,65,73,warm,5);
  cap(219,95,62,73,40,3,alloy,1.2);
  cap(219,95,60,67,35,1.5,warm);
  // 只用近照可辨认的标志，接头周围保留实体压边。
  // 原图中被电缆挡住的标志部分沿用接头底色，避免把遮挡也印在外壳上。
  const stamp=sticker(219,height+95,59,66,34,840,184,172,210);
  stamp.material=warm.clone();
  stamp.material.map=ink;
  stamp.material.onBeforeCompile=shader=>{
    shader.fragmentShader=shader.fragmentShader.replace('#include <map_fragment>',`
      vec4 emboss=texture2D(map,vMapUv);
      diffuseColor.rgb*=1.+emboss.a*clamp((emboss.g-.52)*.81,-.3,.18);
    `);
  };
  sticker(219,height+122,100,29,44,8,415,124,64,true);
  sticker(219,height+20,62,16,10,428,246,72,58);
  for(const side of [-1,1]){
    const x=219+side*50;
    post(x,46,91,8,11,steel,'x');
    post(x+side*5,46,91,5,4,bright,'x');
    cap(x+side*3,32,75,5,28,9,steel,1);
    cap(x+side*3,43,81,5,9,19,steel,1);
    post(x+side*3,21,74,4,9,bright,'x');
  }
  // 顶部横向灰线的六角压盖和靠门一侧带滚花的圆形接头。
  for(const [x,r,len,m,n] of [[266,21,12,alloy,32],[275,19,11,bright,28],
    [286,22,14,nickel,6],[294,17,5,dark,28]])post(x,98,100,r,len,m,'x',n);
  for(const [y,r,len,m,n] of [[7,15,7,nickel,6],[14,12,9,bright,24],
    [24,11,13,nickel,28],[35,11.7,8,bright,24],[51,11.2,25,nickel,32],
    [66,11.8,10,bright,6],[73,8,6,vinyl,24]])post(208,y,28,r,len,m,'y',n);
  for(const y of [16,21,29,39,62])post(208,y,28,12.1,1.9,bright);
  for(let j=0;j<22;j++){
    const t=j*Math.PI/11;
    post(208+11.2*Math.cos(t),51,28+11.2*Math.sin(t),.55,17,bright,'y',6);
  }
  // 电源座前侧是亮红色船形开关，后侧为黑色插头及带横槽的应力消除套。
  cap(566,2,72,58,4,121,vinyl,2);
  for(const x of [545,587])for(const z of [20,119])fastener(x,height+4,z,3.9,true);
  cap(566,5,38,31,5,30,charcoal,2);
  const rocker=paint(0x9e0014,.19,.15);
  rocker.emissive.setHex(0x97000d);
  cap(566,9,38,25,6,21,rocker,2).rotation.x=.24;
  cap(566,12.2,34,19,1.2,1.8,MAT.estopRed,.45);
  cap(566,8,86,41,10,45,charcoal,3);
  cap(566,22,86,36,30,36,vinyl,4);
  cap(566,21,67,11,10,1,charcoal,1);
  cap(566,21,66,5,4,1,MAT.estopRed);
  cap(566,34,86,30,9,30,vinyl,4);
  cyl(g,8.4,16,21,vinyl,566-1040,height+41-583,355-86,{seg:28});
  post(566,57,86,8.5,34,vinyl);
  for(let j=0;j<7;j++)post(566,43+j*4.5,86,11-j*.30,2.6,charcoal);

  // 仅沿 65、76、77 号照片中可见的方向走线。柜后的遮挡段止于遮挡面。
  const sleeve=(mat,r,curve,start,end)=>{
    const pts=Array.from({length:9},(_,i)=>curve.getPointAt(lerp(start,end,i/8)));
    g.add(new Mesh(new TubeGeometry(new CatmullRomCurve3(pts),12,r,12,false),mat));
  };
  const signal=loom(vinyl,5.8,[[208,469,28],[209,489,28],[226,524,33],[264,553,40],
    [316,559,56],[379,540,88],[447,488,133],[502,409,182],[536,326,210],[547,205,226]],72,14);
  sleeve(markWhite,6.25,signal,.069,.121);
  sleeve(markWhite,6.25,signal,.385,.442);
  const marker=signal.getPointAt(.411);
  sticker(marker.x+1036,marker.y+573,352-marker.z,29,14,530,246,96,37).rotation.z=-.40;
  loom(greyLead,13.5,[[296,494,100],[334,491,100],[378,480,105],[426,457,119],
    [468,423,153],[508,361,196],[554,294,214],[617,218,220],[656,147,214],[626,93,219],[563,79,214]],78,16);
  loom(redLead,7.2,[[143,439,96],[144,456,96],[160,480,97],[195,501,116],
    [253,496,144],[307,451,177],[364,361,218],[441,313,255]],58,12);
  // 右上电源线形成一个连续的倒 U，垂到柜底再向后绕回。
  loom(vinyl,5.1,[[566,467,86],[577,501,86],[599,524,88],[617,526,89],
    [631,502,89],[637,436,82],[642,334,70],[652,220,58],[665,114,27],
    [685,37,-28],[729,10,-49],[805,10,-34],[826,11,1],[799,14,82],
    [757,24,145],[683,56,183],[595,122,204]],232,14);
  loom(redLead,4.1,[[451,346,232],[503,408,215],[558,416,208],
    [601,398,204],[625,313,182],[604,245,195],[557,217,200]],56);
  loom(redLead,6.7,[[535,313,226],[601,318,203],[630,264,161],[619,168,106],
    [611,62,69],[639,27,48],[709,30,60],[742,76,92],[703,117,149],[609,132,196],[528,91,211]],126,14);
  loom(redLead,6.1,[[563,222,210],[638,198,164],[688,219,149],[698,228,119],
    [672,209,85],[641,130,50],[633,70,47],[667,37,56],[705,79,112],[619,177,227]],118,14);
  loom(vinyl,5.3,[[561,207,192],[637,174,127],[698,121,95],[743,84,70],
    [803,55,47],[840,22,45],[799,10,56],[675,22,102],[563,86,198]],102,12);
  for(let j=0;j<3;j++){
    const d=214+j*26;
    loom(greyLead,4.7,[[477,339,d],[548,416-j*22,d],[629,413-j*22,d-10],
      [696-j*17,351-j*19,d-28],[717-j*18,307-j*16,d-7],[688,291-j*11,d+12],[577,284,d+27]],68);
  }
  loom(wireMats.G,4.1,[[159,418,113],[223,447,169],[358,397,220],[472,298,224]]);
  // 柜顶固定线束由左向中间立框汇拢，后背保持闭合。
  loom(redLead,5.4,[[43,619,193],[45,561,190],[49,471,190],[42,395,185],[41,310,189]]);
  for(let j=0;j<7;j++){
    const d=226+j*14;
    loom([wireMats.G,wireMats.B,vinyl,vinyl,greyLead,vinyl,greyLead][j],j===0?3.8:2.1,
      [[175+j*43,616,d],[248+j*29,574+j*5,d],[399,537+7*j,d],
       [553,552+5*j,d-15],[716,576-j*3,d-12],[770,574-j*4,d-8],
       [801+j*4,525,d],[811+j*4,426,d],[818+j*4,188,d-5],
       [805,65+j*4,d],[716,44+j*3,d-29],[578,54+j*4,d+24]],84,8);
  }
  // 门框内侧立筋和箱底。柜门开启时随柜内组件显示。
  slab(854,308,-78,59,600,35,cream,2);
  slab(780,307,156,12,594,84,alloy);
  for(let h=39;h<588;h+=24)slab(780,h,113,6,13,2,dark);
  slab(780,23,134,13,9,204,alloy);
  slab(-29,316,260,29,590,39,steel);
  slab(-25,314,240,4,586,4,dark);
  slab(-51,120,-79,19,85,18,alloy,2);
  for(const y of [92,146])pin(-54,y,-87,6,35,steel);
  // 顶盖与底板上的局部遮蔽随三维几何固定，镜头改变时不会漂移。
  const shadowTex=makeCanvasTex(256,128,(c,w,h)=>{
    c.shadowColor='black';c.shadowBlur=14;c.fillStyle='#111';
    c.fillRect(18,16,w-36,h-32);
  });
  const footShadow=new Mesh(new PlaneGeometry(width+92,depth+55),
    new MeshBasicMaterial({map:shadowTex,transparent:true,opacity:.53,depthWrite:false}));
  footShadow.rotation.x=-Math.PI/2;
  footShadow.position.copy(P(width/2,.4,depth/2));
  g.add(footShadow);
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
    addExtrusion(g, 0.075, cx + sx, TABLE_Y + 0.0375, sz, 'y', 0.02);
  }
  // 侧梁（40×40 型材，顶 0.875）
  addExtrusion(g, half * 2, cx - 0.15, 0.855, 0, 'z',.02);
  addExtrusion(g, half * 2, cx + 0.15, 0.855, 0, 'z',.02);
  // 侧梁顶部挡边 + 沉头螺钉
  box(g, 0.018, 0.012, half * 2, MAT.aluBright, cx - 0.15, 0.881, 0);
  box(g, 0.018, 0.012, half * 2, MAT.aluBright, cx + 0.15, 0.881, 0);
  for (const sz of [-.35,-.12,.12,.35]) for (const sx of [-.15,.15]){
    if(sx<0 && sz<0)continue; // 过桥板下无外露螺钉
    addScrew(g,cx+sx,.887,sz,0,1,0,.75);
  }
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

  // 64、68、88 号实拍。按送料方向先过推料台，再到视觉工位和抓取导板。
  // 相机视轴取皮带中心，立柱靠近气缸尾部一侧。相对距离由实拍比例估算。
  const {postX, z: postZ, armY, ringY} = CONFIG.vision;
  const camX = cx;
  const footY=TABLE_Y+.008;
  box(g,.082,.008,.108,MAT.aluBrushed,postX,TABLE_Y+.004,postZ);
  for(const dx of [-.031,.031])for(const dz of [-.043,.043])
    addScrew(g,postX+dx,footY,postZ+dz,0,1,0,.78);
  for(const side of [-1,1]){
    const z=postZ+side*.021;
    addExtrusion(g,armY-footY,postX,(armY+footY)/2,z,'y',.020);
    box(g,.003,armY-footY,.010,MAT.dark,postX-.013,(armY+footY)/2,z);
    box(g,.010,armY-footY,.002,MAT.dark,postX,(armY+footY)/2,z+side*.013);
  }
  // 横臂压在型材顶面，黑色工业相机以竖板侧装，环形光源单独下挂。
  const edgeX=camX-.033;
  box(g,edgeX-postX+.024,.014,.082,MAT.aluBrushed,(edgeX+postX-.024)/2,armY+.007,postZ);
  for(const dz of [-.033,.033])addScrew(g,postX+.011,armY+.014,postZ+dz,0,1,0,.62);
  box(g,.012,.108,.062,MAT.aluBright,edgeX+.006,armY-.009,postZ);
  for(const dz of [-.018,.018])for(const dy of [-.016,.029])
    addScrew(g,edgeX,armY+dy,postZ+dz,-1,0,0,.55);
  rbox(g,.044,.086,.046,.003,MAT.black,camX,armY+.006,postZ);
  box(g,.046,.005,.048,MAT.dark,camX,armY+.049,postZ);
  for(const [r,h,y,material] of [
    [.022,.009,-.041,MAT.steel],[.023,.025,-.058,MAT.black],
    [.024,.004,-.070,MAT.aluBright],[.021,.015,-.079,MAT.dark],
    [.018,.006,-.087,MAT.black],[.012,.002,-.091,MAT.chrome],
  ])cyl(g,r,r,h,material,camX,armY+y,postZ,{seg:36});
  const bracketX=camX-.081;
  box(g,.009,armY-ringY-.012,.040,MAT.alu,bracketX,(armY+ringY+.012)/2,postZ);
  box(g,.051,.006,.040,MAT.aluBright,bracketX+.021,ringY+.014,postZ);
  for(const dz of [-.014,.014])addScrew(g,bracketX,armY+.014,postZ+dz,0,1,0,.55);
  function annulus(inner,outer,y0,y1,mat){
    const profile=[[inner,y0],[outer,y0],[outer,y1],[inner,y1],[inner,y0]];
    const rim=new Mesh(new LatheGeometry(profile.map(([x,y])=>new Vector2(x,y)),64),mat);
    rim.position.set(camX,ringY,postZ);rim.castShadow=rim.receiveShadow=true;g.add(rim);
  }
  annulus(.026,.061,-.011,.009,MAT.black);
  annulus(.026,.060,.009,.012,MAT.aluBright);
  annulus(.031,.056,-.012,-.011,MAT.whiteMatte);
  for(const sign of [-1,1]){
    const dz=sign*.011;
    const r=sign>0?.005:.0036;
    cyl(g,.008,.008,.017,MAT.steel,camX,armY+.060,postZ+dz,{seg:12});
    cyl(g,.007,.008,.024,MAT.black,camX,armY+.079,postZ+dz,{seg:18});
    const z=postZ+sign*.021;
    tube(g,[[camX,armY+.09,postZ+dz],[camX-.018,armY+.130,postZ+dz],
      [camX-.112,armY+.145+sign*.009,z],[postX+.047,armY+.086,z],
      [postX-.016,armY+.036,z],[postX-.023,armY-.025,z]],
      r,sign>0?MAT.greenCable:MAT.rubber,28,10);
    tube(g,[[postX-.023,armY-.025,z],[postX-.023,footY+.04,z],[postX-.029,footY+.007,z]],
      r,sign>0?MAT.greenCable:MAT.rubber,10,10);
  }
  tube(g,[[camX-.048,ringY+.011,postZ+.03],[camX-.061,armY-.023,postZ+.052],
    [camX-.112,armY+.028,postZ+.046],[postX+.056,armY+.025,postZ+.024],
    [postX-.003,armY+.013,postZ+.024]],.0026,MAT.rubber,24,6);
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
  stroke: CV.x - CONFIG.feeder.x,
  rodLen: .164,
  halfWidth: {round:R_PUCK,square:.026,hex:.031*Math.cos(Math.PI/6)},
  barrelY: CONFIG.feeder.deckTop+.020,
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
  const DECK_X0 = FEEDER.x-.255, DECK_X1 = FEEDER.x-.044;
  const DECK_Z0 = FEEDER.zs.round-.063, DECK_Z1 = FEEDER.zs.hex+.063;
  const dW = DECK_X1 - DECK_X0, dD = DECK_Z1 - DECK_Z0;
  const dCx = (DECK_X0 + DECK_X1) / 2, dCz = (DECK_Z0 + DECK_Z1) / 2;
  // 抬高的拉丝铝台面板（厚度 0.012，顶面 0.895）
  const deck = box(fg, dW, 0.012, dD, MAT.aluBrushed, dCx, DECK_Y - 0.006, dCz);
  for (const bx of [DECK_X0+.024, DECK_X1-.024]) for (const bz of [DECK_Z0+.024, DECK_Z1-.024]) {
    addScrew(fg, bx, DECK_Y, bz, 0, 1, 0, 0.7);
  }
  // 型材截面参数为半宽。推料台支腿与上方安装孔对齐。
  const legH = 0.883 - TABLE_Y;
  for (const lx of [DECK_X0+.024, DECK_X1-.024]) for (const lz of [DECK_Z0+.024, DECK_Z1-.024]) {
    addExtrusion(fg,legH,lx,TABLE_Y+legH/2,lz,'y',.016);
    for (const fx of [-0.014, 0.014]) cyl(fg, 0.004, 0.004, 0.006, MAT.steel, lx + fx, TABLE_Y + 0.003, lz + 0.015, { seg: 10 });
  }

  for (const type of TYPES) {
    const zi = FEEDER.zs[type];
    const sg = new Group(); sg.position.set(FEEDER.x, 0, zi); fg.add(sg);
    FEEDER.stations[type] = { type, z: zi, rod: null };

    // ---- 滑槽：过桥板（跨过皮带侧梁）+ 下坡板 ----
    const bridge = box(fg, 0.068, 0.008, 0.112, MAT.aluBrushed, -0.578, DECK_Y - 0.004, zi);
    const ramp = box(fg, 0.064, 0.004, 0.066, MAT.aluBrushed, -0.515, 0.8838, zi, 0, 0, -0.275);
    // 两侧导向条（限制料块沿 X 直线滑出）
    for (const sz of [-1, 1]) {
      const rail = box(fg, 0.071, 0.010, 0.006, MAT.aluBright, FEEDER.x-.012, DECK_Y + 0.005, zi + sz * 0.035);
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
      const foot = box(sg, 0.082, 0.008, 0.016, MAT.alu, -.017, tubeBase + 0.004, sz * (HX + 0.012));
      for (const fx of [-.049, .015]) addScrew(sg, fx, tubeBase + 0.008, sz * (HX + 0.012), 0, 1, 0, 0.62);
    }

    // 照片 64 的三道铝座，活塞杆与对应料筒、过桥板共轴。
    const y=FEEDER.barrelY, rear=-.204, front=-.040;
    // 在金属座中间留出工件及推杆的通道。
    for(const sign of [-1,1]){
      box(sg,.078,.044,.008,MAT.aluBright,0,tubeBase+.030,sign*.040);
      box(sg,.078,.004,.012,MAT.alu,0,tubeBase+.052,sign*.039);
    }
    rbox(sg,front-rear,.038,.050,.002,MAT.aluBrushed,(front+rear)/2,y,0);
    box(sg,.018,.040,.053,MAT.alu,rear+.009,y,0);
    box(sg,.014,.040,.053,MAT.alu,front-.007,y,0);
    for(const x of [rear+.01,front-.007])for(const z of [-.018,.018])
      addScrew(sg,x,y+.020,z,0,1,0,.42);
    cyl(sg,.011,.011,.010,MAT.steel,front+.005,y,0,{axis:'x',seg:20});
    const rest=FEEDER.x-FEEDER.halfWidth[type]-FEEDER.rodLen/2;
    const rod=cyl(sg,.006,.006,FEEDER.rodLen,MAT.chrome,rest-FEEDER.x,y,0,{axis:'x',seg:18});
    Object.assign(FEEDER.stations[type],{rod,rest});

    // 尾端调速阀和快插。蓝色、黑色气管沿板边向第一根支腿下方收束。
    const a=rear-.022, b=rear-.072;
    for(const [x,r,len,mat] of [[rear-.006,.009,.012,MAT.steel],
      [a,.006,.022,MAT.dark],[a-.016,.009,.012,MAT.steel],
      [a-.030,.010,.019,MAT.white],[a-.044,.006,.013,MAT.steel],[b,.009,.016,MAT.steel]]){
      cyl(sg,r,r,len,mat,x,y,0,{axis:'x',seg:12});
    }
    const valve=a-.030;
    cyl(sg,.007,.007,.023,MAT.steel,valve,y+.016,0,{seg:12});
    cyl(sg,.004,.004,.009,MAT.dark,valve,y+.032,0,{seg:16});
    cyl(sg,.004,.004,.014,MAT.aluBright,valve,y+.016,.011,{axis:'z',seg:12});
    for(const side of [-1,1]){
      const x=side>0?b:valve;
      cyl(sg,.007,.007,.019,MAT.white,x,y,side*.012,{axis:'z',seg:18});
      cyl(sg,.006,.006,.004,MAT.dark,x,y,side*.022,{axis:'z',seg:16});
      const outlet=FEEDER.x+x;
      const z=zi+side*.024;
      const index=TYPES.indexOf(type);
      const tail=DECK_X0-.018-.009*index;
      const sinkZ=DECK_Z0+.049+index*.01;
      tube(fg,[[outlet,y,z],[outlet-.013,y,z+side*.012],[tail,y-.009,z+side*.017],
        [tail-.01,DECK_Y-.036,z],[tail-.009,DECK_Y-.081,lerp(z,sinkZ,.57)],
        [tail, TABLE_Y+.021,sinkZ],[tail,TABLE_Y+.002,sinkZ]],
        .0033,side>0?MAT.blueFitting:MAT.rubber,22,8);
    }
  }
  box(fg,.048,.003,.060,MAT.black,DECK_X0-.027,TABLE_Y+.0015,DECK_Z0+.059);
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

  // 机背接线盒与台面穿线口分开。灰、黑电缆接金属插座，粗波纹管由白色托片固定。
  const deck = -R.pedestalH;
  box(robot,.157,.115,.074,MAT.consoleBody,0,.071,-.155);
  box(robot,.164,.009,.079,MAT.alu,0,.132,-.155);
  for (const x of [-.064,.064]) for (const y of [.027,.114])
    cyl(robot,.004,.004,.005,MAT.steel,x,y,-.193,{axis:'z',seg:8});
  for (const [x,r,material] of [[-.023,.014,MAT.alu],[.023,.009,MAT.rubber]]) {
    cyl(robot,r*1.25,r*1.25,.02,MAT.steel,x,.077,-.201,{axis:'z',seg:6});
    cyl(robot,r,r,.022,MAT.steel,x,.077,-.222,{axis:'z',seg:24});
    tube(robot,[[x,.077,-.231],[x,.074,-.255],[x,.048,-.278],[x,deck+.004,-.292]],r*.75,material,24,12);
  }
  box(robot,.114,.003,.106,MAT.black,0,deck+.001,-.312);
  box(robot,.044,.078,.005,MAT.white,0,deck+.039,-.358);
  box(robot,.044,.004,.039,MAT.white,0,deck+.002,-.38);
  cyl(robot,.006,.006,.005,MAT.steel,0,deck+.006,-.38,{seg:6});
  cyl(robot,.022,.019,.086,MAT.black,0,deck+.044,-.334,{seg:28});
  cyl(robot,.025,.025,.006,MAT.white,0,deck+.062,-.334,{seg:32});

  // joint1（绕 Y 轴回转）
  const j1 = new Group(); j1.name = 'joint1'; robot.add(j1);
  cyl(j1, 0.122, 0.122, 0.012, MAT.black, 0, 0.138, 0, { seg: 48 });
  cyl(j1, 0.12, 0.12, 0.05, MAT.white, 0, 0.168, 0, { seg: 48 });
  rbox(j1, 0.24, 0.25, 0.21, 0.055, MAT.white, 0, 0.26, -0.005);
  box(j1, 0.09, 0.05, 0.03, MAT.dark, 0, 0.21, -0.118);
  // 黄色三角警示贴
  const warn = new Mesh(new PlaneGeometry(0.034, 0.034), MAT.warningLabel);
  warn.position.set(0.0, 0.212, 0.1010); warn.userData.noAO = true; j1.add(warn);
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
  // 大臂背面的第一道夹箍。
  box(j2,.042,.031,.053,MAT.steel,0,.226,-.100);
  hoseClip(j2,.226,-.143);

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
  // 实拍中肘顶第二道固定夹随小臂转动，末端是黑护套和白色扎带。
  box(j3,.046,.04,.044,MAT.steel,0,.044,-.088);
  hoseClip(j3,.044,-.126);
  box(j3,.027,.036,.028,MAT.dark,0,.336,-.074);
  cyl(j3,.021,.022,.071,MAT.black,0,.336,-.099,{seg:28});
  cyl(j3,.023,.023,.006,MAT.white,0,.338,-.099,{seg:32});
  cyl(j3,.015,.021,.019,MAT.rubber,0,.381,-.099,{seg:24});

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
  updateHose(RJ.j1.rotation.y, RJ.j2.rotation.x, RJ.j3.rotation.x);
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
      mesh.matrixAutoUpdate = false;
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
  configureBackdrop(roomG);
  const bench = world.getObjectByName('bench');
  // 先让机械臂和台上装置写入深度，避免重复计算被它们遮挡的拉丝金属。
  bench.renderOrder=4;
  run('bench', bench, { stopGroups: new Set([DOORS.L.group, DOORS.R.group, DOORS.interior]) });
  DOORS.interior.renderOrder=5;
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

function hoseClip(parent,y,z) {
  cyl(parent,.036,.036,.031,MAT.black,0,y,z,{seg:36});
  for (const delta of [-.015,.015])
    cyl(parent,.039,.039,.004,MAT.dark,0,y+delta,z,{seg:36});
  cyl(parent,.024,.024,.039,MAT.rubber,0,y,z,{seg:32});
}

// 照片 62–64、85 和视频 20.5、27 秒。台面端不跟腰转，肘顶与腕端在小臂坐标系。
// 各固定点之间按实拍投影拟合柔性弧线，尺寸是画面估值。
function flexibleLine(parent,name,material,knots,radius,sides,segments) {
  const path = new CatmullRomCurve3(knots);
  const steps = (knots.length-1)*segments;
  const pts = Array.from({length:steps+1},()=>new Vector3());
  const geo = new LIB.BufferGeometry(), count = pts.length*sides;
  function buffer(name,size) {
    const a = new LIB.BufferAttribute(new Float32Array(count*size),size);
    geo.setAttribute(name,a.setUsage(LIB.DynamicDrawUsage));
    return a;
  }
  const pos=buffer('position',3), normal=buffer('normal',3), uv=buffer('uv',2);
  const indices=[], cs=[], sn=[];
  for (let j=0;j<sides;j++) {
    cs[j]=Math.cos(j*2*Math.PI/sides);
    sn[j]=Math.sin(j*2*Math.PI/sides);
    for(let i=0;i<steps;i++){
      const a=i*sides+j, b=i*sides+(j+1)%sides;
      indices.push(a,b,a+sides,b,b+sides,a+sides);
    }
  }
  geo.setIndex(indices);
  const mesh = new Mesh(geo,material);
  mesh.name=name;
  mesh.castShadow=mesh.receiveShadow=true;
  mesh.frustumCulled=false;
  parent.add(mesh);
  const tangent=new Vector3(), N=new Vector3(), B=new Vector3(), dir=new Vector3();
  return ()=>{
    for(let i=0;i<=steps;i++)path.getPoint(i/steps,pts[i]);

    // 平行移动截面，按实际弧长布置波纹。只更新预分配的顶点，不重建网格。
    N.set(1,0,0);
    let length=0;
    for(let i=0;i<=steps;i++){
      const p=pts[i];
      if(i)length+=p.distanceTo(pts[i-1]);
      tangent.subVectors(pts[Math.min(i+1,steps)],pts[Math.max(0,i-1)]).normalize();
      B.crossVectors(tangent,N).normalize();
      N.crossVectors(B,tangent);
      for(let j=0;j<sides;j++){
        const k=i*sides+j;
        dir.copy(N).multiplyScalar(cs[j]).addScaledVector(B,sn[j]);
        normal.setXYZ(k,dir.x,dir.y,dir.z);
        pos.setXYZ(k,p.x+radius*dir.x,p.y+radius*dir.y,p.z+radius*dir.z);
        uv.setXY(k,length/.0058,j/sides);
      }
    }
    pos.needsUpdate=normal.needsUpdate=uv.needsUpdate=true;
  };
}

const updateHose = (() => {
  const X = new Vector3(1,0,0), Y = new Vector3(0,1,0);
  const points=n=>Array.from({length:n},()=>new Vector3());
  const knots=points(25);
  const main=flexibleLine(robot,'robotHose',MAT.conduit,knots,.015,16,7);
  // 白色扎带以下，两根气管从护套口绕到夹爪的快插接头，端点跟随法兰。
  const leads=[-1,1].map(side=>{
    const p=points(10);
    return {side,p,update:flexibleLine(RJ.j3,'wristAir'+side,MAT.blueFitting,p,.0044,10,4)};
  });
  let wristState='';
  function updateLeads(){
    const roll=RJ.j4.rotation.y, pitch=RJ.j5.rotation.x, spin=RJ.j6.rotation.y;
    const state=[roll,pitch,spin].join('/');
    if(state===wristState)return;
    wristState=state;
    for(const {side,p,update} of leads){
      p[0].set(side*.006,.005,-.099);
      p[1].set(side*.006,.026,-.101);
      for(let i=1;i<=5;i++){
        const t=i/5;
        const radial=.103+(.02+side*.006)*Math.sin(Math.PI*t);
        p[i+1].set(side*(.006+.016*t),.026+.043*t,-radial)
          .applyAxisAngle(Y,spin*t*t).applyAxisAngle(X,pitch*t)
          .applyAxisAngle(Y,roll*t);
      }
      for(let i=7;i<=9;i++)p[i].set(side*.036,R.wristToFlange+.034,-.054-(9-i)*.015)
        .applyAxisAngle(Y,spin).applyAxisAngle(X,pitch).applyAxisAngle(Y,roll);
      for(const point of p)point.add(RJ.j4.position);
      update();
    }
  }
  const elbow=new Vector3();
  let lastYaw,lastArm,lastBend;
  return (yaw,arm,bend)=>{
    updateLeads();
    if(yaw===lastYaw && arm===lastArm && bend===lastBend)return;
    lastYaw=yaw; lastArm=arm; lastBend=bend;
    // 沿底座外周绕行，避免首尾直线在腰部转动时穿过电机。
    knots[0].set(0,-R.pedestalH+.08,-.334);
    knots[1].set(0,.094,-.334);
    for(let i=1;i<=6;i++){
      const t=i/6, a=yaw*t*t*(3-2*t);
      const r=.334-.126*t*t*(3-2*t);
      const lift=Math.max(0,arm-.55)*.32*t*t;
      knots[i+1].set(-r*Math.sin(a)*Math.cos(lift),.094+.265*t+r*Math.sin(lift),
        -r*Math.cos(a)*Math.cos(lift));
    }
    const upper=(i,y,z)=>knots[i].set(0,y,z).applyAxisAngle(X,arm).add(RJ.j2.position);
    knots[8].set(0,0,-.202).applyAxisAngle(X,arm*.75+.44).add(RJ.j2.position);
    upper(9,.193,-.143);
    upper(10,.226,-.143);
    upper(11,.263,-.146);
    const reverse=MathUtils.smoothstep(-bend,0,.52);
    upper(12,.371-.07*reverse,-.157);
    elbow.copy(RJ.j3.position).applyAxisAngle(X,arm).add(RJ.j2.position);
    // 在肩、肘两坐标系间沿肘壳外侧转弯，弯曲时保留顶部余量。
    for(let i=0;i<=4;i++){
      const t=i/4, r=.15+.019*Math.sin(Math.PI*t)*MathUtils.smoothstep(bend,1,2)-.024*t*t;
      knots[13+i].set(0,(t-1)*(.055+.074*reverse),-r).applyAxisAngle(X,arm+bend*t).add(elbow);
    }
    const fore=(i,x,y,z)=>knots[i].set(x,y,z).applyAxisAngle(X,arm+bend).add(elbow);
    fore(18,0,.044,-.126);
    fore(19,.016,.085,-.127);
    const bow=.055+.088*MathUtils.smoothstep(bend,.93,1.88);
    fore(20,bow*.78,.15,-.154);
    fore(21,bow,.201,-.152);
    fore(22,bow*.53,.261,-.123);
    fore(23,.009,.298,-.099);
    fore(24,0,.339,-.099);
    for(let i=8;i<knots.length;i++)knots[i].applyAxisAngle(Y,yaw);
    main();
  };
})();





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
// 实拍 b63cc0f4…，51.803 s。单机位只提供画面与时间，点位为模型坐标，非控制器程序。
const film = {
  enabled: params.get('program') !== 'sort', duration:51.803, moving:false,
  chapters:[[0,'料台上方'],[1.9,'九宫格上方'],[4.3,'抬升退回'],[8.1,'转向中间工位'],
    [15.5,'移向带端'],[19.2,'带端停留'],[23.5,'返回滑台'],[30.2,'第二次到带端'],
    [37.9,'返回滑台'],[44.6,'第三次到带端']],
};
// 以画面中夹爪相对于导板、滑台和九宫格的位置为锚点。只演示空爪。
const recordedPath=[
  [0,.726,1.05,-.122],[1.05,.663,.988,-.06],[2.25,.487,.952,.092],
  [3.25,.442,.904,.111],[4.2,.442,.904,.111],[5.25,.474,.984,.09],
  [6.7,.55,1.087,.01],[8.1,.58,1.14,-.035],[10.5,.411,1.124,.206],
  [12.8,.138,1.086,.39],[14.6,-.135,1.018,.331],[15.5,-.189,1.004,.305],
  [16.9,-.373,.996,.248],[18.05,-.433,.979,.247],[19.3,-.44,.912,.274],
  [20.7,-.44,.911,.321],[23.35,-.44,.911,.321],
  [24.2,-.415,.986,.313],[25.65,-.199,1.005,.301],[26.65,-.16,.916,.31],
  [29.05,-.16,.916,.31],[30.35,-.175,1.004,.31],[31.65,-.321,.99,.302],
  [33.25,-.44,.914,.291],[34.75,-.44,.911,.321],[37.8,-.44,.911,.321],
  [38.85,-.403,.995,.316],[40.15,-.19,1.003,.30],[41.1,-.16,.916,.31],
  [43.3,-.16,.916,.31],[44.55,-.171,.999,.31],[45.85,-.342,1.0,.304],
  [47.6,-.44,.912,.291],[49.0,-.44,.911,.321],[51.803,-.44,.911,.321]
];
function sampleFilm(time){
  const k=recordedPath.findIndex(p=>p[0]>time);
  const i=k<0?recordedPath.length-2:Math.max(0,k-1);
  const a=recordedPath[i],b=recordedPath[i+1];
  const d=b[0]-a[0],u=MathUtils.clamp((time-a[0])/d,0,1);
  // 单调三次插值，保持停留区间不漂移，避免在低点下冲。
  function slope(j,axis){
    const p=recordedPath[j-1],q=recordedPath[j],r=recordedPath[j+1];
    if(!p||!r)return 0;
    const l=(q[axis]-p[axis])/(q[0]-p[0]),h=(r[axis]-q[axis])/(r[0]-q[0]);
    return l*h>0?2*l*h/(l+h):0;
  }
  const pos=[1,2,3].map(j=>lerp(a[j],b[j],u*u*(3-2*u))+
    d*u*(1-u)*((1-u)*slope(i,j)-u*slope(i+1,j)));
  film.moving=a.some((n,j)=>j>0&&n!==b[j]);
  setJointAngles(solveIK(...pos));
  const step=film.chapters.filter(p=>time>=p[0]).length-1;
  if(M.step!==step || Math.floor(time*10)!==Math.floor(M.runtime*10))uiDirty=true;
  M.step=step; M.runtime=time; M.gripper=0; M.beltOn=false;
}
function advanceFilm(dt){
  if(!M.running||M.mode!=='auto')return;
  const end=M.single?(recordedPath.find(p=>p[0]>M.runtime+1e-7)?.[0]??film.duration):film.duration;
  const next=M.runtime+dt*M.speed;
  const time=next>=end-1e-8 ? end : next;
  sampleFilm(time);
  if(time>=end){M.running=false;uiDirty=true;}
}
function setProgram(video){
  if(film.enabled===video)return;
  if(M.estop||M.running||M.push||M.part||M.placed.length||M.tween||M.mode==='manual'){
    showToast('请先复位并等待回零，再切换程序');return;
  }
  film.enabled=video;
  resetAll(true);
  syncUI(true);
}
function syncProgram(){
  if(uiCache.program!==film.enabled){
    uiCache.program=film.enabled;
    $('programVideo').classList.toggle('on',film.enabled);
    $('programSort').classList.toggle('on',!film.enabled);
    $('feedSec').hidden=film.enabled;
    $('filmTools').hidden=!film.enabled;
    stepItems.forEach((row,i)=>{
      row.children[1].textContent=film.enabled?film.chapters[i][1]:STEP_NAMES[i];
      row.children[2].textContent=film.enabled?film.chapters[i][0].toFixed(1)+' s':STEP_TAGS[i];
    });
  }
  if(film.enabled){
    const slider=$('videoTime');
    if(Math.abs(+slider.value-M.runtime)>.0049)slider.value=M.runtime;
    const disabled=M.estop||M.mode==='manual'||!!M.tween;
    if($('videoTime').disabled!==disabled)$('videoTime').disabled=disabled;
    setText($('filmLabel'),M.runtime.toFixed(1)+' / 51.8 s','filmClock');
  }
}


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
  if (st && st.rod) st.rod.position.x = (st.rest - FEEDER.x) + ext * FEEDER.stroke;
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
  if(film.enabled)return;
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
  if(film.enabled)return;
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
  if(film.enabled && !M.estop && !M.tween){ advanceFilm(dtReal);return; }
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
  if(film.enabled)return M.running && film.moving && !M.estop;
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
  M.tween=null;
  if (film.enabled) sampleFilm(0);
  else if (!poseNear(from, HOME_POSE, 0.05)) {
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
    if(film.enabled && M.manualDirty){resetAll(true);syncUI(true);return;}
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
  if(film.enabled){
    if(M.runtime>=film.duration)sampleFilm(0);
    M.running=M.started=true;uiDirty=true;return;
  }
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
    if(film.enabled && M.runtime>=film.duration) sampleFilm(0);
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
  const g = hmiCanvas.getContext('2d',{willReadFrequently:true});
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
  g.fillText(String(M.step + 1).padStart(2, '0') + ' · ' + (film.enabled?film.chapters[M.step][1]:STEP_NAMES[M.step]), 28, 310);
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

// 手动输入可能把小臂折回到台面出线口。逐段用外壳包围体检查管壁，
// 只拦截发生干涉的姿态，不修改各轴的行程或自动程序点位。
function hoseClear(angles) {
  const [yaw,arm,bend]=angles.map(v=>v*DEG);
  updateHose(yaw,arm,bend);
  const p=new Vector3(),q=new Vector3();
  const X=new Vector3(1,0,0),Y=new Vector3(0,1,0);
  const pos=robot.getObjectByName('robotHose').geometry.attributes.position;
  const margin=.017;
  const boxHit=(y,z,w,h,d)=>Math.hypot(Math.max(0,Math.abs(p.x)-w),
    Math.max(0,Math.abs(p.y-y)-h),Math.max(0,Math.abs(p.z-z)-d))<margin;
  const cylinderHit=(r,halfLen)=>Math.abs(p.x)<halfLen+margin && Math.hypot(p.y,p.z)<r+margin;
  for(let i=0;i<pos.count;i+=16){
    p.fromBufferAttribute(pos,i).add(q.fromBufferAttribute(pos,i+8)).multiplyScalar(.5);
    if(p.y< -R.pedestalH+margin || boxHit(.086,-.16,.084,.056,.045))return false;
    p.applyAxisAngle(Y,-yaw);
    if(boxHit(.26,-.005,.12,.125,.105)||boxHit(.21,-.118,.045,.025,.015)||
      (p.y<.15 && Math.hypot(p.x,p.z)<.142+margin))return false;
    p.sub(RJ.j2.position).applyAxisAngle(X,-arm);
    if(cylinderHit(.095,.138)||boxHit(.225,0,.0675,.25,.075))return false;
    p.sub(RJ.j3.position).applyAxisAngle(X,-bend);
    if(cylinderHit(.082,.12)||boxHit(.175,0,.0575,.21,.0625))return false;
    p.sub(RJ.j4.position);
    if(p.length()<.062+margin)return false;
  }
  return true;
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
      if (i<3 && !hoseClear(arr)) {
        setJointAngles(M.angles);
        slider.value=M.angles[i];
        showToast('该姿态会挤压波纹管，已保留上一个位置');
        return;
      }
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
  syncProgram();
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
  if (ev.buttons) return;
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

$('programVideo').onclick=()=>setProgram(true);
$('programSort').onclick=()=>setProgram(false);
$('videoTime').oninput=e=>{
  if(!film.enabled||M.estop||M.mode!=='auto')return;
  M.running=false;M.started=true;sampleFilm(+e.target.value);syncUI(true);
};
$('filmView').onclick=()=>{
  controls.target.set(-.015,1.045,.025);
  camera.position.set(-1.98,1.8,1.75);camera.fov=fitFov(camera.aspect,36);
  camera.updateProjectionMatrix();controls.update();
};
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
    controls.update(dtReal);
    clampView();
    syncUI();
    renderScene(frameCount < 3);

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
  inspectBay, film, setProgram, CONFIG, M, POCKETS, HOME_POSE, PICK_POSE, PICK_ABOVE_POSE, FEEDER, TYPES, TYPE_CN, DOORS, toggleDoors,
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
