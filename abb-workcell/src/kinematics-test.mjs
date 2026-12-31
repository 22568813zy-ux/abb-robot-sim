// Quick numeric check of the robot kinematics used in app.js
const cfg = {
  fx: 0.0, fz: 0.0, fy: 0.76 + 0.06, shoulderY: 0.36, L1: 0.46, L2: 0.38,
  wristToFlange: 0.065, flangeToTCP: 0.085,
};
const WT = cfg.wristToFlange + cfg.flangeToTCP;
const D2R = Math.PI / 180, R2D = 180 / Math.PI;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

function solveIK(x, y, z) {
  const dx = x - cfg.fx, dz = z - cfg.fz;
  const j1 = Math.atan2(dx, dz);
  const r = Math.hypot(dx, dz);
  const wy = (y + WT) - (cfg.fy + cfg.shoulderY);
  const d = Math.hypot(wy, r);
  const c3 = clamp((d * d - cfg.L1 * cfg.L1 - cfg.L2 * cfg.L2) / (2 * cfg.L1 * cfg.L2), -1, 1);
  const j3 = Math.acos(c3); // elbow up
  const alpha = Math.atan2(r, wy);
  const beta = Math.atan2(cfg.L2 * Math.sin(j3), cfg.L1 + cfg.L2 * Math.cos(j3));
  const j2 = alpha - beta;
  const j5 = Math.PI - j2 - j3;
  const out = [j1 * R2D, j2 * R2D, j3 * R2D, 0, j5 * R2D, 0];
  const q = fk(out);
  console.log(out.map((v) => v.toFixed(2)).join(', '), ' -> TCP', q.x.toFixed(4), q.y.toFixed(4), q.z.toFixed(4), 'err', Math.hypot(q.x - x, q.y - y, q.z - z).toExponential(2), 'reach%', (d / (cfg.L1 + cfg.L2) * 100).toFixed(0));
  return out;
}
function fk(q, zBase = 0) {
  const [a1, a2, a3, , a5] = q.map((v) => v * D2R);
  const z1 = cfg.L1 * Math.sin(a2), y1 = cfg.shoulderY + cfg.L1 * Math.cos(a2);
  const z2 = z1 + cfg.L2 * Math.sin(a2 + a3), y2 = y1 + cfg.L2 * Math.cos(a2 + a3);
  const T = a2 + a3 + a5;
  const zt = z2 + WT * Math.sin(T), yt = y2 + WT * Math.cos(T);
  return { x: cfg.fx + Math.sin(a1) * zt, y: cfg.fy + yt, z: zBase + cfg.fz + Math.cos(a1) * zt };
}

console.log('--- pick (bell, puck centre) ---');
solveIK(-0.44, 0.900, 0.14);
solveIK(-0.44, 1.03, 0.14);   // above pick
console.log('--- tray pockets ---');
for (const x of [0.392, 0.528]) for (const z of [-0.1575, -0.0525, 0.0525, 0.1575]) solveIK(x, 0.894, z);
console.log('--- above pocket ---');
solveIK(0.528, 1.024, -0.1575);
console.log('--- home ---');
console.log([0, 20, 50, 0, 110, 0]);
