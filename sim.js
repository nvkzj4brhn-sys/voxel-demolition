/* Voxel demolition sandbox: the simulation, run in a background worker so the page stays smooth.
   It owns the voxel grid, the static-analysis pipeline (solver.js, a worker of its own), the hand-off of
   failing parts to the dynamics, the moving pieces and their connections (physics.js), the debris
   (debris.js), explosives and saw cuts. After every step it sends the page a snapshot to draw: the
   transforms of moving voxels and fragments, the standing voxels when they change, dust and effect
   events and the text of the analysis panel. */
importScripts(...['structures.js', 'physics.js', 'debris.js'].map(f => f + self.location.search));
// debris fragments are stepped in a worker of their own, on another core (in this thread if none can be started)
const debrisThread = DEBRIS.remote('debrisw.js' + self.location.search);
{
const { A, W, H, D, N, MATS, PRESETS, I, inb } = VOX;
const G = 9.81, WH = W * H;
class V3 {
  constructor(x = 0, y = 0, z = 0) { this.x = x; this.y = y; this.z = z; }
  clone() { return new V3(this.x, this.y, this.z); }
  add(v) { this.x += v.x; this.y += v.y; this.z += v.z; return this; }
  addScaledVector(v, s) { this.x += v.x * s; this.y += v.y * s; this.z += v.z * s; return this; }
  copy(v) { this.x = v.x; this.y = v.y; this.z = v.z; return this; }
  lerp(v, t) { this.x += (v.x - this.x) * t; this.y += (v.y - this.y) * t; this.z += (v.z - this.z) * t; return this; }
  setY(y) { this.y = y; return this; }
  normalize() { const l = Math.hypot(this.x, this.y, this.z) || 1; this.x /= l; this.y /= l; this.z /= l; return this; }
}
// panel text for the page: $(id).textContent / .innerHTML / .firstChild.style.width / .style.display are
// collected (latest value wins) and sent with the next snapshot
const UI = new Map();
const $ = id => ({
  set textContent(v) { UI.set(id, ['t', v]); if (id === 'status') lastStatus = v; }, set innerHTML(v) { UI.set(id, ['h', v]); },
  firstChild: { style: { set width(v) { UI.set(id + ':w', ['w', v]); } } }, style: { set display(v) { UI.set(id + ':d', ['d', v]); } }
});

/* ---------------- grid state ---------------- */
const mat = new Uint8Array(N);       // material of each standing voxel, 0 = empty (or moved into a piece)
const brk = new Uint8Array(N);       // bond states toward +x,+y,+z: bit d broken, bit d+3 cracked/hinged
const hl = new Uint8Array(N);        // health 0..255 (blast damage weakens a voxel)
const chiC = new Float32Array(N).fill(1), baxC = new Uint8Array(N);   // buckling reduction and direction of the column a voxel is in
const util = new Float32Array(N);    // utilisation from the last analysis, per voxel
const nodeOf = new Int32Array(N).fill(-1);
const owner = new Int32Array(N);     // id of the moving piece a cell now belongs to (0 = none)
const snapT = new Float32Array(N);   // time a cell was last put back into the standing structure
const byId = new Map();
let lastCells = new Int32Array(0), lastRes = null, simT = 0;
const cx = c => c % W, cy = c => ((c / W) | 0) % H, cz = c => (c / WH) | 0;
const centre = c => new V3((cx(c) + .5 - W / 2) * A, (cy(c) + .5) * A, (cz(c) + .5 - D / 2) * A);
const cellAt = (x, y, z) => { const gx = Math.floor(x / A + W / 2), gy = Math.floor(y / A), gz = Math.floor(z / A + D / 2); return inb(gx, gy, gz) ? I(gx, gy, gz) : -1; };
const solidAt = (x, y, z) => { const c = cellAt(x, y, z); return c >= 0 && mat[c] > 0; };
const STEP = [1, W, WH];
const GLASS = 3;
const isGlass = c => (mat[c] & 127) === GLASS;
const massOf = m => MATS[m & 127].rho * A ** 3;
let lostStatic = false;                // something left the standing structure: check what it still holds up
function clearCell(c) {                // remove a voxel for good and reset the bonds that point at it
  lostStatic = true;
  mat[c] = 0; brk[c] = 0; hl[c] = 0; util[c] = 0; DEBRIS.cellChanged(c);
  if (cx(c) > 0) brk[c - 1] &= ~(1 | 8);
  if (cy(c) > 0) brk[c - W] &= ~(2 | 16);
  if (cz(c) > 0) brk[c - WH] &= ~(4 | 32);
}

/* ---------------- instance data for the page ---------------- */
const CAP = 160000, DCAP = 70000;     // standing voxels drawn; voxels of moving pieces
const vox = { pos: new Float32Array(CAP * 3), col: new Float32Array(CAP * 3), count: 0, fresh: false };
const dyn = { instanceMatrix: { array: new Float32Array(DCAP * 16), needsUpdate: false }, instanceColor: { array: new Float32Array(DCAP * 3), needsUpdate: false }, count: 0 };

/* ---------------- colours ---------------- */
const col = {                          // the two colour conversions needed (same results as THREE.Color)
  r: 0, g: 0, b: 0,
  setHex(h) { this.r = (h >> 16 & 255) / 255; this.g = (h >> 8 & 255) / 255; this.b = (h & 255) / 255; return this; },
  setHSL(h, s, l) { const f = n => { const k = (n + h * 12) % 12, a = s * Math.min(l, 1 - l); return l - a * Math.max(-1, Math.min(k - 3, 9 - k, 1)); }; this.r = f(0); this.g = f(8); this.b = f(4); return this; }
};
const hash = i => { i = Math.imul(i ^ 61 ^ (i >>> 16), 9); i ^= i >>> 4; i = Math.imul(i, 0x27d4eb2d); return ((i ^ (i >>> 15)) >>> 0) / 4294967296; };
let stressView = false, defView = false, viewMode = 'normal';
/* Views. normal; stress (use of capacity, from the structural analysis); pressure (peak blast pressure each
   voxel has felt, log scale 1 kPa to 10 MPa); damage (condition and cracks); speed (moving pieces and
   debris by speed, 0 to 30 m/s); air (normal colours, plus a live slice of the air pressure, drawn by the
   page). heat(): black-purple-red-orange-yellow-white ramp for 0..1. */
const pk = new Float32Array(N);                 // peak blast pressure felt, kPa
const HEAT = [[0, .06, .04, .18], [.25, .4, .08, .52], [.5, .85, .2, .25], [.75, .98, .6, .08], [1, 1, .98, .8]];
function heat(t, out, o, k = 1) {
  t = Math.max(0, Math.min(1, t));
  let i = 0; while (i < 3 && t > HEAT[i + 1][0]) i++;
  const a = HEAT[i], b = HEAT[i + 1], f = (t - a[0]) / (b[0] - a[0]);
  out[o] = (a[1] + (b[1] - a[1]) * f) * k; out[o + 1] = (a[2] + (b[2] - a[2]) * f) * k; out[o + 2] = (a[3] + (b[3] - a[3]) * f) * k;
}
const speedT = v => Math.min(1, Math.sqrt(v / 30));
const cracked = c => (brk[c] & 56) || (cx(c) > 0 && brk[c - 1] & 8) || (cy(c) > 0 && brk[c - W] & 16) || (cz(c) > 0 && brk[c - WH] & 32);
function cellColour(c, out, o, m = mat[c]) {
  const v = .88 + hash(c) * .24;
  if (viewMode === 'pressure') { if (pk[c] > .5) heat(Math.log10(pk[c]) / 4, out, o); else { out[o] = out[o + 1] = out[o + 2] = .16 * v; } return; }
  if (viewMode === 'damage') {
    const r = Math.min(1, (1 - hl[c] / 255) * 1.4 + (cracked(c) ? .35 : 0));
    col.setHSL(.36 * (1 - r), .8, .3 + .25 * r); out[o] = col.r * v; out[o + 1] = col.g * v; out[o + 2] = col.b * v; return;
  }
  if (viewMode === 'speed') { out[o] = out[o + 1] = out[o + 2] = .2 * v; return; }
  if (stressView && (m & 127) !== GLASS) {
    const r = Math.min(1, Math.sqrt(util[c]));
    col.setHSL(.36 * (1 - r), .82, .32 + .22 * r);
    const k = cracked(c) ? .55 : 1;
    out[o] = col.r * k; out[o + 1] = col.g * k; out[o + 2] = col.b * k; return;
  }
  col.setHex(MATS[m & 127].c);
  let k = v * (.45 + .55 * hl[c] / 255) * (cracked(c) ? .62 : 1);
  if (stressView) k *= .5;
  out[o] = col.r * k; out[o + 1] = col.g * k; out[o + 2] = col.b * k;
}

/* ---------------- coarse occupancy (4x4x4 blocks) ---------------- */
const BW = W / 4, BH = H / 4, BD = D / 4, blk = new Int32Array(BW * BH * BD);
let blkDirty = true;
function rebuildBlocks() {
  blkDirty = false; blk.fill(0);
  for (let c = 0; c < N; c++) if (mat[c]) blk[(cx(c) >> 2) + BW * ((cy(c) >> 2) + BH * (cz(c) >> 2))]++;
}
function anyStatic(x0, y0, z0, x1, y1, z1) {
  if (blkDirty) rebuildBlocks();
  const i0 = Math.max(0, Math.floor((x0 / A + W / 2) / 4)), i1 = Math.min(BW - 1, Math.floor((x1 / A + W / 2) / 4));
  const j0 = Math.max(0, Math.floor(y0 / A / 4)), j1 = Math.min(BH - 1, Math.floor(y1 / A / 4));
  const k0 = Math.max(0, Math.floor((z0 / A + D / 2) / 4)), k1 = Math.min(BD - 1, Math.floor((z1 / A + D / 2) / 4));
  for (let k = k0; k <= k1; k++) for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) if (blk[i + BW * (j + BH * k)]) return true;
  return false;
}

/* ---------------- standing structure: one instance per visible voxel (position and colour) ---------------- */
let total = 0, meshDirty = true, dispArr = null, lastRebuild = 0;
function rebuild() {
  meshDirty = false; lastRebuild = performance.now(); blkDirty = true;
  const pa = vox.pos, ca = vox.col;
  let n = 0; total = 0;
  const sc = defView ? 100 : 1;
  for (let c = 0; c < N; c++) {
    if (!mat[c]) continue;
    total++;
    if (viewMode === 'shock' && (mat[c] & 127) === GLASS) continue;   // x-ray: glass hidden, to see the pressure inside
    const x = c % W, y = ((c / W) | 0) % H, z = (c / WH) | 0;
    if (x > 0 && x < W - 1 && z > 0 && z < D - 1 && y < H - 1 && mat[c + 1] && mat[c - 1] && mat[c + W] && (y === 0 || mat[c - W]) && mat[c + WH] && mat[c - WH]) continue;
    if (n >= CAP) break;
    let px = (x + .5 - W / 2) * A, py = (y + .5) * A, pz = (z + .5 - D / 2) * A;
    const k = nodeOf[c];
    if (dispArr && k >= 0) { px += dispArr[k * 3] * sc; py += dispArr[k * 3 + 1] * sc; pz += dispArr[k * 3 + 2] * sc; }
    pa[n * 3] = px; pa[n * 3 + 1] = py; pa[n * 3 + 2] = pz;
    cellColour(c, ca, n * 3);
    n++;
  }
  vox.count = n; vox.fresh = true;
}

/* ---------------- moving pieces: instance slots ---------------- */
let dynTop = 0, dynHoles = 0;
function allocSlots(b) {
  if (dynTop + b.n > DCAP) compactSlots();
  if (dynTop + b.n > DCAP) { b.slot = -1; return; }
  b.slot = dynTop; dynTop += b.n; b.dirty = true;
  const ca = dyn.instanceColor.array;
  ca.set(b.cols, b.slot * 3);
  dyn.instanceColor.needsUpdate = true;
}
function freeSlots(b) {
  if (b.slot < 0) return;
  dyn.instanceMatrix.array.fill(0, b.slot * 16, (b.slot + b.n) * 16);
  dyn.instanceMatrix.needsUpdate = true;
  dynHoles += b.n; b.slot = -1;
  if (dynHoles > DCAP / 3) compactSlots();
}
function compactSlots() {
  dynTop = 0; dynHoles = 0;
  dyn.instanceMatrix.array.fill(0);
  for (const b of PHYS.bodies) { b.slot = -1; if (dynTop + b.n <= DCAP) { b.slot = dynTop; dynTop += b.n; dyn.instanceColor.array.set(b.cols, b.slot * 3); } b.dirty = true; }
  dyn.instanceColor.needsUpdate = true;
}
let colDirty = false, debForce = false;
function speedColours(b) {
  const ca = dyn.instanceColor.array;
  for (let v = 0; v < b.n; v++) {
    PHYS.rotTo(b, b.loc[v * 3], b.loc[v * 3 + 1], b.loc[v * 3 + 2], TV);
    const vx = b.vx + b.wy * TV[2] - b.wz * TV[1], vy = b.vy + b.wz * TV[0] - b.wx * TV[2], vz = b.vz + b.wx * TV[1] - b.wy * TV[0];
    heat(.08 + .92 * speedT(Math.hypot(vx, vy, vz)), ca, (b.slot + v) * 3);
  }
  colDirty = true;
}
// a change of view: recolour the moving pieces too
function recolourBodies() {
  const ca = dyn.instanceColor.array;
  for (const b of PHYS.bodies) if (b.slot >= 0) { if (viewMode === 'speed') speedColours(b); else ca.set(b.cols, b.slot * 3); }
  dyn.instanceColor.needsUpdate = true;
}
function drawBodies() {
  const ma = dyn.instanceMatrix.array;
  let any = false;
  for (const b of PHYS.bodies) {
    if (!b.dirty || b.slot < 0) continue;
    b.dirty = false; any = true;
    if (viewMode === 'speed') speedColours(b);
    const x = b.qx, y = b.qy, z = b.qz, w = b.qw;
    const r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - z * w), r02 = 2 * (x * z + y * w);
    const r10 = 2 * (x * y + z * w), r11 = 1 - 2 * (x * x + z * z), r12 = 2 * (y * z - x * w);
    const r20 = 2 * (x * z - y * w), r21 = 2 * (y * z + x * w), r22 = 1 - 2 * (x * x + y * y);
    for (let v = 0; v < b.n; v++) {
      const o = (b.slot + v) * 16, lx = b.loc[v * 3], ly = b.loc[v * 3 + 1], lz = b.loc[v * 3 + 2];
      ma[o] = r00; ma[o + 1] = r10; ma[o + 2] = r20; ma[o + 3] = 0;
      ma[o + 4] = r01; ma[o + 5] = r11; ma[o + 6] = r21; ma[o + 7] = 0;
      ma[o + 8] = r02; ma[o + 9] = r12; ma[o + 10] = r22; ma[o + 11] = 0;
      ma[o + 12] = b.x + r00 * lx + r01 * ly + r02 * lz; ma[o + 13] = b.y + r10 * lx + r11 * ly + r12 * lz; ma[o + 14] = b.z + r20 * lx + r21 * ly + r22 * lz; ma[o + 15] = 1;
    }
  }
  dyn.count = dynTop;
  if (any) dyn.instanceMatrix.needsUpdate = true;
  if (colDirty) { dyn.instanceColor.needsUpdate = true; colDirty = false; }
}

/* ---------------- dust: animated and drawn by the page; here only where and how it starts ---------------- */
const dustQ = [], tmpC = [0, 0, 0];
function spawnDust(x, y, z, vx, vy, vz, grey, s) { if (dustQ.length < 6000 * 8) dustQ.push(x, y, z, vx, vy, vz, grey, s); }
function dustAt(p, n, spread = 4) {
  for (let i = 0; i < n; i++) spawnDust(p.x + (Math.random() - .5), p.y + .2, p.z + (Math.random() - .5), (Math.random() - .5) * spread, Math.random() * 1.5, (Math.random() - .5) * spread, .6 + Math.random() * .12, .8 + Math.random() * .8);
}

/* ---------------- debris fragments: physical (see debris.js); their transforms go to the page ---------------- */
const deb = { m: new Float32Array(DEBRIS.MAX * 16) };
function drawDebris() {
  const F = DEBRIS, n = F.n, ma = deb.m;
  for (let i = 0; i < n; i++) {
    const x = F.QX[i], y = F.QY[i], z = F.QZ[i], w = F.QW[i], sx = F.SX[i], sy = F.SY[i], sz = F.SZ[i], o = i * 16;
    ma[o] = (1 - 2 * (y * y + z * z)) * sx; ma[o + 1] = 2 * (x * y + z * w) * sx; ma[o + 2] = 2 * (x * z - y * w) * sx; ma[o + 3] = 0;
    ma[o + 4] = 2 * (x * y - z * w) * sy; ma[o + 5] = (1 - 2 * (x * x + z * z)) * sy; ma[o + 6] = 2 * (y * z + x * w) * sy; ma[o + 7] = 0;
    ma[o + 8] = 2 * (x * z + y * w) * sz; ma[o + 9] = 2 * (y * z - x * w) * sz; ma[o + 10] = (1 - 2 * (x * x + y * y)) * sz; ma[o + 11] = 0;
    ma[o + 12] = F.X[i]; ma[o + 13] = F.Y[i]; ma[o + 14] = F.Z[i]; ma[o + 15] = 1;
  }
}
// break a voxel's worth of material (0.5 m cube) into fragments at p, moving with (vx,vy,vz)
function fragmentsFrom(px, py, pz, vx, vy, vz, m, rgb, spray, count) {
  const glass = (m & 127) === GLASS;
  const k = count ?? (glass ? (Math.random() < .45 ? 1 : 0) : 2);
  for (let i = 0; i < k; i++) {
    const s = glass ? .08 + Math.random() * .1 : .07 + Math.random() * .08;
    const v = .85 + Math.random() * .3;
    DEBRIS.spawn(px + (Math.random() - .5) * A * .7, py + (Math.random() - .5) * A * .7, pz + (Math.random() - .5) * A * .7,
      vx + (Math.random() - .5) * spray, vy + Math.random() * spray * .5, vz + (Math.random() - .5) * spray, s, m, rgb[0] * v, rgb[1] * v, rgb[2] * v, glass ? 1 : 0);
  }
}
// a voxel destroyed outright (blast, saw cut): it breaks into fragments and dust
const NSmat = m => { m &= 127; return m === 12; };   // weight-only cladding is not structure
const dmgPts = [];                    // where blasts destroyed material lately: [x, y, z (cells), time]
function pulverise(c, vx, vy, vz) {
  const m = mat[c]; if (!m) return;
  if (blasts.length && dmgPts.length < 4000 && !isGlass(c) && !NSmat(m)) dmgPts.push(cx(c), cy(c), cz(c), simT);
  cellColour(c, tmpC, 0);
  const p = centre(c);
  if ((m & 127) === GLASS) { shatter(c, vx, vy, vz); return; }
  fragmentsFrom(p.x, p.y, p.z, vx, vy, vz, m, tmpC, 2);
  if (Math.random() < .5) spawnDust(p.x, p.y, p.z, vx * .3, vy * .3 + .5, vz * .3, .58 + Math.random() * .1, 1 + Math.random());
  clearCell(c);
}
function shatter(c, vx = 0, vy = 0, vz = 0) {
  if (!isGlass(c)) return;
  cellColour(c, tmpC, 0);
  const p = centre(c);
  fragmentsFrom(p.x, p.y, p.z, vx, vy + .5, vz, mat[c], tmpC, 2.5);
  clearCell(c);
  meshDirty = true; structDirty = true;
}
/* ---------------- static -> dynamic: cut a moving part into structural pieces ---------------- */
const PIECE = 5;                       // target piece size, voxels (2.5 m)
const mark = new Int32Array(N), lab = new Int32Array(N);
let stamp = 1;
const bondState = (c, d, s) => {       // s = direction index 0..5; returns brk byte bits for the bond (lo cell, bit)
  const ax = s >> 1, lo = s & 1 ? d : c;
  return [lo, 1 << ax];
};
const NB = [[1, 0], [-1, 0], [W, 1], [-W, 1], [WH, 2], [-WH, 2]];
const okDir = (c, s) => {
  const x = cx(c), y = cy(c), z = cz(c);
  return s === 0 ? x < W - 1 : s === 1 ? x > 0 : s === 2 ? y < H - 1 : s === 3 ? y > 0 : s === 4 ? z < D - 1 : z > 0;
};
// joint capacities of one voxel bond (material a meets b, health h, cracked or not)
/* Members. Each voxel of the intact building is a plate (a floor slab: nothing solid above or below it)
   or part of a vertical member (wall, core, column: solid above or below). Pieces are cut along the lines
   where plates meet vertical members, and the connections there are weaker (CONN x the tension, shear and
   bending capacity, and half the reinforcement that can hold after cracking: bars anchored in a joint pull
   out). That is where real frames come apart in a collapse: slabs tear off the core and punch through
   round the columns long before a slab or a wall breaks in the middle. */
const role = new Uint8Array(N), CONN = .4;
// precast panels meet at grouted platform joints with few ties: even weaker where wall meets floor
const PRECAST = { 9: .6, 10: .5 };
// where and when connections fail: [time, original height (m), kind, in the air, a slab joint]
const evLog = [];
function logEv(j, kind) {
  if (evLog.length > 20000 || !j.keys?.length) return;
  const lo = Math.floor(j.keys[0] / 8);
  evLog.push([+simT.toFixed(3), cy(lo) * A, kind, !j.b1.hitT && !(j.b2 && j.b2.hitT) ? 1 : 0, j.conn > .5 ? 1 : 0, (kind === 'hinge' ? j.mode1 : j.mode) || '']);
}
function computeRoles() {
  role.fill(0);
  for (let c = 0; c < N; c++) {
    const m = mat[c]; if (!m || (m & 127) === GLASS) continue;
    const y = cy(c), up = y < H - 1 && mat[c + W] && !isGlass(c + W), dn = y > 0 && mat[c - W] && !isGlass(c - W);
    role[c] = up || dn ? 2 : 1;
  }
}
const sameMember = (c, d) => !role[c] || !role[d] || role[c] === role[d];
function bondCaps(ma, mb, h, crk) {
  const pa = MATS[ma & 127], pb = MATS[mb & 127];
  const ft = Math.min(pa.ft, pb.ft) * h, fc = Math.min(pa.fc, pb.fc) * h, fs = Math.min(pa.fs, pb.fs) * h, tres = Math.min(pa.tres, pb.tres);
  const A2 = A * A, A3 = A2 * A;
  // a grouted precast seam passes shear by friction under compression (the joint adds mu x compression);
  // pulled open or hanging, only its few steel ties hold: a tenth of the grout's shear, a quarter of its tension
  const g = (ma & 127) === 10 || (mb & 127) === 10 ? 1 : 0, kv = g ? .1 : 1, kt = g ? .25 : 1;
  return {
    nt: (crk ? tres * ft * A2 : ft * A2) * kt, nc: fc * A2, vs: (crk ? .3 : 1) * fs * A2 * kv,
    mp: (crk ? .4 * tres * ft * A3 : Math.max(ft * A3 / 6, .4 * tres * ft * A3)) * kt,
    m: pa.tres <= pb.tres ? (ma & 127) : (mb & 127)
  };
}
const convStats = { calls: 0, cells: 0, pieces: 0 };
function convert(list, vel) {
  stamp++;
  const S = stamp;
  const cells = [];
  for (const c of list) if (mat[c] && !isGlass(c) && mark[c] !== S) { mark[c] = S; cells.push(c); }
  if (!cells.length) return [];
  // glass panels hung on the moving part lose their support and break
  for (const c of cells) for (let s = 0; s < 6; s++) if (okDir(c, s)) { const d = c + NB[s][0]; if (isGlass(d)) shatterColumn(d); }
  // 1. Voronoi seeds on a jittered 2 m lattice
  const seedOf = c => {
    const x = cx(c), y = cy(c), z = cz(c);
    const bx = Math.floor(x / PIECE), by = Math.floor(y / PIECE), bz = Math.floor(z / PIECE);
    let best = 0, bd = 1e9;
    for (let k = -1; k <= 1; k++) for (let j = -1; j <= 1; j++) for (let i = -1; i <= 1; i++) {
      const X = bx + i, Y = by + j, Z = bz + k, id = (X + 64) + 256 * ((Y + 64) + 256 * (Z + 64));
      const sx = (X + .5 + (hash(id * 3) - .5) * .7) * PIECE, sy = (Y + .5 + (hash(id * 3 + 1) - .5) * .7) * PIECE, sz = (Z + .5 + (hash(id * 3 + 2) - .5) * .7) * PIECE;
      const dd = (x + .5 - sx) ** 2 + (y + .5 - sy) ** 2 + (z + .5 - sz) ** 2;
      if (dd < bd) { bd = dd; best = id; }
    }
    return best;
  };
  const seed = new Map();
  for (const c of cells) seed.set(c, seedOf(c));
  // 2. pieces = connected parts of each Voronoi cell, never across a broken bond. A crack (a bond that
  //    lost its tension but is still in contact) does not cut a piece: cutting at every crack made crumbs
  //    of 1-2 voxels in a cracked structure, so masonry turned to powder when it fell; the connections
  //    between pieces that run along cracks get the cracked capacities instead.
  const linked = (c, s, crackOk) => {
    if (!okDir(c, s)) return -1;
    const d = c + NB[s][0];
    if (mark[d] !== S) return -1;
    const [lo, bit] = bondState(c, d, s);
    if (brk[lo] & bit) return -1;
    if (!crackOk && (brk[lo] & (bit << 3))) return -1;
    return d;
  };
  const pieces = [];
  for (const c of cells) lab[c] = -1;
  for (const c of cells) {
    if (lab[c] >= 0) continue;
    const id = pieces.length, grp = [c], sd = seed.get(c);
    lab[c] = id;
    for (let h = 0; h < grp.length; h++) for (let s = 0; s < 6; s++) {
      const d = linked(grp[h], s, true);
      if (d >= 0 && lab[d] < 0 && seed.get(d) === sd && sameMember(grp[h], d)) { lab[d] = id; grp.push(d); }
    }
    pieces.push(grp);
  }
  convStats.calls++; convStats.cells += cells.length; convStats.pieces += pieces.length;
  // 3. merge crumbs into the neighbour they share most faces with. First over intact bonds (< 4 voxels);
  //    then, for pieces still under MINP voxels, also over bonds the structural analysis marked broken:
  //    in masonry every crack that opens under load is "broken" (no tension), and a cracked arch or wall
  //    was honeycombed with them, so it fell as 1-3 voxel crumbs. Blocks that only touch along a broken
  //    bond stay one rigid block here; bars that snapped (rup) still cut.
  const MINP = 12;
  const touching = (c, s) => {
    if (!okDir(c, s)) return -1;
    const d = c + NB[s][0]; if (mark[d] !== S) return -1;
    const [lo, bit] = bondState(c, d, s); if (rup[lo] & bit) return -1;
    return d;
  };
  for (let pass = 0; pass < 5; pass++) for (let id = 0; id < pieces.length; id++) {
    const g = pieces[id]; if (!g || g.length >= (pass < 2 ? 4 : MINP)) continue;
    const cnt = new Map();
    for (const c of g) for (let s = 0; s < 6; s++) { const d = pass < 2 ? linked(c, s, true) : touching(c, s); if (d >= 0 && lab[d] !== id) cnt.set(lab[d], (cnt.get(lab[d]) || 0) + 1); }
    let best = -1, bc = 0; for (const [k, v] of cnt) if (v > bc && pieces[k]) { bc = v; best = k; }
    if (best < 0) continue;
    for (const c of g) { lab[c] = best; pieces[best].push(c); }
    pieces[id] = null;
  }
  // 4. rigid bodies
  const made = [];
  const o0 = (.5 - W / 2) * A, o1 = .5 * A, o2 = (.5 - D / 2) * A;
  for (const g of pieces) {
    if (!g) continue;
    const n = g.length, ints = new Int32Array(n * 3), mats = new Uint8Array(n), cols = new Float32Array(n * 3), cl = new Int32Array(n);
    g.forEach((c, i) => { ints[i * 3] = cx(c); ints[i * 3 + 1] = cy(c); ints[i * 3 + 2] = cz(c); mats[i] = mat[c]; cl[i] = c; cellColour(c, cols, i * 3); });
    const b = PHYS.makeBody({ ints, mats, cols, cells: cl, qx: 0, qy: 0, qz: 0, qw: 1, ox: o0, oy: o1, oz: o2, vx: vel ? vel[0] : 0, vy: vel ? vel[1] : 0, vz: vel ? vel[2] : 0, home: true });
    b.vidx = new Map(); g.forEach((c, i) => b.vidx.set(c, i));
    // parts the shock set loose leave with the momentum it gave their voxels
    if (blastV.size) {
      let px = 0, py = 0, pz = 0, hit = 0;
      for (const c of g) { const q = blastV.get(c); if (!q) continue; blastV.delete(c); if (simT - q[3] > 1.5) continue; const m = massOf(mat[c]); px += q[0] * m; py += q[1] * m; pz += q[2] * m; hit++; }
      if (hit) { const e0 = PHYS.kinetic(b); b.vx += px / b.M; b.vy += py / b.M; b.vz += pz / b.M; EN.blast += PHYS.kinetic(b) - e0; }
    }
    byId.set(b.id, b);
    for (const c of g) { owner[c] = b.id; mat[c] = 0; util[c] = 0; DEBRIS.cellChanged(c); }
    lostStatic = true;
    allocSlots(b);
    made.push(b);
  }
  // 5. connections: between new pieces, to older moving pieces, and to the standing structure
  const touched = new Set();
  for (const b of made) b.fresh = stamp;
  for (const b of made) connect(b, true, touched);
  for (const ob of touched) rebuildAnchors(ob);
  const bb = bbox(cells);
  PHYS.wakeBox(bb[0] - 1, bb[1] - 1, bb[2] - 1, bb[3] + 1, bb[4] + 1, bb[5] + 1);
  meshDirty = true; structDirty = true;
  stats.converted += cells.length;
  return made;
}
function bbox(cells) {
  const b = [1e9, 1e9, 1e9, -1e9, -1e9, -1e9];
  for (const c of cells) { const p = centre(c); b[0] = Math.min(b[0], p.x); b[1] = Math.min(b[1], p.y); b[2] = Math.min(b[2], p.z); b[3] = Math.max(b[3], p.x); b[4] = Math.max(b[4], p.y); b[5] = Math.max(b[5], p.z); }
  return b;
}
// make the connections of body b from its unbroken voxel bonds
function connect(b, fresh, touched, staticOnly) {
  const groups = new Map();
  for (let v = 0; v < b.n; v++) {
    const c = b.cells[v];
    for (let s = 0; s < 6; s++) {
      if (!okDir(c, s)) continue;
      const d = c + NB[s][0];
      if (owner[d] === b.id) continue;
      const [lo, bit] = bondState(c, d, s);
      // a bond whose concrete has failed still holds by its bars if both sides are reinforced and the bars are intact
      const cut = (brk[lo] & bit) !== 0;
      if (cut && ((rup[lo] & bit) || !RBS[b.mats[v] & 127])) continue;
      let key, other = null, md;
      if (owner[d]) {
        if (staticOnly) continue;
        other = byId.get(owner[d]);
        if (!other || other.dead) continue;
        if (fresh && other.fresh === stamp && other.id < b.id) continue;     // the pair is made from the other side
        key = other.id; md = other.mats[other.vidx.get(d)];
        if (touched && other.fresh !== stamp) touched.add(other);
      } else if (mat[d] && !isGlass(d) && !NSmat(mat[d])) { key = 0; md = mat[d]; }   // standing sheet cladding is no anchor: it hangs on the frame, not the frame on it
      else continue;
      if (cut) { if (!RBS[md & 127]) continue; key = key + 'h'; }
      const h = Math.max(.05, Math.min(hl[c], hl[d] || 255) / 255);
      const cap = bondCaps(b.mats[v], md, h, (brk[lo] & (bit << 3)) !== 0);
      let g = groups.get(key); if (!g) groups.set(key, g = { other, bonds: [], cells: [], keys: [], hinged: cut });
      // along a column the compression capacity is the buckling load chi * fc * A^2
      if (s === 2 || s === 3) {
        const chi = Math.min(chiC[c], mat[d] || owner[d] ? chiC[d] : 1);
        if (chi < .97) { cap.nc *= chi; cap.chi = chi; cap.bax = chiC[c] <= chiC[d] ? baxC[c] : baxC[d]; }
      }
      if (!sameMember(c, d)) { const k = CONN * (PRECAST[b.mats[v] & 127] || PRECAST[md & 127] || 1); cap.nt *= k; cap.vs *= k; cap.mp *= k; g.conn = (g.conn || 0) + 1; }
      g.bonds.push({ v, dir: s, ...cap }); g.keys.push(lo * 8 + bit);
      if (!other) g.cells.push(d);
    }
  }
  for (const g of groups.values()) {
    const j = PHYS.makeJoint(b, g.other, g.bonds, g.other ? null : g.cells);
    j.keys = g.keys;
    j.conn = (g.conn || 0) / g.bonds.length;
    if (j.conn > .5) j.rb *= .5;
    if (g.hinged) { j.rb = Math.max(j.rb, .5); PHYS.hinge(j, 'cracked', true); }
  }
}
// an older piece next to newly moving cells: its supports changed, remake its connections to the structure
function rebuildAnchors(b) {
  for (const j of b.joints.slice()) if (!j.b2) { if (j.use > .25) markCracked(j); PHYS.breakJoint(j, true); }
  connect(b, false, null, true);
}
function markCracked(j) { for (const k of j.keys || []) { const lo = Math.floor(k / 8), bit = k & 7; brk[lo] |= bit << 3; } }
// a connection gone for good: concrete and bars (rup: the bars across that bond have ruptured)
function markBroken(j) { for (const k of j.keys || []) { const lo = Math.floor(k / 8), bit = k & 7; brk[lo] |= bit; rup[lo] |= bit; } }
// the concrete of a connection has failed, its bars hold (a hinge)
function markHinged(j) { for (const k of j.keys || []) { const lo = Math.floor(k / 8), bit = k & 7; brk[lo] |= bit; } }
const rup = new Uint8Array(N);
const RBS = { 1: 1, 4: .6, 5: 1, 6: .6, 9: .4, 10: .15, 11: 1, 12: .8, 13: .6 };          // reinforcement (bars, fibres) of each material
// a glass panel breaks with the cells above and below it in the same mullion bay
function shatterColumn(c) {
  for (let d = c; d >= 0 && d < N && isGlass(d); d += W) shatter(d);
  for (let d = c - W; d >= 0 && isGlass(d); d -= W) shatter(d);
}

/* ---------------- connectivity: what the standing structure still holds up ---------------- */
const seen = new Uint8Array(N), queue = new Int32Array(N);
const links = (c, d, axis) => {
  if (!mat[d]) return false;
  const lo = d < c ? d : c;
  if (brk[lo] & (1 << axis)) return false;
  if (axis !== 1 && isGlass(c) && isGlass(d)) return false;
  return true;
};
/* What still stands: everything bonded to the ground through load-bearing material. Cladding (glass, sheet)
   is hung on the frame and carries nothing, as in the structural analysis: it stays where it touches standing
   structure (glass also on the panes above and below it, sheet on the sheet around it), but a part of the
   building joined to the ground only through cladding comes loose. Run after anything removes voxels. */
const isClad = c => isGlass(c) || NSmat(mat[c]);
function detach() {
  seen.fill(0);
  let t = 0;
  for (let z = 0; z < D; z++) for (let x = 0; x < W; x++) { const c = I(x, 0, z); if (mat[c] && !isClad(c)) { seen[c] = 1; queue[t++] = c; } }
  for (let h = 0; h < t; h++) {
    const c = queue[h], x = c % W, y = ((c / W) | 0) % H, z = (c / WH) | 0;
    const go = (ok, d, ax) => { if (ok && !seen[d] && !isClad(d) && links(c, d, ax)) { seen[d] = 1; queue[t++] = d; } };
    go(x < W - 1, c + 1, 0); go(x > 0, c - 1, 0); go(y < H - 1, c + W, 1); go(y > 0, c - W, 1); go(z < D - 1, c + WH, 2); go(z > 0, c - WH, 2);
  }
  // then the cladding hanging on what stands
  const t0 = t;
  for (let i = 0; i < t0; i++) {
    const c = queue[i], x = c % W, y = ((c / W) | 0) % H, z = (c / WH) | 0;
    for (const [ok, d] of [[x < W - 1, c + 1], [x > 0, c - 1], [y < H - 1, c + W], [y > 0, c - W], [z < D - 1, c + WH], [z > 0, c - WH]])
      if (ok && !seen[d] && mat[d] && isClad(d)) { seen[d] = 1; queue[t++] = d; }
  }
  for (let h = t0; h < t; h++) {
    const c = queue[h], x = c % W, y = ((c / W) | 0) % H, z = (c / WH) | 0, g = isGlass(c);
    const go = (ok, d, ax) => { if (ok && !seen[d] && mat[d] && isClad(d) && isGlass(d) === g && links(c, d, ax)) { seen[d] = 1; queue[t++] = d; } };
    go(y < H - 1, c + W, 1); go(y > 0, c - W, 1);
    if (!g) { go(x < W - 1, c + 1, 0); go(x > 0, c - 1, 0); go(z < D - 1, c + WH, 2); go(z > 0, c - WH, 2); }
  }
  const loose = [];
  for (let c = 0; c < N; c++) if (mat[c] && !seen[c]) { if (isGlass(c)) shatter(c); else loose.push(c); }
  if (loose.length) convert(loose);
  lostStatic = false;
  // pieces held by joints to voxels that are gone (crushed, blown out, fallen) lose that hold: they are
  // connected again to whatever still stands next to them, or not at all, and fall
  for (const b of PHYS.bodies.slice()) {
    let stale = false;
    for (const j of b.joints) if (!j.b2 && !j.broken && j.scells) { for (const c of j.scells) if (!mat[c]) { stale = true; break; } if (stale) break; }
    if (stale) { rebuildAnchors(b); PHYS.wake(b); b.still = 0; }
  }
  return loose.length;
}

/* Pieces asleep in the air. A resting piece sleeps (it is not simulated until something touches it), but
   what it rested on can go away without touching it: the floor under it crushed or blown out, the piece
   under it broken into fragments or pushed away. A few times a second, every group of sleeping pieces held
   together by joints is checked: held by a joint to the standing structure, on the ground, or with a voxel
   resting on standing structure or on another piece, it stays asleep; otherwise it wakes and falls. */
const occ = new Map();
const okey = (x, y, z) => (Math.floor(x / A) + 512) + 1024 * ((Math.floor(y / A) + 64) + 512 * (Math.floor(z / A) + 512));
function wakeUnsupported() {
  const bs = PHYS.bodies;
  if (!bs.some(b => b.sleep)) return 0;
  occ.clear();
  const wp = new Map();
  for (const b of bs) {
    const p = new Float32Array(b.n * 3);
    for (let v = 0; v < b.n; v++) { const q = PHYS.voxelWorld(b, v); p[v * 3] = q[0]; p[v * 3 + 1] = q[1]; p[v * 3 + 2] = q[2]; occ.set(okey(q[0], q[1], q[2]), b.id); }
    wp.set(b, p);
  }
  const done = new Set(); let woke = 0;
  for (const b0 of bs) {
    if (!b0.sleep || done.has(b0)) continue;
    const grp = [b0], ids = new Set([b0.id]); done.add(b0);
    let held = false, asleep = true;
    for (let h = 0; h < grp.length; h++) for (const j of grp[h].joints) {
      if (j.broken) continue;
      if (!j.b2) { held = true; continue; }
      const o = j.b1 === grp[h] ? j.b2 : j.b1;
      if (!done.has(o)) { done.add(o); grp.push(o); ids.add(o.id); if (!o.sleep) asleep = false; }
    }
    if (held || !asleep) continue;
    // where it rests: every voxel with the ground, standing structure or another piece just under it
    const sp = [];
    for (const b of grp) {
      const p = wp.get(b);
      for (let v = 0; v < b.n; v++) {
        const x = p[v * 3], y = p[v * 3 + 1], z = p[v * 3 + 2];
        let on = y < A * 1.3;
        // below this voxel, and a little to each side (a tilted piece rests on an edge)
        for (const [dx, dz] of [[0, 0], [.3, 0], [-.3, 0], [0, .3], [0, -.3]]) {
          if (on) break;
          for (const dy of [.55, .72]) {             // a voxel resting on something is 0.5 m (0.71 tilted) above its centre; a 0.5 m gap is not support
            const X = x + dx, Y = y - dy, Z = z + dz;
            if (solidAt(X, Y, Z)) { on = true; break; }
            const o = occ.get(okey(X, Y, Z)); if (o !== undefined && !ids.has(o)) { on = true; break; }
          }
        }
        if (on) sp.push(x, z);
      }
    }
    let wakeIt = !sp.length;
    // Resting on something is not enough for a jointed group (a floor, a frame, a whole storey): its weight
    // has to be over what it rests on. A tower left standing on one corner column, or a frame whose
    // supports were cut on one side, was kept asleep and stood in the air, because asleep it is not
    // simulated. Now it wakes and tips. (Single pieces are left out: one leaning on a wall rests sideways.)
    if (!wakeIt && grp.length > 1) {
      let M = 0, X = 0, Z = 0;
      for (const b of grp) { M += b.M; X += b.M * b.x; Z += b.M * b.z; }
      X /= M; Z /= M;
      const g0 = grp[0];
      // the same group woken for this three times without falling: it is held some way this test does not see
      const moved = g0.balP ? Math.hypot(g0.x - g0.balP[0], g0.y - g0.balP[1], g0.z - g0.balP[2]) : 1;
      if (moved > .1) g0.balN = 0;
      if (!(g0.balN >= 3) && !overSupport(sp, X, Z, A * .5)) { wakeIt = true; g0.balN = (g0.balN || 0) + 1; g0.balP = [g0.x, g0.y, g0.z]; }
    }
    if (wakeIt) for (const b of grp) { PHYS.wake(b); b.dirty = true; woke++; }
  }
  return woke;
}
// is (X, Z) over the convex hull of the support points sp (x, z pairs), allowing margin m?
function overSupport(sp, X, Z, m) {
  const P = [];
  for (let i = 0; i < sp.length; i += 2) P.push([sp[i], sp[i + 1]]);
  if (!P.length) return false;
  P.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], hi = [];
  for (const q of P) { while (lo.length > 1 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
  for (let i = P.length - 1; i >= 0; i--) { const q = P[i]; while (hi.length > 1 && cr(hi[hi.length - 2], hi[hi.length - 1], q) <= 0) hi.pop(); hi.push(q); }
  let H = lo.slice(0, -1).concat(hi.slice(0, -1));
  if (!H.length) H = [P[0]];                         // all the points in one place
  const segD = (a, b) => { const ex = b[0] - a[0], ez = b[1] - a[1], L = ex * ex + ez * ez, t = L ? Math.max(0, Math.min(1, ((X - a[0]) * ex + (Z - a[1]) * ez) / L)) : 0; return Math.hypot(X - a[0] - ex * t, Z - a[1] - ez * t); };
  if (H.length < 3) return H.length === 1 ? Math.hypot(X - H[0][0], Z - H[0][1]) <= m : segD(H[0], H[1]) <= m;
  let inside = true;
  for (let i = 0; i < H.length; i++) { const a = H[i], b = H[(i + 1) % H.length]; if (cr(a, b, [X, Z]) < 0) { inside = false; break; } }
  if (inside) return true;
  for (let i = 0; i < H.length; i++) if (segD(H[i], H[(i + 1) % H.length]) <= m) return true;
  return false;
}

/* ---------------- physics hand-off ---------------- */
const stats = { converted: 0, torn: 0, snapped: 0 };
PHYS.setEnv({
  solid: c => { const m = mat[c]; return !m ? 0 : (m & 127) === GLASS ? 2 : 1; },
  anyStatic,
  mat: c => mat[c],
  glass: (c) => shatterColumn(c),
  lost: b => { byId.delete(b.id); freeSlots(b); }
});
let chipPuffs = 0;
DEBRIS.setEnv({
  solid: c => { const m = mat[c]; return !m ? 0 : (m & 127) === GLASS ? 2 : 1; },
  // a fragment landing hard throws up a little dust
  chip: (i, sp, x, y, z) => { if (chipPuffs++ < 12) spawnDust(x, y, z, (Math.random() - .5), .6, (Math.random() - .5), .6 + Math.random() * .1, .5 + Math.random() * .5); }
});
function adopt(out) {
  for (const nb of out) { nb.fracT = simT; nb.vidx = new Map(); for (let v = 0; v < nb.n; v++) nb.vidx.set(nb.cells[v], v); byId.set(nb.id, nb); for (let v = 0; v < nb.n; v++) if (nb.cells[v] >= 0) owner[nb.cells[v]] = nb.id; allocSlots(nb); }
}
/* ---------------- impact fracture ----------------
   Every contact that closes faster than 0.8 m/s is reported by the physics with its contact point, normal,
   closing speed vn and the impulse J it took (from the solver's own multipliers). The energy the impact
   dissipates is about J * vn / 2; a share ETA of it goes into breaking each side: the chunk that struck
   and whatever it struck (another piece, the standing structure of any building; the ground does not
   break). Below a material's threshold speed nothing breaks, so resting contact never does damage.

   Breaking costs energy per bond: toughness (fracture energy per m2 of crack) x bond area A^2 x the
   bond's flaw factor, a random strength (Weibull-like, 0.5 to 1.7, fixed per bond). So the crack is not
   a round crater: within the damage radius, regions grow from seed points (more and closer seeds near
   the impact, spread out further with higher crack spread) and meet along the weakest bonds; all bonds
   between regions break if the energy covers them, else there are fewer seeds or a smaller radius.
   Connections between pieces near the impact break first when the energy covers them.
   A flood fill then finds the parts that no longer hang together: each becomes a rigid body (mass,
   centre of mass and inertia from its own voxels), parts under the minimum size become debris.
   New parts move with the chunk's velocity from before the collision at their own centre of mass,
   v + w x (r_part - r_chunk), and its spin w, both scaled down for the energy lost: by the energy-loss
   setting and the energy the cracks took. The part that took the blow keeps its after-impact motion.
   So the far end of a tipping building, moving fastest, keeps more speed and hits harder than its base.
   Parts can break again in later impacts, down to the minimum fragment size. */
const FS = {                          // tuning; the page's Fracture panel changes these
  concrete: { vth: 3, tough: 20, spread: .6 },     // impact threshold m/s, toughness kJ/m2 of crack, crack spread 0..1
  wood: { vth: 5, tough: 12, spread: .9 },
  steel: { vth: 10, tough: 300, spread: .2 },
  radius: 3, loss: .35, minFrag: 4, perFrame: 8, debug: false
};
const ETA = .5;                       // share of the dissipated impact energy that goes into breaking each side
const MAXB = 1400;                    // most rigid pieces at a time; beyond it the smallest turn into debris
// material -> settings class and toughness scale (brick, stone and rubble use the concrete values, weaker)
// Masonry: dressed stone blocks are tough (a falling block splits in a few big pieces, its edges spall);
// brick and rubble fill less so. Lower values turned a falling arch into gravel on landing.
const CLS = { 9: ['concrete', .8], 10: ['concrete', .2], 11: ['steel', .4], 12: ['steel', .08], 13: ['wood', 1.3], 1: ['concrete', 1], 2: ['concrete', .5], 7: ['concrete', 1.2], 8: ['concrete', .4], 3: ['concrete', .05], 4: ['wood', 1], 6: ['wood', 1], 5: ['steel', 1] };
const clsOf = m => CLS[m & 127] || CLS[1];
const params = m => { const [k, f] = clsOf(m), p = FS[k]; return { vth: p.vth, Gb: p.tough * 1e3 * f * A * A, spread: p.spread, cls: k }; };
const flaw = key => .35 + .85 * Math.pow(-Math.log(Math.max(1e-6, hash(key * 7 + 3))), .3);
const TV = [0, 0, 0], AXB = [1, 2, 4];
const fq = [];                        // impacts waiting to be broken
const dbg = { hits: [], bonds: [] };  // debug view: impacts [x,y,z,J,vn,state] and broken bonds [x,y,z,axis]
const fstats = { fractures: 0, queued: 0, bending: 0, toDebris: 0, structureHits: 0, vnByOrigin: [0, 0, 0, 0], hinged: 0, crushed: 0, wave: 0, waveReach: 0, firstTopHit: 0 };

function queueHits() {
  const best = new Map();
  for (const h of PHYS.hits) {
    const E = .5 * h.J * h.vn;
    const d = FS.debug && dbg.hits.length < 300 ? [h.x, h.y, h.z, h.J, h.vn, 0] : null;
    if (d) dbg.hits.push(d);
    if (h.a) h.a.hitT = h.a.hitT || simT; if (h.b) h.b.hitT = h.b.hitT || simT;
    // the first hard landing of a piece from the upper half of a building
    if (h.vn > 5 && h.a && h.a.cells[0] >= 0 && cy(h.a.cells[0]) * A > 17 && !fstats.firstTopHit) fstats.firstTopHit = simT;
    const sides = [[h.a, 1], [h.b, -1]];
    for (const [b, s] of sides) {
      // fastest impact by the height the piece came from (0-9, 9-18, 18-27, 27+ m): checks that the top hits hardest
      if (b && b.cells[0] >= 0 && h.vn > 2) { const band = Math.min(3, Math.floor(cy(b.cells[0]) * A / 9)); fstats.vnByOrigin[band] = Math.max(fstats.vnByOrigin[band], +h.vn.toFixed(1)); }
      const key = b ? b : h.cell >= 0 && s < 0 ? 'c' + h.cell : null;
      if (!key) continue;                                    // the ground does not break
      const o = best.get(key);
      if (o && o.E >= E) continue;
      best.set(key, { b, cell: b ? -1 : h.cell, x: h.x, y: h.y, z: h.z, nx: h.nx * s, ny: h.ny * s, nz: h.nz * s, vn: h.vn, J: h.J, E, t: simT,
        n0: b ? b.n : 0, v0: b ? Float64Array.from(b.v0) : null, d });
    }
  }
  for (const r of best.values()) fq.push(r);
}
function fractureStep() {
  queueHits();
  fq.sort((p, q) => q.E - p.E);
  let done = 0, i = 0;
  for (; i < fq.length && done < FS.perFrame; i++) {
    const r = fq[i];
    if (simT - r.t > .3) continue;
    if (r.b ? (!r.b.dead && r.b.n === r.n0 && fractureBody(r)) : fractureStatic(r)) done++;
  }
  fq.splice(0, i);
  if (fq.length > 300) fq.length = 300;
  fstats.queued = fq.length;
  bendBreaks();
}

// a small binary heap for the region growth (distance, node)
const heapD = [], heapN = [];
function hpush(d, n) { let i = heapD.length; heapD.push(d); heapN.push(n); while (i > 0) { const p = (i - 1) >> 1; if (heapD[p] <= d) break; heapD[i] = heapD[p]; heapN[i] = heapN[p]; i = p; } heapD[i] = d; heapN[i] = n; }
function hpop() {
  const n = heapN[0], d = heapD.pop(), m = heapN.pop(), L = heapD.length;
  if (L) { let i = 0; for (;;) { let c = 2 * i + 1; if (c >= L) break; if (c + 1 < L && heapD[c + 1] < heapD[c]) c++; if (heapD[c] >= d) break; heapD[i] = heapD[c]; heapN[i] = heapN[c]; i = c; } heapD[i] = d; heapN[i] = m; }
  return n;
}
/* The crack. net: N nodes at px,py,pz; edges ea,eb with strength es (flaw x health); CSR off/adj/ae.
   rest: nodes that stay with the main body whatever happens (outside the damage zone), or none.
   Returns { reg, broken: edge list, cost } or null when the energy cannot open any crack. */
function crack(net, imp, budget, Gb, R, spread, minFrag, fixed) {
  const { N, px, py, pz, ea, eb, es, off, adj, ae } = net;
  const d0 = new Float32Array(N);
  for (let i = 0; i < N; i++) d0[i] = Math.hypot(px[i] - px[imp], py[i] - py[imp], pz[i] - pz[imp]);
  const reg = new Int32Array(N), dist = new Float32Array(N);
  let k = 0;
  for (let tries = 0; tries < 7; tries++) {
    const zone = []; let rest = 0;
    for (let i = 0; i < N; i++) if (d0[i] <= R && !(fixed && fixed[i])) zone.push(i); else rest++;
    if (zone.length < 2) return null;
    const maxK = Math.max(1, Math.floor(zone.length / minFrag));
    if (!tries) k = Math.min(maxK, 1 + Math.floor(Math.sqrt(budget / Gb) * (.5 + spread)));
    k = Math.min(k, maxK);
    if (k < 1 || (k < 2 && !rest)) { R *= .7; k = 1; continue; }
    // seeds: the impact point, then random zone nodes weighted toward the impact (less so with more spread),
    // kept apart so that no region starts smaller than the minimum fragment
    const seeds = [imp], gap = A * Math.cbrt(minFrag) * 1.1, sc = spread * R + A;
    const keyed = zone.filter(i => i !== imp).map(i => [Math.pow(Math.random(), 1 / Math.exp(-d0[i] / sc)), i]).sort((p, q) => q[0] - p[0]);
    for (const [, i] of keyed) {
      if (seeds.length >= k) break;
      let ok = true;
      for (const s of seeds) if (Math.hypot(px[i] - px[s], py[i] - py[s], pz[i] - pz[s]) < gap) { ok = false; break; }
      if (ok) seeds.push(i);
    }
    // regions grow from the seeds (and from the rest, region 0) at speed ~ bond strength,
    // so they meet, and the crack runs, along the weak bonds
    reg.fill(-1); dist.fill(Infinity); heapD.length = heapN.length = 0;
    const inZone = new Uint8Array(N); for (const i of zone) inZone[i] = 1;
    for (let i = 0; i < N; i++) if (!inZone[i]) { reg[i] = 0; dist[i] = 0; hpush(0, i); }
    seeds.forEach((s, q) => { reg[s] = q + 1; dist[s] = 0; hpush(0, s); });
    while (heapD.length) {
      const d = heapD[0], i = hpop();
      if (d > dist[i]) continue;
      for (let e = off[i]; e < off[i + 1]; e++) {
        const j = adj[e], nd = d + A / es[ae[e]];
        if (!inZone[j] || nd >= dist[j]) continue;
        dist[j] = nd; reg[j] = reg[i]; hpush(nd, j);
      }
    }
    const broken = []; let cost = 0;
    for (let e = 0; e < ea.length; e++) if (reg[ea[e]] !== reg[eb[e]]) { broken.push(e); cost += Gb * es[e]; }
    if (broken.length && cost <= budget) return { reg, broken, cost };
    if (k > 1) k = Math.floor(k * .6); else R *= .7;
  }
  return null;
}
// connected parts after the crack: flood fill over the bonds that did not break
function components(net, brokenSet) {
  const { N, off, adj, ae } = net, comp = new Int32Array(N).fill(-1), groups = [];
  for (let s = 0; s < N; s++) {
    if (comp[s] >= 0) continue;
    const g = [s]; comp[s] = groups.length;
    for (let h = 0; h < g.length; h++) for (let e = off[g[h]]; e < off[g[h] + 1]; e++) {
      const j = adj[e]; if (comp[j] >= 0 || brokenSet.has(ae[e])) continue;
      comp[j] = groups.length; g.push(j);
    }
    groups.push(g);
  }
  return groups;
}
function makeNet(N, px, py, pz, ea, eb, es, ax) {
  const off = new Int32Array(N + 1);
  for (let e = 0; e < ea.length; e++) { off[ea[e] + 1]++; off[eb[e] + 1]++; }
  for (let i = 0; i < N; i++) off[i + 1] += off[i];
  const fill = off.slice(0, N), adj = new Int32Array(ea.length * 2), ae = new Int32Array(ea.length * 2);
  for (let e = 0; e < ea.length; e++) { adj[fill[ea[e]]] = eb[e]; ae[fill[ea[e]]++] = e; adj[fill[eb[e]]] = ea[e]; ae[fill[eb[e]]++] = e; }
  return { N, px, py, pz, ea, eb, es, ax, off, adj, ae };
}
const radiusFor = (budget, P) => Math.min(FS.radius, A * (1 + (.5 + P.spread) * Math.cbrt(budget / P.Gb)));

// a moving piece breaks where it was hit
/* Stress wave. An impact sends a compression wave through the piece and on through its connections at the
   bar wave speed c = sqrt(E / rho) (3,500 m/s in concrete: the whole falling section within milliseconds, so
   in one step). Peak force: the impulse over the contact time, two transits of the piece (2 L / c), at most
   what crushes the piece's section (1.5 fc x section, dynamic). It is followed piece by piece, strongest
   first (Dijkstra on the force):
   - at a connection, narrower than the piece it leaves (section A1 = n^(2/3) voxel faces, joint A2 = bonds),
     part of the wave reflects; the reflection is tension: sigma_t = F / A1 x (A1 - A2) / (A1 + A2) taken on
     the joint's section A2. Above the dynamic tensile strength (1.5 x static; bars 1.2 x) the connection
     cracks (concrete: it becomes a hinge; bars already alone: they snap). A crack stops the wave there;
   - the rest goes on: 4 A1 A2 / (A1 + A2)^2 of it (into the joint and out into the next piece), shared among the piece's other connections by their size, and
     weakened over its path by exp(-d / lambda) (lambda 4 + 20 x crack spread m: scattering at cracks);
   - at a free end (a piece with no connection further on) the whole wave reflects as tension and pulls the
     end piece off its last connection, as in spalling.
   Each crack costs its bond energy (as before) from the budget. */
const TW = [0, 0, 0];
function stressWave(b0, r, budget) {
  let used = 0;
  const mat0 = MATS[b0.mats[0] & 127], c0 = Math.sqrt(mat0.E / mat0.rho);
  const A1_0 = Math.pow(b0.n, 2 / 3) * A * A, Lb = Math.cbrt(b0.n) * A;
  const F0 = Math.min(r.J / (2 * Lb / c0), 1.5 * mat0.fc * A1_0);
  const lam = 4 + 20 * params(b0.mats[0]).spread;
  const seenB = new Set();
  // queue: [force, body, entry point x, y, z, joint it came through]
  let Q = [[F0, b0, r.x, r.y, r.z, null]];
  let visits = 0;
  while (Q.length && visits < 400 && used < budget) {
    let bi = 0; for (let i = 1; i < Q.length; i++) if (Q[i][0] > Q[bi][0]) bi = i;
    const [F, g, ex, ey, ez, jin] = Q[bi]; Q[bi] = Q[Q.length - 1]; Q.pop();
    if (seenB.has(g) || g.dead) continue;
    seenB.add(g); visits++;
    const A1 = Math.pow(g.n, 2 / 3) * A * A;
    const outs = []; let area = 0;
    for (const j of g.joints) { if (j === jin || j.broken) continue; outs.push(j); area += j.nb; }
    const tough = j => { const Pj = params(j.bonds?.[0]?.m || 1); return j.nb * Pj.Gb * j.weak; };
    const crack = (j, x, y, z) => {
      const cost = tough(j); if (used + cost > budget) return false;
      used += cost;
      if (j.rb > .3 && !j.stage2) { PHYS.hinge(j, 'wave'); fstats.wave++; }
      else { logEv(j, 'break'); markBroken(j); j.mode = 'stress wave'; PHYS.breakJoint(j, true); stats.torn++; fstats.wave++; }
      if (FS.debug) dbg.bonds.push([x, y, z, -1]);
      return true;
    };
    const ftDyn = j => (j.stage2 ? 1.2 : 1.5) * j.Nt / (j.nb * A * A);
    // a free end: the whole wave comes back as tension on the connection it came through
    if (!outs.length) {
      if (jin && !jin.broken && F / (jin.nb * A * A) > ftDyn(jin)) crack(jin, ex, ey, ez);
      continue;
    }
    for (const j of outs) {
      const rr = j.b1 === g ? j.r1 : j.r2;
      PHYS.rotTo(g, rr[0], rr[1], rr[2], TW);
      const x = g.x + TW[0], y = g.y + TW[1], z = g.z + TW[2];
      const d = Math.hypot(x - ex, y - ey, z - ez);
      const Fj = F * (j.nb / area) * Math.exp(-d / lam);
      const A2 = j.nb * A * A;
      const sigT = Fj / A1 * Math.max(0, (A1 - A2) / (A1 + A2)) * (A1 / A2);
      if (sigT > ftDyn(j)) { if (j.b2) crack(j, x, y, z); continue; }      // the hold on the standing structure tears by force
      const o = j.b1 === g ? j.b2 : j.b1;
      // through the narrow joint into the next piece: 2 A2/(A1+A2) x 2 A1/(A1+A2)
      if (o && !seenB.has(o)) Q.push([Fj * 4 * A1 * A2 / ((A1 + A2) * (A1 + A2)), o, x, y, z, j]);
    }
  }
  fstats.waveReach = Math.max(fstats.waveReach, visits);
  return used;
}
function fractureBody(r) {
  const b = r.b;
  if (simT - b.fracT < .12) return false;
  PHYS.irotTo(b, r.x - b.x, r.y - b.y, r.z - b.z, TV);
  let imp = 0, bd = 1e9;
  for (let v = 0; v < b.n; v++) { const d = (b.loc[v * 3] - TV[0]) ** 2 + (b.loc[v * 3 + 1] - TV[1]) ** 2 + (b.loc[v * 3 + 2] - TV[2]) ** 2; if (d < bd) { bd = d; imp = v; } }
  const P = params(b.mats[imp]);
  if (r.vn < P.vth) return false;
  let budget = ETA * r.E, used = 0;
  const R = radiusFor(budget, P);
  // 1. the stress wave through the assembly the piece belongs to
  if (b.joints.length) used += stressWave(b, r, budget * .6);
  // 2. the crack through the piece itself
  const n = b.n, ea = [], eb = [], es = [], ax = [];
  for (let v = 0; v < n; v++) {
    const i = b.ints[v * 3] - b.i0, j = b.ints[v * 3 + 1] - b.j0, k = b.ints[v * 3 + 2] - b.k0;
    for (let a = 0; a < 3; a++) {
      const I2 = i + (a === 0), J2 = j + (a === 1), K2 = k + (a === 2);
      if (I2 >= b.nx || J2 >= b.ny || K2 >= b.nz) continue;
      const u = b.occ[I2 + b.nx * (J2 + b.ny * K2)] - 1; if (u < 0) continue;
      const c = b.cells[v];
      ea.push(v); eb.push(u); ax.push(a); es.push(flaw(c >= 0 ? c * 8 + AXB[a] : b.id * 4096 + v * 3 + a));
    }
  }
  const net = makeNet(n, b.loc.filter((_, q) => q % 3 === 0), b.loc.filter((_, q) => q % 3 === 1), b.loc.filter((_, q) => q % 3 === 2), ea, eb, Float32Array.from(es), ax);
  const minFrag = PHYS.bodies.length > MAXB ? FS.minFrag * 2 : FS.minFrag;
  const res = crack(net, imp, budget - used, P.Gb, R, P.spread, minFrag, null);
  if (!res) { if (!used) chip(b, imp, r); return used > 0; }
  used += res.cost; EN.fracture += used;
  const brokenSet = new Set(res.broken);
  const groups = components(net, brokenSet);
  if (groups.length < 2) return used > 0;
  // the cracks are broken bonds of the grid too (they stay broken if the piece settles back)
  for (const e of res.broken) {
    const c = b.cells[ea[e]]; if (c >= 0) brk[c] |= AXB[ax[e]];
    if (FS.debug) { const p = PHYS.voxelWorld(b, ea[e]), q = PHYS.voxelWorld(b, eb[e]); dbg.bonds.push([(p[0] + q[0]) / 2, (p[1] + q[1]) / 2, (p[2] + q[2]) / 2, ax[e]]); }
  }
  splitBody(b, groups, imp, r, used, minFrag);
  fstats.fractures++;
  if (r.d) r.d[5] = 2;
  return true;
}
// light blow: a few chips off the struck edge
function chip(b, v, r) {
  if (r.d) r.d[5] = 1;
  if (r.vn < 3 || Math.random() > .5) return;
  for (let i = 0; i < 2; i++) DEBRIS.spawn(r.x + r.nx * .1, r.y + r.ny * .1, r.z + r.nz * .1, b.vx + r.nx * r.vn * .2 + (Math.random() - .5), b.vy + r.ny * r.vn * .2 + Math.random(), b.vz + r.nz * r.vn * .2 + (Math.random() - .5),
    .035 + Math.random() * .04, b.mats[v], b.cols[v * 3], b.cols[v * 3 + 1], b.cols[v * 3 + 2], 0);
  spawnDust(r.x, r.y, r.z, r.nx, .5 + r.ny, r.nz, .6, .6 + Math.random() * .6);
}
/* Replace body b by its parts. Velocities: from before the collision, reduced for the energy lost. The
   connections b had are remade on the parts that hold their voxels. */
function splitBody(b, groups, imp, r, used, minFrag) {
  const v0 = r.v0, w2 = v0[3] * v0[3] + v0[4] * v0[4] + v0[5] * v0[5];
  const Ek = .5 * b.M * (v0[0] * v0[0] + v0[1] * v0[1] + v0[2] * v0[2] + w2 * b.rad * b.rad * .25);
  const k = Math.sqrt(Math.max(.05, 1 - FS.loss - used / Math.max(1, Ek)));
  const velAt = (X, Y, Z) => { const rx = X - b.x, ry = Y - b.y, rz = Z - b.z; return [k * (v0[0] + v0[4] * rz - v0[5] * ry), k * (v0[1] + v0[5] * rx - v0[3] * rz), k * (v0[2] + v0[3] * ry - v0[4] * rx), k * v0[3], k * v0[4], k * v0[5]]; };
  const spray = 1 + .12 * r.vn;
  // the connections, by which grid bond (key) and which of b's cells (ours) they go through
  const old = b.joints.map(j => ({ j, role: j.b1 === b ? 1 : 2, ours: (j.keys || []).map(key => { const lo = Math.floor(key / 8), hi = lo + STEP[(key & 7) >> 1]; return owner[lo] === b.id ? lo : owner[hi] === b.id ? hi : -1; }) }));
  const big = [], small = [];
  for (const g of groups) (g.length >= minFrag ? big : small).push(g);
  // tiny parts: debris, thrown off the struck face
  let k2 = 0;
  for (const g of small) for (const v of g) {
    const p = PHYS.voxelWorld(b, v), u = velAt(p[0], p[1], p[2]);
    tmpC[0] = b.cols[v * 3]; tmpC[1] = b.cols[v * 3 + 1]; tmpC[2] = b.cols[v * 3 + 2];
    fragmentsFrom(p[0], p[1], p[2], u[0] + r.nx * spray, u[1] + r.ny * spray, u[2] + r.nz * spray, b.mats[v], tmpC, spray, (b.mats[v] & 127) === GLASS ? undefined : 1);
    if (k2++ < 3) dustAt(new V3(p[0], p[1], p[2]), 3, 3);
    if (b.cells[v] >= 0 && owner[b.cells[v]] === b.id) owner[b.cells[v]] = 0;
  }
  byId.delete(b.id); freeSlots(b);
  if (!big.length) { PHYS.removeBody(b); return; }
  const out = PHYS.partition(b, big, (g, X, Y, Z) => g.includes(imp) ? null : velAt(X, Y, Z));
  adopt(out);
  dustAt(new V3(r.x, r.y, r.z), 6, 4);
  // remake the connections on the parts
  for (const { j, role, ours } of old) {
    if (!j.keys || (role === 2 && j.b1.dead) || (role === 1 && j.b2 && j.b2.dead)) continue;
    const byPart = new Map();
    j.keys.forEach((key, i) => {
      const oc = ours[i]; if (oc < 0) return;
      const nid = owner[oc]; if (!nid || nid === b.id) return;
      const lo = Math.floor(key / 8), axis = (key & 7) >> 1, other = oc === lo ? lo + STEP[axis] : lo;
      let o = byPart.get(nid); if (!o) byPart.set(nid, o = { bonds: [], keys: [], cells: [] });
      const nb = byId.get(nid), src = j.bonds[i] || j.bonds[0];
      if (role === 1) { const v = nb.vidx.get(oc); if (v === undefined) return; o.bonds.push({ ...src, v, dir: axis * 2 + (oc === lo ? 0 : 1) }); if (!j.b2) o.cells.push(other); }
      else { const v = j.b1.vidx?.get(other); if (v === undefined) return; o.bonds.push({ ...src, v, dir: axis * 2 + (other === lo ? 0 : 1) }); }
      o.keys.push(key);
    });
    for (const [nid, o] of byPart) {
      if (!o.bonds.length) continue;
      const nb = byId.get(nid);
      const nj = role === 1 ? PHYS.makeJoint(nb, j.b2, o.bonds, j.b2 ? null : o.cells) : PHYS.makeJoint(j.b1, nb, o.bonds, null);
      nj.keys = o.keys; nj.pt = j.pt; nj.pc = j.pc; nj.ps = j.ps; nj.pr = j.pr; nj.use = j.use;
      if (j.buckled) { nj.buckled = true; nj.Nc *= .3; nj.M0 *= .25; }
    }
  }
}

// the standing structure (any building) breaks where a piece struck it
function fractureStatic(r) {
  const c0 = r.cell;
  if (!mat[c0] || isGlass(c0) || cy(c0) === 0) return false;
  const P = params(mat[c0]);
  if (r.vn < P.vth) return false;
  const budget = ETA * r.E, R = radiusFor(budget, P), r2 = (R / A) ** 2;
  // nodes: the struck zone (cells within R, through intact bonds, foundations excluded) and one layer around it
  const idx = new Map(), cells = [c0], fixed = [0];
  idx.set(c0, 0);
  const x0 = cx(c0), y0 = cy(c0), z0 = cz(c0);
  for (let h = 0; h < cells.length; h++) {
    const c = cells[h]; if (fixed[h]) continue;
    for (let s = 0; s < 6; s++) {
      if (!okDir(c, s)) continue;
      const d = c + NB[s][0];
      if (idx.has(d) || !links(c, d, NB[s][1]) || isGlass(d)) continue;
      const out = (cx(d) - x0) ** 2 + (cy(d) - y0) ** 2 + (cz(d) - z0) ** 2 > r2 || cy(d) === 0;
      idx.set(d, cells.length); cells.push(d); fixed.push(out ? 1 : 0);
    }
  }
  const N = cells.length, px = new Float32Array(N), py = new Float32Array(N), pz = new Float32Array(N), ea = [], eb = [], es = [], ax = [];
  cells.forEach((c, i) => { px[i] = (cx(c) + .5) * A; py[i] = (cy(c) + .5) * A; pz[i] = (cz(c) + .5) * A; });
  cells.forEach((c, i) => {
    for (let a = 0; a < 3; a++) {
      const d = c + STEP[a], j = idx.get(d);
      if (j === undefined || (fixed[i] && fixed[j]) || !links(c, d, a) || (a === 0 && cx(c) === W - 1) || (a === 1 && cy(c) === H - 1) || (a === 2 && cz(c) === D - 1)) continue;
      ea.push(i); eb.push(j); ax.push(a); es.push(flaw(c * 8 + AXB[a]) * Math.max(.05, Math.min(hl[c], hl[d]) / 255));
    }
  });
  if (ea.length < 2) return false;
  const net = makeNet(N, px, py, pz, ea, eb, Float32Array.from(es), ax);
  const res = crack(net, 0, budget, P.Gb, R, P.spread, FS.minFrag, Uint8Array.from(fixed));
  if (res) EN.fracture += res.cost;
  if (!res) { if (r.d) r.d[5] = 1; return false; }
  for (const e of res.broken) {
    const c = cells[ea[e]]; brk[c] |= AXB[ax[e]];
    if (FS.debug) { const q = cells[eb[e]]; const p1 = centre(c), p2 = centre(q); dbg.bonds.push([(p1.x + p2.x) / 2, (p1.y + p2.y) / 2, (p1.z + p2.z) / 2, ax[e]]); }
  }
  // small loose bits are crushed to debris; the rest falls once the structure no longer holds it
  const groups = components(net, new Set(res.broken));
  for (const g of groups) {
    if (g.length >= FS.minFrag || g.some(i => fixed[i])) continue;
    for (const i of g) { const sp = 1 + .1 * r.vn; pulverise(cells[i], r.nx * sp, r.ny * sp + .5, r.nz * sp); }
  }
  dustAt(new V3(r.x, r.y, r.z), 6);
  structDirty = true; meshDirty = true;
  detach();
  PHYS.wakeBox(r.x - R - 2, r.y - R - 2, r.z - R - 2, r.x + R + 2, r.y + R + 2, r.z + R + 2);
  fstats.fractures++; fstats.structureHits++;
  if (r.d) r.d[5] = 2;
  return true;
}

/* Breakup in the air. A connection between two pieces of a tilting, falling or spinning group carries
   bending from the group's own weight and inertia; the solver gives its moment each frame (mUse: moment
   over the connection's current bending capacity). In a turning group (tipping or spinning), where it is
   above 90% and above the connection's flaw factor, a brittle crack opens instead of a ductile hinge: the
   weak connections snap, the sound ones hinge. Steel bends and does not snap. Cheap: one comparison per working connection. */
function bendBreaks() {
  let n = 0;
  for (const j of PHYS.joints.slice()) {
    if (j.broken || j.stage2 || !j.b2 || (j.b1.sleep && j.b2.sleep) || j.mUse < .9 || j.mUse < j.weak) continue;
    // only a turning group bends (in free fall without rotation nothing does)
    const b = j.b1, o = j.b2, turning = b.wx * b.wx + b.wy * b.wy + b.wz * b.wz > .04 || o.wx * o.wx + o.wy * o.wy + o.wz * o.wz > .04;
    if (!turning || clsOf(j.bonds?.[0]?.m || 1)[0] === 'steel') continue;
    if (FS.debug) { PHYS.rotTo(b, j.r1[0], j.r1[1], j.r1[2], TV); dbg.bonds.push([b.x + TV[0], b.y + TV[1], b.z + TV[2], -2]); }
    // reinforced: the concrete cracks open and the bars hold it as a hinge; unreinforced: it snaps
    if (j.rb > .3) PHYS.hinge(j, 'bending'); else { logEv(j, 'break'); markBroken(j); j.mode = 'bending'; PHYS.breakJoint(j, true); stats.torn++; }
    fstats.bending++;
    if (++n >= FS.perFrame) break;
  }
}

// too many rigid pieces: the smallest (resting ones first) turn into debris
function capBodies() {
  const bs = PHYS.bodies;
  if (bs.length <= MAXB) return;
  const cand = bs.filter(b => !b.joints.length && b.n <= 2 * FS.minFrag + 4).sort((p, q) => (q.sleep - p.sleep) || p.n - q.n);
  for (const b of cand.slice(0, bs.length - Math.floor(MAXB * .95))) {
    for (let v = 0; v < b.n; v++) {
      const p = PHYS.voxelWorld(b, v);
      tmpC[0] = b.cols[v * 3]; tmpC[1] = b.cols[v * 3 + 1]; tmpC[2] = b.cols[v * 3 + 2];
      fragmentsFrom(p[0], p[1], p[2], b.vx, b.vy, b.vz, b.mats[v], tmpC, .5);
      if (b.cells[v] >= 0 && owner[b.cells[v]] === b.id) owner[b.cells[v]] = 0;
    }
    byId.delete(b.id); freeSlots(b); PHYS.removeBody(b); fstats.toDebris++;
  }
}

// take voxels out of a piece as fragments; joints through them go; a piece that falls apart becomes its parts
function removeVoxels(target, gone, spray, nx, ny, nz, out, spare) {
  chipsFromBody(target, gone, spray, nx, ny, nz, out);
  const cells = new Set();
  for (const v of gone) if (target.cells[v] >= 0) cells.add(target.cells[v]);
  for (const o of target.joints.slice()) {
    if (o === spare) {
      o.keys = (o.keys || []).filter(k => { const lo = Math.floor(k / 8), hi = lo + STEP[(k & 7) >> 1]; return !cells.has(lo) && !cells.has(hi); });
      if (!o.keys.length) { PHYS.breakJoint(o, true); stats.torn++; }
      continue;
    }
    for (const k of o.keys || []) {
      const lo = Math.floor(k / 8), hi = lo + STEP[(k & 7) >> 1];
      if (cells.has(lo) || cells.has(hi)) { markBroken(o); PHYS.breakJoint(o, true); break; }
    }
  }
  for (const c of cells) if (owner[c] === target.id) owner[c] = 0;
  freeSlots(target);
  if (gone.size >= target.n) { byId.delete(target.id); PHYS.removeBody(target); return; }
  PHYS.carve(target, gone);
  const parts = PHYS.splitComponents(target);
  if (parts) { byId.delete(target.id); adopt(parts); return; }
  target.vidx = new Map(); for (let v = 0; v < target.n; v++) target.vidx.set(target.cells[v], v);
  allocSlots(target);
}
function afterBreaks(broken) {
  const crushed = [];
  for (const j of broken) {
    markBroken(j); stats.torn++; logEv(j, 'break');
    if (j.mode === 'crushed') crushed.push(j);
    else if (Math.random() < .3 && j.bonds[0].v < j.b1.n) { const p = PHYS.voxelWorld(j.b1, j.bonds[0].v); dustAt(new V3(p[0], p[1], p[2]), 2, 2); }
  }
  for (const j of crushed) crush(j);
}
// a connection that failed in compression has crushed: that layer of material is gone (rubble and dust),
// so the pieces on either side can move together until they meet again
function crush(j) {
  const cellsA = new Set(), cellsB = new Set();
  for (const k of j.keys || []) {
    const lo = Math.floor(k / 8), bit = k & 7, hi = lo + STEP[bit >> 1];
    const inA = owner[lo] === j.b1.id ? lo : hi, other = inA === lo ? hi : lo;
    cellsA.add(inA); cellsB.add(other);
  }
  // the weaker side crushes (lower compressive strength; the smaller piece if equal)
  const fcA = MATS[j.b1.mats[0] & 127].fc;
  let target = j.b1, cells = cellsA;
  if (j.b2 && !j.b2.dead) {
    const fcB = MATS[j.b2.mats[0] & 127].fc;
    if (fcB < fcA || (fcB === fcA && j.b2.n < j.b1.n)) { target = j.b2; cells = cellsB; }
  } else if (!j.b2) {
    // against the standing structure: crush whichever is weaker; a standing cell is pulverised
    let fcS = 1e12; for (const c of cellsB) if (mat[c]) fcS = Math.min(fcS, MATS[mat[c] & 127].fc);
    if (fcS < fcA) { for (const c of cellsB) if (mat[c] && cy(c) > 0) pulverise(c, 0, .5, 0); structDirty = true; meshDirty = true; return; }
  }
  if (target.dead) return;
  const gone = new Set();
  for (const c of cells) { const v = target.vidx?.get(c); if (v !== undefined) gone.add(v); }
  if (!gone.size) return;
  removeVoxels(target, gone, 2, 0, 1, 0, 0);
}
/* Hinges and crushing (events from the physics, see RB and CRUSH there). A hinge spalls: some voxels on
   both faces of the cracked section break off as rubble, so the crack edge is ragged rather than a clean
   cut along the piece boundary. A crushing step turns part of the interface layer of the weaker side into
   rubble and dust: the member gets shorter and its end crumbles while the connection keeps working. */
function interfaceCells(j) {
  const a = new Set(), b = new Set();
  for (const k of j.keys || []) {
    const lo = Math.floor(k / 8), hi = lo + STEP[(k & 7) >> 1];
    if (owner[lo] === j.b1.id) { a.add(lo); b.add(hi); } else if (owner[hi] === j.b1.id) { a.add(hi); b.add(lo); }
  }
  return [a, b];
}
function takeSome(body, cells, frac) {
  const gone = new Set();
  if (!body || body.dead || !body.vidx) return gone;
  const vs = []; for (const c of cells) { const v = body.vidx.get(c); if (v !== undefined) vs.push(v); }
  const want = Math.min(vs.length, Math.max(1, Math.round(vs.length * frac)));
  for (let i = 0; i < want; i++) { const k = i + Math.floor(Math.random() * (vs.length - i)); [vs[i], vs[k]] = [vs[k], vs[i]]; gone.add(vs[i]); }
  if (gone.size >= body.n) gone.clear();
  return gone;
}
let evBudget = 0;
function jointEvents(evs) {
  evBudget = Math.min(60, evBudget + 30);
  for (const [kind, j] of evs) {
    if (j.broken || j.b1.dead || (j.b2 && j.b2.dead)) continue;
    if (kind === 'hinge') {
      markHinged(j); fstats.hinged++; logEv(j, 'hinge');
      if (j.nb < 2 || evBudget <= 0) continue;
      evBudget--;
      const [ca, cb] = interfaceCells(j);
      const ga = takeSome(j.b1, ca, .18); if (ga.size && ga.size < ca.size) removeVoxels(j.b1, ga, 1.5, 0, 0, 0, 0, j);
      if (j.b2 && !j.broken && !j.b2.dead) { const gb = takeSome(j.b2, cb, .18); if (gb.size && gb.size < cb.size) removeVoxels(j.b2, gb, 1.5, 0, 0, 0, 0, j); }
      const p = PHYS.voxelWorld(j.b1, 0); if (Math.random() < .5) dustAt(new V3(p[0], p[1], p[2]), 2, 2);
    } else if (kind === 'crush') {
      fstats.crushed++;
      if (evBudget <= 0) continue;
      evBudget--;
      const [ca, cb] = interfaceCells(j);
      // the weaker side crushes (lower compressive strength; the smaller piece if equal)
      let target = j.b1, cells = ca;
      if (j.b2) {
        const fA = MATS[j.b1.mats[0] & 127].fc, fB = MATS[j.b2.mats[0] & 127].fc;
        if (fB < fA || (fB === fA && j.b2.n < j.b1.n)) { target = j.b2; cells = cb; }
      } else {
        // against the standing structure: crush a few standing cells if they are the weaker
        let fcS = 1e12; for (const c of cb) if (mat[c]) fcS = Math.min(fcS, MATS[mat[c] & 127].fc);
        if (fcS < MATS[j.b1.mats[0] & 127].fc) {
          let k = 0; for (const c of cb) if (mat[c] && cy(c) > 0 && Math.random() < .35) { pulverise(c, 0, .5, 0); k++; }
          if (k) { structDirty = true; meshDirty = true; } continue;
        }
      }
      const g = takeSome(target, cells, .35);
      if (g.size && g.size < cells.size) removeVoxels(target, g, 2.5, 0, 1, 0, 0, j);
      else if (g.size) removeVoxels(target, g, 2.5, 0, 1, 0, 0);
    }
  }
}
function chipsFromBody(b, gone, spray = 2, nx = 0, ny = 1, nz = 0, out = 0) {
  let k = 0;
  for (const v of gone) {
    const p = PHYS.voxelWorld(b, v);
    tmpC[0] = b.cols[v * 3]; tmpC[1] = b.cols[v * 3 + 1]; tmpC[2] = b.cols[v * 3 + 2];
    // velocity of the piece at that voxel, plus the spray thrown off the impact face
    const rx = p[0] - b.x, ry = p[1] - b.y, rz = p[2] - b.z;
    const vx = b.vx + b.wy * rz - b.wz * ry + nx * out, vy = b.vy + b.wz * rx - b.wx * rz + ny * out, vz = b.vz + b.wx * ry - b.wy * rx + nz * out;
    fragmentsFrom(p[0], p[1], p[2], vx, vy, vz, b.mats[v], tmpC, spray);
    if (k++ < 3) dustAt(new V3(p[0], p[1], p[2]), 3, 3);
  }
}
// pieces that came to rest within a few cm of where they started, still held by the structure,
// go back into it (their yielded connections stay cracked)
let snapClock = 0;
/* Buckling lengths change during a collapse: a column whose floors tear away loses its bracing. Every half
   second each connection along a column is re-checked against the column as it is now connected (static
   voxels plus the original cells of the moving pieces, through bonds that are not torn), and its
   compression capacity set to chi * (its full squash load). */
function bodyMat(q) { const b = byId.get(owner[q]); if (!b || b.dead) return 0; const v = b.vidx?.get(q); return v === undefined ? 0 : b.mats[v]; }
const bSolid = q => mat[q] ? !isGlass(q) : owner[q] ? bodyMat(q) !== 0 : false;
const bBond = (lo, ax) => !(brk[lo] & (1 << ax));
const bMat = q => mat[q] || bodyMat(q), bHp = q => Math.max(.05, (hl[q] || 255) / 255);
function updateBuckling() {
  for (const j of PHYS.joints) {
    if (j.broken || j.buckled || !j.bonds) continue;
    let o = null;
    for (const x of j.bonds) if (x.dir === 2 || x.dir === 3) { o = x; break; }
    if (!o) continue;
    if (j.Nc0 === undefined) j.Nc0 = j.Nc / (j.chi || 1);
    const c = j.b1.cells[o.v], col = c >= 0 && bMat(c) ? VOX.column(c, bSolid, bBond, bMat, bHp) : null;
    const chi = col ? col.chi : 1;
    j.chi = chi; j.bax = col ? col.axis : 0; j.Nc = j.Nc0 * chi;
  }
}
function snapBack() {
  const bs = PHYS.bodies, seenB = new Set();
  for (const b of bs) {
    if (seenB.has(b) || !b.sleep || !b.home) continue;
    const grp = [b]; seenB.add(b);
    let ok = true, anchored = false;
    for (let h = 0; h < grp.length; h++) {
      const g = grp[h];
      if (!g.sleep || !g.home || Math.hypot(g.x - g.home[0], g.y - g.home[1], g.z - g.home[2]) > .03 || g.qw < .99995) ok = false;
      for (const j of g.joints) {
        if (j.use > .5 || j.stage2) ok = false;
        if (!j.b2) anchored = true;
        else { const o = j.b1 === g ? j.b2 : j.b1; if (!seenB.has(o)) { seenB.add(o); grp.push(o); } }
      }
    }
    if (!ok || !anchored) continue;
    for (const g of grp) {
      for (const j of g.joints) if (j.use > .05) markCracked(j);
      for (let v = 0; v < g.n; v++) { const c = g.cells[v]; mat[c] = g.mats[v]; owner[c] = 0; snapT[c] = simT; DEBRIS.cellChanged(c); }
      blkDirty = true;
      byId.delete(g.id); freeSlots(g); PHYS.removeBody(g);
      stats.snapped++;
    }
    meshDirty = true; structDirty = true;
  }
}

/* ---------------- explosives: a shock wave that flows through the air ----------------
   Free-air blast from Kinney and Graham: overpressure ps and specific impulse at scaled distance
   Z = L / W^(1/3) (W kg of TNT). The shock speed follows from ps (Rankine-Hugoniot for air, gamma 1.4):
   U = c0 sqrt(1 + 6 ps / (7 p0)), several km/s next to the charge, slowing to the speed of sound.

   Where the wave goes. The air is a grid of 1 m cells; a cell is solid where at least half of its eight
   voxels are (a 0.5 m slab or wall seals it, a column does not; glass counts as open because it fails
   at a few kPa). The wave travels along the shortest path through open cells (Dijkstra, arrival time as
   the key, 18 neighbours, no cutting corners between solid cells), so it goes round walls, in through
   windows, doors and holes, along corridors, between floors through shafts, and out of a building
   through its openings. At path length L the strength is the free-air value at L, reduced again by
   (direct distance / L)^2 for the energy spread when it bends round a corner (diffraction). The grid
   is worked through as the front reaches it (the cells whose arrival time has come, each step).

   What it does. A surface the wave reaches is hit by the reflected pressure
   pr = 2 ps (7 p0 + 4 ps) / (7 p0 + ps) (two to eight times the incident). Voxels the incident pressure
   overloads beyond their resistance are pulverised; weaker hits damage them; the rest carry it into the
   structure as an equivalent static load (min(pr, impulse x 2 pi / 50 ms) on the face) for the next
   structural analysis, and their parts leave with the momentum if they come loose. Next to the charge
   (where it would breach any wall) the old direct path through the material still applies: a contact
   charge cuts a column or wall even where no air reaches the inside.

   Confined spaces. A charge inside a closed room also fills it with hot gas: quasi-static pressure
   P = 2410 (W / V)^0.72 kPa (UFC 3-340-02), for room volume V (flood fill of the open cells round the
   charge, glass and walls as its bounds, up to 5,000 m3; more, or out through a hole, is not confined).
   It lasts until the gas vents through the windows (t = V / (vent area x 150 m/s)), which makes it far
   more destructive than the shock alone: walls, floors and ceilings get P on their whole area, blow out
   where they cannot take it, and the glass goes outward. */
const BLAST = { 1: 1500, 2: 250, 3: 7, 4: 120, 5: 4000, 6: 60, 7: 600, 8: 400, 9: 1200, 10: 400, 11: 2500, 12: 15, 13: 200 };
const overpressure = Z => 101.325 * 808 * (1 + (Z / 4.5) ** 2) / Math.sqrt((1 + (Z / .048) ** 2) * (1 + (Z / .32) ** 2) * (1 + (Z / 1.35) ** 2)); // kPa
// Kinney-Graham positive-phase specific impulse, Pa s (for W kg of TNT at scaled distance Z)
const blastImpulse = (Z, W3) => 100 * W3 * .067 * Math.sqrt(1 + (Z / .23) ** 4) / (Z * Z * Math.cbrt(1 + (Z / 1.55) ** 3));
const P0 = 101.325, C0 = 343, OMEGA_EL = 2 * Math.PI / .05;
const reflected = ps => 2 * ps * (7 * P0 + 4 * ps) / (7 * P0 + ps);
const fxQ = [];                       // explosions and saw cuts for the page to draw
const blasts = [];
const blastLoad = new Map();          // cell -> [fx, fy, fz]: equivalent blast load for the next analysis
const blastV = new Map();             // cell -> [vx, vy, vz, time]: velocity the shock gave a surviving voxel
const EN = { blast: 0, gravity: 0, weapons: 0, fracture: 0, excess: 0, plastic: 0 };   // energy put in (J, cumulative), spent in cracks, and the worst excess seen
const bstats = { rooms: 0, roomP: 0, reached: 0, pulverised: 0, spalled: 0, byGas: 0, byShock: 0, byNear: 0, roomV: 0, roomVents: 0 };

// scaled arrival time tZ(Z) for 1 kg (time scales with W^(1/3) at the same Z)
const TZ_D = .02, TZ = (() => {
  const n = 2500, t = new Float32Array(n);
  for (let i = 1; i < n; i++) t[i] = t[i - 1] + TZ_D / (C0 * Math.sqrt(1 + 6 * overpressure(Math.max(.02, (i - .5) * TZ_D)) / (7 * P0)));
  return t;
})();
const tZ = Z => { const f = Z / TZ_D, i = Math.min(TZ.length - 2, f | 0); return f >= TZ.length - 1 ? TZ[TZ.length - 1] + (Z - (TZ.length - 1) * TZ_D) / C0 : TZ[i] + (TZ[i + 1] - TZ[i]) * (f - i); };

// ---- the air grid: 1 m cells ----
const CW = W >> 1, CH = H >> 1, CD = D >> 1, NC = CW * CH * CD;
const CI = (x, y, z) => x + CW * (y + CH * z);
/* Live air pressure for the slice view. Each air cell the front reached keeps its arrival time ta, peak
   overpressure ps and positive-phase duration td (Kinney-Graham: td / W^(1/3) in ms as a function of Z);
   its pressure at time t is the Friedlander waveform p = ps (1 - tau) e^(-tau), tau = (t - ta) / td: the
   sudden peak, the decay, then the suction (negative) phase. Rooms add their gas pressure P e^(-(t - at) / tv). */
const airTa = new Float32Array(NC).fill(-1e9), airPs = new Float32Array(NC), airTd = new Float32Array(NC), airGas = new Float32Array(NC), airGasT = new Float32Array(NC), airGasTv = new Float32Array(NC);
const tdOf = (Z, W3) => W3 * 1e-3 * 980 * (1 + (Z / .54) ** 10) / ((1 + (Z / .02) ** 3) * (1 + (Z / .74) ** 6) * Math.sqrt(1 + (Z / 6.9) ** 2));
let sliceO = 'h', sliceK = 3, lastAir = -9, sliceSend = true;
function airAt(i, t) {
  let p = 0;
  const dt = t - airTa[i];
  if (dt >= 0) { const tau = dt / Math.max(1e-4, airTd[i]); if (tau < 6) p = airPs[i] * (1 - tau) * Math.exp(-tau); }
  if (airGas[i] && t >= airGasT[i]) p += airGas[i] * Math.exp(-(t - airGasT[i]) / Math.max(.005, airGasTv[i]));
  return p;
}
/* Shockwave view: the pressure in the air as a glowing 3D cloud. Every air cell is looked at each frame:
   - the front: cells the shock reached in the last moment (within the time it takes to cross 1.6 m at its
     speed, or since the last frame), so it is a shell that bends round walls, squeezes through openings
     and splits and rejoins round buildings, because it comes from the paths the wave took;
   - reflections: front cells touching a wall, floor or the ground, where the pressure doubles or more
     (reflected pressure), flare white;
   - behind the front: the decaying overpressure as a fading glow, and the suction phase in blue;
   - closed rooms: the hot gas glowing orange until it has vented.
   Out: [x, y, z, pressure kPa, kind] per point (kind 0 front, 1 reflection, 2 overpressure, 3 suction,
   4 room gas), at most SHOCK_MAX, the front first. */
const SHOCK_MAX = 14000, shockBuf = new Float32Array(SHOCK_MAX * 5);
let lastFrameDt = 1 / 60;
function shockCloud() {
  const t = simT, out = shockBuf; let n = 0;
  const fog = [];
  for (let z = 0; z < CD; z++) for (let y = 0; y < CH; y++) for (let x = 0; x < CW; x++) {
    const i = CI(x, y, z);
    if (airSolid[i]) continue;
    const ta = airTa[i], gas = airGas[i] && t >= airGasT[i] ? airGas[i] * Math.exp(-(t - airGasT[i]) / Math.max(.005, airGasTv[i])) : 0;
    if (ta < -1e8 && gas < 1) continue;
    const dt = t - ta;
    if (dt < 0 && gas < 1) continue;
    const ps = airPs[i];
    const U = C0 * Math.sqrt(1 + 6 * ps / (7 * P0));
    let kind = -1, p = 0;
    if (dt >= 0 && dt < Math.max(1.6 / U, lastFrameDt * 1.05) && ps > .5) {
      // touching something solid (or the ground): the wave reflects there
      const near = y === 0 || (x > 0 && airSolid[i - 1]) || (x < CW - 1 && airSolid[i + 1]) || (y > 0 && airSolid[i - CW]) || (y < CH - 1 && airSolid[i + CW]) || (z > 0 && airSolid[i - CW * CH]) || (z < CD - 1 && airSolid[i + CW * CH]);
      kind = near && y > 0 ? 1 : 0; p = near ? reflected(ps) : ps;
    } else {
      p = airAt(i, t);
      if (gas > 2) { kind = 4; p = gas; }
      else if (p > 1.5) kind = 2; else if (p < -.8) kind = 3;
    }
    if (kind < 0) continue;
    const jx = hash(i * 3) - .5, jy = hash(i * 3 + 1) - .5, jz = hash(i * 3 + 2) - .5;
    const X = x - CW / 2 + .5 + jx * .8, Y = y + .5 + jy * .8, Z = z - CD / 2 + .5 + jz * .8;
    if (kind <= 1) { if (n < SHOCK_MAX) { const o = n++ * 5; out[o] = X; out[o + 1] = Y; out[o + 2] = Z; out[o + 3] = p; out[o + 4] = kind; } }
    else if (hash(i * 7 + 1) < .45) fog.push(X, Y, Z, p, kind);
  }
  // the glow behind the front fills what is left
  const room = SHOCK_MAX - n, step = Math.max(1, Math.ceil(fog.length / 5 / Math.max(1, room)));
  for (let k = 0; k < fog.length && n < SHOCK_MAX; k += 5 * step) { const o = n++ * 5; for (let q = 0; q < 5; q++) out[o + q] = fog[k + q]; }
  return n ? out.slice(0, n * 5) : null;
}
function airSlice() {
  const t = simT;
  if (sliceO === 'h') {
    const y = Math.max(0, Math.min(CH - 1, sliceK)), out = new Float32Array(CW * CD);
    for (let z = 0; z < CD; z++) for (let x = 0; x < CW; x++) { const i = CI(x, y, z); out[x + CW * z] = airSolid[i] ? NaN : airAt(i, t); }
    return { o: 'h', k: y, nx: CW, ny: CD, d: out };
  }
  const z = Math.max(0, Math.min(CD - 1, sliceK)), out = new Float32Array(CW * CH);
  for (let y = 0; y < CH; y++) for (let x = 0; x < CW; x++) { const i = CI(x, y, z); out[x + CW * y] = airSolid[i] ? NaN : airAt(i, t); }
  return { o: 'v', k: z, nx: CW, ny: CH, d: out };
}
const airSolid = new Uint8Array(NC), airGlass = new Uint8Array(NC), airCovered = new Uint8Array(NC);
function airGrid() {
  for (let z = 0; z < CD; z++) for (let y = 0; y < CH; y++) for (let x = 0; x < CW; x++) {
    let s = 0, g = 0;
    for (let k = 0; k < 8; k++) { const c = I(2 * x + (k & 1), 2 * y + (k >> 1 & 1), 2 * z + (k >> 2)), m = mat[c]; if (m) { if ((m & 127) === GLASS) g++; else s++; } }
    const i = CI(x, y, z); airSolid[i] = s >= 4 ? 1 : 0; airGlass[i] = g;
  }
  // under a roof or a floor: the inside of a building (where gas can be held)
  for (let z = 0; z < CD; z++) for (let x = 0; x < CW; x++) { let roof = 0; for (let y = CH - 1; y >= 0; y--) { const i = CI(x, y, z); if (airSolid[i]) roof = 1; airCovered[i] = roof; } }
}
const cellOfPos = (x, y, z) => { const gx = Math.floor(x + CW / 2), gy = Math.floor(y), gz = Math.floor(z + CD / 2); return gx >= 0 && gx < CW && gy >= 0 && gy < CH && gz >= 0 && gz < CD ? CI(gx, gy, gz) : -1; };
const cellCentre = i => [i % CW - CW / 2 + .5, ((i / CW) | 0) % CH + .5, ((i / (CW * CH)) | 0) - CD / 2 + .5];
// 26 neighbours (diagonals only where the faces they cross are open). A path over the grid is a little
// longer than the straight line even in open air (up to 8%); chamfer() is that free-air grid length, and
// the true distance is taken as L x straight / chamfer, so open air is exact and only detours add length.
const NB18 = [];
for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
  if (!dx && !dy && !dz) continue;
  NB18.push([dx, dy, dz, Math.hypot(dx, dy, dz)]);
}
const chamfer = (x, y, z) => {
  let a = Math.abs(x), b = Math.abs(y), c = Math.abs(z), t;
  if (a < b) { t = a; a = b; b = t; } if (b < c) { t = b; b = c; c = t; } if (a < b) { t = a; a = b; b = t; }
  return (a - b) + Math.SQRT2 * (b - c) + Math.sqrt(3) * c;
};

// binary min-heap of (time, cell)
function Heap(cap) { this.t = new Float64Array(cap); this.c = new Int32Array(cap); this.n = 0; }
Heap.prototype.push = function (t, c) {
  if (this.n >= this.t.length) { const t2 = new Float64Array(this.t.length * 2), c2 = new Int32Array(this.t.length * 2); t2.set(this.t); c2.set(this.c); this.t = t2; this.c = c2; }
  let i = this.n++; const T = this.t, C = this.c;
  while (i > 0) { const p = (i - 1) >> 1; if (T[p] <= t) break; T[i] = T[p]; C[i] = C[p]; i = p; }
  T[i] = t; C[i] = c;
};
Heap.prototype.pop = function () {
  const T = this.t, C = this.c, c0 = C[0], n = --this.n, t = T[n], c = C[n];
  let i = 0;
  for (;;) { let k = 2 * i + 1; if (k >= n) break; if (k + 1 < n && T[k + 1] < T[k]) k++; if (T[k] >= t) break; T[i] = T[k]; C[i] = C[k]; i = k; }
  T[i] = t; C[i] = c; return c0;
};

// ---- placed charges: fixed to the voxel they were put on (if that part moves, the charge goes with it),
//      set off together on a key, at once or one after another with a delay (a demolition sequence) ----
let charges = [], firing = [];
function chargePos(q) {
  if (q.c >= 0 && !mat[q.c] && owner[q.c]) {
    const b = byId.get(owner[q.c]);
    if (b && !b.dead) { const v = b.cells.indexOf(q.c); if (v >= 0) { const w = PHYS.voxelWorld(b, v); q.p.set(w[0] + q.off.x, w[1] + q.off.y, w[2] + q.off.z); } }
  }
  return q.p;
}
function stepCharges() {
  for (let i = firing.length - 1; i >= 0; i--) if (firing[i].t <= simT) { const q = firing[i].q; detonate(chargePos(q).clone(), q.kg); firing.splice(i, 1); }
}
function chargeList() {
  const all = [...charges.map(q => [q, 0]), ...firing.map(f => [f.q, Math.max(1e-3, f.t - simT)])];
  if (!all.length) return null;
  const out = new Float32Array(all.length * 5);
  all.forEach(([q, w], i) => { const p = chargePos(q); out.set([p.x, p.y, p.z, q.kg, w], i * 5); });
  return out;
}
// ---- detonation: charges set off in the same step make one blast with several sources ----
let pending = [];
function detonate(p, kg) {
  pending.push({ p, kg, W3: Math.cbrt(kg) });
  fxQ.push({ k: 'blast', x: p.x, y: p.y, z: p.z, R: Math.min(14, 1.2 * Math.cbrt(kg) + 1), W3: Math.cbrt(kg) });
  dustAt(p, 40, 8);
}
function startBlast() {
  const srcs = pending; pending = [];
  airGrid();
  const B = { t0: simT, srcs, L: new Float32Array(NC).fill(Infinity), T: new Float32Array(NC).fill(Infinity), S: new Uint8Array(NC), done: new Uint8Array(NC),
    heap: new Heap(1 << 16), near: [], hi: 0, frac: [], vox: new Uint8Array(N), rooms: [], pts: [], ptT: 0 };
  srcs.forEach((s, k) => {
    s.Rmax = .5; while (s.Rmax < 45 && overpressure(s.Rmax / s.W3) > 3) s.Rmax += .5;
    // close to the charge the shock breaches material directly: voxels within the breach radius, as before
    let Rb = .5; while (Rb < 12 && overpressure(Rb / s.W3) > 400) Rb += .25;
    s.Rb = Rb;
    nearHits(s, B.near);
    // seed the open cells round the charge
    const c0 = cellOfPos(s.p.x, s.p.y, s.p.z);
    if (c0 < 0) return;
    const [x0, y0, z0] = [c0 % CW, ((c0 / CW) | 0) % CH, (c0 / (CW * CH)) | 0];
    for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      const x = x0 + dx, y = y0 + dy, z = z0 + dz; if (x < 0 || y < 0 || z < 0 || x >= CW || y >= CH || z >= CD) continue;
      const i = CI(x, y, z); if (airSolid[i] && i !== c0) continue;
      const cc = cellCentre(i), L = Math.max(.3, Math.hypot(cc[0] - s.p.x, cc[1] - s.p.y, cc[2] - s.p.z));
      const t = s.W3 * tZ(L / s.W3);
      if (t < B.T[i]) { B.T[i] = t; B.L[i] = L; B.S[i] = k; B.heap.push(t, i); }
    }
    room(B, s, c0);
  });
  B.near.sort((a, b) => a[6] - b[6]);
  for (const R of B.rooms) {
    R.P = Math.min(2500, 2410 * Math.pow(R.kg / R.V, .72));        // kPa, room volume in m3 (1 m cells)
    R.tv = R.vents > 0 ? R.V / (R.vents * 150) : 1;
    const W3 = Math.cbrt(R.kg); R.at = B.t0 + Math.min(.05, W3 * tZ(Math.cbrt(R.V) / W3));
    if (R.P < 8) R.done = true;
  }
  // for the page: where the charges are and how big
  blasts.push(B);
}
// direct hits next to the charge (through material, shielded x0.3 by each solid voxel on the way)
function nearHits(s, out) {
  const p = s.p, W3 = s.W3, Rb = s.Rb, r = Math.ceil(Rb / A), g = cellAt(p.x, p.y, p.z);
  const gx = Math.floor(p.x / A + W / 2), gy = Math.floor(p.y / A), gz = Math.floor(p.z / A + D / 2);
  for (let z = Math.max(0, gz - r); z <= Math.min(D - 1, gz + r); z++)
    for (let y = Math.max(0, gy - r); y <= Math.min(H - 1, gy + r); y++)
      for (let x = Math.max(0, gx - r); x <= Math.min(W - 1, gx + r); x++) {
        const c = I(x, y, z), m = mat[c]; if (!m) continue;
        const dx = (x + .5 - W / 2) * A - p.x, dy = (y + .5) * A - p.y, dz = (z + .5 - D / 2) * A - p.z, d = Math.max(A * .5, Math.hypot(dx, dy, dz));
        if (d > Rb) continue;
        let ps = overpressure(d / W3);
        const psU = ps, thr = BLAST[m & 127], steps = Math.floor(d / A);
        for (let k = 1; k < steps && ps >= thr * .05; k++) {
          const t = k / steps, c2 = cellAt(p.x + dx * t, p.y + dy * t, p.z + dz * t);
          if (c2 >= 0 && c2 !== c && c2 !== g && mat[c2]) ps *= .3;
        }
        if (ps < thr * .05 && psU < thr) continue;
        out.push([c, ux_(dx, d), ux_(dy, d), ux_(dz, d), ps, d, s.W3 * tZ(d / W3), W3, psU, s]);
      }
}
const ux_ = (a, d) => a / d;
// the gas of a charge inside a closed room
function room(B, s, c0) {
  if (!airCovered[c0]) return;                                  // in the open: nothing holds the gas
  if (airSolid[c0]) { const alt = cellOfPos(s.p.x, s.p.y + .5, s.p.z); if (alt < 0 || airSolid[alt]) return; c0 = alt; }
  const seenR = new Uint8Array(NC), q = [c0]; seenR[c0] = 1;
  let vents = 0, open = false;
  const faces = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
  for (let h = 0; h < q.length; h++) {
    if (q.length > 5000) { open = true; break; }
    const i = q[h], x = i % CW, y = ((i / CW) | 0) % CH, z = (i / (CW * CH)) | 0;
    for (const [dx, dy, dz] of faces) {
      const X = x + dx, Y = y + dy, Z = z + dz;
      if (Y < 0) continue;                                       // the ground
      if (X < 0 || Z < 0 || X >= CW || Z >= CD || Y >= CH) { vents++; continue; }
      const k = CI(X, Y, Z);
      if (airSolid[k]) continue;
      if (airGlass[k]) { vents += Math.min(1, airGlass[k] / 4); continue; }
      if (!airCovered[k]) { vents++; continue; }                 // an opening to the outside
      if (!seenR[k]) { seenR[k] = 1; q.push(k); }
    }
    if (open) break;
  }
  if (open) return;
  // several charges in one room fill it together
  let key = q[0]; for (const c of q) if (c < key) key = c;
  const same = B.rooms.find(r => r.key === key);
  if (same) { same.kg += s.kg; return; }
  B.rooms.push({ key, cells: q, V: q.length, kg: s.kg, vents, s, done: false });
}
// apply the room gas pressure to everything round the room
function roomGas(R) {
  R.done = true; bstats.rooms++; bstats.roomP = Math.max(bstats.roomP, R.P); bstats.roomV = R.V; bstats.roomVents = R.vents;
  const fv = Math.min(2, Math.max(.2, OMEGA_EL * R.tv)), Peq = R.P * fv;  // equivalent static pressure, kPa
  const seenV = new Set();
  let changed = false;
  for (const i of R.cells) {
    const x = i % CW, y = ((i / CW) | 0) % CH, z = (i / (CW * CH)) | 0;
    for (const [dx, dy, dz] of [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]) {
      const X = x + dx, Y = y + dy, Z = z + dz;
      if (Y < 0 || X < 0 || Z < 0 || X >= CW || Z >= CD || Y >= CH) continue;
      const k = CI(X, Y, Z); if (!airSolid[k] && !airGlass[k]) continue;
      // the layer of voxels of that cell facing the room (and the one behind it if the first is empty)
      for (let layer = 0; layer < 2; layer++) {
        let any = false;
        for (let a = 0; a < 2; a++) for (let b = 0; b < 2; b++) {
          const lx = dx ? (dx > 0 ? layer : 1 - layer) : a, ly = dy ? (dy > 0 ? layer : 1 - layer) : (dx ? a : b), lz = dz ? (dz > 0 ? layer : 1 - layer) : b;
          const c = I(2 * X + lx, 2 * Y + ly, 2 * Z + lz), m = mat[c];
          if (!m || seenV.has(c)) continue;
          seenV.add(c); any = true;
          changed = gasOn(c, m, dx, dy, dz, R.P, Peq, R.tv) || changed;
        }
        if (any) break;
      }
    }
  }
  for (const i of R.cells) { airGas[i] = R.P; airGasT[i] = simT; airGasTv[i] = R.tv; }
  lastAir = simT;
  fxQ.push({ k: 'room', x: R.s.p.x, y: R.s.p.y, z: R.s.p.z, P: R.P, V: R.V });
  if (changed) { structDirty = true; meshDirty = true; detach(); }
}
function gasOn(c, m, nx, ny, nz, P, Peq, tv) {
  if (P > pk[c]) { pk[c] = P; if (viewMode === 'pressure') meshDirty = true; }
  const glass = (m & 127) === GLASS, thr = BLAST[m & 127];
  // the venting gas: glass and anything it overloads goes outward with the gas
  if (glass || P >= thr) {
    const sp = Math.min(40, Math.sqrt(2 * P * 1e3 / 1.2) * (glass ? .25 : .1));
    pulverise(c, nx * sp + (Math.random() - .5) * 3, ny * sp + 1, nz * sp + (Math.random() - .5) * 3); bstats.pulverised++; bstats.byGas++;
    return true;
  }
  const F = Peq * 1e3 * A * A, v = blastLoad.get(c) || [0, 0, 0];
  v[0] += nx * F; v[1] += ny * F; v[2] += nz * F; blastLoad.set(c, v);
  const dv = Math.min(25, P * 1e3 * A * A * Math.min(tv, .1) / massOf(m));
  const q = blastV.get(c); if (!q || simT - q[3] > 2) blastV.set(c, [nx * dv, ny * dv, nz * dv, simT]); else { q[0] += nx * dv; q[1] += ny * dv; q[2] += nz * dv; }
  if (P >= .3 * thr) hl[c] = Math.max(1, hl[c] - P / thr * 255);
  structDirty = true;
  return false;
}
/* Close to the charge. The material is not deleted: it is broken and thrown.
   - Energy: a voxel at distance d takes its share of the solid angle, A^2 / (4 pi d^2), of ETA_C (20%) of
     the charge's energy (4.184 MJ per kg of TNT), less what the material in front of it took (the same
     x0.3 per voxel shielding as the pressure). Its speed is sqrt(2 E / m): 10 kg against concrete throws
     the voxels next to it at ~65 m/s, those 1 m away at ~30 m/s, as fragments from contact charges do.
   - Crushed zone (pressure over 6x what the material survives): it turns to powder and small fast
     fragments (most of the mass goes into the dust cloud).
   - Fractured zone (1-6x): it breaks along its bonds into ragged chunks of 1-8 voxels that keep their
     mass and fly off with that momentum and a tumble, as rigid pieces that hit, bounce and break what
     they strike.
   - Spalling: a voxel on the far face of a wall (air behind it, away from the charge) is pulled off by
     the compression wave reflecting there as tension, when sigma = p x exp(-depth / 1 m) beats 3 x its
     dynamic tensile strength; it leaves at the free-surface velocity 2 sigma / (rho c).
   - Everything else: loaded and weakened (shockOn), and pushed when it comes loose. */
const ETA_C = .2, CRUSH = 6, VFRAG = 120;
function nearOn(B, c, ux, uy, uz, ps, d, W3, psU, s) {
  const m = mat[c]; if (!m) return false;
  const thr = BLAST[m & 127];
  if (ps < thr || isGlass(c)) {
    if (!isGlass(c) && spall(B, c, ux, uy, uz, ps, psU)) return true;
    return shockOn(c, ux, uy, uz, ps, d / W3, W3);
  }
  if (ps > pk[c]) { pk[c] = ps; if (viewMode === 'pressure') meshDirty = true; }
  const Om = Math.min(.12, A * A / (4 * Math.PI * d * d)), Ev = ETA_C * 4.184e6 * s.kg * Om * Math.min(1, ps / psU);
  const v = Math.min(VFRAG, Math.sqrt(2 * Ev / massOf(m)));
  bstats.pulverised++; bstats.byNear++;
  if (ps >= CRUSH * thr) {
    cellColour(c, tmpC, 0);
    const p = centre(c);
    fragmentsFrom(p.x, p.y, p.z, ux * v, uy * v, uz * v, m, tmpC, .25 * v, 3);
    spawnDust(p.x, p.y, p.z, ux * v * .15, uy * v * .15 + .5, uz * v * .15, .6 + Math.random() * .1, 1.2 + Math.random());
    clearCell(c);
    return true;
  }
  B.frac.push(c, ux * v, uy * v, uz * v);
  if (dmgPts.length < 4000 && !isGlass(c) && !NSmat(mat[c])) dmgPts.push(cx(c), cy(c), cz(c), simT);
  return true;
}
function spall(B, c, ux, uy, uz, ps, psU) {
  const P = MATS[mat[c] & 127];
  if (!P || psU < BLAST[mat[c] & 127] * .5) return false;
  // the face away from the charge is free (air behind it)
  const ax = Math.abs(ux) >= Math.abs(uy) && Math.abs(ux) >= Math.abs(uz) ? 0 : Math.abs(uy) >= Math.abs(uz) ? 1 : 2;
  const sg = (ax === 0 ? ux : ax === 1 ? uy : uz) > 0 ? 1 : -1, x = cx(c), y = cy(c), z = cz(c);
  const X = x + (ax === 0 ? sg : 0), Y = y + (ax === 1 ? sg : 0), Z = z + (ax === 2 ? sg : 0);
  if (!inb(X, Y, Z) || Y < 0) return false;
  const d = I(X, Y, Z); if (mat[d] && !isGlass(d)) return false;
  const depth = Math.max(0, Math.log(Math.max(1e-9, ps / psU)) / Math.log(.3)) * A;   // material passed through
  const sig = psU * 1e3 * Math.exp(-depth / 1.0);
  if (sig < 3 * P.ft) return false;
  const v = Math.min(40, 2 * sig / (P.rho * Math.sqrt(P.E / P.rho)));
  B.frac.push(c, ux * v, uy * v, uz * v);
  bstats.spalled = (bstats.spalled || 0) + 1;
  return true;
}
// the fractured zone: ragged chunks (nearest seed of a jittered 1 m lattice, then connected parts), cut
// free of everything round them (bars too) and thrown
function flingChunks(L) {
  const vel = new Map();
  for (let i = 0; i < L.length; i += 4) if (mat[L[i]] && !isGlass(L[i])) vel.set(L[i], [L[i + 1], L[i + 2], L[i + 3]]);
  const P2 = 2, seedOf = c => {
    const x = cx(c), y = cy(c), z = cz(c), bx = Math.floor(x / P2), by = Math.floor(y / P2), bz = Math.floor(z / P2);
    let best = 0, bd = 1e9;
    for (let k = -1; k <= 1; k++) for (let j = -1; j <= 1; j++) for (let i = -1; i <= 1; i++) {
      const X = bx + i, Y = by + j, Z = bz + k, id = (X + 64) + 256 * ((Y + 64) + 256 * (Z + 64)) + 7e6;
      const dd = (x + .5 - (X + .5 + (hash(id * 3) - .5) * .9) * P2) ** 2 + (y + .5 - (Y + .5 + (hash(id * 3 + 1) - .5) * .9) * P2) ** 2 + (z + .5 - (Z + .5 + (hash(id * 3 + 2) - .5) * .9) * P2) ** 2;
      if (dd < bd) { bd = dd; best = id; }
    }
    return best;
  };
  const sd = new Map(); for (const c of vel.keys()) sd.set(c, seedOf(c));
  const seen = new Set(), n0 = DEBRIS.n;
  for (const c0 of vel.keys()) {
    if (seen.has(c0)) continue;
    const comp = [c0]; seen.add(c0);
    for (let h = 0; h < comp.length; h++) for (let s = 0; s < 6; s++) {
      if (!okDir(comp[h], s)) continue;
      const d = comp[h] + NB[s][0];
      if (!seen.has(d) && vel.has(d) && sd.get(d) === sd.get(c0)) { seen.add(d); comp.push(d); }
    }
    let mx = 0, my = 0, mz = 0, M = 0;
    for (const c of comp) { const m = massOf(mat[c]), v = vel.get(c); mx += v[0] * m; my += v[1] * m; mz += v[2] * m; M += m; }
    const vx = mx / M, vy = my / M, vz = mz / M, sp = Math.hypot(vx, vy, vz);
    if (comp.length === 1) {                                  // one voxel: a few big fragments
      const c = comp[0], p = centre(c); cellColour(c, tmpC, 0);
      for (let k = 0; k < 3; k++) DEBRIS.spawn(p.x + (Math.random() - .5) * .3, p.y + (Math.random() - .5) * .3, p.z + (Math.random() - .5) * .3,
        vx + (Math.random() - .5) * sp * .25, vy + (Math.random() - .5) * sp * .25, vz + (Math.random() - .5) * sp * .25, .14 + Math.random() * .07, mat[c], tmpC[0], tmpC[1], tmpC[2], 0);
      if (Math.random() < .5) spawnDust(p.x, p.y, p.z, vx * .1, vy * .1 + .5, vz * .1, .6, 1);
      clearCell(c);
      continue;
    }
    // cut it free: every bond to anything outside the chunk breaks, bars included
    const inC = new Set(comp);
    for (const c of comp) for (let s = 0; s < 6; s++) {
      if (!okDir(c, s)) continue;
      const d = c + NB[s][0]; if (inC.has(d)) continue;
      const [lo, bit] = bondState(c, d, s); brk[lo] |= bit; rup[lo] |= bit;
    }
    const made = convert(comp, [vx, vy, vz]);
    for (const b of made) {
      // tumble: the spread of the voxels' speeds across the chunk, plus some randomness
      const w = sp / Math.max(.5, Math.cbrt(b.n) * A) * (.15 + .35 * Math.random());
      const rx = Math.random() - .5, ry = Math.random() - .5, rz = Math.random() - .5, rl = Math.hypot(rx, ry, rz) || 1;
      b.wx = rx / rl * w; b.wy = ry / rl * w; b.wz = rz / rl * w;
      PHYS.wake(b); EN.blast += PHYS.kinetic(b);
    }
    if (Math.random() < .6) { const p = centre(c0); spawnDust(p.x, p.y, p.z, vx * .1, vy * .1 + .5, vz * .1, .62, 1.2); }
  }
  for (let i = n0; i < DEBRIS.n; i++) EN.blast += .5 * DEBRIS.MS[i] * (DEBRIS.VX[i] ** 2 + DEBRIS.VY[i] ** 2 + DEBRIS.VZ[i] ** 2);
}
// one voxel hit by the shock: incident overpressure ps (kPa) from direction u, scaled distance Z
function shockOn(c, ux, uy, uz, ps, Z, W3) {
  const m = mat[c]; if (!m) return false;
  if (ps > pk[c]) { pk[c] = ps; if (viewMode === 'pressure') meshDirty = true; }
  const thr = BLAST[m & 127];
  if (ps < thr * .05) return false;
  if (ps >= thr) {
    const sp = Math.min(25, 2 + Math.sqrt(ps) * .5 * (isGlass(c) ? 1 : .6));
    pulverise(c, ux * sp, uy * sp + 2, uz * sp); bstats.pulverised++; bstats.byShock++;
    return true;
  }
  if (ps >= thr * .3) hl[c] = Math.max(1, hl[c] - ps / thr * 255);
  if (isGlass(c)) return false;
  const pr = reflected(ps), imp = blastImpulse(Math.max(.3, Z), W3) * pr / ps;   // reflected impulse, Pa s
  const F = Math.min(pr * 1e3, imp * OMEGA_EL) * A * A;
  const v = blastLoad.get(c) || [0, 0, 0];
  v[0] += ux * F; v[1] += uy * F; v[2] += uz * F; blastLoad.set(c, v);
  const dv = Math.min(60, imp * A * A / massOf(m));
  const q = blastV.get(c);
  if (!q || simT - q[3] > 2) blastV.set(c, [ux * dv, uy * dv, uz * dv, simT]); else { q[0] += ux * dv; q[1] += uy * dv; q[2] += uz * dv; }
  // slender steel and timber members do not fail in a static way: the shock throws them, they bend at
  // plastic hinges and tear at their joints. Hand any member it hits hard to the rigid-body physics with
  // the velocity it gave it; its joints keep their real capacities and decide what bends and what holds.
  if (MEMBER[m & 127] && dv > LOOSE_V) looseQ.push(c);
  structDirty = true;
  return false;
}
const MEMBER = { 5: 1, 11: 1, 13: 1 }, LOOSE_V = 3, looseQ = [];
/* A piece that already broke loose is hit by the shock like everything else: the front often arrives a few
   milliseconds after the near field or the cladding blowing off has set a part moving. Each of its voxels
   the front reaches (where the voxel still is) takes the reflected impulse on its face, as a velocity
   change at that voxel, so the piece is pushed and spun. */
function pushBody(c, ux, uy, uz, ps, Z, W3) {
  const b = byId.get(owner[c]); if (!b || b.dead) return;
  const v = b.vidx && b.vidx.get(c); if (v === undefined) return;
  const p = PHYS.voxelWorld(b, v), cc = centre(c);
  if (Math.hypot(p[0] - cc.x, p[1] - cc.y, p[2] - cc.z) > 1.5) return;     // it has moved away from here
  const ul = Math.hypot(ux, uy, uz) || 1, m = b.mats[v];
  const J = Math.min(60 * massOf(m), blastImpulse(Math.max(.3, Z), W3) * reflected(ps) / ps * A * A);
  const R = PHYS.R; PHYS.wake(b);
  const e0 = PHYS.kinetic(b);
  PHYS.velImpulse(b, p[0] - (b.x + R[0]), p[1] - (b.y + R[1]), p[2] - (b.z + R[2]), J * ux / ul, J * uy / ul, J * uz / ul);
  EN.blast += PHYS.kinetic(b) - e0; bstats.bodiesHit = (bstats.bodiesHit || 0) + 1;
}
// the voxels of the 1 m cell i
const blockCells = (i, out) => { const x = i % CW, y = ((i / CW) | 0) % CH, z = (i / (CW * CH)) | 0; out.length = 0; for (let k = 0; k < 8; k++) out.push(I(2 * x + (k & 1), 2 * y + (k >> 1 & 1), 2 * z + (k >> 2))); return out; };
const blkC = [];
let popTick = new Int32Array(NC), tickNo = 0;
// move every front on to the current time and act on what it reached
function stepBlasts() {
  if (pending.length) startBlast();
  if (looseQ.length) {
    const L = looseQ.filter(c => mat[c] && !owner[c]); looseQ.length = 0;
    if (L.length) { convert(L); bstats.membersThrown = (bstats.membersThrown || 0) + L.length; structDirty = true; meshDirty = true; }
  }
  tickNo++;
  let budget = 60000;
  for (let k = blasts.length - 1; k >= 0; k--) {
    const B = blasts[k], now = simT - B.t0;
    let changed = false;
    const n0 = DEBRIS.n;
    // near the charge: direct hits
    for (; B.hi < B.near.length && B.near[B.hi][6] <= now; B.hi++) {
      const [c, ux, uy, uz, ps, d, , W3, psU, s] = B.near[B.hi];
      if (B.vox[c]) continue; B.vox[c] = 1;
      changed = nearOn(B, c, ux, uy, uz, ps, d, W3, psU, s) || changed;
    }
    if (B.frac.length) { flingChunks(B.frac); B.frac.length = 0; changed = true; }
    // the front through the air
    const H_ = B.heap, pts = B.pts;
    while (H_.n && H_.t[0] <= now && budget-- > 0) {
      const t = H_.t[0], i = H_.pop();
      if (B.done[i] || t > B.T[i]) continue;
      B.done[i] = 1; popTick[i] = tickNo; bstats.reached++;
      const s = B.srcs[B.S[i]], L = B.L[i], W3 = s.W3;
      const cc = cellCentre(i), ex = cc[0] - s.p.x, ey = cc[1] - s.p.y, ez = cc[2] - s.p.z, dd = Math.max(.3, Math.hypot(ex, ey, ez));
      const Lt = Math.max(dd, L * dd / Math.max(dd, chamfer(ex, ey, ez)));          // true path length
      const diff = Math.min(1, (dd / Lt) ** 2), ps = overpressure(Lt / W3) * diff;
      if (pts.length < 6000 && (pts.length < 1200 || Math.random() < .3)) pts.push(cc[0], cc[1], cc[2], ps);
      const ta = B.t0 + B.T[i];
      if (ps > airAt(i, ta)) { airTa[i] = ta; airPs[i] = ps; airTd[i] = tdOf(Math.max(.05, Lt / W3), W3); }
      lastAir = simT;
      // the walls, floors and anything else round this cell
      const x = i % CW, y = ((i / CW) | 0) % CH, z = (i / (CW * CH)) | 0;
      for (let f = -1; f < 6; f++) {
        let X = x, Y = y, Z = z;
        if (f >= 0) { const ax = f >> 1, sg = f & 1 ? -1 : 1; if (ax === 0) X += sg; else if (ax === 1) Y += sg; else Z += sg; }
        if (X < 0 || Y < 0 || Z < 0 || X >= CW || Y >= CH || Z >= CD) continue;
        const j = CI(X, Y, Z);
        if (f >= 0 && !airSolid[j]) continue;
        for (const c of blockCells(j, blkC)) {
          if (B.vox[c] || (!mat[c] && !owner[c])) continue;
          const vx = (cx(c) + .5 - W / 2) * A, vy = (cy(c) + .5) * A, vz = (cz(c) + .5 - D / 2) * A;
          const d0 = Math.hypot(vx - s.p.x, vy - s.p.y, vz - s.p.z);
          if (d0 < s.Rb) continue;                              // the direct hits have it
          B.vox[c] = 1;
          if (!mat[c]) { pushBody(c, vx - s.p.x, vy - s.p.y, vz - s.p.z, ps, (Lt + .5) / W3, W3); continue; }
          // pushed away from the open cell the wave arrives through
          let ux = vx - cc[0], uy = vy - cc[1], uz = vz - cc[2]; const ul = Math.hypot(ux, uy, uz);
          if (ul < .2) { ux = vx - s.p.x; uy = vy - s.p.y; uz = vz - s.p.z; } const ul2 = Math.hypot(ux, uy, uz) || 1;
          changed = shockOn(c, ux / ul2, uy / ul2, uz / ul2, ps, (Lt + .5) / W3, W3) || changed;
        }
      }
      // spread on
      if (L >= s.Rmax) continue;
      for (const [dx, dy, dz, len] of NB18) {
        const X = x + dx, Y = y + dy, Z = z + dz;
        if (X < 0 || Y < 0 || Z < 0 || X >= CW || Y >= CH || Z >= CD) continue;
        const j = CI(X, Y, Z);
        if (airSolid[j] || B.done[j]) continue;
        if (len > 1) {                                           // no cutting corners between solid cells
          if (dx && dy && airSolid[CI(x + dx, y + dy, z)]) continue;
          if (dx && dz && airSolid[CI(x + dx, y, z + dz)]) continue;
          if (dy && dz && airSolid[CI(x, y + dy, z + dz)]) continue;
          if (dx && airSolid[CI(x + dx, y, z)]) continue;
          if (dy && airSolid[CI(x, y + dy, z)]) continue;
          if (dz && airSolid[CI(x, y, z + dz)]) continue;
        }
        // the front's time uses the corrected length, so it spreads as a round dome in open air
        const L2 = L + len, fx_ = X - CW / 2 + .5 - s.p.x, fy_ = Y + .5 - s.p.y, fz_ = Z - CD / 2 + .5 - s.p.z, d2 = Math.hypot(fx_, fy_, fz_);
        const t2 = W3 * tZ(Math.max(d2, L2 * d2 / Math.max(d2, chamfer(fx_, fy_, fz_), 1e-6)) / W3);
        if (t2 < B.T[j]) { B.T[j] = t2; B.L[j] = L2; B.S[j] = B.S[i]; H_.push(t2, j); }
      }
    }
    // the gas in closed rooms, once the shock has filled them
    for (const R of B.rooms) if (!R.done && simT >= R.at) roomGas(R);
    // kinetic energy the blast gave the new fragments
    for (let i = n0; i < DEBRIS.n; i++) EN.blast += .5 * DEBRIS.MS[i] * (DEBRIS.VX[i] ** 2 + DEBRIS.VY[i] ** 2 + DEBRIS.VZ[i] ** 2);
    // moving pieces and debris in the cells the front reached this step: reflected impulse on their face
    const hitAt = (x, y, z) => { const i = cellOfPos(x, y, z); if (i < 0 || popTick[i] !== tickNo || !B.done[i]) return null; const s = B.srcs[B.S[i]]; return [s, B.L[i]]; };
    for (const b of PHYS.bodies) {
      const h = hitAt(b.x, b.y, b.z); if (!h) continue;
      const [s, L] = h, dx = b.x - s.p.x, dy = b.y - s.p.y, dz = b.z - s.p.z, d = Math.max(.5, Math.hypot(dx, dy, dz));
      const imp = 2 * blastImpulse(L / s.W3, s.W3) * Math.min(1, (d / L) ** 2) * Math.pow(b.n, 2 / 3) * A * A;
      const dv = Math.min(60, imp / b.M); if (dv < .01) continue;
      const e0 = PHYS.kinetic(b);
      PHYS.wake(b); b.vx += dx / d * dv; b.vy += dy / d * dv; b.vz += dz / d * dv;
      EN.blast += PHYS.kinetic(b) - e0;
    }
    if (DEBRIS.n) DEBRIS.pushEach(i => {
      const h = hitAt(DEBRIS.X[i], DEBRIS.Y[i], DEBRIS.Z[i]); if (!h) return null;
      const [s, L] = h, dx = DEBRIS.X[i] - s.p.x, dy = DEBRIS.Y[i] - s.p.y, dz = DEBRIS.Z[i] - s.p.z, d = Math.max(.3, Math.hypot(dx, dy, dz));
      const dv = Math.min(80, 2 * blastImpulse(Math.max(.3, L) / s.W3, s.W3) * Math.min(1, (d / L) ** 2) * 4 * DEBRIS.R[i] * DEBRIS.R[i] / DEBRIS.MS[i]);
      if (dv < .05) return null;
      const v = [dx / d * dv, dy / d * dv + dv * .2, dz / d * dv];
      EN.blast += .5 * DEBRIS.MS[i] * ((DEBRIS.VX[i] + v[0]) ** 2 + (DEBRIS.VY[i] + v[1]) ** 2 + (DEBRIS.VZ[i] + v[2]) ** 2 - DEBRIS.VX[i] ** 2 - DEBRIS.VY[i] ** 2 - DEBRIS.VZ[i] ** 2);
      return v;
    });
    if (changed) { structDirty = true; meshDirty = true; detach(); }
    if (!H_.n && B.hi >= B.near.length && B.rooms.every(R => R.done)) blasts.splice(k, 1);
  }
}
// the front for the page: the cells it reached lately, with their pressure
function frontPoints() {
  const out = [];
  for (const B of blasts) { if (B.pts.length) { out.push(...B.pts); B.pts.length = 0; } }
  return out.length ? Float32Array.from(out) : null;
}

/* ---------------- cutting: a 6 m saw cut (removes a 0.5 m kerf) ---------------- */
// The cut goes through the standing structure and through pieces that are already moving or lying about
// (a column that has come loose, a hanging floor): before, pieces were out of reach of the saw and charges.
function cutLine(o, dir) {
  const hit = pick(o, dir); if (!hit) return;
  let cutN = 0;
  const near = bodiesNearRay(o, dir, hit.t + 6), gone = new Map();
  for (let t = hit.t; t < hit.t + 6; t += A * .5) {
    const x = o.x + dir.x * t, y = o.y + dir.y * t, z = o.z + dir.z * t;
    for (const b of near) {
      if (b.dead) continue;
      const v = bodyVoxelAt(b, x, y, z); if (v < 0) continue;
      if (!gone.has(b)) gone.set(b, new Set());
      gone.get(b).add(v);
    }
    const c = cellAt(x, y, z);
    if (c < 0 || !mat[c]) continue;
    pulverise(c, (Math.random() - .5), .5, (Math.random() - .5)); cutN++;
  }
  for (const [b, g] of gone) {
    if (b.dead || !g.size) continue;
    PHYS.wake(b); for (const j of b.joints) { PHYS.wake(j.b1); if (j.b2) PHYS.wake(j.b2); }
    removeVoxels(b, g, 1, 0, 0, 0, 0); cutN += g.size;
  }
  fxQ.push({ k: 'beam', from: [o.x, o.y - 1, o.z], to: [o.x + dir.x * (hit.t + 6), o.y + dir.y * (hit.t + 6), o.z + dir.z * (hit.t + 6)] });
  if (cutN) { structDirty = true; meshDirty = true; detach(); const p = hit.p; PHYS.wakeBox(p.x - 8, p.y - 8, p.z - 8, p.x + 8, p.y + 8, p.z + 8); DEBRIS.wakeBox(p.x - 8, p.y - 8, p.z - 8, p.x + 8, p.y + 8, p.z + 8); }
}
/* ---------------- first-person weapons ----------------
   Bullets and hammer blows put their kinetic energy into the voxels along the line of fire. A voxel takes
   6 bond fracture energies (its six faces, Gb of its material: about 30 kJ for concrete, 18 kJ for timber,
   450 kJ for a steel member) before it breaks out; less wears it down: its health falls, the structural
   solver weakens it in proportion, and it darkens. So a column under fire loses strength until the load it
   carries fails it. What is left after a voxel breaks out goes on into the next one (penetration, up to
   pen metres). Only part of a bullet's energy goes into breaking material (eff; the rest is heat, the
   bullet's own deformation and ricochet); a hammer's slow blow goes almost all into crushing. Heavy rounds
   also crack the structure around the hit, by the impact-fracture model the falling pieces use. A moving
   piece takes the bullet's momentum. */
const GUNS = {
  rifle:  { m: .0095, v: 850, eff: .5, pen: 1.5 },               // 7.62 mm: 9.5 g at 850 m/s, 3.4 kJ
  hmg:    { m: .042, v: 890, eff: .5, pen: 3 },                  // 12.7 mm: 42 g at 890 m/s, 17 kJ
  cannon: { m: .39, v: 1000, eff: .5, pen: 4, frac: true },      // 30 mm: 390 g at 1 km/s, 195 kJ
  hammer: { m: 5, v: 12, eff: 2, pen: .5, reach: 2.6 }           // sledgehammer: 5 kg head at 12 m/s, 360 J
};
const voxEnergy = m => (m & 127) === GLASS ? 30 : 6 * params(m).Gb;
function shoot(o, dir, kind) {
  const g = GUNS[kind]; if (!g) return;
  const hit = pick(o, dir), reach = g.reach || 400;
  if (!hit || hit.t > reach) { if (!g.reach) fxQ.push({ k: 'tr', to: [o.x + dir.x * 300, o.y + dir.y * 300, o.z + dir.z * 300] }); return; }
  const p = hit.p, J = g.m * g.v, E0 = .5 * g.m * g.v * g.v;
  EN.weapons += E0;
  if (!g.reach) fxQ.push({ k: 'tr', to: [p.x, p.y, p.z] });
  fxQ.push({ k: 'hit', x: p.x, y: p.y, z: p.z, w: kind });
  if (hit.b) {                                         // a moving piece
    const b = hit.b; PHYS.wake(b);
    b.vx += dir.x * J * b.im; b.vy += dir.y * J * b.im; b.vz += dir.z * J * b.im;
    const rx = p.x - b.x, ry = p.y - b.y, rz = p.z - b.z, tx = ry * dir.z - rz * dir.y, ty = rz * dir.x - rx * dir.z, tz = rx * dir.y - ry * dir.x, I = b.Iw;
    b.wx += J * (I[0] * tx + I[1] * ty + I[2] * tz); b.wy += J * (I[3] * tx + I[4] * ty + I[5] * tz); b.wz += J * (I[6] * tx + I[7] * ty + I[8] * tz);
    const v = bodyVoxelAt(b, p.x, p.y, p.z);
    if (v >= 0) {
      const q = b.cells[v], m = b.mats[v], Ev = voxEnergy(m), hp = q >= 0 ? hl[q] || 255 : 255, E = E0 * g.eff;
      if (q >= 0 && E < Ev * hp / 255) { hl[q] = Math.max(1, hp - E / Ev * 255); EN.fracture += E; }
      else if (b.n > 1 || q >= 0) { removeVoxels(b, new Set([v]), 2, -dir.x, -dir.y, -dir.z, 0); meshDirty = true; }
    }
    if (g.frac && !b.dead) fq.push({ b, cell: -1, x: p.x, y: p.y, z: p.z, nx: dir.x, ny: dir.y, nz: dir.z, vn: g.v, J, E: E0, t: simT, n0: b.n, v0: Float64Array.from(b.v0), d: null });
    return;
  }
  if (hit.c < 0) { spawnDust(p.x, .1, p.z, -dir.x, .8, -dir.z, .55, .6); return; }   // the ground
  if (g.frac) fq.push({ b: null, cell: hit.c, x: p.x, y: p.y, z: p.z, nx: dir.x, ny: dir.y, nz: dir.z, vn: g.v, J, E: E0, t: simT, d: null });
  let E = E0 * g.eff, last = -1, broke = 0;
  const m0 = mat[hit.c];
  for (let t = hit.t; t < hit.t + g.pen && E > 0; t += A * .25) {
    const c = cellAt(o.x + dir.x * t, o.y + dir.y * t, o.z + dir.z * t);
    if (c < 0 || c === last) continue;
    last = c;
    if (!mat[c]) continue;
    if (cy(c) === 0) break;                              // the foundation course
    const Ev = voxEnergy(mat[c]), need = Ev * hl[c] / 255;
    if (E < need) { hl[c] = Math.max(1, hl[c] - E / Ev * 255); EN.fracture += E; E = 0; break; }
    E -= need; EN.fracture += need; pulverise(c, dir.x * 3, dir.y * 3 + .5, dir.z * 3); broke++;
  }
  // a spray of chips and a puff off the face that was struck
  cellColour(hit.c, tmpC, 0, m0);
  if ((m0 & 127) !== GLASS && Math.random() < (kind === 'rifle' ? .35 : .8)) fragmentsFrom(p.x - dir.x * .3, p.y - dir.y * .3, p.z - dir.z * .3, -dir.x * 3, 1.5 - dir.y * 3, -dir.z * 3, m0, tmpC, 3, 1);
  spawnDust(p.x - dir.x * .3, p.y - dir.y * .3, p.z - dir.z * .3, -dir.x * 1.5, .5, -dir.z * 1.5, .6, kind === 'rifle' ? .5 : 1);
  meshDirty = true; structDirty = true;
  if (broke) { detach(); PHYS.wakeBox(p.x - 3, p.y - 3, p.z - 3, p.x + 3, p.y + 3, p.z + 3); DEBRIS.wakeBox(p.x - 3, p.y - 3, p.z - 3, p.x + 3, p.y + 3, p.z + 3); }
}
// thrown and launched explosives, stepped in simulation time (so slow motion slows them too)
const projs = [];
let projSent = false;
function pickSeg(o, dir, tMax) {
  const p = new V3(), near = bodiesNearRay(o, dir, tMax);
  for (let t = 0; t <= tMax; t += A * .4) {
    p.copy(o).addScaledVector(dir, t);
    if (p.y < 0) return { t, c: -1 };
    const c = cellAt(p.x, p.y, p.z);
    if (c >= 0 && mat[c]) return { t, c };
    for (const b of near) if (bodyVoxelAt(b, p.x, p.y, p.z) >= 0) return { t, c: -1, b };
  }
  return null;
}
function stepProjs(dt) {
  for (let i = projs.length - 1; i >= 0; i--) {
    const q = projs[i], rocket = q.kind === 'rocket';
    let boom = null;
    const n = Math.max(1, Math.ceil(Math.hypot(q.vx, q.vy, q.vz) * dt / .25)), h = dt / n;
    for (let k = 0; k < n && !boom; k++) {
      q.vy -= (rocket ? 1.5 : 9.81) * h;                // a rocket's motor holds it up, mostly
      const sp = Math.hypot(q.vx, q.vy, q.vz); if (sp < 1e-6) continue;
      const dir = new V3(q.vx / sp, q.vy / sp, q.vz / sp), o = new V3(q.x, q.y, q.z), hit = pickSeg(o, dir, sp * h + .05);
      if (hit) {
        if (rocket) { boom = o.addScaledVector(dir, Math.max(0, hit.t - .3)); break; }
        // a grenade bounces: the face it went in through (from the cell it was in), or the ground
        let nx = 0, ny = 1, nz = 0;
        if (hit.c >= 0) {
          const c = cellAt(q.x, q.y, q.z), dx = c >= 0 ? cx(hit.c) - cx(c) : 0, dy = c >= 0 ? cy(hit.c) - cy(c) : 0, dz = c >= 0 ? cz(hit.c) - cz(c) : 0;
          const ax = Math.abs(dx) * Math.abs(dir.x), ay = Math.abs(dy) * Math.abs(dir.y), az = Math.abs(dz) * Math.abs(dir.z);
          if (ax >= ay && ax >= az && ax > 0) { nx = -Math.sign(dx); ny = 0; } else if (az >= ay && az > 0) { nz = -Math.sign(dz); ny = 0; } else ny = dy ? -Math.sign(dy) : 1;
        } else if (hit.b) { nx = -dir.x; ny = -dir.y; nz = -dir.z; }
        const vn = q.vx * nx + q.vy * ny + q.vz * nz;
        if (vn < 0) { q.vx -= 1.35 * vn * nx; q.vy -= 1.35 * vn * ny; q.vz -= 1.35 * vn * nz; q.vx *= .7; q.vy *= .7; q.vz *= .7; }
        continue;
      }
      q.x += q.vx * h; q.y += q.vy * h; q.z += q.vz * h;
      if (rocket && Math.random() < .5) spawnDust(q.x, q.y, q.z, (Math.random() - .5) * .4, .3, (Math.random() - .5) * .4, .75, .5 + Math.random() * .4);
    }
    if (!boom && simT >= q.fuse) boom = new V3(q.x, Math.max(.1, q.y), q.z);
    if (boom) { detonate(boom, q.kg); projs.splice(i, 1); }
  }
}
// a 1 m steel block (8 voxels of the steel-column material, 1.5 t) launched as a real piece: it strikes and
// breaks things by the same contact and impact-fracture physics as the falling parts of a building
function launchBlock(o, v) {
  const ints = new Int32Array(24), mats = new Uint8Array(8).fill(5), cols = new Float32Array(24), cells = new Int32Array(8).fill(-1);
  for (let k = 0; k < 8; k++) { ints[k * 3] = k & 1; ints[k * 3 + 1] = k >> 1 & 1; ints[k * 3 + 2] = k >> 2; cols[k * 3] = .36; cols[k * 3 + 1] = .4; cols[k * 3 + 2] = .46; }
  const b = PHYS.makeBody({ ints, mats, cols, cells, qx: 0, qy: 0, qz: 0, qw: 1, ox: o.x - A / 2, oy: o.y - A / 2, oz: o.z - A / 2, vx: v.x, vy: v.y, vz: v.z });
  b.vidx = new Map(); byId.set(b.id, b); allocSlots(b); b.launched = true;
  EN.weapons += PHYS.kinetic(b);
}
// pieces whose bounding sphere the ray o + t dir (0 <= t <= tMax) passes through
function bodiesNearRay(o, dir, tMax) {
  const out = [];
  for (const b of PHYS.bodies) {
    const dx = b.x - o.x, dy = b.y - o.y, dz = b.z - o.z, t = Math.max(0, Math.min(tMax, dx * dir.x + dy * dir.y + dz * dir.z));
    const ex = dx - dir.x * t, ey = dy - dir.y * t, ez = dz - dir.z * t, r = b.rad + A;
    if (ex * ex + ey * ey + ez * ez < r * r) out.push(b);
  }
  return out;
}
// the voxel of piece b at world point (x, y, z), or -1
const R3 = [0, 0, 0];
function bodyVoxelAt(b, x, y, z) {
  const dx = x - b.x, dy = y - b.y, dz = z - b.z;
  if (dx * dx + dy * dy + dz * dz > (b.rad + A) ** 2) return -1;
  if (b._vmL !== b.loc || b._vmN !== b.n) {
    b._vm = new Map(); b._vmL = b.loc; b._vmN = b.n;
    for (let v = 0; v < b.n; v++) b._vm.set((b.ints[v * 3] + 1024) + 2048 * ((b.ints[v * 3 + 1] + 1024) + 2048 * (b.ints[v * 3 + 2] + 1024)), v);
  }
  PHYS.irotTo(b, dx, dy, dz, R3);
  const ox = b.loc[0] - b.ints[0] * A, oy = b.loc[1] - b.ints[1] * A, oz = b.loc[2] - b.ints[2] * A;
  const i = Math.round((R3[0] - ox) / A), j = Math.round((R3[1] - oy) / A), k = Math.round((R3[2] - oz) / A);
  const v = b._vm.get((i + 1024) + 2048 * ((j + 1024) + 2048 * (k + 1024)));
  return v === undefined ? -1 : v;
}
// what a click ray hits first: standing structure, a piece, or the ground
function pick(o, dir) {
  const p = new V3(), near = bodiesNearRay(o, dir, 300);
  for (let t = 0; t < 300; t += A * .4) {
    p.copy(o).addScaledVector(dir, t);
    if (p.y < 0) return { t, p: p.clone().setY(.05), c: -1 };
    const c = cellAt(p.x, p.y, p.z);
    if (c >= 0 && mat[c]) return { t, p: p.clone(), c };
    for (const b of near) if (bodyVoxelAt(b, p.x, p.y, p.z) >= 0) return { t, p: p.clone(), c: -1, b };
  }
  return null;
}

/* ---------------- static analysis pipeline ---------------- */
const worker = new Worker('solver.js' + self.location.search);
let busy = false, structDirty = false, solveId = 0, lf = 1, settlePasses = 0, lastFail = 0, solveT0 = 0, lastExt = 0, lastSolveT = -9;
const fmt = (v, d = 0) => v.toLocaleString(undefined, { maximumFractionDigits: d, minimumFractionDigits: d });
const MODES = ['', 'axial tension', 'bending tension', 'crushing', 'shear', 'hinge over-rotated', 'joint pulled apart', 'collapse mechanism', 'column buckling'];
function extLoads() {
  const m = DEBRIS.loads(PHYS.staticLoads()), cells = [], f = [];
  let tot = 0;
  for (const [c, v] of blastLoad) { const w = m.get(c); if (w) { w[0] += v[0]; w[1] += v[1]; w[2] += v[2]; } else m.set(c, [v[0], v[1], v[2], 0, 0, 0]); }
  for (const [c, v] of m) { if (!mat[c]) continue; cells.push(c); f.push(...v); tot += Math.abs(v[0]) + Math.abs(v[1]) + Math.abs(v[2]); }
  return { cells: Int32Array.from(cells), f: Float64Array.from(f), tot };
}
function pump() {
  if (busy) return;
  const ext = extLoads();
  // debris and hanging pieces change the loads: re-analyse when they have moved enough
  const extChanged = Math.abs(ext.tot - lastExt) > Math.max(2e4, .05 * lastExt) && simT - lastSolveT > .3;
  if (!structDirty && !extChanged) return;
  if (blastLoad.size) blastLoad.clear();
  structDirty = false; busy = true; solveId++; solveT0 = performance.now(); lastExt = ext.tot; lastSolveT = simT;
  const cascade = lastFail > 20 && !settlePasses;
  const msg = { type: 'solve', id: solveId, mat: mat.slice(), brk: brk.slice(), health: hl.slice(), lf, tol: cascade ? 1e-3 : 1e-4, maxIt: cascade ? 250 : 700, etol: cascade ? 3e-4 : 1e-4, ext: { cells: ext.cells, f: ext.f } };
  worker.postMessage(msg, [msg.mat.buffer, msg.brk.buffer, msg.health.buffer, ext.cells.buffer, ext.f.buffer]);
  $('status').innerHTML = settlePasses ? '<b>Settling under self-weight…</b>' : '<b>Analysing…</b>';
}
worker.onmessage = e => {
  const r = e.data;
  if (r.type === 'progress') {
    $('status').innerHTML = `<b>${settlePasses ? 'Settling' : 'Analysing'}…</b> iteration ${r.it}, residual ${r.res.toExponential(1)}`;
    $('bar').firstChild.style.width = Math.min(100, 100 * Math.log10(1 / r.res) / 4) + '%';
    return;
  }
  busy = false;
  applyResult(r);
};
const D_MECH = 0.05, FAIL_REL = 0.2, FAIL_R = 6, NC_U = 4, HAND_BREAKS = 150;
let badSolves = 0;                     // a static displacement this large means the part is a mechanism
function applyResult(r) {
  for (const c of lastCells) { util[c] = 0; nodeOf[c] = -1; }
  lastCells = r.cells; lastRes = r; dispArr = r.disp;
  for (let k = 0; k < r.cells.length; k++) { const c = r.cells[k]; util[c] = r.util[k]; nodeOf[c] = k; chiC[c] = r.chi[k]; baxC[c] = r.bax[k]; }
  let cracks = 0, breaks = 0;
  const mech = [];
  // A solve that did not converge is not a picture of the whole building: its forces can be off by a
  // lot. Act only on joints so overloaded (NC_U times their capacity) that the error cannot explain it,
  // a few at a time, and let the next solve see the result. Trusting all of it released whole buildings at
  // once after a nearby blast; trusting its worst joints every time wore the edge of a collapse away, bay
  // after bay, long after the collapse had stopped.
  const conv = r.stats.converged !== false;
  let budget = conv ? Infinity : Math.max(25, Math.round(r.cells.length * .003));
  // Fail where it is worst first. One analysis is a snapshot of how the load flows now: a part that hangs
  // on badly overloaded joints also overloads joints far away a little (it pulls on the whole building), but
  // those overloads last only until the bad joints give and the part drops. Breaking every overloaded joint
  // at once spread a local failure through the whole building. So the joints overloaded within a factor
  // FAIL_REL of the worst one mark the failing zone; every overloaded joint within FAIL_R of that zone fails
  // now, and those farther away wait for the next analysis, which shows whether they are still overloaded.
  const uCut = Math.max(1, (r.failU.length ? r.failU[0] : 0) * FAIL_REL);
  const zone = new Set(), ZB = Math.round(2 / A), zkey = (x, y, z) => x + 256 * (y + 256 * z);
  for (let j = 0; j < r.failCell.length && r.failU[j] >= uCut; j++) { const c = r.failCell[j]; zone.add(zkey(Math.floor(cx(c) / ZB), Math.floor(cy(c) / ZB), Math.floor(cz(c) / ZB))); }
  const zr = Math.ceil(FAIL_R / 2), nearZone = c => {
    const X = Math.floor(cx(c) / ZB), Y = Math.floor(cy(c) / ZB), Z = Math.floor(cz(c) / ZB);
    for (let dz = -zr; dz <= zr; dz++) for (let dy = -zr; dy <= zr; dy++) for (let dx = -zr; dx <= zr; dx++) if (zone.has(zkey(X + dx, Y + dy, Z + dz))) return true;
    return false;
  };
  for (let j = 0; j < r.failCell.length && budget > 0; j++) {
    if (r.failU[j] < uCut && r.failAct[j] !== 3 && !nearZone(r.failCell[j])) continue;
    if (!conv && r.failU[j] < NC_U && r.failAct[j] !== 3) continue;
    const c = r.failCell[j], bit = r.failBit[j], d = c + STEP[bit >> 1];
    if (!mat[c] || !mat[d] || (brk[c] & bit)) continue;
    budget--;
    const a = r.failAct[j];
    if (a === 1) { if (!(brk[c] & (bit << 3))) { brk[c] |= bit << 3; cracks++; } }
    else if (a === 3) { brk[c] |= bit << 3; mech.push(c, d); }
    else { brk[c] |= bit; breaks++; if (breaks < 40 && Math.random() < .5) dustAt(centre(c).lerp(centre(d), .5), 2); }
  }
  // the part of the structure that moves far in the static solution is a collapse mechanism
  if (conv && r.stats.maxDisp > D_MECH) for (let k = 0; k < r.cells.length; k++) {
    const d = r.disp;
    if (Math.hypot(d[k * 3], d[k * 3 + 1], d[k * 3 + 2]) > D_MECH) mech.push(r.cells[k]);
  }
  // A solve that does not converge often has one part that hangs on almost nothing (a piece of slab on a
  // few cracked bonds): that part is a near-mechanism, it makes the equations nearly singular, and its
  // displacement keeps growing however long the solver runs. Waiting for convergence left such parts
  // hanging in the air. A connected part that has moved more than 10 cm in the best solution found, and
  // is small next to the whole model, is released to fall; the rest is solved again without it.
  else if (!conv && r.stats.maxDisp > 2 * D_MECH) {
    const d = r.disp, far = new Map();
    for (let k = 0; k < r.cells.length; k++) if (Math.hypot(d[k * 3], d[k * 3 + 1], d[k * 3 + 2]) > 2 * D_MECH) far.set(r.cells[k], 0);
    let gid = 0;
    for (const c0 of far.keys()) {
      if (far.get(c0)) continue;
      const grp = [c0]; far.set(c0, ++gid);
      for (let h = 0; h < grp.length; h++) for (let s = 0; s < 6; s++) {
        const c = grp[h]; if (!okDir(c, s)) continue;
        const e = c + NB[s][0]; if (far.get(e) === 0) { far.set(e, gid); grp.push(e); }
      }
      // ...and only a part that really hangs on little: a solve far from converging can show large
      // movements anywhere, and released sound parts of the building far from any damage
      if (grp.length > r.cells.length * .25) continue;
      const inG = new Set(grp); let hold = 0;
      for (const c of grp) for (let s = 0; s < 6; s++) {
        if (!okDir(c, s)) continue;
        const e = c + NB[s][0]; if (inG.has(e) || !mat[e] || isClad(e)) continue;
        const lo = s & 1 ? e : c, bit = 1 << (s >> 1);
        if (!(brk[lo] & bit)) hold += brk[lo] & (bit << 3) ? .3 : 1;
      }
      if (hold <= Math.max(6, grp.length * .06)) for (const c of grp) mech.push(c);
    }
  }
  let moved = 0;
  if (breaks) moved += detach();
  const go = mech.filter(c => mat[c] && (breaks || simT - snapT[c] > 4 || !snapT[c]));
  if (go.length) { moved += go.length; convert(go); }
  lastFail = cracks + breaks + (go.length ? 1 : 0);
  if (lastFail) structDirty = true;
  if (settlePasses) settlePasses = lastFail ? settlePasses - 1 : 0;
  meshDirty = true;
  const s = r.stats;
  if (!conv || r.stats.unsettled) structDirty = true;
  // The analysis cannot solve the damaged building: hand the structure above the blast damage to the
  // rigid-body physics, cut into pieces held by joints with their real capacities. Gravity then shows
  // what falls (the part that lost its walls) and what holds (the parts still standing on intact walls).
  badSolves = conv ? 0 : badSolves + 1;
  if (badSolves >= 5) structDirty = false;          // it will not converge: wait for something to change
  // ...and also when a solved analysis breaks many joints at once under fresh blast damage: the part
  // above the damage is failing as a whole, and joint by joint through the analysis it would take minutes
  if ((!conv && (badSolves >= 3 || (badSolves >= 2 && r.stats.res > .3))) || (conv && breaks >= HAND_BREAKS && dmgPts.length)) {
    while (dmgPts.length && simT - dmgPts[3] > 30) dmgPts.splice(0, 4);
    if (dmgPts.length) {
      let xMid = 0, zMid = 0; for (let i = 0; i < dmgPts.length; i += 4) { xMid += dmgPts[i]; zMid += dmgPts[i + 2]; } xMid /= dmgPts.length / 4; zMid /= dmgPts.length / 4;
      // only where the blast destroyed a lot (15+ voxels within 2 m): a few scattered voxels far
      // away do not leave the structure above them unsupported
      const Rm = Math.round(2 / A), mask = new Uint8Array(W * D), cnt = new Uint16Array(W * D); let ymin = H;
      for (let i = 0; i < dmgPts.length; i += 4) cnt[dmgPts[i] + W * dmgPts[i + 2]]++;
      const dense = i => { let n = 0; const x0 = dmgPts[i], z0 = dmgPts[i + 2];
        for (let dz = -Rm; dz <= Rm; dz++) for (let dx = -Rm; dx <= Rm; dx++) { const X = x0 + dx, Z = z0 + dz; if (X >= 0 && Z >= 0 && X < W && Z < D) n += cnt[X + W * Z]; }
        return n >= 15; };
      for (let i = 0; i < dmgPts.length; i += 4) {
        if (!dense(i)) continue;
        const x = dmgPts[i], y = dmgPts[i + 1], z = dmgPts[i + 2]; ymin = Math.min(ymin, y);
        for (let dz = -Rm; dz <= Rm; dz++) for (let dx = -Rm; dx <= Rm; dx++) {
          const X = x + dx, Z = z + dz; if (X < 0 || Z < 0 || X >= W || Z >= D || dx * dx + dz * dz > Rm * Rm) continue;
          mask[X + W * Z] = 1;
        }
      }
      const reg = [], inR = new Uint8Array(N);
      for (let z = 0; z < D; z++) for (let x = 0; x < W; x++) if (mask[x + W * z]) for (let y = Math.max(1, ymin - 1); y < H; y++) { const c = I(x, y, z); if (mat[c] && !isGlass(c)) { reg.push(c); inR[c] = 1; } }
      // precast buildings: grow it to whole panels (out to 6 m from the damage), stopping at the grouted
      // seams and at cracks, so the pieces handed over hang on the building's real joints and not on solid
      // panel the cut happened to go through. Cast-in-place concrete really is continuous: no growing.
      const GR = Math.round(6 / A);
      for (let h = 0; h < reg.length && reg.length < 20000; h++) {
        const c = reg[h], m = mat[c] & 127;
        if (m !== 9) continue;
        for (let s = 0; s < 6; s++) {
          if (!okDir(c, s)) continue;
          const d = c + NB[s][0], lo = s & 1 ? d : c, bit = 1 << (s >> 1);
          if (inR[d] || !mat[d] || (mat[d] & 127) !== m || isGlass(d) || (brk[lo] & (bit | bit << 3)) || cy(d) < 1) continue;
          if (Math.abs(cx(d) - xMid) > GR || Math.abs(cz(d) - zMid) > GR * 1.5) continue;
          inR[d] = 1; reg.push(d);
        }
      }
      dmgPts.length = 0; badSolves = 0;
      if (reg.length) { convert(reg.slice(0, 20000)); fstats.handedToPhysics = (fstats.handedToPhysics || 0) + reg.length; lastFail = 1; structDirty = true; }
    }
  }
  $('status').textContent = (go.length ? 'Collapse mechanism: part of the structure is moving' : !conv ? 'Not converged: failing the worst joints first' : lastFail ? 'Redistributing load after failures' : 'Stable') + ` · solved in ${fmt((performance.now() - solveT0) / 1000, 2)} s`;
  $('bar').firstChild.style.width = '100%';
  $('h-model').textContent = `${fmt(s.nodes)} nodes · ${fmt(s.dof)} DOF`;
  $('h-it').textContent = `${s.it} (residual ${s.res.toExponential(0)})`;
  $('h-w').textContent = `${fmt(s.weight / G / 1e3 / lf)} t × ${lf.toFixed(2)}`;
  $('h-x').textContent = `${fmt(s.extW / 1e3)} kN`;
  $('h-r').textContent = `${fmt(s.reaction / 1e3)} kN (${(100 * s.reaction / ((s.weight + s.extW) || 1)).toFixed(1)}%)`;
  $('h-d').textContent = s.maxDisp < .1 ? `${fmt(s.maxDisp * 1e3, 1)} mm` : `${fmt(s.maxDisp, 2)} m`;
  $('h-c').textContent = s.worstCell >= 0 ? `${fmt(s.worst * 100)}% · ${MODES[s.worstMode]}` : '–';
  $('h-k').textContent = fmt(s.cracked);
  $('h-f').textContent = `${cracks} cracked · ${breaks} broken · ${fmt(go.length)} set moving`;
  if (inspCell >= 0) showInspector(inspCell);
}

/* ---------------- inspector ---------------- */
let inspCell = -1;
function showInspector(c) {
  inspCell = c;
  const box = $('insp');
  if (c < 0 || !mat[c]) { box.style.display = 'none'; return; }
  const m = mat[c], p = MATS[m & 127], k = nodeOf[c], esc = s => String(s).replace(/[&<>"']/g, ch => '&#' + ch.charCodeAt(0) + ';');
  let rows = `<dt>Density</dt><dd>${fmt(p.rho)} kg/m³</dd><dt>Young's modulus</dt><dd>${fmt(p.E / 1e9, 1)} GPa</dd>
    <dt>Strength t / c / s</dt><dd>${fmt(p.ft / 1e6, 2)} / ${fmt(p.fc / 1e6, 1)} / ${fmt(p.fs / 1e6, 2)} MPa</dd>
    <dt>Voxel mass</dt><dd>${fmt(massOf(m))} kg</dd><dt>Condition</dt><dd>${Math.round(hl[c] / 2.55)}%${cracked(c) ? ', cracked' : ''}</dd>`;
  if (k >= 0 && lastRes && lastRes.cells[k] === c) {
    const F = lastRes.forces, d = lastRes.disp;
    rows += `<dt>Utilisation</dt><dd><b>${fmt(lastRes.util[k] * 100)}%</b> ${MODES[lastRes.mode[k]]}</dd>
      <dt>Axial force N</dt><dd>${fmt(F[k * 4] / 1e3, 1)} kN ${F[k * 4] > 0 ? 'tension' : 'compression'}</dd>
      <dt>Shear V</dt><dd>${fmt(F[k * 4 + 1] / 1e3, 1)} kN</dd><dt>Bending M</dt><dd>${fmt(F[k * 4 + 2] / 1e3, 1)} kNm</dd>
      <dt>Torsion T</dt><dd>${fmt(Math.abs(F[k * 4 + 3]) / 1e3, 1)} kNm</dd>
      <dt>Displacement</dt><dd>${fmt(Math.hypot(d[k * 3], d[k * 3 + 1], d[k * 3 + 2]) * 1e3, 2)} mm</dd>`;
  } else rows += `<dt>Load path</dt><dd>${isGlass(c) ? 'cladding, hung on structure' : 'not part of the analysed structure'}</dd>`;
  box.innerHTML = `<h2>${esc(p.n)}</h2><p>${esc(p.note)}</p><dl>${rows}</dl><p>Worst joint of this voxel. Forces in SI units.</p>`;
  box.style.display = 'block';
}

/* ---------------- messages from the page ---------------- */
const state = { preset: 'tower', slow: false };
let resetN = 0;
function reset() {
  mat.fill(0); brk.fill(0); rup.fill(0); hl.fill(0); util.fill(0); nodeOf.fill(-1); owner.fill(0); snapT.fill(0);
  lastCells = new Int32Array(0); lastRes = null; dispArr = null;
  PHYS.clear(); DEBRIS.clear(); byId.clear(); dynTop = 0; dynHoles = 0; dyn.count = 0; dyn.instanceMatrix.array.fill(0);
  dustQ.length = 0; fxQ.length = 0; resetN++; evLog.length = 0; PHYS.events.length = 0; PHYS.stats.maxRate = 0; blasts.length = 0; pending = []; charges = []; firing = []; projs.length = 0; dmgPts.length = 0; badSolves = 0; blastLoad.clear(); looseQ.length = 0; pk.fill(0); airTa.fill(-1e9); airPs.fill(0); airGas.fill(0); lastAir = -9; sliceSend = true; blastV.clear(); EN.blast = EN.gravity = EN.weapons = EN.fracture = EN.excess = EN.plastic = 0; debSent = -1; fq.length = 0; dbg.hits.length = dbg.bonds.length = 0;
  Object.assign(stats, { converted: 0, torn: 0, snapped: 0 }); Object.assign(bstats, { rooms: 0, roomP: 0, reached: 0, pulverised: 0 }); Object.assign(fstats, { fractures: 0, queued: 0, bending: 0, toDebris: 0, structureHits: 0, vnByOrigin: [0, 0, 0, 0], hinged: 0, crushed: 0, wave: 0, waveReach: 0, firstTopHit: 0 });
  const p = PRESETS[state.preset] || PRESETS.tower;
  p.build(mat);
  computeRoles();
  for (let c = 0; c < N; c++) if (mat[c]) hl[c] = 255;
  worker.postMessage({ type: 'reset' });
  settlePasses = 12; structDirty = true; meshDirty = true; lastExt = 0; showInspector(-1);
}
const v3 = a => new V3(a[0], a[1], a[2]);
self.onmessage = e => {
  const m = e.data;
  switch (m.type) {
    case 'ack': inflight = false; break;
    // send the whole scene in the next snapshot (the page starts a recording, or comes back from a replay)
    case 'resync': meshDirty = true; lastRebuild = 0; dyn.instanceMatrix.needsUpdate = true; dyn.instanceColor.needsUpdate = true; debForce = true; inflight = false; break;
    case 'start':
      state.preset = m.preset; state.slow = !!m.slow; lf = m.lf; stressView = !!m.stress; defView = !!m.def; if (m.view) { viewMode = m.view; stressView = m.view === 'stress'; } if (m.slowF) state.slowF = m.slowF; if (m.slice) { sliceO = m.slice.o; sliceK = m.slice.k; }
      reset();
      if (!running) { running = true; last = performance.now(); tick(); }
      break;
    case 'reset': if (m.preset) state.preset = m.preset; reset(); break;
    case 'set':
      if ('lf' in m) { lf = m.lf; structDirty = true; }
      if ('stress' in m) { stressView = m.stress; meshDirty = true; }
      if ('def' in m) { defView = m.def; meshDirty = true; }
      if ('pause' in m) { paused = !!m.pause; inflight = false; }
      if ('slow' in m) state.slow = m.slow;
      if ('slowF' in m) state.slowF = m.slowF;
      if ('view' in m) { viewMode = m.view; stressView = m.view === 'stress'; meshDirty = true; recolourBodies(); debForce = true; sliceSend = true; }
      if ('slice' in m) { sliceO = m.slice.o; sliceK = m.slice.k; sliceSend = true; }
      if (m.elastic) { Object.assign(PHYS.opt, m.elastic); if ('bounce' in m.elastic) DEBRIS.opt.bounce = m.elastic.bounce; }
      if (m.fracture) for (const [k, v] of Object.entries(m.fracture)) { if (v && typeof v === 'object' && FS[k]) Object.assign(FS[k], v); else if (k in FS) FS[k] = v; }
      break;
    case 'charge': { const dir = v3(m.dir), h = pick(v3(m.o), dir); if (h) detonate(h.p.addScaledVector(dir, -.2), m.kg); break; }
    case 'blast': detonate(v3(m.p), m.kg); break;
    case 'place': {
      const dir = v3(m.dir), h = pick(v3(m.o), dir); if (!h) break;
      const p = h.p.addScaledVector(dir, -.15);
      charges.push({ p, kg: m.kg, c: h.c, off: h.c >= 0 ? (q => ({ x: p.x - q.x, y: p.y - q.y, z: p.z - q.z }))(centre(h.c)) : null });
      break;
    }
    case 'unplace': charges.pop(); break;
    case 'clearCharges': charges = []; break;
    case 'fire': { const dl = Math.max(0, m.delay || 0); charges.forEach((q, i) => firing.push({ t: simT + i * dl, q })); charges = []; break; }
    case 'cut': cutLine(v3(m.o), v3(m.dir)); break;
    case 'shoot': shoot(v3(m.o), v3(m.dir).normalize(), m.w); break;
    case 'throw': if (projs.length < 40) projs.push({ kind: m.kind, x: m.o[0], y: m.o[1], z: m.o[2], vx: m.v[0], vy: m.v[1], vz: m.v[2], kg: m.kg, fuse: simT + m.fuse }); break;
    case 'block': launchBlock(v3(m.o), v3(m.v)); break;
    case 'inspect': showInspector(m.c); break;
    case 'probe':
      if (m.resetVn) fstats.vnByOrigin = [0, 0, 0, 0];
      self.postMessage({ type: 'probe', v: { frags: DEBRIS.n, fragsMoving: DEBRIS.stats.awake, debrisT: DEBRIS.mass() / 1000, bodies: PHYS.bodies.length, awake: PHYS.stats.awake,
        joints: PHYS.stats.joints, total, simT, physMs, speed, busy, converted: stats.converted, torn: stats.torn, snapped: stats.snapped, status: lastStatus, ...clusters(), ...fstats, ...bstats, maxRate: PHYS.stats.maxRate, evLog: m.log ? evLog : undefined, en: ledger(), charges: charges.length, firing: firing.length, vBody: Math.max(0, ...PHYS.bodies.map(b => Math.hypot(b.vx, b.vy, b.vz))), vDeb: (() => { let v = 0; for (let i = 0; i < DEBRIS.n; i++) v = Math.max(v, Math.hypot(DEBRIS.VX[i], DEBRIS.VY[i], DEBRIS.VZ[i])); return v; })(), belowGround: PHYS.bodies.filter(b => b.y < -1).length } });
      break;
  }
};

// sizes of the groups of pieces still held together by connections (for checks and the debug view)
function clusters() {
  const par = new Map(), f = b => { while (par.get(b) !== b) b = par.get(b); return b; };
  for (const b of PHYS.bodies) par.set(b, b);
  for (const j of PHYS.joints) if (j.b2 && par.has(j.b1) && par.has(j.b2)) { const x = f(j.b1), y = f(j.b2); if (x !== y) par.set(x, y); }
  const size = new Map(); let maxY = 0;
  for (const b of PHYS.bodies) { const r = f(b); size.set(r, (size.get(r) || 0) + b.n); }
  const s = [...size.values()].sort((a, b) => b - a);
  for (const b of PHYS.bodies) maxY = Math.max(maxY, b.y);
  let top = null, tn = 0; for (const [r, n] of size) if (n > tn) { tn = n; top = r; }
  const bb = [1e9, 1e9, 1e9, -1e9, -1e9, -1e9]; let anch = 0, vmax = 0, members = 0;
  for (const b of PHYS.bodies) if (f(b) === top) { members++; bb[0] = Math.min(bb[0], b.x); bb[1] = Math.min(bb[1], b.y); bb[2] = Math.min(bb[2], b.z); bb[3] = Math.max(bb[3], b.x); bb[4] = Math.max(bb[4], b.y); bb[5] = Math.max(bb[5], b.z); for (const j of b.joints) if (!j.b2) anch++; vmax = Math.max(vmax, Math.hypot(b.vx, b.vy, b.vz)); }
  const bins = [0, 0, 0, 0, 0]; for (const n of s) bins[n < 10 ? 0 : n < 100 ? 1 : n < 500 ? 2 : n < 2000 ? 3 : 4]++;
  return { sizes: s.slice(0, 10), bins, topBox: bb.map(v => +v.toFixed(1)), topAnchors: anch, topMembers: members, topV: +vmax.toFixed(2), biggestGroup: s[0] || 0, groups: s.length, groupsOver100: s.filter(x => x > 100).length, biggestBody: Math.max(0, ...PHYS.bodies.map(b => b.n)) };
}

/* ---------------- the simulation loop (its own clock, independent of the page's frame rate) ---------------- */
let last = 0, running = false, inflight = false, hudT = 0, physMs = 0, simAcc = 0, realAcc = 0, speed = 1, debSent = -1, debWasAwake = true, lastStatus = '';
let paused = false, lastDetach = 0, lastSupport = 0;                    // while the page replays a recording, nothing is calculated
// is any other piece's box within r of b's (fast check, used only for fast pieces)
function nearBody(b, r) {
  const a = b.aabb;
  for (const o of PHYS.bodies) {
    if (o === b) continue;
    const q = o.aabb;
    if (q[0] - r < a[3] && q[3] + r > a[0] && q[1] - r < a[4] && q[4] + r > a[1] && q[2] - r < a[5] && q[5] + r > a[2]) return true;
  }
  return false;
}
function tick() {
  if (paused) { last = performance.now(); setTimeout(tick, 50); return; }
  const t0 = performance.now();
  const real = Math.min(.05, (t0 - last) / 1000); last = t0;
  // the simulation follows real time (steps up to 1/30 s; when a step takes longer it runs slower than real time)
  const dt = Math.max(1 / 120, Math.min(1 / 30, real)) * (state.slow ? state.slowF || .25 : 1);
  simT += dt; lastFrameDt = dt;
  if (firing.length) stepCharges();
  if (projs.length) stepProjs(dt);
  if (blasts.length || pending.length) stepBlasts();
  if (t0 - lastSupport > 300) { lastSupport = t0; wakeUnsupported(); }
  if (lostStatic && t0 - lastDetach > 100) { lastDetach = t0; if (detach()) { structDirty = true; meshDirty = true; } }
  if (PHYS.bodies.length) {
    // fast pieces (blast fragments) would pass through walls in one step: split the step so that none
    // moves more than 0.3 m per sub-step (at most 8). Only pieces that can reach something this frame count:
    // a fragment flying through open air cannot pass through anything, and one of them made every piece
    // of a collapse take up to 8 full steps a frame.
    // Only those pieces, with the pieces joined to them, take the short steps; the rest of the collapse is
    // stepped once (see PHYS.step: part). Before, every piece was stepped again for each short step: 4 to 6
    // full steps a frame through most of a collapse, for the 10 to 35% of pieces that were fast.
    let vmax = 0, vslow = 0, nAwake = 0;
    const fast = [];
    for (const b of PHYS.bodies) {
      if (b.sleep) continue;
      nAwake++;
      const v2 = b.vx * b.vx + b.vy * b.vy + b.vz * b.vz;
      if (v2 > VFRAG * VFRAG) { const k = VFRAG / Math.sqrt(v2); b.vx *= k; b.vy *= k; b.vz *= k; }
      const sp = Math.sqrt(Math.min(v2, VFRAG * VFRAG)) + Math.sqrt(b.wx * b.wx + b.wy * b.wy + b.wz * b.wz) * (b.rad || 0);
      if (sp * dt <= .3) { if (sp > vslow) vslow = sp; continue; }
      const r = sp * dt + .5, bb = b.aabb;
      if (bb[1] - r < 0 || anyStatic(bb[0] - r, bb[1] - r, bb[2] - r, bb[3] + r, bb[4] + r, bb[5] + r) || nearBody(b, r)) { fast.push(b); if (sp > vmax) vmax = sp; }
    }
    const nsub = Math.min(8, Math.max(1, Math.ceil(vmax * dt / .3)));
    let set = null;
    if (nsub > 1) {
      // the fast pieces and everything joined to them through awake pieces
      set = new Set(fast);
      const adj = new Map();
      for (const j of PHYS.joints) {
        if (j.broken || !j.b2 || j.b1.sleep || j.b2.sleep) continue;
        let l = adj.get(j.b1); if (!l) adj.set(j.b1, l = []); l.push(j.b2);
        l = adj.get(j.b2); if (!l) adj.set(j.b2, l = []); l.push(j.b1);
      }
      for (let q = fast.slice(); q.length;) { const l = adj.get(q.pop()); if (l) for (const o of l) if (!set.has(o)) { set.add(o); q.push(o); } }
      if (set.size > .6 * nAwake) set = null;            // most of what moves: the old way is as cheap
    }
    const run = (n, part) => {
      for (let k = 0; k < n && PHYS.bodies.length; k++) {
        const broken = PHYS.step(dt / n, k > 0, part);
        afterBreaks(broken);
        fractureStep();
        if (PHYS.events.length) jointEvents(PHYS.events.splice(0));
      }
    };
    if (!set) run(nsub);
    else {
      // the rest in one step, with as many solver substeps as the short steps give the fast pieces: the joints
      // of a structure that is giving way (a masonry arch) need them; fewer made them softer, and more broke
      run(Math.min(8, Math.max(1, Math.ceil(vslow * dt / .3))), { set, fast: false, subs: nsub * Math.max(2, Math.ceil(dt / nsub * 180)) });
      for (const b of set) if (b.dead) set.delete(b);
      run(nsub, { set, fast: true });
    }
    physMs = physMs * .9 + (PHYS.stats.ms + DEBRIS.stats.ms) * .1;
    if ((snapClock += dt) > .5) { snapClock = 0; snapBack(); updateBuckling(); capBodies(); }
  } else { Object.assign(PHYS.stats, { awake: 0, sleeping: 0, joints: 0, ms: 0 }); physMs = physMs * .9 + DEBRIS.stats.ms * .1; }
  chipPuffs = 0;
  DEBRIS.step(dt, PHYS.bodies);
  // work done by gravity on everything that moves (potential energy released)
  { let w = 0; for (const b of PHYS.bodies) if (!b.sleep) w -= b.M * b.vy; const D_ = DEBRIS; for (let i = 0; i < D_.n; i++) w -= D_.MS[i] * D_.VY[i]; EN.gravity += 9.81 * dt * w; }
  pump();
  realAcc += real; simAcc += dt; hudT += real;
  if (hudT > .5) { hud(); speed = simAcc / realAcc; hudT = realAcc = simAcc = 0; }
  if (!inflight) send();
  setTimeout(tick, Math.max(0, 1000 / 60 - (performance.now() - t0)));
}
/* energy ledger: what went in (explosives, gravity) and where it is now. Kinetic energy of the pieces
   (translation and rotation) and fragments, elastic energy in the connections, plastic work done bending and
   crushing them, the energy that opened cracks; the rest went into friction, impacts and damping (heat, sound). */
let enMsg = null;
function ledger() {
  let kin = DEBRIS.kinetic();
  for (const b of PHYS.bodies) if (!b.sleep) kin += PHYS.kinetic(b);
  // plastic work as estimated by the connections, but never more than the steps actually took out of the motion;
  // work done cannot be undone, so it only grows (energy the steps put back into motion then shows as excess)
  EN.plastic = Math.max(EN.plastic, Math.min(PHYS.stats.plasticW || 0, Math.max(0, PHYS.stats.stepLoss ?? Infinity)));
  const el = PHYS.stats.elastic || 0, pl = EN.plastic, fr = EN.fracture, inp = EN.blast + EN.weapons + Math.max(0, EN.gravity);
  // the rest is heat and sound; if more is accounted for than went in, the simulation made energy somewhere:
  // report that excess (and the worst seen since the last rebuild) instead of hiding it
  const rest = inp - kin - el - pl - fr;
  if (-rest > EN.excess) EN.excess = -rest;
  return { blast: EN.blast, gravity: Math.max(0, EN.gravity), weapons: EN.weapons, kin, el, pl, fr, heat: Math.max(0, rest), excess: Math.max(0, -rest), worst: EN.excess };
}
function hud() {
  enMsg = ledger();
  if (viewMode === 'speed') recolourBodies();
  const st = PHYS.stats;
  let moving = 0; for (const b of PHYS.bodies) moving += b.n;
  $('h-v').textContent = fmt(total);
  $('h-fr').textContent = `${fmt(st.awake)} (${fmt(moving)} voxels in all pieces)`;
  $('h-p').textContent = fmt(st.sleeping);
  $('h-db').textContent = DEBRIS.n ? `${fmt(DEBRIS.n)} (${fmt(DEBRIS.stats.awake)} moving · ${fmt(DEBRIS.mass() / 1000, 1)} t)` : '0';
  $('h-rb').textContent = `${fmt(st.joints)} holding · ${fmt(stats.torn)} torn${st.buckled ? ` · ${fmt(st.buckled)} buckled` : ''}`;
  $('h-fx').textContent = `${fmt(fstats.fractures)} impact · ${fmt(fstats.bending)} bending · ${fmt(fstats.wave)} stress wave · ${fmt(fstats.hinged)} hinged · ${fmt(fstats.crushed)} crushed${fstats.queued ? ` · ${fstats.queued} queued` : ''}`;
}
// one snapshot for the page: what moved since the last one, plus dust, effects and panel text
function send() {
  drawBodies();
  if (meshDirty && performance.now() - lastRebuild > 120) rebuild();
  const msg = { type: 'frame', reset: resetN, simT, physMs, speed, dynN: dynTop }, tr = [];
  msg.charges = chargeList();
  if (projs.length || projSent) {
    msg.proj = new Float32Array(projs.length * 5);
    projs.forEach((q, i) => msg.proj.set([q.x, q.y, q.z, q.kind === 'rocket' ? 1 : 0, Math.max(0, q.fuse - simT)], i * 5));
    projSent = projs.length > 0;
  }
  if (dyn.instanceMatrix.needsUpdate) { msg.dyn = dyn.instanceMatrix.array.slice(0, dynTop * 16); tr.push(msg.dyn.buffer); dyn.instanceMatrix.needsUpdate = false; }
  if (dyn.instanceColor.needsUpdate) { msg.dynC = dyn.instanceColor.array.slice(0, dynTop * 3); tr.push(msg.dynC.buffer); dyn.instanceColor.needsUpdate = false; }
  const F = DEBRIS, dAwake = F.stats.awake > 0;
  if (F.n !== debSent || dAwake || debWasAwake || debForce) {
    debForce = false;
    drawDebris();
    msg.deb = deb.m.slice(0, F.n * 16); msg.debN = F.n;
    if (viewMode === 'speed') { msg.debC = new Float32Array(F.n * 3); for (let i = 0; i < F.n; i++) heat(.08 + .92 * speedT(Math.hypot(F.VX[i], F.VY[i], F.VZ[i])), msg.debC, i * 3); }
    else msg.debC = F.COL.slice(0, F.n * 3);
    tr.push(msg.deb.buffer, msg.debC.buffer); debSent = F.n;
  }
  debWasAwake = dAwake;
  if (vox.fresh) {
    vox.fresh = false;
    msg.vox = { n: vox.count, pos: vox.pos.slice(0, vox.count * 3), col: vox.col.slice(0, vox.count * 3), mat: mat.slice() };
    tr.push(msg.vox.pos.buffer, msg.vox.col.buffer, msg.vox.mat.buffer);
  }
  if (dustQ.length) { msg.dust = Float32Array.from(dustQ); dustQ.length = 0; tr.push(msg.dust.buffer); }
  if (fxQ.length) msg.fx = fxQ.splice(0);
  { const fp = frontPoints(); if (fp) { msg.fronts = fp; tr.push(fp.buffer); } }
  if (viewMode === 'shock' && simT - lastAir < 4) { const sc = shockCloud(); if (sc) { msg.shock = sc; tr.push(sc.buffer); } }
  if (viewMode === 'air') { if (simT - lastAir < 3 || sliceSend) { msg.slice = airSlice(); tr.push(msg.slice.d.buffer); sliceSend = simT - lastAir < 3; } }
  if (enMsg) { msg.en = enMsg; enMsg = null; }
  if (UI.size) { msg.ui = [...UI]; UI.clear(); }
  if (FS.debug) {
    const cp = new Float32Array(3 * 3000), n = PHYS.contactPoints(cp, 3000);
    msg.dbg = { hits: dbg.hits.splice(0), bonds: dbg.bonds.splice(0), contacts: cp.slice(0, n * 3) };
    tr.push(msg.dbg.contacts.buffer);
  } else dbg.hits.length = dbg.bonds.length = 0;
  inflight = true;
  self.postMessage(msg, tr);
}
}