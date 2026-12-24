/* Voxel demolition sandbox: the page. It draws the scene and takes the input; the whole simulation runs in
   a background worker (sim.js: the voxel grid, structural analysis, moving pieces and debris), so the view
   and the camera stay smooth however much is happening. The worker sends a snapshot after every step. */
{
const $ = id => document.getElementById(id);
const { A, W, H, D, N, PRESETS, I, inb } = VOX;
const WH = W * H;
const V3 = THREE.Vector3;
const DMAX = 8000;                   // most debris fragments (DEBRIS.MAX in debris.js)
$('load').remove();
const sim = new Worker('sim.js' + (window.__bust || ''));
sim.onerror = e => console.error('simulation worker:', e.message);
const mat = new Uint8Array(N);       // copy of the standing structure, for aiming and picking
let total = 0;
const cellAt = (x, y, z) => { const gx = Math.floor(x / A + W / 2), gy = Math.floor(y / A), gz = Math.floor(z / A + D / 2); return inb(gx, gy, gz) ? I(gx, gy, gz) : -1; };

/* ---------------- three.js ---------------- */
const canvas = $('c');
let renderer = null;
try {
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
} catch (err) { renderer = null; }
// without WebGL (switched off, or the graphics driver unavailable) the scene is drawn by a software renderer
let soft = null;
if (!renderer) {
  soft = SoftRenderer(canvas);
  const m = document.createElement('div'); m.id = 'softnote';
  m.textContent = 'WebGL is unavailable in this browser, so the 3D view is drawn in software: simpler lighting, no shadows.';
  document.body.append(m);
}
const scene = new THREE.Scene(), world = new THREE.Group(); scene.add(world);
canvas.addEventListener('webglcontextrestored', () => {
  world.traverse(o => { if (o.isInstancedMesh) { o.instanceMatrix.needsUpdate = true; if (o.instanceColor) o.instanceColor.needsUpdate = true; } });
});
const camera = new THREE.PerspectiveCamera(50, 1, 0.1, 800);
camera.position.set(48, 32, 56);
const controls = new THREE.OrbitControls(camera, canvas);
controls.target.set(0, 12, 0); controls.enableDamping = true;
controls.maxPolarAngle = Math.PI / 2 - 0.03; controls.minDistance = 6; controls.maxDistance = 220;
scene.add(new THREE.HemisphereLight(0xbcd0ff, 0x5a4634, 0.72));
const sun = new THREE.DirectionalLight(0xffd2a1, 1.15);
sun.position.set(40, 70, 24); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -40, right: 40, top: 40, bottom: -40, near: 1, far: 200 });
sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.03; scene.add(sun);
const flash = new THREE.PointLight(0xff9a40, 0, 80, 2); scene.add(flash);
const ground = new THREE.Mesh(new THREE.PlaneGeometry(800, 800), new THREE.MeshStandardMaterial({ color: 0x6a6150, roughness: 1 }));
ground.rotation.x = -Math.PI / 2; ground.receiveShadow = true; world.add(ground);
const pad = new THREE.Mesh(new THREE.PlaneGeometry(W * A, D * A), new THREE.MeshStandardMaterial({ color: 0x7d7564, roughness: 1 }));
pad.rotation.x = -Math.PI / 2; pad.position.y = .01; pad.receiveShadow = true; world.add(pad);

const geo = new THREE.BoxGeometry(A, A, A);
const smat = new THREE.MeshStandardMaterial({ roughness: .85 });
function instanced(cap, material = smat) {
  const m = new THREE.InstancedMesh(geo, material, cap);
  m.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
  m.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(cap * 3), 3);
  m.castShadow = m.receiveShadow = true; m.frustumCulled = false; m.count = 0; world.add(m);
  return m;
}
const CAP = 160000, vox = instanced(CAP);       // standing structure
const DCAP = 70000, dyn = instanced(DCAP);      // moving pieces and debris, one instance per voxel
{ const ma = vox.instanceMatrix.array; for (let i = 0; i < CAP; i++) ma[i * 16] = ma[i * 16 + 5] = ma[i * 16 + 10] = ma[i * 16 + 15] = 1; }

/* ---------------- dust: soft point sprites that billow, drift and fade (visual only) ---------------- */
const MAXP = 6000;
const PK = ['x', 'y', 'z', 'vx', 'vy', 'vz', 's', 'life', 'life0'];
const P = Object.fromEntries(PK.map(k => [k, new Float32Array(MAXP)]));
const PC = new Float32Array(MAXP * 3);
let np = 0;
const tmpC = [0, 0, 0];
const dustGeo = new THREE.BufferGeometry();
const dPos = new THREE.BufferAttribute(new Float32Array(MAXP * 3), 3).setUsage(THREE.DynamicDrawUsage);
const dCol = new THREE.BufferAttribute(new Float32Array(MAXP * 3), 3).setUsage(THREE.DynamicDrawUsage);
const dSize = new THREE.BufferAttribute(new Float32Array(MAXP), 1).setUsage(THREE.DynamicDrawUsage);
const dAlpha = new THREE.BufferAttribute(new Float32Array(MAXP), 1).setUsage(THREE.DynamicDrawUsage);
dustGeo.setAttribute('position', dPos); dustGeo.setAttribute('dcol', dCol); dustGeo.setAttribute('dsize', dSize); dustGeo.setAttribute('dalpha', dAlpha);
const dustMat = new THREE.ShaderMaterial({
  transparent: true, depthWrite: false, uniforms: { vh: { value: 800 } },
  vertexShader: `attribute vec3 dcol; attribute float dsize; attribute float dalpha; uniform float vh; varying vec3 vC; varying float vA;
    void main() { vC = dcol; vA = dalpha; vec4 mv = modelViewMatrix * vec4(position, 1.0);
      gl_PointSize = dsize * projectionMatrix[1][1] * vh * .5 / max(.1, -mv.z); gl_Position = projectionMatrix * mv; }`,
  fragmentShader: `varying vec3 vC; varying float vA;
    void main() { vec2 p = gl_PointCoord * 2.0 - 1.0; float r = dot(p, p); if (r > 1.0) discard; gl_FragColor = vec4(vC, vA * (1.0 - r) * (1.0 - r)); }`
});
const dust = new THREE.Points(dustGeo, dustMat); dust.frustumCulled = false; world.add(dust);
/* ---------------- shockwave view: the air pressure as glowing particles in the scene ----------------
   From the worker each frame: [x, y, z, kPa, kind] (0 front, 1 reflection on a surface, 2 overpressure
   behind the front, 3 suction phase, 4 gas in a closed room). Additive light, depth-tested against the
   buildings, so the front is seen to wrap round them and light up the walls it hits. */
const SMAX = 14000;
const shockGeo = new THREE.BufferGeometry();
const sPos = new THREE.BufferAttribute(new Float32Array(SMAX * 3), 3).setUsage(THREE.DynamicDrawUsage);
const sCol = new THREE.BufferAttribute(new Float32Array(SMAX * 3), 3).setUsage(THREE.DynamicDrawUsage);
const sSize = new THREE.BufferAttribute(new Float32Array(SMAX), 1).setUsage(THREE.DynamicDrawUsage);
const sAlpha = new THREE.BufferAttribute(new Float32Array(SMAX), 1).setUsage(THREE.DynamicDrawUsage);
shockGeo.setAttribute('position', sPos); shockGeo.setAttribute('dcol', sCol); shockGeo.setAttribute('dsize', sSize); shockGeo.setAttribute('dalpha', sAlpha);
const shockMat = dustMat.clone(); shockMat.blending = THREE.AdditiveBlending; shockMat.depthTest = true; shockMat.uniforms = dustMat.uniforms;
const shockPts = new THREE.Points(shockGeo, shockMat); shockPts.frustumCulled = false; world.add(shockPts);
let ns = 0, shockT = 0;
const HEAT3 = [[0, .35, .08, .55], [.33, .9, .2, .25], [.66, 1, .6, .1], [1, 1, .97, .75]];
function heat3(t, out, o, k) {
  t = Math.max(0, Math.min(1, t)); let i = 0; while (i < 2 && t > HEAT3[i + 1][0]) i++;
  const A_ = HEAT3[i], B_ = HEAT3[i + 1], f = (t - A_[0]) / (B_[0] - A_[0]);
  out[o] = (A_[1] + (B_[1] - A_[1]) * f) * k; out[o + 1] = (A_[2] + (B_[2] - A_[2]) * f) * k; out[o + 2] = (A_[3] + (B_[3] - A_[3]) * f) * k;
}
function setShock(d) {
  const pa = sPos.array, ca = sCol.array, sa = sSize.array, aa = sAlpha.array;
  ns = Math.min(SMAX, d.length / 5);
  for (let i = 0; i < ns; i++) {
    const o = i * 5, p = d[o + 3], kind = d[o + 4], t = Math.log10(Math.max(1, Math.abs(p))) / 3.5;
    pa[i * 3] = d[o]; pa[i * 3 + 1] = d[o + 1]; pa[i * 3 + 2] = d[o + 2];
    if (kind === 0) { heat3(.3 + .7 * t, ca, i * 3, 1); sa[i] = 1.3; aa[i] = .4 + .4 * t; }
    else if (kind === 1) { heat3(.7 + .3 * t, ca, i * 3, 1); sa[i] = 2.1; aa[i] = .6 + .4 * t; }
    else if (kind === 2) { heat3(.1 + .45 * t, ca, i * 3, .7); sa[i] = 1.7; aa[i] = .02 + .08 * t; }
    else if (kind === 3) { ca[i * 3] = .2; ca[i * 3 + 1] = .45; ca[i * 3 + 2] = 1; sa[i] = 1.9; aa[i] = Math.min(.25, .04 + Math.abs(p) / 120); }
    else { ca[i * 3] = 1; ca[i * 3 + 1] = .45; ca[i * 3 + 2] = .12; sa[i] = 2.2; aa[i] = .15 + .3 * t; }
  }
  shockGeo.setDrawRange(0, ns);
  sPos.needsUpdate = sCol.needsUpdate = sSize.needsUpdate = sAlpha.needsUpdate = true;
  shockT = performance.now();
}
// smoke setting (0-100%): that share of the dust and smoke is drawn, and it clears sooner the lower it is
function spawnDust(x, y, z, vx, vy, vz, grey, s) {
  const k = (state.smoke ?? 100) / 100;
  if (np >= MAXP || Math.random() >= k) return;
  const i = np++;
  P.x[i] = x; P.y[i] = y; P.z[i] = z; P.vx[i] = vx; P.vy[i] = vy; P.vz[i] = vz;
  P.s[i] = s; P.life[i] = P.life0[i] = (2.5 + Math.random() * 3) * (.4 + .6 * k);
  PC[i * 3] = grey * 1.02; PC[i * 3 + 1] = grey; PC[i * 3 + 2] = grey * .95;
}
function kill(i) {
  const j = --np; if (i === j) return;
  for (const k of PK) P[k][i] = P[k][j];
  PC[i * 3] = PC[j * 3]; PC[i * 3 + 1] = PC[j * 3 + 1]; PC[i * 3 + 2] = PC[j * 3 + 2];
}
function stepParticles(dt) {
  const pa = dPos.array, ca = dCol.array, sa = dSize.array, aa = dAlpha.array;
  for (let i = 0; i < np; i++) {
    P.life[i] -= dt;
    if (P.life[i] <= 0) { kill(i); i--; continue; }
    // dust: air drag, a little buoyancy, slowly spreading cloud
    const k = Math.exp(-1.6 * dt);
    P.vx[i] *= k; P.vy[i] = P.vy[i] * k + .25 * dt; P.vz[i] *= k;
    P.x[i] += P.vx[i] * dt; P.y[i] = Math.max(P.s[i] * .3, P.y[i] + P.vy[i] * dt); P.z[i] += P.vz[i] * dt;
    const a = P.life[i] / P.life0[i];
    pa[i * 3] = P.x[i]; pa[i * 3 + 1] = P.y[i]; pa[i * 3 + 2] = P.z[i];
    ca[i * 3] = PC[i * 3]; ca[i * 3 + 1] = PC[i * 3 + 1]; ca[i * 3 + 2] = PC[i * 3 + 2];
    sa[i] = P.s[i] * (1 + 2.5 * (1 - a)); aa[i] = .5 * Math.min(1, a * 1.5) * Math.min(1, (P.life0[i] - P.life[i]) * 6);
  }
  dustGeo.setDrawRange(0, np);
  dPos.needsUpdate = dCol.needsUpdate = dSize.needsUpdate = dAlpha.needsUpdate = true;
}
function dustAt(p, n, spread = 4) {
  for (let i = 0; i < n; i++) spawnDust(p.x + (Math.random() - .5), p.y + .2, p.z + (Math.random() - .5), (Math.random() - .5) * spread, Math.random() * 1.5, (Math.random() - .5) * spread, .6 + Math.random() * .12, .8 + Math.random() * .8);
}

/* ---------------- debris fragments (simulated in debris.js, in the worker) ---------------- */
// an irregular low-poly chunk: an icosahedron with jittered vertices, flat shaded
const rockGeo = (() => {
  const g0 = new THREE.IcosahedronGeometry(1, 0), g = g0.index ? g0.toNonIndexed() : g0, p = g.attributes.position;
  const jit = new Map();
  for (let i = 0; i < p.count; i++) {
    const k = `${p.getX(i).toFixed(3)},${p.getY(i).toFixed(3)},${p.getZ(i).toFixed(3)}`;
    if (!jit.has(k)) jit.set(k, .75 + Math.random() * .4);
    const f = jit.get(k); p.setXYZ(i, p.getX(i) * f, p.getY(i) * f, p.getZ(i) * f);
  }
  g.computeVertexNormals();
  return g;
})();
const debMesh = new THREE.InstancedMesh(rockGeo, new THREE.MeshStandardMaterial({ roughness: .9, flatShading: true }), DMAX);
debMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
debMesh.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(DMAX * 3), 3);
debMesh.castShadow = debMesh.receiveShadow = true; debMesh.frustumCulled = false; debMesh.count = 0; world.add(debMesh);

/* ---------------- snapshots from the simulation ---------------- */
let resetSeen = -1, physMs = 0, speed = 1, probeRes = null;
const upload = (attr, count) => { attr.updateRange.offset = 0; attr.updateRange.count = count; attr.needsUpdate = true; };
sim.onmessage = e => {
  const m = e.data;
  if (m.type === 'probe') { probeRes?.(m.v); probeRes = null; return; }
  if (m.type !== 'frame') return;
  if (rp.on) return;                                     // replaying: the worker is paused
  if (m.reset !== resetSeen) { resetSeen = m.reset; np = 0; }
  physMs = m.physMs; speed = m.speed;
  if (m.vox) {
    const v = m.vox, ma = vox.instanceMatrix.array, p = v.pos;
    for (let i = 0; i < v.n; i++) { const o = i * 16; ma[o + 12] = p[i * 3]; ma[o + 13] = p[i * 3 + 1]; ma[o + 14] = p[i * 3 + 2]; }
    vox.instanceColor.array.set(v.col); vox.count = v.n;
    upload(vox.instanceMatrix, v.n * 16); upload(vox.instanceColor, v.n * 3);
    mat.set(v.mat);
    total = 0; for (let c = 0; c < N; c++) if (mat[c]) total++;
  }
  dyn.count = m.dynN;
  if (m.dyn) { dyn.instanceMatrix.array.set(m.dyn); upload(dyn.instanceMatrix, m.dyn.length); }
  if (m.dynC) { dyn.instanceColor.array.set(m.dynC); upload(dyn.instanceColor, m.dynC.length); }
  if (m.deb) {
    debMesh.instanceMatrix.array.set(m.deb); debMesh.instanceColor.array.set(m.debC); debMesh.count = m.debN;
    upload(debMesh.instanceMatrix, m.deb.length); upload(debMesh.instanceColor, m.debC.length);
  }
  if (m.dust) { const d = m.dust; for (let i = 0; i < d.length; i += 8) spawnDust(d[i], d[i + 1], d[i + 2], d[i + 3], d[i + 4], d[i + 5], d[i + 6], d[i + 7]); }
  if (m.dbg) {
    const t = performance.now();
    for (const x of m.dbg.hits) { x.push(t); dHits.push(x); } if (dHits.length > 600) dHits.splice(0, dHits.length - 600);
    for (const x of m.dbg.bonds) { x.push(t); dBonds.push(x); } if (dBonds.length > 4000) dBonds.splice(0, dBonds.length - 4000);
    dContacts = m.dbg.contacts;
  }
  if (m.fx) for (const f of m.fx) f.k === 'blast' ? blastFx(f) : f.k === 'beam' ? beamFx(f) : f.k === 'tr' ? fp.on && fpTracer(f) : f.k === 'hit' ? fp.on && fpHit(f) : f.k === 'room' ? roomLabels.push({ ...f, t: performance.now() }) : 0;
  if (m.fronts) frontBatches.push([m.fronts, performance.now()]);
  if (m.slice) slice = m.slice;
  setCharges(m.charges || null);
  if (m.proj) fp.proj = m.proj.length ? m.proj : null;
  if (m.shock) setShock(m.shock);
  if (frontBatches.length || roomLabels.length) fronts = [1];
  if (m.en) showEnergy(m.en);
  if (m.ui) for (const [key, [kind, v]] of m.ui) {
    const el = $(key.split(':')[0]); if (!el) continue;
    if (kind === 't') el.textContent = v; else if (kind === 'h') el.innerHTML = v;
    else if (kind === 'w') el.firstChild.style.width = v; else el.style.display = v;
  }
  if (rec.on) recFrame(m);
  sim.postMessage({ type: 'ack' });
};

/* ---------------- explosions and saw cuts (drawn here, simulated in the worker) ---------------- */
// Kinney-Graham free-air overpressure, kPa, at scaled distance Z: here only for the size of the aiming sphere
const overpressure = Z => 101.325 * 808 * (1 + (Z / 4.5) ** 2) / Math.sqrt((1 + (Z / .048) ** 2) * (1 + (Z / .32) ** 2) * (1 + (Z / 1.35) ** 2));
const BREAK_RC = 1500;               // kPa that pulverises reinforced concrete (BLAST[1] in sim.js)
const fxs = [], fxGeo = new THREE.SphereGeometry(1, 20, 14), beamGeo = new THREE.CylinderGeometry(.08, .08, 1, 8);
let shake = 0;
function blastFx(f) {
  const fire = new THREE.Mesh(fxGeo, new THREE.MeshBasicMaterial({ color: 0xffb347, transparent: true, opacity: .9, blending: THREE.AdditiveBlending, depthWrite: false }));
  fire.position.set(f.x, f.y, f.z); world.add(fire);
  fxs.push({ m: fire, t: 0, R: f.R, life: .4 });
  flash.position.set(f.x, f.y, f.z); flash.intensity = 4 + f.W3;
  shake = Math.max(shake, Math.min(1.5, .15 * f.W3));
}
function beamFx(f) {
  const from = new V3(...f.from), to = new V3(...f.to);
  const beam = new THREE.Mesh(beamGeo, new THREE.MeshBasicMaterial({ color: 0xff7a2a, transparent: true, opacity: .9, blending: THREE.AdditiveBlending, depthWrite: false }));
  beam.position.copy(from).lerp(to, .5); beam.scale.y = from.distanceTo(to);
  beam.quaternion.setFromUnitVectors(new V3(0, 1, 0), to.clone().sub(from).normalize());
  world.add(beam); fxs.push({ m: beam, t: 0, life: .25, beam: true });
}
function pick(o, dir) {
  const p = new V3();
  for (let t = 0; t < 300; t += A * .4) {
    p.copy(o).addScaledVector(dir, t);
    if (p.y < 0) return { t, p: p.clone().setY(.05), c: -1 };
    const c = cellAt(p.x, p.y, p.z);
    if (c >= 0 && mat[c]) return { t, p: p.clone(), c };
  }
  return null;
}

/* ---------------- recording and replay ----------------
   Recording keeps the snapshots the worker sends, packed small (positions to the centimetre, rotations to
   1/16000, colours as bytes) and at most 20 a second: whatever a skipped snapshot carried goes into the next
   one kept, so nothing is lost. A replay pauses the simulation and plays the snapshots back by simulation
   time, blending the moving pieces and fragments between them, so it runs smoothly at any speed and slow
   motion: nothing is calculated. */
const REC_MAX = 700e6, REC_DT = 50, M9 = [0, 1, 2, 4, 5, 6, 8, 9, 10];
const rec = { on: false, sync: false, frames: [], bytes: 0, pend: null, lastW: 0 };
const rp = { on: false, t: 0, k: -1, playing: false, rate: 1, v: -1, c: -1, bc: -1 };
const q16 = v => v > 32767 ? 32767 : v < -32767 ? -32767 : Math.round(v);
function packM(a, n) {
  const o = new Int16Array(n * 12);
  for (let i = 0; i < n; i++) {
    const s = i * 16, d = i * 12;
    for (let k = 0; k < 9; k++) o[d + k] = q16(a[s + M9[k]] * 16000);
    o[d + 9] = q16(a[s + 12] * 100); o[d + 10] = q16(a[s + 13] * 100); o[d + 11] = q16(a[s + 14] * 100);
  }
  return o;
}
// unpack n instance matrices; with q (the next snapshot, same instances) blend toward it by f. An instance
// that jumps more than 3 m between snapshots changed owner (slots are reused): it is not blended.
function unpackM(p, out, n, q, f) {
  for (let i = 0; i < n; i++) {
    const s = i * 12, d = i * 16;
    let g = 0;
    if (q) { const dx = q[s + 9] - p[s + 9], dy = q[s + 10] - p[s + 10], dz = q[s + 11] - p[s + 11]; g = dx * dx + dy * dy + dz * dz < 9e4 ? f : 0; }
    for (let k = 0; k < 9; k++) { const v = p[s + k]; out[d + M9[k]] = (g ? v + (q[s + k] - v) * g : v) / 16000; }
    for (let k = 9; k < 12; k++) { const v = p[s + k]; out[d + 3 + k] = (g ? v + (q[s + k] - v) * g : v) / 100; }
    out[d + 3] = out[d + 7] = out[d + 11] = 0; out[d + 15] = 1;
  }
}
const packC = a => { const o = new Uint8Array(a.length); for (let i = 0; i < a.length; i++) { const v = a[i] * 255; o[i] = v > 255 ? 255 : v < 0 ? 0 : v + .5; } return o; };
const unpackC = (p, out) => { for (let i = 0; i < p.length; i++) out[i] = p[i] / 255; };
const fmtMB = b => b < 1e6 ? Math.round(b / 1e3) + ' kB' : Math.round(b / 1e6) + ' MB';

function recFrame(m) {
  if (rec.sync) { if (!m.vox) return; rec.sync = false; rec.lastW = 0; }   // start on the full scene the worker resends
  const p = rec.pend || (rec.pend = { ev: { dust: [], fx: [], ui: [], fronts: [] } });
  p.t = m.simT;
  if (m.dyn) { p.dyn = m.dyn; p.dynN = m.dynN; } else if (p.dynN === undefined) p.dynN = m.dynN;
  if (m.dynC) p.dynC = m.dynC;
  if (m.deb) { p.deb = m.deb; p.debN = m.debN; p.debC = m.debC; }
  if (m.vox) p.vox = m.vox;
  const ev = p.ev;
  if (m.dust) ev.dust.push(m.dust);
  if (m.fx) ev.fx.push(...m.fx);
  if (m.ui) ev.ui.push(...m.ui);
  if (m.fronts) ev.fronts.push(m.fronts);
  ev.charges = m.charges || null;
  if (m.shock) ev.shock = m.shock;
  if (m.slice) ev.slice = m.slice;
  if (m.en) ev.en = m.en;
  if (m.dynN !== p.dynN && !m.dyn) p.dynN = m.dynN;
  const now = performance.now();
  if (now - rec.lastW < REC_DT) return;
  rec.lastW = now; rec.pend = null;
  const f = { t: p.t, ev };
  let b = 300;
  if (p.dyn) { f.dyn = packM(p.dyn, p.dyn.length / 16); b += f.dyn.byteLength; }
  f.dynN = p.dyn ? p.dyn.length / 16 : p.dynN;
  if (p.dynC) { f.dynC = packC(p.dynC); b += f.dynC.byteLength; }
  if (p.deb) { f.deb = packM(p.deb, p.debN); f.debN = p.debN; f.debC = packC(p.debC); b += f.deb.byteLength + f.debC.byteLength; }
  if (p.vox) {
    const v = p.vox, pos = new Int16Array(v.n * 3);
    for (let i = 0; i < pos.length; i++) pos[i] = q16(v.pos[i] * 100);
    f.vox = { n: v.n, pos, col: packC(v.col) }; b += pos.byteLength + f.vox.col.byteLength;
  }
  for (const d of ev.dust) b += d.length * 4;
  if (!ev.dust.length) delete ev.dust; if (!ev.fx.length) delete ev.fx; if (!ev.ui.length) delete ev.ui; if (!ev.fronts.length) delete ev.fronts;
  rec.frames.push(f); rec.bytes += b;
  showRec();
  if (rec.bytes > REC_MAX) stopRec(true);
}
function showRec(full) {
  const F = rec.frames, dur = F.length > 1 ? F[F.length - 1].t - F[0].t : 0, el = $('rect');
  if (!F.length && !rec.on) { el.hidden = true; return; }
  el.hidden = false;
  el.textContent = `${dur.toFixed(1)} s · ${fmtMB(rec.bytes)}${full ? ' · memory full, stopped' : ''}`;
  el.title = 'Length of the recording in simulated time, and the memory it uses (up to ' + fmtMB(REC_MAX) + ')';
}
function startRec() {
  if (rp.on) exitReplay();
  rec.frames = []; rec.bytes = 0; rec.pend = null; rec.on = true; rec.sync = true;
  sim.postMessage({ type: 'resync' });
  $('rec').classList.add('on'); $('recl').textContent = 'Stop'; $('play').disabled = true; showRec();
}
function stopRec(full) {
  rec.on = false; rec.pend = null;
  $('rec').classList.remove('on'); $('recl').textContent = 'Record';
  // for each snapshot, the one whose static voxels, moving pieces, colours and fragments are current there
  const F = rec.frames;
  let iv = -1, id = -1, ic = -1, ib = -1;
  for (let i = 0; i < F.length; i++) { const f = F[i]; if (f.vox) iv = i; if (f.dyn) id = i; if (f.dynC) ic = i; if (f.deb) ib = i; f.iv = iv; f.id = id; f.ic = ic; f.ib = ib; }
  $('play').disabled = F.length < 2;
  showRec(full);
}
$('rec').addEventListener('click', () => rec.on ? stopRec() : startRec());
$('play').addEventListener('click', () => enterReplay());

function enterReplay() {
  if (rec.on) stopRec();
  const F = rec.frames; if (F.length < 2) return;
  rp.on = true; rp.playing = true; rp.t = F[0].t; rp.k = -1; rp.v = rp.c = rp.bc = -1;
  sim.postMessage({ type: 'set', pause: true });
  document.body.classList.add('replay'); $('rbar').classList.add('show'); placeBar();
  aim.visible = false; if (inspCell >= 0) inspect(-1);
  showAt(rp.t, true); rpUi();
}
// the bar sits just above the toolbar, however many rows that wraps to
const placeBar = () => { $('rbar').style.bottom = ($('tools').offsetHeight + 22) + 'px'; };
addEventListener('resize', () => rp.on && placeBar());
function exitReplay() {
  if (!rp.on) return;
  rp.on = false; np = 0; frontBatches.length = roomLabels.length = 0;
  document.body.classList.remove('replay'); $('rbar').classList.remove('show');
  sim.postMessage({ type: 'set', pause: false });
  sim.postMessage({ type: 'resync' });                // the live scene comes back as it was
}
function applyEv(ev) {
  const now = performance.now();
  if (ev.dust) for (const d of ev.dust) for (let i = 0; i < d.length; i += 8) spawnDust(d[i], d[i + 1], d[i + 2], d[i + 3], d[i + 4], d[i + 5], d[i + 6], d[i + 7]);
  if (ev.fx) for (const f of ev.fx) f.k === 'blast' ? blastFx(f) : f.k === 'beam' ? beamFx(f) : f.k === 'room' ? roomLabels.push({ ...f, t: now }) : 0;
  if (ev.fronts) for (const fr of ev.fronts) frontBatches.push([fr, now]);
  if (frontBatches.length || roomLabels.length) fronts = [1];
  if (ev.slice) slice = ev.slice;
  if (ev.shock) setShock(ev.shock);
  if (ev.en) showEnergy(ev.en);
  setCharges(ev.charges || null);
  if (ev.ui) applyUi(ev.ui);
}
function applyUi(ui) {
  for (const [key, [kind, v]] of ui) {
    const el = $(key.split(':')[0]); if (!el) continue;
    if (kind === 't') el.textContent = v; else if (kind === 'h') el.innerHTML = v;
    else if (kind === 'w') el.firstChild.style.width = v; else el.style.display = v;
  }
}
// draw the recording at simulated time t; seek: a jump, so effects in between are not replayed
function showAt(t, seek) {
  const F = rec.frames;
  let lo = 0, hi = F.length - 1;
  while (lo < hi) { const m = (lo + hi + 1) >> 1; if (F[m].t <= t) lo = m; else hi = m - 1; }
  const k = lo, f = F[k], nx = F[k + 1];
  if (seek || k < rp.k || k - rp.k > 40) {
    np = 0; frontBatches.length = roomLabels.length = 0;
    const ui = new Map(); for (let i = 0; i <= k; i++) if (F[i].ev.ui) for (const u of F[i].ev.ui) ui.set(u[0], u);
    applyUi(ui.values());
    let ch = null, en = null; for (let i = 0; i <= k; i++) { ch = F[i].ev.charges; if (F[i].ev.en) en = F[i].ev.en; }
    setCharges(ch); if (en) showEnergy(en);
  } else for (let i = rp.k + 1; i <= k; i++) applyEv(F[i].ev);
  rp.k = k;
  if (f.iv >= 0 && f.iv !== rp.v) {
    const v = F[f.iv].vox, ma = vox.instanceMatrix.array, p = v.pos;
    for (let i = 0; i < v.n; i++) { const o = i * 16; ma[o + 12] = p[i * 3] / 100; ma[o + 13] = p[i * 3 + 1] / 100; ma[o + 14] = p[i * 3 + 2] / 100; }
    unpackC(v.col, vox.instanceColor.array); vox.count = v.n;
    upload(vox.instanceMatrix, v.n * 16); upload(vox.instanceColor, v.n * 3); rp.v = f.iv;
  }
  if (f.ic >= 0 && f.ic !== rp.c) { const c = F[f.ic].dynC; unpackC(c, dyn.instanceColor.array); upload(dyn.instanceColor, c.length); rp.c = f.ic; }
  const w = nx && nx.t > f.t ? Math.min(1, Math.max(0, (t - f.t) / (nx.t - f.t))) : 0;
  if (f.id >= 0) {
    const a = F[f.id].dyn, n = a.length / 12, q = nx && nx.dyn && nx.dyn.length === a.length ? nx.dyn : null;
    unpackM(a, dyn.instanceMatrix.array, n, q, w); dyn.count = Math.min(n, f.dynN ?? n); upload(dyn.instanceMatrix, n * 16);
  } else dyn.count = 0;
  if (f.ib >= 0) {
    const s = F[f.ib], q = nx && nx.deb && nx.debN === s.debN ? nx.deb : null;
    unpackM(s.deb, debMesh.instanceMatrix.array, s.debN, q, w); debMesh.count = s.debN; upload(debMesh.instanceMatrix, s.debN * 16);
    if (f.ib !== rp.bc) { unpackC(s.debC, debMesh.instanceColor.array); upload(debMesh.instanceColor, s.debC.length); rp.bc = f.ib; }
  } else debMesh.count = 0;
}
function rpUi() {
  const F = rec.frames, t0 = F[0].t, dur = F[F.length - 1].t - t0;
  $('rpos').value = dur > 0 ? Math.round((rp.t - t0) / dur * 1000) : 0;
  $('rtime').textContent = `${(rp.t - t0).toFixed(2)} / ${dur.toFixed(2)} s`;
  $('rpp').textContent = rp.playing ? 'Pause' : (rp.t >= F[F.length - 1].t ? 'Replay again' : 'Play');
}
function replayStep(real) {
  const F = rec.frames, end = F[F.length - 1].t;
  if (rp.playing) {
    rp.t += real * rp.rate;
    if (rp.t >= end) { rp.t = end; rp.playing = false; }
    showAt(rp.t, false);
  }
  rpUi();
}
function rpToggle() {
  const F = rec.frames;
  if (!rp.playing && rp.t >= F[F.length - 1].t) { rp.t = F[0].t; showAt(rp.t, true); }
  rp.playing = !rp.playing; rpUi();
}
$('rpp').addEventListener('click', rpToggle);
$('rexit').addEventListener('click', exitReplay);
$('rrate').addEventListener('change', e => { rp.rate = +e.target.value; });
$('rpos').addEventListener('input', e => {
  const F = rec.frames, t0 = F[0].t, dur = F[F.length - 1].t - t0;
  rp.t = t0 + dur * e.target.value / 1000; showAt(rp.t, true); rpUi();
});

/* ---------------- input ---------------- */
const fmt = (v, d = 0) => v.toLocaleString(undefined, { maximumFractionDigits: d, minimumFractionDigits: d });
const state = { preset: 'tower', tool: 'charge', kg: 45, lf: 100, smoke: 100, stress: false, slow: false, view: 'normal', slowv: 20, sliceO: 'h', sliceK: 1 };
const kgOf = v => .5 * Math.pow(1000, v / 100);
const arr = v => [v.x, v.y, v.z];
const ray = new THREE.Raycaster(), ndc = new THREE.Vector2();
const aim = new THREE.Mesh(fxGeo, new THREE.MeshBasicMaterial({ color: 0xff5a36, wireframe: true, transparent: true, opacity: .3, depthWrite: false }));
aim.visible = false; world.add(aim);
let inspCell = -1;
const inspect = c => { inspCell = c; sim.postMessage({ type: 'inspect', c }); };
function setRay(e) {
  const r = canvas.getBoundingClientRect();
  ndc.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera); return ray.ray;
}
let down = null;
canvas.addEventListener('pointerdown', e => { if (fp.on) return; down = { x: e.clientX, y: e.clientY, b: e.button }; });
canvas.addEventListener('pointerup', e => {
  if (fp.on) return;
  if (!down || down.b !== 0 || Math.hypot(e.clientX - down.x, e.clientY - down.y) > 6) { down = null; return; }
  down = null;
  if (rp.on) return;
  const r = setRay(e);
  if (state.tool === 'charge') sim.postMessage({ type: 'charge', o: arr(r.origin), dir: arr(r.direction), kg: kgOf(state.kg) });
  else if (state.tool === 'place') sim.postMessage({ type: 'place', o: arr(r.origin), dir: arr(r.direction), kg: kgOf(state.kg) });
  else if (state.tool === 'cut') sim.postMessage({ type: 'cut', o: arr(r.origin), dir: arr(r.direction) });
  else { const h = pick(r.origin, r.direction); inspect(h && h.c >= 0 ? h.c : -1); }
});
canvas.addEventListener('pointermove', e => {
  if (e.buttons || rp.on || fp.on) { aim.visible = false; return; }
  const r = setRay(e), h = pick(r.origin, r.direction);
  if ((state.tool === 'charge' || state.tool === 'place') && h) {
    const W3 = Math.cbrt(kgOf(state.kg));
    let R = .5; while (R < 40 && overpressure(R / W3) > BREAK_RC) R += .1;
    aim.visible = true; aim.position.copy(h.p); aim.scale.setScalar(Math.max(.4, R));
  } else aim.visible = false;
  if (state.tool === 'inspect' && h && h.c >= 0 && h.c !== inspCell) inspect(h.c);
});
canvas.addEventListener('pointerleave', () => aim.visible = false);

function setTool(t) {
  state.tool = t;
  for (const b of document.querySelectorAll('#toolset button')) b.classList.toggle('on', b.dataset.t === t);
  if (t !== 'charge' && t !== 'place') aim.visible = false;
  if (t !== 'inspect' && inspCell >= 0) inspect(-1);
  snap();
}
for (const b of document.querySelectorAll('#toolset button')) b.addEventListener('click', () => setTool(b.dataset.t));
// placed charges: [x, y, z, kg, seconds to go off (0 = waiting for Fire)] from the worker
let chargesNow = null, nArmed = 0;
const fireCharges = () => { if (nArmed) sim.postMessage({ type: 'fire', delay: +$('delay').value }); };
$('fire').addEventListener('click', fireCharges);
$('undoc').addEventListener('click', () => sim.postMessage({ type: 'unplace' }));
$('clearc').addEventListener('click', () => sim.postMessage({ type: 'clearCharges' }));
$('delay').addEventListener('change', e => { state.delay = +e.target.value; snap(); });
function setCharges(c) {
  chargesNow = c;
  let n = 0; if (c) for (let i = 4; i < c.length; i += 5) if (!c[i]) n++;
  if (n !== nArmed) { nArmed = n; $('nch').textContent = n; $('fire').disabled = $('undoc').disabled = $('clearc').disabled = !n; $('fire').classList.toggle('on', n > 0); }
}
function drawCharges(w, h, proj, now) {
  const c = chargesNow; if (!c) return;
  dctx.font = '11px "Chakra Petch", sans-serif';
  for (let i = 0; i < c.length; i += 5) {
    const p = proj(c[i], c[i + 1], c[i + 2]); if (!p) continue;
    const wait = c[i + 4], blink = wait ? (now % 120 < 60) : (now % 1000 < 140);
    dctx.globalAlpha = 1; dctx.fillStyle = '#2b2b2b'; dctx.strokeStyle = '#ffb02e'; dctx.lineWidth = 1.5;
    dctx.fillRect(p[0] - 5, p[1] - 4, 10, 8); dctx.strokeRect(p[0] - 5, p[1] - 4, 10, 8);
    dctx.fillStyle = blink ? '#ff3b2f' : '#5a1410'; dctx.beginPath(); dctx.arc(p[0], p[1] - 7, 2.5, 0, 7); dctx.fill();
    const kg = c[i + 3], lab = (kg < 10 ? kg.toFixed(1) : Math.round(kg)) + ' kg' + (wait ? ' · ' + (wait < 1 ? Math.round(wait * 1000) + ' ms' : wait.toFixed(1) + ' s') : '');
    dctx.lineWidth = 3; dctx.strokeStyle = 'rgba(0,0,0,.6)'; dctx.strokeText(lab, p[0] + 8, p[1] + 4);
    dctx.fillStyle = '#ffd9a0'; dctx.fillText(lab, p[0] + 8, p[1] + 4);
  }
}
const showKg = () => { const kg = kgOf(state.kg); $('kgv').textContent = (kg < 10 ? kg.toFixed(1) : Math.round(kg)) + ' kg'; };
$('kg').addEventListener('input', e => { state.kg = +e.target.value; showKg(); snap(); });
const showSmoke = () => { $('smokev').textContent = state.smoke + '%'; };
$('smoke').addEventListener('input', e => { state.smoke = +e.target.value; showSmoke(); if (!state.smoke) np = 0; snap(); });
$('lf').addEventListener('input', e => { state.lf = +e.target.value; $('lfv').textContent = (state.lf / 100).toFixed(2); sim.postMessage({ type: 'set', lf: state.lf / 100 }); snap(); });
for (const [k, p] of Object.entries(PRESETS)) { const o = document.createElement('option'); o.value = k; o.textContent = p.name; $('preset').append(o); }
$('preset').addEventListener('change', e => { state.preset = e.target.value; reset(); snap(); });
$('reset').addEventListener('click', () => reset());
let defView = false;
/* views and their legends */
const HEATCSS = 'linear-gradient(90deg,rgb(15,10,46),rgb(102,20,133),rgb(217,51,64),rgb(250,153,20),rgb(255,250,204))';
const STRESSCSS = 'linear-gradient(90deg,hsl(130,80%,32%),hsl(60,85%,45%),hsl(0,85%,55%))';
const VIEWS = {
  normal: null,
  stress: ['Stress', STRESSCSS, ['0%', '50%', '100% of capacity'], 'Use of each joint\'s capacity in the structural analysis. Darker: cracked.'],
  pressure: ['Peak blast pressure', HEATCSS, ['1 kPa', '10', '100', '1 MPa', '10 MPa'], 'Highest overpressure each voxel has felt, from the shock and from gas in closed rooms. Glass breaks at about 7 kPa, brick at 250 kPa, concrete at 1.5 MPa.'],
  air: ['Air pressure, live', 'linear-gradient(90deg,rgb(60,120,255),rgba(60,120,255,0) 30%,rgb(102,20,133) 36%,rgb(217,51,64),rgb(250,153,20),rgb(255,250,204))', ['−30 kPa', '0', '10 kPa', '100 kPa', '1 MPa+'], 'A slice through the air: the shock front, the pressure behind it, the suction phase (blue) and gas in closed rooms. Use slow motion at 1/100× or slower to watch it move.'],
  shock: ['Shockwave 3D', 'linear-gradient(90deg,rgb(60,120,255),rgba(60,120,255,0) 22%,rgb(90,20,140) 28%,rgb(230,51,64),rgb(255,153,25),rgb(255,248,190))', ['suction', '10 kPa', '100 kPa', '1 MPa', '3 MPa+'], 'The shock front as a glowing shell in the air: it wraps round buildings, squeezes through openings and flares white where it hits a wall or floor (reflection). Behind it the fading pressure, the suction phase in blue, and hot gas (orange) in closed rooms. Glass is hidden in this view so you can see inside. Watch at 1/100× or slower.'],
  damage: ['Damage', STRESSCSS, ['intact', 'damaged', 'destroyed or cracked'], 'Condition of the standing voxels after blasts and overloads.'],
  speed: ['Speed', HEATCSS, ['0', '2', '8', '17', '30 m/s'], 'Moving pieces and debris by speed (each voxel of a piece at its own speed, so spinning shows). The standing structure is grey.']
};
const VKEYS = Object.keys(VIEWS);
// the legend sits just above the toolbar, however many rows it wraps to
const placeLegend = () => { const t = $('tools').getBoundingClientRect().top; $('legend').style.bottom = Math.max(12, innerHeight - t + 10) + 'px'; };
addEventListener('resize', placeLegend);
const setView = (v, quiet) => {
  state.view = VIEWS[v] !== undefined ? v : 'normal'; state.stress = state.view === 'stress';
  $('view').value = state.view; document.body.classList.toggle('sv', false);
  const L = VIEWS[state.view];
  $('legend').style.display = L ? 'block' : 'none'; placeLegend();
  if (L) { $('lg-t').textContent = L[0]; $('lg-bar').style.background = L[1]; $('lg-lab').innerHTML = L[2].map(x => `<span>${x}</span>`).join(''); $('lg-p').textContent = L[3]; }
  $('lg-slice').style.display = state.view === 'air' ? 'block' : 'none';
  if (state.view !== 'air') slice = null;
  if (!quiet) sim.postMessage({ type: 'set', view: state.view });
  snap();
};
const setStress = (v, quiet) => setView(v ? 'stress' : 'normal', quiet);
$('view').addEventListener('change', e => setView(e.target.value));
// the air pressure slice
let slice = null;
const showSlice = () => {
  const o = state.sliceO || 'h', k = state.sliceK ?? 1;
  $('sl-o').value = o; $('sl-k').max = o === 'h' ? 47 : 63; $('sl-k').value = k;
  $('sl-l').textContent = o === 'h' ? 'Height' : 'Depth z';
  $('sl-v').textContent = o === 'h' ? (k + .5).toFixed(1) + ' m' : (k - 32 + .5).toFixed(1) + ' m';
};
const sendSlice = () => { showSlice(); sim.postMessage({ type: 'set', slice: { o: state.sliceO || 'h', k: state.sliceK ?? 1 } }); snap(); };
$('sl-o').addEventListener('change', e => { state.sliceO = e.target.value; state.sliceK = state.sliceO === 'h' ? 1 : 32; sendSlice(); });
$('sl-k').addEventListener('input', e => { state.sliceK = +e.target.value; sendSlice(); });
// slow motion speed: slider 10..100 -> 1/2 .. 1/1000 of real time (logarithmic)
const slowOf = v => Math.pow(10, -3 * v / 100);
const slowText = f => f >= .1 ? '1/' + Math.round(1 / f) + '×' : '1/' + (1 / f >= 100 ? Math.round(1 / f / 10) * 10 : Math.round(1 / f)) + '×';
const showSlowF = () => { $('slowv').textContent = slowText(slowOf(state.slowv)); $('slowf').value = state.slowv; };
$('slowf').addEventListener('input', e => { state.slowv = +e.target.value; showSlowF(); sim.postMessage({ type: 'set', slowF: slowOf(state.slowv) }); if (!state.slow) setSlow(true); snap(); });
const setDef = v => { defView = v; $('dview').classList.toggle('on', v); sim.postMessage({ type: 'set', def: v }); };
const setSlow = (v, quiet) => { state.slow = v; $('slow').classList.toggle('on', v); if (!quiet) sim.postMessage({ type: 'set', slow: v }); snap(); };
$('dview').addEventListener('click', () => setDef(!defView));
$('slow').addEventListener('click', () => setSlow(!state.slow));
/* ---------------- fracture settings and the debug view ---------------- */
const FDEF = { concrete: { vth: 3, tough: 20, spread: .6 }, wood: { vth: 5, tough: 12, spread: .9 }, steel: { vth: 10, tough: 300, spread: .2 }, radius: 3, loss: .35, minFrag: 4, perFrame: 8, elastic: { stiff: 1, bounce: 1 } };
const clone = o => JSON.parse(JSON.stringify(o));
state.fracture = clone(FDEF);
const MATROWS = [
  ['Impact threshold', 'vth', .5, 20, .5, v => v.toFixed(1) + ' m/s', 'Slowest impact that can break it. Resting contact never does.'],
  ['Toughness', 'tough', 0, 100, 1, v => (v < 10 ? v.toFixed(1) : Math.round(v)) + ' kJ/m²', 'Energy per m² of crack. Higher: fewer, bigger pieces.', true],
  ['Crack spread', 'spread', 0, 1, .05, v => v.toFixed(2), 'Low: local crumbling. High: long cracks through the chunk.']
];
const GROWS = [
  ['Max damage radius', 'radius', .5, 8, .25, v => v.toFixed(2) + ' m'],
  ['Energy loss', 'loss', 0, .9, .05, v => Math.round(v * 100) + '%'],
  ['Min fragment size', 'minFrag', 1, 30, 1, v => v + ' voxels'],
  ['Max fractures per frame', 'perFrame', 1, 40, 1, v => String(v)]
];
// the toughness slider is logarithmic: 0..100 -> 0.5..1000 kJ/m2
const logTo = s => .5 * Math.pow(2000, s / 100), logFrom = v => 100 * Math.log(v / .5) / Math.log(2000);
const sendFracture = () => { sim.postMessage({ type: 'set', fracture: state.fracture, elastic: state.fracture.elastic }); snap(); };
const fInputs = [];
function slider(parent, get, set, min, max, step, show, title, log) {
  const l = document.createElement('label'); l.className = 'sl'; if (title) l.title = title;
  const i = document.createElement('input'); i.type = 'range'; i.min = min; i.max = max; i.step = log ? 1 : step;
  const o = document.createElement('output');
  const sync = () => { const v = get(); i.value = log ? logFrom(v) : v; o.textContent = show(v); };
  i.addEventListener('input', () => { set(log ? +logTo(+i.value).toPrecision(2) : +i.value); o.textContent = show(get()); sendFracture(); });
  l.append(i, o); parent.append(l); fInputs.push(sync); sync();
  return i;
}
{
  const g = $('fmat');
  g.append(document.createElement('span'));
  for (const k of ['Concrete', 'Wood', 'Steel']) { const b = document.createElement('b'); b.textContent = k; g.append(b); }
  for (const [name, key, min, max, step, show, title, log] of MATROWS) {
    const s = document.createElement('span'); s.textContent = name; s.title = title; g.append(s);
    for (const m of ['concrete', 'wood', 'steel'])
      slider(g, () => state.fracture[m][key], v => { state.fracture[m][key] = v; }, min, max, step, show, title, log).setAttribute('aria-label', `${name}, ${m}`);
  }
  const h = $('fglob');
  for (const [name, key, min, max, step, show] of GROWS) {
    const s = document.createElement('span'); s.textContent = name; h.append(s);
    slider(h, () => state.fracture[key], v => { state.fracture[key] = v; }, min, max, step, show).setAttribute('aria-label', name);
  }
  // elasticity: stiffness of the connections (1 = the real material, logarithmic down to 1/10,000) and bounce
  const e = $('felas'), el = () => state.fracture.elastic;
  const stiffShow = s => { const v = Math.pow(10, (s - 100) / 25); return v >= .999 ? '×1 (real material)' : '×' + v.toPrecision(1); };
  let s = document.createElement('span'); s.textContent = 'Stiffness'; s.title = 'Spring stiffness of the connections between pieces. 1 = the real material; lower it to see members flex, sway and vibrate.'; e.append(s);
  slider(e, () => Math.round(100 + 25 * Math.log10(el().stiff)), v => { el().stiff = +Math.pow(10, (v - 100) / 25).toPrecision(2); }, 0, 100, 1, stiffShow).setAttribute('aria-label', 'Stiffness');
  s = document.createElement('span'); s.textContent = 'Bounce'; s.title = 'Scales every material\'s coefficient of restitution (concrete 0.15, brick 0.1, timber 0.35, steel 0.45, ground 0.25).'; e.append(s);
  slider(e, () => el().bounce, v => { el().bounce = v; }, 0, 3, .1, v => '×' + v.toFixed(1)).setAttribute('aria-label', 'Bounce');
}
const setPanel = v => { state.panel = v; $('fpanel').style.display = v ? 'block' : 'none'; $('fbtn').classList.toggle('on', v); snap(); };
// debug view: contact points, impacts with their impulse, broken bonds and connections (drawn over the scene)
const dbgCv = $('dbg'), dctx = dbgCv.getContext('2d');
let debugOn = false, dContacts = new Float32Array(0);
const dHits = [], dBonds = [];
const setDebug = v => {
  debugOn = v; $('fdbg').classList.toggle('on', v);
  sim.postMessage({ type: 'set', fracture: { debug: v } });
  if (!v) { dHits.length = dBonds.length = 0; dContacts = new Float32Array(0); }
};
$('fbtn').addEventListener('click', () => setPanel(!state.panel));
$('fdbg').addEventListener('click', () => setDebug(!debugOn));
$('fdef').addEventListener('click', () => { state.fracture = clone(FDEF); for (const s of fInputs) s(); sendFracture(); });
const pv = new V3();
let fronts = [], frontT = 0, overlayDirty = false;
const ENC = { kin: '#ffb347', el: '#6fd3ff', pl: '#c58cff', fr: '#ff6a4d', heat: '#8a8f98' };
function showEnergy(e) {
  const tot = e.kin + e.el + e.pl + e.fr + e.heat, bar = $('enbar');
  if (!bar) return;
  const J = v => v < 1e3 ? Math.round(v) + ' J' : v < 1e6 ? fmt(v / 1e3, 1) + ' kJ' : fmt(v / 1e6, 2) + ' MJ';
  bar.innerHTML = tot > 1 ? Object.keys(ENC).map(k => `<i style="width:${100 * e[k] / tot}%;background:${ENC[k]}"></i>`).join('') : '';
  $('en-in').textContent = `${J(e.blast)} explosive · ${J(e.gravity)} gravity` + (e.weapons ? ` · ${J(e.weapons)} weapons` : '');
  for (const k of Object.keys(ENC)) $('en-' + k).textContent = J(e[k]) + (tot > 1 ? ` · ${Math.round(100 * e[k] / tot)}%` : '');
  // energy balance: more accounted for than put in means the simulation created energy somewhere
  const inp = e.blast + e.gravity + (e.weapons || 0), bal = $('en-bal');
  if (bal) {
    const now = e.excess || 0, worst = e.worst || 0, bad = worst > .02 * inp && worst > 1e3;
    bal.textContent = worst < 1 ? 'balanced' : `${J(now)} over now · worst ${J(worst)}` + (inp > 1 ? ` (${(100 * worst / inp).toFixed(worst < .01 * inp ? 2 : 0)}% of input)` : '');
    bal.style.color = bad ? '#ff6a4d' : '';
  }
}
// the shock front: the 1 m air cells it reached in the last moments, coloured by overpressure (white
// over 100 kPa, orange to red below), so it shows going round walls, in through windows and along floors
const frontBatches = [], roomLabels = [];
function drawFronts(w, h, proj) {
  const now = performance.now();
  while (frontBatches.length && now - frontBatches[0][1] > 260) frontBatches.shift();
  for (const [pts, t] of state.view === 'shock' ? [] : frontBatches) {
    const a = 1 - (now - t) / 260;
    for (let i = 0; i < pts.length; i += 4) {
      const p = proj(pts[i], pts[i + 1], pts[i + 2]); if (!p) continue;
      const ps = pts[i + 3], k = Math.min(1, Math.log10(1 + ps) / 2);
      dctx.globalAlpha = a * (.35 + .6 * k);
      dctx.fillStyle = `rgb(255,${Math.round(90 + 165 * k)},${Math.round(40 + 215 * k * k)})`;
      const r = 1.5 + 2.5 * k; dctx.fillRect(p[0] - r / 2, p[1] - r / 2, r, r);
    }
  }
  dctx.globalAlpha = 1; dctx.font = '12px "Chakra Petch", sans-serif';
  for (let i = roomLabels.length - 1; i >= 0; i--) {
    const L = roomLabels[i], age = (now - L.t) / 3500; if (age > 1) { roomLabels.splice(i, 1); continue; }
    const p = proj(L.x, L.y + 1, L.z); if (!p) continue;
    dctx.globalAlpha = 1 - age * age; dctx.fillStyle = '#ffd38a';
    dctx.fillText(`room gas ${L.P < 1000 ? Math.round(L.P) + ' kPa' : fmt(L.P / 1000, 2) + ' MPa'} · ${fmt(L.V)} m³`, p[0] + 8, p[1]);
  }
  dctx.globalAlpha = 1;
  fronts = frontBatches.length || roomLabels.length ? [1] : [];
}
// the air pressure slice: a grid of 1 m cells in a plane, coloured by the live pressure
const SL_STOPS = [[0, 15, 10, 46], [.25, 102, 20, 133], [.5, 217, 51, 64], [.75, 250, 153, 20], [1, 255, 250, 204]];
function slColour(p) {
  if (p < 0) { const a = Math.min(1, -p / 30); return [`rgb(60,120,255)`, .15 + .6 * a]; }
  const t = Math.max(0, Math.min(1, (Math.log10(Math.max(p, .5)) + .3) / 3.3));
  let i = 0; while (i < 3 && t > SL_STOPS[i + 1][0]) i++;
  const A_ = SL_STOPS[i], B_ = SL_STOPS[i + 1], f = (t - A_[0]) / (B_[0] - A_[0]);
  return [`rgb(${Math.round(A_[1] + (B_[1] - A_[1]) * f)},${Math.round(A_[2] + (B_[2] - A_[2]) * f)},${Math.round(A_[3] + (B_[3] - A_[3]) * f)})`, Math.min(.85, .25 + .6 * t)];
}
let slPts = null;
function drawSlice(w, h, proj) {
  if (!slice) return;
  const { o, k, nx, ny, d } = slice, P = slPts && slPts.length === (nx + 1) * (ny + 1) * 2 ? slPts : (slPts = new Float32Array((nx + 1) * (ny + 1) * 2));
  const ok = new Uint8Array((nx + 1) * (ny + 1));
  for (let j = 0; j <= ny; j++) for (let i = 0; i <= nx; i++) {
    const x = i - nx / 2, q = o === 'h' ? proj(x, k + .5, j - ny / 2) : proj(x, j, k - 32 + .5), n = i + (nx + 1) * j;
    if (q) { P[n * 2] = q[0]; P[n * 2 + 1] = q[1]; ok[n] = 1; }
  }
  for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
    const p = d[i + nx * j]; if (!(p > .3 || p < -.5)) continue;
    const a = i + (nx + 1) * j, b = a + 1, c = a + nx + 2, e = a + nx + 1;
    if (!ok[a] || !ok[b] || !ok[c] || !ok[e]) continue;
    const [fill, al] = slColour(p);
    dctx.globalAlpha = al; dctx.fillStyle = fill;
    dctx.beginPath(); dctx.moveTo(P[a * 2], P[a * 2 + 1]); dctx.lineTo(P[b * 2], P[b * 2 + 1]); dctx.lineTo(P[c * 2], P[c * 2 + 1]); dctx.lineTo(P[e * 2], P[e * 2 + 1]); dctx.closePath(); dctx.fill();
  }
  // the outline of the plane and the walls it cuts
  dctx.globalAlpha = .5; dctx.strokeStyle = '#9fd4ff'; dctx.lineWidth = 1;
  const corner = n => [P[n * 2], P[n * 2 + 1]], c0 = 0, c1 = nx, c2 = (nx + 1) * ny + nx, c3 = (nx + 1) * ny;
  if (ok[c0] && ok[c1] && ok[c2] && ok[c3]) { dctx.beginPath(); dctx.moveTo(...corner(c0)); dctx.lineTo(...corner(c1)); dctx.lineTo(...corner(c2)); dctx.lineTo(...corner(c3)); dctx.closePath(); dctx.stroke(); }
  dctx.fillStyle = 'rgba(200,220,240,.35)';
  for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
    if (!Number.isNaN(d[i + nx * j])) continue;
    const a = i + (nx + 1) * j; if (!ok[a]) continue;
    dctx.fillRect(P[a * 2] - 1, P[a * 2 + 1] - 1, 2, 2);
  }
  dctx.globalAlpha = 1;
}
function drawOverlay(now) {
  if (!debugOn && !fronts.length && !slice && !chargesNow) { if (overlayDirty) { dctx.setTransform(1, 0, 0, 1, 0, 0); dctx.clearRect(0, 0, dbgCv.width, dbgCv.height); overlayDirty = false; } return; }
  overlayDirty = true;
  drawDebug(now);
}
function drawDebug(now) {
  const w = dbgCv.clientWidth, h = dbgCv.clientHeight, dpr = Math.min(devicePixelRatio, 2);
  if (dbgCv.width !== Math.round(w * dpr) || dbgCv.height !== Math.round(h * dpr)) { dbgCv.width = Math.round(w * dpr); dbgCv.height = Math.round(h * dpr); }
  dctx.setTransform(dpr, 0, 0, dpr, 0, 0); dctx.clearRect(0, 0, w, h);
  const proj = (x, y, z) => { pv.set(x, y, z).project(camera); return pv.z > 1 ? null : [(pv.x + 1) / 2 * w, (1 - pv.y) / 2 * h]; };
  drawSlice(w, h, proj);
  drawFronts(w, h, proj);
  drawCharges(w, h, proj, now);
  if (!debugOn) return;
  dctx.fillStyle = 'rgba(160,175,175,.7)';
  for (let i = 0; i < dContacts.length; i += 3) { const p = proj(dContacts[i], dContacts[i + 1], dContacts[i + 2]); if (p) dctx.fillRect(p[0] - 1, p[1] - 1, 2, 2); }
  for (let i = dBonds.length - 1; i >= 0; i--) {
    const [x, y, z, ax, t] = dBonds[i], age = (now - t) / 4000;
    if (age > 1) { dBonds.splice(i, 1); continue; }
    dctx.globalAlpha = 1 - age;
    if (ax < 0) { const p = proj(x, y, z); if (!p) continue; dctx.fillStyle = ax === -2 ? '#f6f' : '#fff'; dctx.fillRect(p[0] - 4, p[1] - 4, 8, 8); continue; }
    const d = [0, 0, 0]; d[ax] = .3;
    const p = proj(x - d[0], y - d[1], z - d[2]), q = proj(x + d[0], y + d[1], z + d[2]); if (!p || !q) continue;
    dctx.strokeStyle = '#ff7a2a'; dctx.lineWidth = 2; dctx.beginPath(); dctx.moveTo(p[0], p[1]); dctx.lineTo(q[0], q[1]); dctx.stroke();
  }
  dctx.font = '11px "Chakra Petch", sans-serif'; dctx.lineWidth = 1.5;
  const labels = [];
  for (let i = dHits.length - 1; i >= 0; i--) {
    const [x, y, z, J, vn, st, t] = dHits[i], age = (now - t) / 1500;
    if (age > 1) { dHits.splice(i, 1); continue; }
    const p = proj(x, y, z); if (!p) continue;
    dctx.globalAlpha = 1 - age; dctx.strokeStyle = ['#8cf', '#fd5', '#f44'][st];
    dctx.beginPath(); dctx.arc(p[0], p[1], 3 + 2 * Math.log10(1 + J / 1e3), 0, 7); dctx.stroke();
    labels.push([J, vn, p, st, age]);
  }
  labels.sort((p, q) => q[0] - p[0]);
  for (const [J, vn, p, st, age] of labels.slice(0, 12)) {
    dctx.globalAlpha = 1 - age; dctx.fillStyle = ['#bde', '#fd5', '#f88'][st];
    dctx.fillText(`${J < 1e3 ? Math.round(J) + ' N·s' : fmt(J / 1e3, 1) + ' kN·s'} · ${fmt(vn, 1)} m/s`, p[0] + 7, p[1] - 5);
  }
  dctx.globalAlpha = 1;
}

addEventListener('keydown', e => {
  if (e.target.tagName === 'SELECT' || e.target.tagName === 'INPUT') return;
  const k = e.key.toLowerCase();
  if (k === 'c') { rec.on ? stopRec() : startRec(); return; }
  if (k === 'p') { rp.on ? rpToggle() : enterReplay(); return; }
  if (k === 'escape' && rp.on) { exitReplay(); return; }
  if (rp.on && k !== 'v' && k !== 'f') return;           // while replaying only the view can change
  if (k === 'enter') { e.preventDefault(); fireCharges(); return; }
  if (k === '1') setTool('charge'); else if (k === '2') setTool('cut'); else if (k === '3') setTool('inspect'); else if (k === '4') setTool('place');
  else if (k === 'z' && !e.ctrlKey && !e.metaKey) sim.postMessage({ type: 'unplace' }); else if (k === 'x') sim.postMessage({ type: 'clearCharges' });
  else if (k === 'r') reset(); else if (k === 'v') setView(VKEYS[(VKEYS.indexOf(state.view || 'normal') + 1) % VKEYS.length]); else if (k === 'd') setDef(!defView);
  else if (k === ' ') { e.preventDefault(); setSlow(!state.slow); }
  else if (k === 'f') setPanel(!state.panel); else if (k === 'g') setDebug(!debugOn);
});
function reset(first) {
  if (rp.on) exitReplay();
  const p = PRESETS[state.preset];
  $('info').textContent = p.info;
  np = 0; inspCell = -1; dHits.length = dBonds.length = 0;
  for (const f of fxs) { world.remove(f.m); f.m.material.dispose(); } fxs.length = 0;
  if (first) sim.postMessage({ type: 'start', preset: state.preset, lf: state.lf / 100, stress: state.view === 'stress', view: state.view || 'normal', slowF: slowOf(state.slowv ?? 20), slice: { o: state.sliceO || 'h', k: state.sliceK ?? 1 }, slow: state.slow, def: defView });
  else sim.postMessage({ type: 'reset', preset: state.preset });
}

/* ---------------- loop: drawing only ---------------- */
function resize() { const w = innerWidth, h = innerHeight; renderer?.setSize(w, h, false); soft?.setSize(w, h); dustMat.uniforms.vh.value = h * (renderer ? renderer.getPixelRatio() : 1); camera.aspect = w / h; camera.updateProjectionMatrix(); }
const ro = new ResizeObserver(resize); ro.observe(document.body);
const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
let last = performance.now(), fpsT = 0, frames = 0;
function frame(now) {
  const real = Math.min(.05, (now - last) / 1000); last = now;
  const tsc = rp.on ? rp.playing ? Math.min(1, rp.rate) : 0 : state.slow ? slowOf(state.slowv ?? 20) : 1;
  if (rp.on) replayStep(real);
  stepParticles(real * tsc);
  if (ns && (state.view !== 'shock' || performance.now() - shockT > 300)) { ns = 0; shockGeo.setDrawRange(0, 0); }
  for (let k = fxs.length - 1; k >= 0; k--) {
    const f = fxs[k]; f.t += real * Math.max(tsc, .05); const a = f.t / f.life;
    if (a >= 1) { world.remove(f.m); f.m.material.dispose(); fxs.splice(k, 1); continue; }
    if (!f.beam) f.m.scale.setScalar(f.R * (.3 + .8 * Math.sqrt(a)));
    f.m.material.opacity = .9 * (1 - a);
  }
  flash.intensity *= Math.exp(-real * Math.max(tsc, .05) * 9);
  shake *= Math.exp(-real * 6);
  const s = reduce ? 0 : shake * .4;
  world.position.set((Math.random() - .5) * s, (Math.random() - .5) * s, (Math.random() - .5) * s);
  if (fp.on) fpStep(real); else controls.update();
  drawOverlay(now);
  if (renderer) renderer.render(scene, camera);
  else soft.render({
    camera, world, meshes: [[vox, A], [dyn, A]], geoMeshes: [[debMesh, rockGeo]],
    dust: { n: np, pos: dPos.array, col: dCol.array, size: dSize.array, alpha: dAlpha.array },
    shock: { n: ns, pos: sPos.array, col: sCol.array, size: sSize.array, alpha: sAlpha.array },
    ground: [[-400, -400, 400, 400, 0, 0x6a6150], [-W * A / 2, -D * A / 2, W * A / 2, D * A / 2, .01, 0x7d7564]],
    glows: fxs.filter(f => !f.beam).map(f => ({ x: f.m.position.x, y: f.m.position.y, z: f.m.position.z, r: f.m.scale.x, a: f.m.material.opacity }))
  });
  if (fp.on) fpDraw(now);
  frames++; fpsT += real;
  if (fpsT > .5) {
    const sp = speed > .97 ? 'real time' : `${fmt(speed * 100)}% of real time`;
    $('h-fps').textContent = `${Math.round(frames / fpsT)} · physics ${fmt(physMs, 1)} ms · ${sp}`; frames = 0; fpsT = 0;
  }
  requestAnimationFrame(frame);
}

/* ---------------- first person: walk around and test the structure with weapons and tools ----------------
   The player is a 0.6 x 1.8 m box that walks on the ground and on the standing voxels (it steps up one voxel,
   0.5 m, by itself), with real gravity. Moving pieces and debris do not push the player. The weapons are
   simulated in the worker (sim.js: shoot, stepProjs, launchBlock): bullets and the hammer put their energy
   into the voxels they strike, grenades and rockets are blasts like the charges, the block launcher fires a
   real 1.5 t steel piece. The player moves in real time; slow motion slows the simulation, not you. */
const FPW = [
  { name: 'Rifle', note: '7.62 mm · 9.5 g at 850 m/s · 3.4 kJ', rate: .14, shoot: 'rifle', draw: 'rifle' },
  { name: 'Heavy MG', note: '12.7 mm · 42 g at 890 m/s · 17 kJ · hold to fire', rate: .1, auto: true, shoot: 'hmg', draw: 'hmg' },
  { name: 'Autocannon', note: '30 mm · 390 g at 1 km/s · 195 kJ · cracks what it hits', rate: .3, auto: true, shoot: 'cannon', draw: 'cannon' },
  { name: 'Sledgehammer', note: '5 kg head at 12 m/s · reach 2.6 m', rate: .65, shoot: 'hammer', draw: 'hammer' },
  { name: 'Grenade', note: '0.25 kg TNT · 4 s fuse · bounces', rate: .7, toss: { kind: 'grenade', v: 17, kg: .25, fuse: 4 }, draw: 'grenade' },
  { name: 'Rocket', note: '1 kg TNT · goes off on impact', rate: 1.1, toss: { kind: 'rocket', v: 120, kg: 1, fuse: 8 }, draw: 'rocket' },
  { name: 'Steel block', note: '1 m steel block, 1.5 t at 25 m/s: a real piece', rate: 1.2, block: true, draw: 'block' },
  { name: 'C4', note: '', rate: .3, c4: true, draw: 'c4' },
  { name: 'Saw', note: 'cuts 6 m along the line of sight', rate: .5, saw: true, draw: 'saw' }
];
const fp = { on: false, x: 0, y: 0, z: 0, ey: 0, vx: 0, vy: 0, vz: 0, yaw: 0, pitch: 0, kick: 0, ground: false, fly: false, keys: new Set(), w: 0, cool: 0,
  held: false, look: false, recoil: 0, flash: 0, bob: 0, walk: 0, tracers: [], hits: [], proj: null, locked: false, lockOK: !!canvas.requestPointerLock, toast: '', toastT: 0 };
const PR = .3, PH = 1.8, EYE = 1.65;
const fpc = document.createElement('canvas'); fpc.id = 'fpc'; document.body.append(fpc);
const fctx = fpc.getContext('2d');
function boxHits(x, y, z) {                      // does the player's box at feet (x, y, z) overlap anything solid
  if (y < -1e-4) return true;
  const e = 1e-4;
  const i0 = Math.floor((x - PR + e) / A + W / 2), i1 = Math.floor((x + PR - e) / A + W / 2);
  const j0 = Math.max(0, Math.floor((y + e) / A)), j1 = Math.floor((y + PH - e) / A);
  const k0 = Math.floor((z - PR + e) / A + D / 2), k1 = Math.floor((z + PR - e) / A + D / 2);
  for (let k = k0; k <= k1; k++) for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) if (inb(i, j, k) && mat[I(i, j, k)]) return true;
  return false;
}
function moveAxis(ax, d) {
  const n = Math.max(1, Math.ceil(Math.abs(d) / .2)), s = d / n;
  for (let q = 0; q < n; q++) {
    const nx = fp.x + (ax === 0 ? s : 0), ny = fp.y + (ax === 1 ? s : 0), nz = fp.z + (ax === 2 ? s : 0);
    if (!boxHits(nx, ny, nz)) { fp.x = nx; fp.y = ny; fp.z = nz; continue; }
    if (ax !== 1 && (fp.ground || fp.fly)) {     // a step: up to one voxel
      let up = 0; for (const u of [.26, A + .01]) if (!boxHits(nx, fp.y + u, nz)) { up = u; break; }
      if (up) { fp.x = nx; fp.y += up; fp.z = nz; continue; }
    }
    // blocked: close in on the contact (halving the step), so the player stands on the floor, not above it
    for (let hs = s / 2; Math.abs(hs) > .002; hs /= 2) {
      const tx = fp.x + (ax === 0 ? hs : 0), ty = fp.y + (ax === 1 ? hs : 0), tz = fp.z + (ax === 2 ? hs : 0);
      if (!boxHits(tx, ty, tz)) { fp.x = tx; fp.y = ty; fp.z = tz; }
    }
    if (ax === 1) fp.vy = 0; else if (ax === 0) fp.vx = 0; else fp.vz = 0;
    return;
  }
}
function unstick() { let k = 0; while (boxHits(fp.x, fp.y, fp.z) && k++ < 200) fp.y += A; }
const fpFwd = () => new V3(-Math.sin(fp.yaw) * Math.cos(fp.pitch), Math.sin(fp.pitch), -Math.cos(fp.yaw) * Math.cos(fp.pitch));
const fpEye = () => new V3(fp.x, fp.ey + EYE, fp.z);
const fpLock = () => { try { const p = canvas.requestPointerLock(); if (p && p.catch) p.catch(() => {}); } catch (e) { /* refused: pointerlockerror says so */ } };
function fpEnter() {
  if (rp.on) exitReplay();
  // stand at the edge of the site, on the side the camera was looking from, facing the building
  const t = controls.target, dx = camera.position.x - t.x, dz = camera.position.z - t.z, l = Math.hypot(dx, dz) || 1;
  const R = Math.max(W, D) * A / 2 + 3;
  fp.x = dx / l * R; fp.z = dz / l * R; fp.y = 0; unstick(); fp.ey = fp.y;
  fp.yaw = Math.atan2(dx, dz); fp.pitch = .12; fp.vx = fp.vy = fp.vz = 0; fp.fly = false;
  fp.on = true; document.body.classList.add('fp'); controls.enabled = false; aim.visible = false;
  camera.fov = 72; camera.updateProjectionMatrix();
  if (fp.lockOK) fpLock();
}
function fpExit() {
  fp.on = false; fp.keys.clear(); fp.held = false; document.body.classList.remove('fp');
  if (document.pointerLockElement) document.exitPointerLock();
  camera.fov = 50; camera.updateProjectionMatrix();
  const f = fpFwd(), e = fpEye();
  controls.target.set(e.x + f.x * 15, Math.max(1, e.y + f.y * 15), e.z + f.z * 15); controls.enabled = true; controls.update();
  fctx.clearRect(0, 0, fpc.width, fpc.height);
}
function fpToast(s) { fp.toast = s; fp.toastT = performance.now(); }
function fpFire() {
  const w = FPW[fp.w], f = fpFwd(), e = fpEye(), r = new V3(Math.cos(fp.yaw), 0, -Math.sin(fp.yaw));
  if (rp.on) { fpToast('Replaying: leave the replay (Esc) to use weapons'); return; }
  fp.cool = w.rate; fp.recoil = 1;
  if (w.shoot) {
    sim.postMessage({ type: 'shoot', o: arr(e), dir: arr(f), w: w.shoot });
    fp.kick += w.shoot === 'cannon' ? .03 : w.shoot === 'hmg' ? .012 : w.shoot === 'rifle' ? .008 : 0;
    if (w.shoot !== 'hammer') { fp.flash = 1; shake = Math.max(shake, w.shoot === 'cannon' ? .12 : .03); }
  } else if (w.toss) {
    const o = e.clone().addScaledVector(f, .6).addScaledVector(r, .25), up = w.toss.kind === 'grenade' ? 2.5 : 0;
    sim.postMessage({ type: 'throw', kind: w.toss.kind, o: arr(o), v: [f.x * w.toss.v + fp.vx, f.y * w.toss.v + up + fp.vy, f.z * w.toss.v + fp.vz], kg: w.toss.kg, fuse: w.toss.fuse });
    if (w.toss.kind === 'rocket') { fp.flash = 1; shake = Math.max(shake, .1); }
  } else if (w.block) {
    const o = e.clone().addScaledVector(f, 2.2);
    if (o.y < .6 || boxHits(o.x, o.y - .6, o.z)) { fpToast('No room in front of you for the block'); return; }
    sim.postMessage({ type: 'block', o: arr(o), v: [f.x * 25 + fp.vx, f.y * 25 + fp.vy, f.z * 25 + fp.vz] });
    shake = Math.max(shake, .15);
  } else if (w.c4) sim.postMessage({ type: 'place', o: arr(e), dir: arr(f), kg: kgOf(state.kg) });
  else if (w.saw) sim.postMessage({ type: 'cut', o: arr(e), dir: arr(f) });
}
function fpTracer(f) { const m = fpMuzzle(); if (m) fp.tracers.push({ a: m, b: new V3(...f.to), t: performance.now() }); }
function fpHit(f) { fp.hits.push({ p: new V3(f.x, f.y, f.z), t: performance.now(), big: f.w === 'cannon' }); if (fp.hits.length > 60) fp.hits.shift(); }
function fpMuzzle() {                            // world point of the muzzle, a little right of and below the eye
  const f = fpFwd(), r = new V3(Math.cos(fp.yaw), 0, -Math.sin(fp.yaw));
  return fpEye().addScaledVector(f, .7).addScaledVector(r, .22).add(new V3(0, -.2, 0));
}
function fpStep(dt) {
  const k = fp.keys;
  if (k.has('ArrowLeft')) fp.yaw += 2 * dt; if (k.has('ArrowRight')) fp.yaw -= 2 * dt;
  if (k.has('ArrowUp')) fp.pitch += 1.5 * dt; if (k.has('ArrowDown')) fp.pitch -= 1.5 * dt;
  fp.pitch = Math.max(-1.53, Math.min(1.53, fp.pitch));
  const fw = (k.has('KeyW') ? 1 : 0) - (k.has('KeyS') ? 1 : 0), st = (k.has('KeyD') ? 1 : 0) - (k.has('KeyA') ? 1 : 0);
  const sy = Math.sin(fp.yaw), cy = Math.cos(fp.yaw), run = k.has('ShiftLeft') || k.has('ShiftRight');
  let wx = -sy * fw + cy * st, wz = -cy * fw - sy * st; const wl = Math.hypot(wx, wz); if (wl > 1) { wx /= wl; wz /= wl; }
  if (fp.fly) {
    const sp = run ? 22 : 9, up = (k.has('Space') || k.has('KeyE') ? 1 : 0) - (k.has('KeyQ') ? 1 : 0);
    const a = Math.min(1, dt * 8);
    fp.vx += (wx * sp - fp.vx) * a; fp.vz += (wz * sp - fp.vz) * a; fp.vy += (up * sp - fp.vy) * a;
  } else {
    const sp = run ? 8 : 4.5, a = Math.min(1, dt * (fp.ground ? 12 : 1.5));
    fp.vx += (wx * sp - fp.vx) * a; fp.vz += (wz * sp - fp.vz) * a;
    fp.vy -= 9.81 * dt;
    if (fp.ground && k.has('Space')) { fp.vy = 4.6; fp.ground = false; }
  }
  if (boxHits(fp.x, fp.y, fp.z)) unstick();       // the structure was rebuilt around you
  moveAxis(1, fp.vy * dt); moveAxis(0, fp.vx * dt); moveAxis(2, fp.vz * dt);
  fp.x = Math.max(-200, Math.min(200, fp.x)); fp.z = Math.max(-200, Math.min(200, fp.z));
  fp.ground = !fp.fly && boxHits(fp.x, fp.y - .03, fp.z);
  // the eye follows a step up smoothly
  fp.ey = fp.y > fp.ey && fp.y - fp.ey < .6 ? fp.ey + (fp.y - fp.ey) * Math.min(1, dt * 14) : fp.y;
  const hs = Math.hypot(fp.vx, fp.vz);
  if (fp.ground && hs > .5) fp.walk += dt * hs * 1.9; fp.bob += (Math.min(1, hs / 5) * (fp.ground ? 1 : 0) - fp.bob) * Math.min(1, dt * 8);
  fp.kick *= Math.exp(-dt * 7); fp.recoil *= Math.exp(-dt * 12); fp.flash = Math.max(0, fp.flash - dt * 20);
  fp.cool -= dt;
  if (fp.held && fp.cool <= 0 && FPW[fp.w].auto) fpFire();
  camera.position.set(fp.x, fp.ey + EYE + Math.sin(fp.walk * 2) * .035 * fp.bob, fp.z);
  camera.rotation.set(fp.pitch + fp.kick, fp.yaw, 0, 'YXZ');
}
// HUD: crosshair, weapon, hotbar, tracers, projectiles (on a 2D canvas over the 3D view)
const prj = new V3();
function toScreen(p, w, h) {
  prj.copy(p).applyMatrix4(camera.matrixWorldInverse); if (prj.z > -.05) return null;
  const d = -prj.z; prj.applyMatrix4(camera.projectionMatrix);
  return [(prj.x * .5 + .5) * w, (.5 - prj.y * .5) * h, d];
}
function fpDraw(now) {
  const dpr = Math.min(2, devicePixelRatio || 1), w = innerWidth, h = innerHeight;
  if (fpc.width !== Math.round(w * dpr) || fpc.height !== Math.round(h * dpr)) { fpc.width = Math.round(w * dpr); fpc.height = Math.round(h * dpr); }
  const c = fctx; c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, w, h);
  camera.updateMatrixWorld();
  // tracers
  c.lineCap = 'round';
  for (let i = fp.tracers.length - 1; i >= 0; i--) {
    const t = fp.tracers[i], a = 1 - (now - t.t) / 90; if (a <= 0) { fp.tracers.splice(i, 1); continue; }
    const p = toScreen(t.a, w, h), q = toScreen(t.b, w, h); if (!p || !q) continue;
    c.strokeStyle = `rgba(255,220,140,${(.8 * a).toFixed(2)})`; c.lineWidth = 2; c.beginPath(); c.moveTo(p[0], p[1]); c.lineTo(q[0], q[1]); c.stroke();
  }
  // hits: a short flash where a round struck
  for (let i = fp.hits.length - 1; i >= 0; i--) {
    const t = fp.hits[i], a = 1 - (now - t.t) / (t.big ? 220 : 120); if (a <= 0) { fp.hits.splice(i, 1); continue; }
    const p = toScreen(t.p, w, h); if (!p) continue;
    const r = Math.max(2, (t.big ? 1.2 : .35) * h / p[2] * (1.2 - a * .4));
    const g = c.createRadialGradient(p[0], p[1], 0, p[0], p[1], r);
    g.addColorStop(0, `rgba(255,240,200,${a})`); g.addColorStop(1, 'rgba(255,140,40,0)');
    c.fillStyle = g; c.beginPath(); c.arc(p[0], p[1], r, 0, 6.29); c.fill();
  }
  // grenades and rockets in flight
  const P = fp.proj;
  if (P) for (let i = 0; i < P.length; i += 5) {
    const p = toScreen(new V3(P[i], P[i + 1], P[i + 2]), w, h); if (!p) continue;
    const r = Math.max(2, .09 * h / p[2]);
    if (P[i + 3]) { const g = c.createRadialGradient(p[0], p[1], 0, p[0], p[1], r * 4); g.addColorStop(0, 'rgba(255,240,190,1)'); g.addColorStop(1, 'rgba(255,120,30,0)'); c.fillStyle = g; c.beginPath(); c.arc(p[0], p[1], r * 4, 0, 6.29); c.fill(); }
    else { c.fillStyle = '#3d4a2c'; c.beginPath(); c.arc(p[0], p[1], r, 0, 6.29); c.fill(); if (now % 400 < 200) { c.fillStyle = '#ff4030'; c.beginPath(); c.arc(p[0], p[1] - r, Math.max(1.5, r * .35), 0, 6.29); c.fill(); } }
  }
  // crosshair
  const cxs = w / 2, cys = h / 2, gap = 5 + fp.recoil * 10;
  c.strokeStyle = 'rgba(255,255,255,.9)'; c.lineWidth = 2; c.shadowColor = 'rgba(0,0,0,.7)'; c.shadowBlur = 3;
  c.beginPath(); c.moveTo(cxs - gap - 8, cys); c.lineTo(cxs - gap, cys); c.moveTo(cxs + gap, cys); c.lineTo(cxs + gap + 8, cys);
  c.moveTo(cxs, cys - gap - 8); c.lineTo(cxs, cys - gap); c.moveTo(cxs, cys + gap); c.lineTo(cxs, cys + gap + 8); c.stroke();
  c.fillStyle = '#fff'; c.fillRect(cxs - 1, cys - 1, 2, 2); c.shadowBlur = 0;
  drawWeapon(c, w, h, now);
  // hotbar
  const n = FPW.length, bw = Math.min(104, (w - 40) / n), x0 = w / 2 - bw * n / 2, y0 = h - 58;
  const hf = `600 ${bw < 92 ? 10 : 12}px "Chakra Petch", sans-serif`;
  c.font = hf; c.textBaseline = 'middle'; c.textAlign = 'center';
  FPW.forEach((q, i) => {
    const on = i === fp.w;
    c.fillStyle = on ? 'rgba(255,90,54,.85)' : 'rgba(16,20,34,.72)'; c.fillRect(x0 + i * bw + 2, y0, bw - 4, 40);
    c.fillStyle = on ? '#fff' : 'rgba(244,239,230,.8)'; c.fillText(q.name, x0 + i * bw + bw / 2, y0 + 25);
    c.font = '500 10px "Chakra Petch", sans-serif'; c.fillStyle = 'rgba(244,239,230,.55)'; c.fillText(String(i + 1), x0 + i * bw + bw / 2, y0 + 9); c.font = hf;
  });
  const cur = FPW[fp.w], note = cur.c4 ? `${$('kgv').textContent} TNT ([ ] to change) · click to fix a charge · right-click or Enter: fire ${nArmed}` : cur.note;
  c.font = '500 13px "Chakra Petch", sans-serif'; c.fillStyle = 'rgba(244,239,230,.92)'; c.shadowColor = 'rgba(0,0,0,.8)'; c.shadowBlur = 4;
  c.fillText(note, w / 2, y0 - 14);
  // status and help
  c.textAlign = 'left'; c.font = '500 12px "Chakra Petch", sans-serif';
  const sp = speed > .97 ? 'real time' : `${fmt(speed * 100)}% of real time`;
  c.fillText(`${state.slow ? 'SLOW MOTION ' + $('slowv').textContent + ' · ' : ''}${fp.fly ? 'FLYING · ' : ''}physics ${fmt(physMs, 1)} ms · ${sp} · ${fmt(total)} voxels standing`, 14, 18);
  c.fillStyle = 'rgba(244,239,230,.7)';
  c.fillText(`WASD move · Shift run · Space jump${fp.fly ? '/up · Q down' : ''} · N fly · 1–9 or wheel: weapon · T slow motion · R rebuild · B leave`, 14, 36);
  if (fp.toast && now - fp.toastT < 2500) { c.textAlign = 'center'; c.fillStyle = '#ffd27a'; c.fillText(fp.toast, w / 2, h / 2 + 46); }
  if (fp.lockOK && !fp.locked && !fp.look) {
    c.textAlign = 'center'; c.fillStyle = 'rgba(16,20,34,.75)'; c.fillRect(w / 2 - 170, h / 2 - 70, 340, 44);
    c.fillStyle = '#fff'; c.font = '600 15px "Chakra Petch", sans-serif'; c.fillText('Click to look around · B to leave', w / 2, h / 2 - 48);
  }
  c.shadowBlur = 0;
}
// the weapon in hand, drawn bottom right (moves with walking, kicks back when it fires)
function drawWeapon(c, w, h, now) {
  const s = Math.min(w, h * 1.4) / 900, q = FPW[fp.w];
  const bx = w * .5 + 260 * s + Math.cos(fp.walk) * 7 * s * fp.bob, by = h - 70 * s + Math.abs(Math.sin(fp.walk)) * 6 * s * fp.bob + fp.recoil * 18 * s;
  c.save(); c.translate(bx, by); c.scale(s, s);
  const box = (x, y, ww, hh, col) => { c.fillStyle = col; c.fillRect(x, y, ww, hh); };
  const flash = (x, y, r) => { if (fp.flash <= 0) return; const g = c.createRadialGradient(x, y, 0, x, y, r); g.addColorStop(0, `rgba(255,245,200,${fp.flash})`); g.addColorStop(.4, `rgba(255,170,60,${fp.flash * .8})`); g.addColorStop(1, 'rgba(255,100,20,0)'); c.fillStyle = g; c.beginPath(); c.arc(x, y, r, 0, 6.29); c.fill(); };
  c.rotate(-.08);
  switch (q.draw) {
    case 'rifle': flash(-215, -122, 50); box(-210, -128, 150, 12, '#2a2c2e'); box(-80, -134, 190, 26, '#3a3d40'); box(10, -112, 26, 60, '#2e3134'); box(100, -128, 120, 34, '#6b4a2e'); box(-40, -150, 70, 14, '#1f2123'); break;
    case 'hmg': flash(-245, -126, 70); box(-240, -134, 190, 18, '#262829'); box(-90, -146, 220, 42, '#3b3f3a'); box(-20, -104, 60, 26, '#55603f'); box(130, -140, 80, 30, '#2e3132'); box(-60, -170, 50, 24, '#2b2d2e'); break;
    case 'cannon': flash(-260, -130, 110); box(-255, -142, 210, 28, '#2c2f33'); box(-60, -168, 250, 70, '#4a5045'); box(-20, -98, 80, 34, '#3a3d40'); box(-250, -148, 30, 40, '#1d1f21'); break;
    case 'hammer': {
      const a = fp.recoil * 1.3;                        // swing
      c.translate(60, 40); c.rotate(-a); box(-14, -260, 28, 280, '#7a5534'); box(-60, -300, 120, 62, '#4b4f55'); box(-60, -300, 120, 10, '#6a6f76'); break;
    }
    case 'grenade': c.fillStyle = '#e0b090'; c.beginPath(); c.ellipse(40, -40, 70, 55, -.3, 0, 6.29); c.fill();
      c.fillStyle = '#4a5a32'; c.beginPath(); c.arc(10, -100, 46, 0, 6.29); c.fill(); box(-6, -156, 34, 20, '#777'); box(20, -152, 40, 6, '#999'); break;
    case 'rocket': flash(-250, -140, 90); box(-240, -158, 360, 40, '#4f5a3a'); box(-270, -166, 40, 56, '#3a4230'); box(40, -118, 30, 70, '#2e3134'); box(-60, -186, 50, 30, '#222'); break;
    case 'block': box(-200, -170, 300, 70, '#30353b'); box(-230, -180, 70, 90, '#1f2327'); box(-100, -100, 40, 60, '#2e3134'); c.fillStyle = '#5c6670'; c.fillRect(-224, -168, 56, 66); break;
    case 'c4': box(-120, -120, 130, 70, '#d8cfa8'); box(-120, -98, 130, 10, '#6b6b6b'); box(-40, -140, 30, 24, '#222'); c.strokeStyle = '#c33'; c.lineWidth = 4; c.beginPath(); c.moveTo(-25, -140); c.quadraticCurveTo(40, -190, 80, -120); c.stroke();
      box(60, -130, 60, 110, '#2b2d2f'); box(74, -116, 32, 14, nArmed ? (now % 600 < 300 ? '#ff3b2f' : '#5a1410') : '#333'); break;
    case 'saw': {
      c.fillStyle = '#c8ccd2'; c.beginPath(); c.arc(-90, -130, 70, 0, 6.29); c.fill();
      c.strokeStyle = '#8a9098'; c.lineWidth = 3; const r0 = now / 40; for (let i = 0; i < 12; i++) { const a = r0 + i * .52; c.beginPath(); c.moveTo(-90 + Math.cos(a) * 20, -130 + Math.sin(a) * 20); c.lineTo(-90 + Math.cos(a) * 68, -130 + Math.sin(a) * 68); c.stroke(); }
      box(-40, -170, 190, 70, '#e0782a'); box(60, -110, 40, 80, '#2e3134'); break;
    }
  }
  c.restore();
}
function setWeapon(i) { fp.w = (i + FPW.length) % FPW.length; fp.held = false; fp.cool = Math.max(fp.cool, .15); }
// input: in first person these keys belong to walking and the weapons (captured before the other shortcuts)
const FPKEYS = new Set(['KeyW', 'KeyA', 'KeyS', 'KeyD', 'Space', 'ShiftLeft', 'ShiftRight', 'KeyQ', 'KeyE', 'ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown']);
addEventListener('keydown', e => {
  if (e.target.tagName === 'SELECT' || e.target.tagName === 'INPUT') return;
  if (e.code === 'KeyB' && !e.ctrlKey && !e.metaKey && !e.altKey) { e.stopImmediatePropagation(); fp.on ? fpExit() : fpEnter(); return; }
  if (!fp.on) return;
  const d = /^Digit([1-9])$/.exec(e.code);
  if (d) { setWeapon(+d[1] - 1); e.stopImmediatePropagation(); return; }
  if (FPKEYS.has(e.code)) { fp.keys.add(e.code); e.preventDefault(); e.stopImmediatePropagation(); return; }
  if (e.code === 'KeyN') { fp.fly = !fp.fly; fp.vy = 0; fpToast(fp.fly ? 'Flying: Space or E up, Q down, N to walk again' : 'Walking'); e.stopImmediatePropagation(); return; }
  if (e.code === 'KeyT') { setSlow(!state.slow); e.stopImmediatePropagation(); return; }
  if (e.code === 'BracketLeft' || e.code === 'BracketRight') { state.kg = Math.max(0, Math.min(100, state.kg + (e.code === 'BracketRight' ? 5 : -5))); $('kg').value = state.kg; showKg(); snap(); e.stopImmediatePropagation(); return; }
  if (e.code === 'Escape' && !rp.on) { e.stopImmediatePropagation(); if (!fp.locked) fpExit(); return; }
}, true);
addEventListener('keyup', e => { fp.keys.delete(e.code); }, true);
addEventListener('blur', () => { fp.keys.clear(); fp.held = false; fp.look = false; });
document.addEventListener('pointerlockchange', () => { fp.locked = document.pointerLockElement === canvas; if (!fp.locked) { fp.held = false; fp.keys.clear(); } });
document.addEventListener('pointerlockerror', () => { fp.lockOK = false; fpToast('Mouse capture is not allowed here: hold the right button and drag to look, or use the arrow keys'); });
document.addEventListener('mousemove', e => {
  if (!fp.on || !(fp.locked || fp.look)) return;
  const k = fp.locked ? .0022 : .005;
  fp.yaw -= e.movementX * k; fp.pitch = Math.max(-1.53, Math.min(1.53, fp.pitch - e.movementY * k));
});
document.addEventListener('mousedown', e => {
  if (!fp.on || (e.target.closest && e.target.closest('#rbar'))) return;
  e.preventDefault();
  if (e.button === 0) {
    if (fp.lockOK && !fp.locked) { fpLock(); return; }
    fp.held = true; if (fp.cool <= 0) { fpFire(); if (!FPW[fp.w].auto) fp.held = false; }
  } else if (e.button === 2) { if (FPW[fp.w].c4) fireCharges(); else if (!fp.locked) fp.look = true; }
});
document.addEventListener('mouseup', e => { if (e.button === 0) fp.held = false; if (e.button === 2) fp.look = false; });
document.addEventListener('contextmenu', e => { if (fp.on) e.preventDefault(); });
addEventListener('wheel', e => { if (!fp.on) return; e.preventDefault(); setWeapon(fp.w + (e.deltaY > 0 ? 1 : -1)); }, { passive: false });
$('fpbtn').addEventListener('click', () => fp.on ? fpExit() : fpEnter());

function snap() { window.claude?.hot?.snapshot?.(() => state); }
function start(d) {
  Object.assign(state, d || {});
  if (!PRESETS[state.preset]) state.preset = 'tower';
  state.kg = Math.min(100, Math.max(0, +state.kg || 45)); state.lf = Math.min(300, Math.max(100, +state.lf || 100));
  state.smoke = Math.min(100, Math.max(0, state.smoke ?? 100)); $('smoke').value = state.smoke; showSmoke();
  $('kg').value = state.kg; showKg(); $('lf').value = state.lf; $('lfv').textContent = (state.lf / 100).toFixed(2); $('preset').value = state.preset;
  setTool(['charge', 'cut', 'inspect', 'place'].includes(state.tool) ? state.tool : 'charge');
  $('delay').value = String(state.delay ?? 0);
  state.slowv = Math.min(100, Math.max(10, +state.slowv || 20)); showSlowF(); showSlice();
  setView(state.view || (state.stress ? 'stress' : 'normal'), true); setSlow(!!state.slow, true);
  const fd = state.fracture && typeof state.fracture === 'object' ? state.fracture : {};
  state.fracture = clone(FDEF);
  for (const k of Object.keys(FDEF)) if (typeof FDEF[k] === 'object') Object.assign(state.fracture[k], fd[k] || {}); else if (typeof fd[k] === 'number') state.fracture[k] = fd[k];
  for (const s of fInputs) s();
  setPanel(!!state.panel);
  resize(); reset(true);
  sendFracture();
  // hooks for automated checks
  window.__demo = {
    state, V3, sim, fp, get np() { return np; }, get total() { return total; },
    detonate: (p, kg) => sim.postMessage({ type: 'blast', p: arr(p), kg }),
    reset: () => reset(), probe: (resetVn, log) => new Promise(r => { probeRes = r; sim.postMessage({ type: 'probe', resetVn, log }); })
  };
  requestAnimationFrame(t => { last = t; frame(t); });
}
window.claude?.hot?.ready ? window.claude.hot.ready(start) : start(window.claude?.hot?.data ?? {});
}
