/* Debris: the fragments that break off when material is crushed, blasted, spalled or shattered.
   Every fragment is a small rigid body (about 0.1 to 0.3 m) with its own mass, position, velocity,
   orientation and spin. Fragments collide with the ground, with the standing structure (its voxels),
   with the moving structural pieces (their voxels, two-way: a fragment's momentum is passed to the
   piece it hits) and with each other, so they bounce, slide with Coulomb friction, roll, pile up and
   come to rest. Resting fragments sleep and are woken when what carries them moves or disappears.
   The weight of fragments resting on the structure is a load on it.
   Collision shape: a sphere of the fragment's mean radius (cheap and robust for many small bodies);
   the drawn shape is an irregular chunk or a thin glass shard of the same size. */
(function (root) {
  'use strict';
  const { A, W, H, D, MATS } = root.VOX;
  const G = 9.81, MAX = 8000, MU = .7;
  const f32 = () => new Float32Array(MAX);
  const X = f32(), Y = f32(), Z = f32(), VX = f32(), VY = f32(), VZ = f32();
  const QX = f32(), QY = f32(), QZ = f32(), QW = f32(), WX = f32(), WY = f32(), WZ = f32();
  const R = f32(), SX = f32(), SY = f32(), SZ = f32(), MS = f32(), STILL = f32(), COL = new Float32Array(MAX * 3);
  const EL = new Float32Array(MAX);                    // coefficient of restitution
  const opt = { bounce: 1 };
  const SLEEP = new Uint8Array(MAX), KIND = new Uint8Array(MAX), SUP = new Int32Array(MAX), BID = new Int32Array(MAX);
  const UID = new Int32Array(MAX);                     // stable id of each fragment (its index changes as others are removed)
  let n = 0, env = null, evict = 0, uidC = 0;
  const stats = { n: 0, awake: 0, ms: 0 };

  // ---------- create / remove ----------
  // kind 0: chunk of concrete, masonry or stone; 1: glass shard. s: half size (m)
  function spawn(x, y, z, vx, vy, vz, s, mat, r, g, b, kind) {
    if (n >= MAX) {                                     // full: recycle a fragment at rest
      let k = -1;
      for (let t = 0; t < 600; t++) { evict = (evict + 1) % n; if (SLEEP[evict]) { k = evict; break; } }
      if (k < 0) return -1;
      remove(k);
    }
    const i = n++;
    X[i] = x; Y[i] = y; Z[i] = z; VX[i] = vx; VY[i] = vy; VZ[i] = vz;
    // random orientation and tumble
    let qx = Math.random() - .5, qy = Math.random() - .5, qz = Math.random() - .5, qw = Math.random() - .5;
    const ql = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) || 1;
    QX[i] = qx / ql; QY[i] = qy / ql; QZ[i] = qz / ql; QW[i] = qw / ql;
    WX[i] = (Math.random() - .5) * 14; WY[i] = (Math.random() - .5) * 14; WZ[i] = (Math.random() - .5) * 14;
    KIND[i] = kind;
    if (kind === 1) { SX[i] = s; SY[i] = s * .1; SZ[i] = s * (.55 + .45 * Math.random()); R[i] = s * .45; }
    else { SX[i] = s; SY[i] = s * (.55 + .45 * Math.random()); SZ[i] = s * (.65 + .35 * Math.random()); R[i] = (SX[i] + SY[i] + SZ[i]) / 3 * .9; }
    const rho = kind === 1 ? 2500 : MATS[mat & 127].rho;
    MS[i] = rho * 8 * SX[i] * SY[i] * SZ[i] * .5;         // an irregular chunk fills about half its box
    EL[i] = kind === 1 ? .1 : (root.VOX.REST[mat & 127] ?? .15) + .05;
    COL[i * 3] = r; COL[i * 3 + 1] = g; COL[i * 3 + 2] = b;
    SLEEP[i] = 0; STILL[i] = 0; SUP[i] = -1; BID[i] = 0; UID[i] = ++uidC;
    return i;
  }
  function remove(i) {
    const j = --n; if (i === j) return;
    X[i] = X[j]; Y[i] = Y[j]; Z[i] = Z[j]; VX[i] = VX[j]; VY[i] = VY[j]; VZ[i] = VZ[j];
    QX[i] = QX[j]; QY[i] = QY[j]; QZ[i] = QZ[j]; QW[i] = QW[j]; WX[i] = WX[j]; WY[i] = WY[j]; WZ[i] = WZ[j];
    R[i] = R[j]; SX[i] = SX[j]; SY[i] = SY[j]; SZ[i] = SZ[j]; MS[i] = MS[j]; STILL[i] = STILL[j]; EL[i] = EL[j];
    COL[i * 3] = COL[j * 3]; COL[i * 3 + 1] = COL[j * 3 + 1]; COL[i * 3 + 2] = COL[j * 3 + 2];
    SLEEP[i] = SLEEP[j]; KIND[i] = KIND[j]; SUP[i] = SUP[j]; BID[i] = BID[j]; UID[i] = UID[j];
  }
  const wakeI = i => { SLEEP[i] = 0; STILL[i] = 0; };

  // ---------- spatial hash of fragments (0.5 m cells) ----------
  const HS = 1 << 15, head = new Int32Array(HS), next = new Int32Array(MAX);
  const hkey = (i, j, k) => ((i * 73856093) ^ (j * 19349663) ^ (k * 83492791)) & (HS - 1);
  const HC = .5;
  function buildHash() {
    head.fill(-1);
    for (let i = 0; i < n; i++) { const k = hkey(Math.floor(X[i] / HC), Math.floor(Y[i] / HC), Math.floor(Z[i] / HC)); next[i] = head[k]; head[k] = i; }
  }
  // ---------- moving pieces on 2 m cells ----------
  let bgrid = new Map(), byId = new Map();
  const bkey = (x, y, z) => (x + 512) + 1024 * ((y + 64) + 256 * (z + 512));
  function buildBodyGrid(bodies) {
    bgrid = new Map(); byId = new Map();
    for (const b of bodies) {
      byId.set(b.id, b);
      const a = b.aabb;
      for (let z = Math.floor(a[2] / 2); z <= Math.floor(a[5] / 2); z++) for (let y = Math.floor(a[1] / 2); y <= Math.floor(a[4] / 2); y++)
        for (let x = Math.floor(a[0] / 2); x <= Math.floor(a[3] / 2); x++) { const k = bkey(x, y, z); let l = bgrid.get(k); if (!l) bgrid.set(k, l = []); l.push(b); }
    }
  }

  // ---------- contact response ----------
  // push fragment i out along n by depth; the surface it touches moves with velocity (ux,uy,uz)
  // b: piece it touches (two-way momentum), cx..cz: contact point
  let h = 1 / 120;
  function respond(i, nx, ny, nz, depth, ux, uy, uz, sup, b, cx, cy, cz) {
    X[i] += nx * depth; Y[i] += ny * depth; Z[i] += nz * depth;
    const rvx = VX[i] - ux, rvy = VY[i] - uy, rvz = VZ[i] - uz;
    const vn = rvx * nx + rvy * ny + rvz * nz;
    if (vn < 0) {
      const e = vn < -1.5 ? Math.min(.9, EL[i] * opt.bounce / (1 - vn / 25)) : 0;
      const jn = -vn * (1 + e);                          // normal velocity change
      let tx = rvx - vn * nx, ty = rvy - vn * ny, tz = rvz - vn * nz;
      const vt = Math.sqrt(tx * tx + ty * ty + tz * tz);
      let dvx = jn * nx, dvy = jn * ny, dvz = jn * nz;
      if (vt > 1e-6) {
        // Coulomb: friction removes up to mu * (normal change + weight over the substep) of sliding speed
        const ft = Math.min(vt, MU * (jn + G * h * Math.max(0, ny)));
        tx /= vt; ty /= vt; tz /= vt;
        dvx -= ft * tx; dvy -= ft * ty; dvz -= ft * tz;
        // rolling: spin follows the sliding (n x v / r)
        const r = R[i], k = .35;
        WX[i] += k * ((ny * tz - nz * ty) * vt / r - WX[i]); WY[i] += k * ((nz * tx - nx * tz) * vt / r - WY[i]); WZ[i] += k * ((nx * ty - ny * tx) * vt / r - WZ[i]);
      }
      VX[i] += dvx; VY[i] += dvy; VZ[i] += dvz;
      if (b && !b.sleep) {
        // equal and opposite impulse on the piece
        const m = MS[i], px = -dvx * m, py = -dvy * m, pz = -dvz * m;
        b.vx += px * b.im; b.vy += py * b.im; b.vz += pz * b.im;
        const rx = cx - b.x, ry = cy - b.y, rz = cz - b.z, I = b.Iw;
        const ax = ry * pz - rz * py, ay = rz * px - rx * pz, az = rx * py - ry * px;
        b.wx += I[0] * ax + I[1] * ay + I[2] * az; b.wy += I[3] * ax + I[4] * ay + I[5] * az; b.wz += I[6] * ax + I[7] * ay + I[8] * az;
      }
      const sp = -vn;
      if (sp > 4 && env.chip) env.chip(i, sp, X[i], Y[i], Z[i]);
    }
    // spin dies out in contact
    WX[i] *= .97; WY[i] *= .97; WZ[i] *= .97;
    if (ny > .5) { SUP[i] = sup; BID[i] = b ? b.id : 0; }
  }

  function collideStatic(i) {
    const x = X[i], y = Y[i], z = Z[i], r = R[i];
    if (y < r) respond(i, 0, 1, 0, r - y, 0, 0, 0, -2, null, x, 0, z);
    const i0 = Math.floor((x - r) / A + W / 2), i1 = Math.floor((x + r) / A + W / 2);
    const j0 = Math.max(0, Math.floor((Y[i] - r) / A)), j1 = Math.floor((Y[i] + r) / A);
    const k0 = Math.floor((z - r) / A + D / 2), k1 = Math.floor((z + r) / A + D / 2);
    if (i1 < 0 || i0 >= W || j0 >= H || k1 < 0 || k0 >= D) return;
    for (let k = Math.max(0, k0); k <= Math.min(D - 1, k1); k++) for (let j = j0; j <= Math.min(H - 1, j1); j++) for (let ii = Math.max(0, i0); ii <= Math.min(W - 1, i1); ii++) {
      const c = ii + W * (j + H * k);
      if (env.solid(c) !== 1) continue;
      const bx0 = (ii - W / 2) * A, by0 = j * A, bz0 = (k - D / 2) * A;
      sphereBox(i, bx0 + A / 2, by0 + A / 2, bz0 + A / 2, c);
    }
  }
  // sphere i against an axis-aligned voxel box centred at (cx,cy,cz) (world)
  function sphereBox(i, cx, cy, cz, cell) {
    const x = X[i], y = Y[i], z = Z[i], r = R[i], a = A / 2;
    const px = Math.max(cx - a, Math.min(cx + a, x)), py = Math.max(cy - a, Math.min(cy + a, y)), pz = Math.max(cz - a, Math.min(cz + a, z));
    let dx = x - px, dy = y - py, dz = z - pz;
    const d2 = dx * dx + dy * dy + dz * dz;
    if (d2 >= r * r) return;
    if (d2 > 1e-10) { const d = Math.sqrt(d2); respond(i, dx / d, dy / d, dz / d, r - d, 0, 0, 0, cell, null, px, py, pz); return; }
    // centre inside the box: out through the nearest face
    const ex = a - Math.abs(x - cx), ey = a - Math.abs(y - cy), ez = a - Math.abs(z - cz);
    if (ex <= ey && ex <= ez) respond(i, Math.sign(x - cx) || 1, 0, 0, ex + r, 0, 0, 0, cell, null, x, y, z);
    else if (ey <= ez) respond(i, 0, Math.sign(y - cy) || 1, 0, ey + r, 0, 0, 0, cell, null, x, y, z);
    else respond(i, 0, 0, Math.sign(z - cz) || 1, ez + r, 0, 0, 0, cell, null, x, y, z);
  }
  const TV = new Float64Array(3);
  // is fragment i within margin m of one of piece b's voxels?
  function touches(i, b, m) {
    root.PHYS.irotTo(b, X[i] - b.x, Y[i] - b.y, Z[i] - b.z, TV);
    const lx = TV[0], ly = TV[1], lz = TV[2], r = R[i] + m, rl = r / A;
    const u = (lx - b.lo[0]) / A + .5, v = (ly - b.lo[1]) / A + .5, w = (lz - b.lo[2]) / A + .5, h2 = A / 2;
    for (let k = Math.floor(w - rl); k <= Math.floor(w + rl); k++) for (let j = Math.floor(v - rl); j <= Math.floor(v + rl); j++) for (let ii = Math.floor(u - rl); ii <= Math.floor(u + rl); ii++) {
      if (ii < 0 || j < 0 || k < 0 || ii >= b.nx || j >= b.ny || k >= b.nz || !b.occ[ii + b.nx * (j + b.ny * k)]) continue;
      const cx = b.lo[0] + ii * A, cy = b.lo[1] + j * A, cz = b.lo[2] + k * A;
      const dx = lx - Math.max(cx - h2, Math.min(cx + h2, lx)), dy = ly - Math.max(cy - h2, Math.min(cy + h2, ly)), dz = lz - Math.max(cz - h2, Math.min(cz + h2, lz));
      if (dx * dx + dy * dy + dz * dz < r * r) return true;
    }
    return false;
  }
  function collideBodies(i) {
    const l = bgrid.get(bkey(Math.floor(X[i] / 2), Math.floor(Y[i] / 2), Math.floor(Z[i] / 2)));
    if (!l) return;
    const P = root.PHYS;
    for (const b of l) {
      const x = X[i], y = Y[i], z = Z[i], r = R[i], a = b.aabb;
      if (b.dead || x < a[0] - r || x > a[3] + r || y < a[1] - r || y > a[4] + r || z < a[2] - r || z > a[5] + r) continue;
      P.irotTo(b, x - b.x, y - b.y, z - b.z, TV);
      const lx = TV[0], ly = TV[1], lz = TV[2];
      const u = (lx - b.lo[0]) / A + .5, v = (ly - b.lo[1]) / A + .5, w = (lz - b.lo[2]) / A + .5, rl = r / A;
      // nearest occupied voxel box (body frame)
      let best = 1e9, bnx = 0, bny = 0, bnz = 0, bd = 0;
      for (let k = Math.floor(w - rl); k <= Math.floor(w + rl); k++) for (let j = Math.floor(v - rl); j <= Math.floor(v + rl); j++) for (let ii = Math.floor(u - rl); ii <= Math.floor(u + rl); ii++) {
        if (ii < 0 || j < 0 || k < 0 || ii >= b.nx || j >= b.ny || k >= b.nz || !b.occ[ii + b.nx * (j + b.ny * k)]) continue;
        const cx = b.lo[0] + ii * A, cy = b.lo[1] + j * A, cz = b.lo[2] + k * A, h2 = A / 2;
        const px = Math.max(cx - h2, Math.min(cx + h2, lx)), py = Math.max(cy - h2, Math.min(cy + h2, ly)), pz = Math.max(cz - h2, Math.min(cz + h2, lz));
        const dx = lx - px, dy = ly - py, dz = lz - pz, d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= r * r || d2 >= best) continue;
        if (d2 > 1e-10) { const d = Math.sqrt(d2); best = d2; bnx = dx / d; bny = dy / d; bnz = dz / d; bd = r - d; }
        else {
          const ex = h2 - Math.abs(lx - cx), ey = h2 - Math.abs(ly - cy), ez = h2 - Math.abs(lz - cz);
          best = 0;
          if (ex <= ey && ex <= ez) { bnx = Math.sign(lx - cx) || 1; bny = bnz = 0; bd = ex + r; }
          else if (ey <= ez) { bny = Math.sign(ly - cy) || 1; bnx = bnz = 0; bd = ey + r; }
          else { bnz = Math.sign(lz - cz) || 1; bnx = bny = 0; bd = ez + r; }
        }
      }
      if (best === 1e9) continue;
      P.rotTo(b, bnx, bny, bnz, TV);
      const nx = TV[0], ny = TV[1], nz = TV[2];
      // velocity of the piece's surface at the fragment
      const rx = x - b.x, ry = y - b.y, rz = z - b.z;
      const ux = b.sleep ? 0 : b.vx + b.wy * rz - b.wz * ry, uy = b.sleep ? 0 : b.vy + b.wz * rx - b.wx * rz, uz = b.sleep ? 0 : b.vz + b.wx * ry - b.wy * rx;
      respond(i, nx, ny, nz, bd, ux, uy, uz, -3, b, x, y, z);
    }
  }
  function collideFrags(i) {
    // fragments are smaller than half a cell, so the 2x2x2 cells on the near side are enough
    const fx = X[i] / HC, fy = Y[i] / HC, fz = Z[i] / HC, ci = Math.floor(fx), cj = Math.floor(fy), ck = Math.floor(fz);
    const si = fx - ci < .5 ? -1 : 1, sj = fy - cj < .5 ? -1 : 1, sk = fz - ck < .5 ? -1 : 1;
    for (let q = 0; q < 8; q++) {
      const di = q & 1 ? si : 0, dj = q & 2 ? sj : 0, dk = q & 4 ? sk : 0;
      for (let j = head[hkey(ci + di, cj + dj, ck + dk)]; j >= 0; j = next[j]) {
        if (j === i || (!SLEEP[j] && j < i)) continue;   // a pair of moving fragments is done once
        const dx = X[i] - X[j], dy = Y[i] - Y[j], dz = Z[i] - Z[j], rs = R[i] + R[j], d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= rs * rs || d2 < 1e-12) continue;
        const d = Math.sqrt(d2), nx = dx / d, ny = dy / d, nz = dz / d, depth = rs - d;
        const vn = (VX[i] - VX[j]) * nx + (VY[i] - VY[j]) * ny + (VZ[i] - VZ[j]) * nz;
        if (SLEEP[j] && vn < -.8) wakeI(j);
        const wi = 1 / MS[i], wj = SLEEP[j] ? 0 : 1 / MS[j], ws = wi + wj;
        X[i] += nx * depth * wi / ws; Y[i] += ny * depth * wi / ws; Z[i] += nz * depth * wi / ws;
        X[j] -= nx * depth * wj / ws; Y[j] -= ny * depth * wj / ws; Z[j] -= nz * depth * wj / ws;
        if (vn < 0) {
          const J = -vn / ws;                              // inelastic
          let tx = VX[i] - VX[j] - vn * nx, ty = VY[i] - VY[j] - vn * ny, tz = VZ[i] - VZ[j] - vn * nz;
          const vt = Math.sqrt(tx * tx + ty * ty + tz * tz), Jt = vt > 1e-6 ? Math.min(vt / ws, MU * (J + G * h / ws * Math.max(0, ny))) / vt : 0;
          const px = J * nx - Jt * tx, py = J * ny - Jt * ty, pz = J * nz - Jt * tz;
          VX[i] += px * wi; VY[i] += py * wi; VZ[i] += pz * wi;
          VX[j] -= px * wj; VY[j] -= py * wj; VZ[j] -= pz * wj;
        }
        if (ny > .5 && SUP[j] !== -1) { SUP[i] = SUP[j]; BID[i] = BID[j]; }   // carried by what carries j
        WX[i] *= .97; WY[i] *= .97; WZ[i] *= .97;
      }
    }
  }

  let frameN = 0;
  function carried(i) {
    const x = X[i], y = Y[i] - R[i] - .06, z = Z[i];
    if (y < .02) return true;
    const a = Math.floor(x / A + W / 2), b = Math.floor(y / A), c = Math.floor(z / A + D / 2);
    if (a >= 0 && b >= 0 && c >= 0 && a < W && b < H && c < D && env.solid(a + W * (b + H * c)) === 1) return true;
    const l = bgrid.get(bkey(Math.floor(x / 2), Math.floor(y / 2), Math.floor(z / 2)));
    if (l) for (const o of l) { const q = o.aabb; if (x > q[0] && x < q[3] && y > q[1] && y < q[4] && z > q[2] && z < q[5]) return true; }
    const ci = Math.floor(X[i] / HC), cj = Math.floor(Y[i] / HC), ck = Math.floor(Z[i] / HC);
    for (let dk = -1; dk <= 1; dk++) for (let dj = -1; dj <= 0; dj++) for (let di = -1; di <= 1; di++)
      for (let j = head[hkey(ci + di, cj + dj, ck + dk)]; j >= 0; j = next[j]) {
        if (j === i || j >= n || Y[j] >= Y[i]) continue;
        const dx = X[i] - X[j], dy = Y[i] - Y[j], dz = Z[i] - Z[j], rs = R[i] + R[j] + .06;
        if (dx * dx + dy * dy + dz * dz < rs * rs) return true;
      }
    return false;
  }
  // ---------- one frame ----------
  function step(dt, bodies) {
    const t0 = performance.now();
    if (!n) { stats.n = 0; stats.awake = 0; stats.ms = 0; return; }
    buildBodyGrid(bodies);
    // wake fragments whose support has moved or gone, or that a moving piece is reaching
    for (let i = 0; i < n; i++) {
      if (!SLEEP[i]) continue;
      const s = SUP[i];
      if (s >= 0 && env.solid(s) !== 1) { wakeI(i); continue; }
      if (s === -3) { const b = byId.get(BID[i]); if (!b || b.dead || (!b.sleep && b.vx * b.vx + b.vy * b.vy + b.vz * b.vz + b.wx * b.wx + b.wy * b.wy + b.wz * b.wz > .02)) { wakeI(i); continue; } }
      const l = bgrid.get(bkey(Math.floor(X[i] / 2), Math.floor(Y[i] / 2), Math.floor(Z[i] / 2)));
      if (l) for (const b of l) {
        if (b.sleep) continue;
        const v2 = b.vx * b.vx + b.vy * b.vy + b.vz * b.vz;
        if (v2 < .04) continue;
        const a = b.aabb, r = R[i] + .1;
        if (!(X[i] > a[0] - r && X[i] < a[3] + r && Y[i] > a[1] - r && Y[i] < a[4] + r && Z[i] > a[2] - r && Z[i] < a[5] + r)) continue;
        // a piece that only creeps (under 0.5 m/s, like settling rubble) wakes the fragments it touches,
        // not every one near its box: those it kept waking, about 2000 a second after a collapse, and
        // with them thousands of fragments lying still were simulated for as long as anything crept
        if (v2 < .25 && !touches(i, b, .05)) continue;
        wakeI(i); break;
      }
    }
    const ns = Math.max(2, Math.ceil(dt * 60 - 1e-6)); h = dt / ns;   // 2 substeps a frame (more only if a frame was skipped, see remote)
    for (let s = 0; s < ns; s++) {
      for (let i = 0; i < n; i++) {
        if (SLEEP[i]) continue;
        VY[i] -= G * h;
        const v2 = VX[i] * VX[i] + VY[i] * VY[i] + VZ[i] * VZ[i];
        if (v2 > 22500) { const k = 150 / Math.sqrt(v2); VX[i] *= k; VY[i] *= k; VZ[i] *= k; }
        // air drag on a fast fragment: a = 1/2 rho Cd (pi r^2) v^2 / m
        if (v2 > 25) { const k = 1 / (1 + .6 * Math.PI * R[i] * R[i] / MS[i] * Math.sqrt(v2) * h); VX[i] *= k; VY[i] *= k; VZ[i] *= k; }
        const ox = X[i], oy = Y[i], oz = Z[i];
        X[i] += VX[i] * h; Y[i] += VY[i] * h; Z[i] += VZ[i] * h;
        // swept: a fast fragment stops at the first wall on its way instead of jumping through it
        const Ls = Math.sqrt((X[i] - ox) * (X[i] - ox) + (Y[i] - oy) * (Y[i] - oy) + (Z[i] - oz) * (Z[i] - oz));
        if (Ls > .2) {
          const solidAt = (x, y, z) => { const a = Math.floor(x / A + W / 2), b = Math.floor(y / A), c = Math.floor(z / A + D / 2); return a >= 0 && b >= 0 && c >= 0 && a < W && b < H && c < D && env.solid(a + W * (b + H * c)) === 1; };
          const ux = (X[i] - ox) / Ls, uy = (Y[i] - oy) / Ls, uz = (Z[i] - oz) / Ls;
          for (let t = .2; t < Ls + .2; t += .2) {
            const tt = Math.min(t, Ls);
            if (!solidAt(ox + ux * tt, oy + uy * tt, oz + uz * tt)) continue;
            let lo = t - .2, hi = tt;
            for (let q = 0; q < 5; q++) { const mid = (lo + hi) / 2; if (solidAt(ox + ux * mid, oy + uy * mid, oz + uz * mid)) hi = mid; else lo = mid; }
            const st = Math.max(0, lo + .7 * R[i]);                 // just touching the wall: the contact below responds
            X[i] = ox + ux * st; Y[i] = oy + uy * st; Z[i] = oz + uz * st;
            break;
          }
        }
        // q += 0.5 [w,0] q h
        const qx = QX[i], qy = QY[i], qz = QZ[i], qw = QW[i], wx = WX[i] * h * .5, wy = WY[i] * h * .5, wz = WZ[i] * h * .5;
        const nx = qx + wx * qw + wy * qz - wz * qy, ny = qy + wy * qw + wz * qx - wx * qz, nz = qz + wz * qw + wx * qy - wy * qx, nw = qw - wx * qx - wy * qy - wz * qz;
        const l = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw); QX[i] = nx * l; QY[i] = ny * l; QZ[i] = nz * l; QW[i] = nw * l;
        SUP[i] = -1;
      }
      buildHash();
      for (let i = 0; i < n; i++) {
        if (SLEEP[i]) continue;
        collideStatic(i);
        collideBodies(i);
        collideFrags(i);
      }
    }
    // rest, sleep, lost
    let awake = 0;
    for (let i = n - 1; i >= 0; i--) {
      if (Y[i] < -20) { remove(i); continue; }
      if (SLEEP[i]) continue;
      awake++;
      const v2 = VX[i] * VX[i] + VY[i] * VY[i] + VZ[i] * VZ[i], w2 = WX[i] * WX[i] + WY[i] * WY[i] + WZ[i] * WZ[i];
      // Slow for 0.4 s means it rests on something (falling, it would pass 0.17 m/s in 0.02 s), even when
      // what carries it is a fragment that was not yet marked as carried (SUP -1): before, those never slept,
      // and thousands of fragments lying still in heaps were simulated for as long as a collapse went on.
      STILL[i] = v2 < .03 && w2 < 2 ? STILL[i] + dt : 0;
      if (STILL[i] > .4) { SLEEP[i] = 1; VX[i] = VY[i] = VZ[i] = WX[i] = WY[i] = WZ[i] = 0; }
    }
    // a sleeping fragment that does not know what carries it checks, a few times a second, that something
    // still does (the ground, the structure, a piece or another fragment just below); if not, it falls
    frameN++;
    for (let i = frameN & 7; i < n; i += 8) if (SLEEP[i] && SUP[i] === -1 && !carried(i)) wakeI(i);
    stats.n = n; stats.awake = awake; stats.ms = performance.now() - t0;
  }

  // weight of fragments carried by the standing structure: cell -> [0, -m g, 0]
  function loads(out) {
    for (let i = 0; i < n; i++) {
      const c = SUP[i];
      if (c < 0 || !SLEEP[i] || env.solid(c) !== 1) continue;
      let v = out.get(c); if (!v) out.set(c, v = [0, 0, 0, 0, 0, 0]);
      v[1] -= MS[i] * G;
    }
    return out;
  }
  // blast: velocity change dv(d) away from the centre for every fragment within R
  function push(x, y, z, Rm, dvOf) {
    for (let i = 0; i < n; i++) {
      const dx = X[i] - x, dy = Y[i] - y, dz = Z[i] - z, d = Math.sqrt(dx * dx + dy * dy + dz * dz);
      if (d > Rm || d < 1e-3) continue;
      const dv = dvOf(d, i);
      if (dv < .05) continue;
      wakeI(i); VX[i] += dx / d * dv; VY[i] += dy / d * dv + dv * .2; VZ[i] += dz / d * dv;
    }
  }
  // a velocity change for each fragment from f(i): [dvx, dvy, dvz] or null
  function pushEach(f) {
    for (let i = 0; i < n; i++) { const v = f(i); if (!v) continue; wakeI(i); VX[i] += v[0]; VY[i] += v[1]; VZ[i] += v[2]; }
  }
  function wakeBox(x0, y0, z0, x1, y1, z1) { for (let i = 0; i < n; i++) if (SLEEP[i] && X[i] > x0 && X[i] < x1 && Y[i] > y0 && Y[i] < y1 && Z[i] > z0 && Z[i] < z1) wakeI(i); }
  function clear() { n = 0; }
  function mass() { let m = 0; for (let i = 0; i < n; i++) m += MS[i]; return m; }

  /* ---------- running in a worker of its own ----------
     The fragments are stepped in their own worker, on another CPU core, while the simulation goes on with the
     next frame of the structural pieces. The simulation keeps a copy of the fragments (this module, as it
     was after the worker's last step, one frame old) for everything that reads them: drawing, the energy
     ledger, the loads on the structure, blast pushes. What changes them goes to the worker as commands with
     the next step: fragments spawned (with their stable ids), velocity changes, wake-ups, a clear. With each
     step go the moving pieces (pose, speed, inertia; their voxel lattice only when it changed) and the cells
     of the standing structure that changed; back come the fragments, the momentum they passed to the pieces
     (applied a frame late) and where they landed hard (dust). */
  const FA = [X, Y, Z, VX, VY, VZ, QX, QY, QZ, QW, WX, WY, WZ, R, SX, SY, SZ, MS, STILL, EL], FS = 23, IS = 5, BS = 31;
  function pack(i, F, o, I, p) {
    for (let a = 0; a < 20; a++) F[o + a] = FA[a][i];
    F[o + 20] = COL[i * 3]; F[o + 21] = COL[i * 3 + 1]; F[o + 22] = COL[i * 3 + 2];
    I[p] = SLEEP[i]; I[p + 1] = KIND[i]; I[p + 2] = SUP[i]; I[p + 3] = BID[i]; I[p + 4] = UID[i];
  }
  function unpack(i, F, o, I, p) {
    for (let a = 0; a < 20; a++) FA[a][i] = F[o + a];
    COL[i * 3] = F[o + 20]; COL[i * 3 + 1] = F[o + 21]; COL[i * 3 + 2] = F[o + 22];
    SLEEP[i] = I[p]; KIND[i] = I[p + 1]; SUP[i] = I[p + 2]; BID[i] = I[p + 3]; UID[i] = I[p + 4];
  }
  function insert(F, I) {                                  // a fragment made elsewhere (same recycling as spawn)
    if (n >= MAX) {
      let k = -1;
      for (let t = 0; t < 600; t++) { evict = (evict + 1) % n; if (SLEEP[evict]) { k = evict; break; } }
      if (k < 0) return -1;
      remove(k);
    }
    const i = n++; unpack(i, F, 0, I, 0); return i;
  }
  // the simulation's side: returns false (and everything stays in this thread) if no worker can be started
  function remote(url) {
    let w;
    try { w = new Worker(url); } catch (e) { return false; }
    const D = root.DEBRIS, L = { spawn, step, clear };
    let inflight = 0, failed = false, acc = 0, epoch = 0, full = true;
    let cmds = [], pendS = [], cells = [];
    const sentOcc = new Map(), live = new Map();
    w.onerror = e => { failed = true; inflight = 0; if (e.preventDefault) e.preventDefault(); };
    w.onmessage = e => {
      const m = e.data; inflight = Math.max(0, inflight - 1);
      if (m.epoch !== epoch || failed) return;
      n = 0; for (let i = 0; i < m.n; i++) unpack(n++, m.F, i * FS, m.I, i * IS);
      for (const [F, I] of pendS) insert(F, I);          // spawned since that step was sent: keep them in view
      stats.n = n; stats.awake = m.awake; stats.ms = m.ms;
      const im = m.imp;
      for (let k = 0; k < im.length; k += 7) {
        const b = live.get(im[k]); if (!b || b.dead || b.sleep) continue;
        b.vx += im[k + 1]; b.vy += im[k + 2]; b.vz += im[k + 3]; b.wx += im[k + 4]; b.wy += im[k + 5]; b.wz += im[k + 6];
      }
      const c = m.chips; if (env.chip) for (let k = 0; k < c.length; k += 4) env.chip(-1, c[k + 3], c[k], c[k + 1], c[k + 2]);
    };
    D.spawn = function () {
      const i = L.spawn.apply(null, arguments);
      if (i < 0 || failed) return i;
      const F = new Float32Array(FS), I = new Int32Array(IS); pack(i, F, 0, I, 0);
      cmds.push(['s', F, I]); pendS.push([F, I]);
      return i;
    };
    D.pushEach = f => {
      const out = [];
      for (let i = 0; i < n; i++) { const v = f(i); if (!v) continue; wakeI(i); VX[i] += v[0]; VY[i] += v[1]; VZ[i] += v[2]; out.push(UID[i], v[0], v[1], v[2]); }
      if (out.length && !failed) cmds.push(['p', out]);
    };
    D.push = (x, y, z, Rm, dvOf) => D.pushEach(i => {
      const dx = X[i] - x, dy = Y[i] - y, dz = Z[i] - z, d = Math.sqrt(dx * dx + dy * dy + dz * dz);
      if (d > Rm || d < 1e-3) return null;
      const dv = dvOf(d, i); if (dv < .05) return null;
      return [dx / d * dv, dy / d * dv + dv * .2, dz / d * dv];
    });
    D.wakeBox = function () { wakeBox.apply(null, arguments); if (!failed) cmds.push(['w', Array.from(arguments)]); };
    D.clear = () => { L.clear(); epoch++; cmds = [['c']]; pendS = []; cells = []; full = true; sentOcc.clear(); };
    D.cellChanged = c => { if (full) return; cells.push(c); if (cells.length > 300000) { full = true; cells = []; } };
    D.step = (dt, bodies) => {
      if (failed) { const t = acc + dt; acc = 0; return L.step(t, bodies); }
      acc += dt;
      if (inflight) return;                              // the worker is still on the last frame: this one goes with the next
      if (!n && !cmds.length) { stats.n = stats.awake = stats.ms = 0; acc = 0; return; }
      const B = new Float64Array(bodies.length * BS), shapes = [];
      let nb = 0; live.clear();
      for (const b of bodies) {
        if (b.dead) continue;
        live.set(b.id, b);
        if (sentOcc.get(b.id) !== b.occ) { sentOcc.set(b.id, b.occ); shapes.push({ id: b.id, lo: b.lo.slice(), nx: b.nx, ny: b.ny, nz: b.nz, occ: b.occ.slice() }); }
        const o = nb++ * BS, I = b.Iw, a = b.aabb;
        B[o] = b.id; B[o + 1] = b.x; B[o + 2] = b.y; B[o + 3] = b.z; B[o + 4] = b.qx; B[o + 5] = b.qy; B[o + 6] = b.qz; B[o + 7] = b.qw;
        B[o + 8] = b.vx; B[o + 9] = b.vy; B[o + 10] = b.vz; B[o + 11] = b.wx; B[o + 12] = b.wy; B[o + 13] = b.wz; B[o + 14] = b.im;
        for (let q = 0; q < 9; q++) B[o + 15 + q] = I[q];
        for (let q = 0; q < 6; q++) B[o + 24 + q] = a[q];
        B[o + 30] = b.sleep ? 1 : 0;
      }
      if (sentOcc.size > live.size + 500) for (const id of sentOcc.keys()) if (!live.has(id)) sentOcc.delete(id);
      const msg = { epoch, dt: acc, B, nb, shapes, cmds, opt: { bounce: opt.bounce } }, tr = [B.buffer];
      if (full) {
        const N = W * H * D, sol = new Uint8Array(N);
        for (let c = 0; c < N; c++) sol[c] = env.solid(c);
        msg.sol = sol; tr.push(sol.buffer); full = false; cells = [];
      } else if (cells.length) {
        const ci = Int32Array.from(cells), cv = new Uint8Array(ci.length);
        for (let k = 0; k < ci.length; k++) cv[k] = env.solid(ci[k]);
        msg.cells = ci; msg.vals = cv; tr.push(ci.buffer, cv.buffer); cells = [];
      }
      w.postMessage(msg, tr);
      inflight++; acc = 0; cmds = []; pendS = [];
    };
    return true;
  }
  // the worker's side
  function serve() {
    const SOL = new Uint8Array(W * H * D), shapes = new Map(), objs = new Map();
    let chips = [];
    env = { solid: c => SOL[c], chip: (i, sp, x, y, z) => { if (chips.length < 48) chips.push(x, y, z, sp); } };
    root.onmessage = e => {
      const m = e.data, t0 = performance.now();
      if (m.sol) SOL.set(m.sol);
      if (m.cells) { const c = m.cells, v = m.vals; for (let k = 0; k < c.length; k++) SOL[c[k]] = v[k]; }
      if (m.opt) Object.assign(opt, m.opt);
      let umap = null;
      for (const c of m.cmds) {
        if (c[0] === 'c') { n = 0; shapes.clear(); objs.clear(); umap = null; }
        else if (c[0] === 's') { insert(c[1], c[2]); umap = null; }
        else if (c[0] === 'p') {
          if (!umap) { umap = new Map(); for (let i = 0; i < n; i++) umap.set(UID[i], i); }
          const l = c[1];
          for (let k = 0; k < l.length; k += 4) { const i = umap.get(l[k]); if (i === undefined) continue; wakeI(i); VX[i] += l[k + 1]; VY[i] += l[k + 2]; VZ[i] += l[k + 3]; }
        } else if (c[0] === 'w') wakeBox.apply(null, c[1]);
      }
      for (const s of m.shapes) shapes.set(s.id, s);
      const B = m.B, list = [];
      for (let k = 0; k < m.nb; k++) {
        const o = k * BS, id = B[o];
        let b = objs.get(id);
        if (!b) objs.set(id, b = { id, dead: false, Iw: new Float64Array(9), aabb: new Float64Array(6), v0: new Float64Array(6) });
        const s = shapes.get(id); if (!s) continue;
        b.lo = s.lo; b.nx = s.nx; b.ny = s.ny; b.nz = s.nz; b.occ = s.occ;
        b.x = B[o + 1]; b.y = B[o + 2]; b.z = B[o + 3]; b.qx = B[o + 4]; b.qy = B[o + 5]; b.qz = B[o + 6]; b.qw = B[o + 7];
        b.vx = B[o + 8]; b.vy = B[o + 9]; b.vz = B[o + 10]; b.wx = B[o + 11]; b.wy = B[o + 12]; b.wz = B[o + 13]; b.im = B[o + 14];
        for (let q = 0; q < 9; q++) b.Iw[q] = B[o + 15 + q];
        for (let q = 0; q < 6; q++) b.aabb[q] = B[o + 24 + q];
        b.sleep = B[o + 30] > 0;
        b.v0[0] = b.vx; b.v0[1] = b.vy; b.v0[2] = b.vz; b.v0[3] = b.wx; b.v0[4] = b.wy; b.v0[5] = b.wz;
        list.push(b);
      }
      if (objs.size > list.length + 500) { const keep = new Set(list.map(b => b.id)); for (const id of objs.keys()) if (!keep.has(id)) { objs.delete(id); shapes.delete(id); } }
      chips = [];
      step(Math.min(m.dt, .1), list);
      const imp = [];
      for (const b of list) {
        if (b.sleep) continue;
        const v = b.v0, a = b.vx - v[0], c = b.vy - v[1], d = b.vz - v[2], f = b.wx - v[3], g = b.wy - v[4], q = b.wz - v[5];
        if (a || c || d || f || g || q) imp.push(b.id, a, c, d, f, g, q);
      }
      const F = new Float32Array(n * FS), I = new Int32Array(n * IS);
      for (let i = 0; i < n; i++) pack(i, F, i * FS, I, i * IS);
      const ib = Float64Array.from(imp);
      root.postMessage({ epoch: m.epoch, n, F, I, imp: ib, chips, awake: stats.awake, ms: performance.now() - t0 }, [F.buffer, I.buffer, ib.buffer]);
    };
  }

  root.DEBRIS = {
    MAX, stats, spawn, step, loads, push, pushEach, wakeBox, mass, remote, serve, cellChanged() {},
    opt, kinetic() { let e = 0; for (let i = 0; i < n; i++) e += .5 * MS[i] * (VX[i] * VX[i] + VY[i] * VY[i] + VZ[i] * VZ[i]); return e; },
    potential() { let e = 0; for (let i = 0; i < n; i++) e += MS[i] * Y[i]; return e * 9.81; },
    get n() { return n; }, X, Y, Z, VX, VY, VZ, QX, QY, QZ, QW, SX, SY, SZ, COL, KIND, SLEEP, MS, R,
    setEnv(e) { env = e; }, clear
  };
})(self);
