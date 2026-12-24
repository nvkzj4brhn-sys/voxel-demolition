/* Collapse dynamics: rigid structural pieces joined by breakable, plastic connections.

   This is the approach of the Applied Element Method used for progressive-collapse analysis,
   run as a rigid-body simulation. A part of the structure that starts to move is cut into
   pieces of about 2 m (slab panels, column and wall segments), preferably along the joints
   that have already cracked. Each piece is a rigid body with its real mass and inertia tensor.

   Neighbouring pieces stay joined by a connection that stands for all the voxel bonds across
   their interface. A connection is rigid until its force reaches the section's capacity:
     axial      tension  Nt  (concrete, or only the reinforcement once cracked; 0 for masonry)
                compression Nc (crushing)
     shear      V + mu * compression (friction and dowel action)
     bending    plastic moment of the section, plus rocking about its edge under compression
     torsion    T
   Beyond that the connection yields (elastic-perfectly-plastic): it keeps carrying its capacity
   while it deforms. The plastic deformation is accumulated, and the connection tears once it
   exceeds the material's ductility (rebar elongation, hinge rotation, crushing, slip).
   Capacity drops as ductility is used up.

   Solver: Extended Position Based Dynamics (Mueller et al. 2020, "Detailed rigid body simulation
   with extended position based dynamics"), with many substeps and one iteration each. It keeps
   stiff, rigid connections in long chains stable, and its Lagrange multipliers give the real
   constraint forces, which is what the capacity checks and the loads passed back to the static
   structure need. Contacts use the voxel shapes themselves (lattice corner and edge points
   against the other body's voxels, the static grid and the ground), with static and kinetic
   Coulomb friction and restitution. Bodies sleep in islands. */
(function (root) {
  const { A, W, H, D, MATS, REST, REST_GROUND } = root.VOX;
  /* Elasticity. A connection is a set of springs, as in the Applied Element Method: axial and shear
     springs E*Ab/L and G*Ab/L, bending and torsion springs E*I/L and G*J/L, for the bond area Ab, the
     second moments I, J of its section and the distance L between the two pieces' centres. In XPBD a
     spring is a compliance alpha = 1/k: lambda = C / (w + alpha/h^2). So the assemblies of pieces flex,
     sway and vibrate, store elastic energy and give it back; slabs and columns are stiff along their axis
     (effectively rigid at these time steps) and flexible in bending, as real members are.
     opt.stiff scales the stiffness (1 = real material), opt.bounce the coefficients of restitution. */
  const opt = { stiff: 1, bounce: 1, elastic: true, hingeCollide: true, crackSoft: false };   // crackSoft: softer cracked hinges (they jitter against contacts and never settle)
  let plasticW = 0;                                     // plastic work done in the connections, J (cumulative)
  // energy the steps actually took out of the pieces' motion and height, less what went into elastic energy (J, cumulative).
  // The plastic work above is worked out from each connection's predicted correction, and when several connections and
  // contacts act on the same pieces in one substep it comes out a few per cent high; this is the exact total it cannot exceed.
  let stepLoss = 0, elPrev = 0;
  const mechE = () => { let e = 0; for (const b of bodies) e += b.sleep ? b.M * G * b.y : root.PHYS.kinetic(b) + b.M * G * b.y; return e; };
  const G = 9.81;
  const MU_S = 0.75, MU_D = 0.6, MU_J = 0.6;           // friction: contact static/kinetic, across a cracked joint
  const SHRINK = 0.012 * A;                            // contact points sit this far inside the body
  // ductility of a connection, per material: tension elongation, crushing, slip (m), rotation (rad)
  const DUCT = {
    1: [0.05, 0.04, 0.04, 0.06], 2: [0.008, 0.03, 0.02, 0.04], 3: [0.002, 0.005, 0.005, 0.01],
    4: [0.02, 0.04, 0.03, 0.08], 5: [0.10, 0.06, 0.05, 0.15], 6: [0.02, 0.04, 0.03, 0.08],
    7: [0.006, 0.03, 0.02, 0.04], 8: [0.004, 0.02, 0.01, 0.03]
  };

  /* Reinforcement. A reinforced-concrete connection does not vanish when its concrete fails: the concrete
     cracks or crushes, the cover spalls, and the bars keep the two pieces together as a ductile hinge
     and tie. Stage 2 of the connection: tension tie of the bars (about 60% of the concrete's tensile
     capacity), 20-25% of the bending capacity (the bar couple), dowel shear, crushed-concrete compression,
     cracked stiffness (a quarter to an eighth), and the deformation the bars can take before they rupture
     or pull out: 0.4 m of stretch, 1.4 rad of rotation. So slabs fold and hang from their bars and walls
     lean over instead of snapping off along a clean line. Timber gets a weaker version (splintering
     fibres), steel a strong one (it tears late). RB: share of bars or fibres in each material. */
  const RB = { 1: 1, 4: .6, 5: 1, 6: .6, 9: .4, 10: .15, 11: 1, 12: .8, 13: .6 };
  /* Crushing. Every CRUSH of plastic shortening (75% of the material's crushing ductility) crushes a
     layer at the interface: the sim turns some of those voxels into rubble and dust, the connection
     carries on 20% weaker, and the member gets shorter. It fails only after CRUSH_MAX layers. */
  const CRUSH_MAX = 6;
  const SETTLE_T = 3, FREEZE_T = 2, HOLD_T = 1.5;                    // s: rubble resting this long stops being simulated (see sleep)
  /* Bars under fast loading. Reinforcing steel loaded at a high strain rate is stronger but ruptures at a
     smaller strain (and bars pull out of cracked concrete more easily), so a hinge torn open by an impact
     gives way much sooner than one that bends slowly under weight. The strain rate is the hinge's opening
     speed over its length (LH, about one section deep): stretch rate / LH, or rotation rate x lever / LH.
     The deformation it can take is scaled by 1 / (1 + 1.5 log10(1 + rate)): unchanged when slow, about
     40% at 10/s (a hard impact), 25% at 100/s. Damage accumulates: each increment counts against the
     capacity at the rate it happened. */
  const LH = .5, rateF = r => 1 / (1 + 1.5 * Math.log10(1 + r));
  const events = [];                                    // ['hinge' | 'crush', joint], for the sim to act on
  let nextId = 1;
  const bodies = [], joints = [];
  let RX = 0, RY = 0, RZ = 0;                          // scratch results

  // ---------- quaternion / inertia helpers ----------
  function rot(b, x, y, z) {                           // R(q) v
    const qx = b.qx, qy = b.qy, qz = b.qz, qw = b.qw;
    const tx = 2 * (qy * z - qz * y), ty = 2 * (qz * x - qx * z), tz = 2 * (qx * y - qy * x);
    RX = x + qw * tx + (qy * tz - qz * ty); RY = y + qw * ty + (qz * tx - qx * tz); RZ = z + qw * tz + (qx * ty - qy * tx);
  }
  function irot(b, x, y, z) {                          // R(q)^T v
    const qx = -b.qx, qy = -b.qy, qz = -b.qz, qw = b.qw;
    const tx = 2 * (qy * z - qz * y), ty = 2 * (qz * x - qx * z), tz = 2 * (qx * y - qy * x);
    RX = x + qw * tx + (qy * tz - qz * ty); RY = y + qw * ty + (qz * tx - qx * tz); RZ = z + qw * tz + (qx * ty - qy * tx);
  }
  function rotPrev(b, x, y, z) {
    const qx = b.pqx, qy = b.pqy, qz = b.pqz, qw = b.pqw;
    const tx = 2 * (qy * z - qz * y), ty = 2 * (qz * x - qx * z), tz = 2 * (qx * y - qy * x);
    RX = x + qw * tx + (qy * tz - qz * ty); RY = y + qw * ty + (qz * tx - qx * tz); RZ = z + qw * tz + (qx * ty - qy * tx);
  }
  function updIw(b) {                                  // world inverse inertia R I^-1 R^T
    const x = b.qx, y = b.qy, z = b.qz, w = b.qw;
    const r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - z * w), r02 = 2 * (x * z + y * w);
    const r10 = 2 * (x * y + z * w), r11 = 1 - 2 * (x * x + z * z), r12 = 2 * (y * z - x * w);
    const r20 = 2 * (x * z - y * w), r21 = 2 * (y * z + x * w), r22 = 1 - 2 * (x * x + y * y);
    const I = b.iI, o = b.Iw;
    // M = R I
    const m00 = r00 * I[0] + r01 * I[3] + r02 * I[6], m01 = r00 * I[1] + r01 * I[4] + r02 * I[7], m02 = r00 * I[2] + r01 * I[5] + r02 * I[8];
    const m10 = r10 * I[0] + r11 * I[3] + r12 * I[6], m11 = r10 * I[1] + r11 * I[4] + r12 * I[7], m12 = r10 * I[2] + r11 * I[5] + r12 * I[8];
    const m20 = r20 * I[0] + r21 * I[3] + r22 * I[6], m21 = r20 * I[1] + r21 * I[4] + r22 * I[7], m22 = r20 * I[2] + r21 * I[5] + r22 * I[8];
    o[0] = m00 * r00 + m01 * r01 + m02 * r02; o[1] = m00 * r10 + m01 * r11 + m02 * r12; o[2] = m00 * r20 + m01 * r21 + m02 * r22;
    o[3] = m10 * r00 + m11 * r01 + m12 * r02; o[4] = m10 * r10 + m11 * r11 + m12 * r12; o[5] = m10 * r20 + m11 * r21 + m12 * r22;
    o[6] = m20 * r00 + m21 * r01 + m22 * r02; o[7] = m20 * r10 + m21 * r11 + m22 * r12; o[8] = m20 * r20 + m21 * r21 + m22 * r22;
  }
  const act = b => b !== null && !b.sleep && !b.pin;     // pin: held still for this step (see step: part)
  // generalised inverse mass of body b for a positional correction along n at arm r
  function wPos(b, rx, ry, rz, nx, ny, nz) {
    if (!act(b)) return 0;
    const cx = ry * nz - rz * ny, cy = rz * nx - rx * nz, cz = rx * ny - ry * nx, I = b.Iw;
    return b.im + cx * (I[0] * cx + I[1] * cy + I[2] * cz) + cy * (I[3] * cx + I[4] * cy + I[5] * cz) + cz * (I[6] * cx + I[7] * cy + I[8] * cz);
  }
  function wRot(b, nx, ny, nz) {
    if (!act(b)) return 0;
    const I = b.Iw;
    return nx * (I[0] * nx + I[1] * ny + I[2] * nz) + ny * (I[3] * nx + I[4] * ny + I[5] * nz) + nz * (I[6] * nx + I[7] * ny + I[8] * nz);
  }
  function rotate(b, dx, dy, dz) {                     // q += 0.5 [d,0] q
    const qx = b.qx, qy = b.qy, qz = b.qz, qw = b.qw;
    let nx = qx + .5 * (dx * qw + dy * qz - dz * qy), ny = qy + .5 * (dy * qw + dz * qx - dx * qz);
    let nz = qz + .5 * (dz * qw + dx * qy - dy * qx), nw = qw - .5 * (dx * qx + dy * qy + dz * qz);
    const l = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
    b.qx = nx * l; b.qy = ny * l; b.qz = nz * l; b.qw = nw * l;
  }
  // positional impulse p applied at arm r
  function impulse(b, rx, ry, rz, px, py, pz) {
    if (!act(b)) return;
    b.x += px * b.im; b.y += py * b.im; b.z += pz * b.im;
    const cx = ry * pz - rz * py, cy = rz * px - rx * pz, cz = rx * py - ry * px, I = b.Iw;
    rotate(b, I[0] * cx + I[1] * cy + I[2] * cz, I[3] * cx + I[4] * cy + I[5] * cz, I[6] * cx + I[7] * cy + I[8] * cz);
  }
  function angImpulse(b, px, py, pz) {
    if (!act(b)) return;
    const I = b.Iw;
    rotate(b, I[0] * px + I[1] * py + I[2] * pz, I[3] * px + I[4] * py + I[5] * pz, I[6] * px + I[7] * py + I[8] * pz);
  }
  function velImpulse(b, rx, ry, rz, px, py, pz) {
    if (!act(b)) return;
    b.vx += px * b.im; b.vy += py * b.im; b.vz += pz * b.im;
    const cx = ry * pz - rz * py, cy = rz * px - rx * pz, cz = rx * py - ry * px, I = b.Iw;
    b.wx += I[0] * cx + I[1] * cy + I[2] * cz; b.wy += I[3] * cx + I[4] * cy + I[5] * cz; b.wz += I[6] * cx + I[7] * cy + I[8] * cz;
  }

  // ---------- bodies ----------
  /* spec: ints (lattice coords, Int32Array n*3), mats (Uint8Array), cols (Float32Array n*3),
     cells (Int32Array grid cell of each voxel, -1 if none), frame q (qx..qw) and world position
     (ox,oy,oz) of the lattice point (0,0,0); velocity v and spin w at the frame origin. */
  function makeBody(s, into) {
    const n = s.mats.length, ints = s.ints;
    let M = 0, cx = 0, cy = 0, cz = 0;
    let i0 = 1e9, j0 = 1e9, k0 = 1e9, i1 = -1e9, j1 = -1e9, k1 = -1e9;
    for (let v = 0; v < n; v++) {
      const m = MATS[s.mats[v] & 127].rho * A ** 3, i = ints[v * 3], j = ints[v * 3 + 1], k = ints[v * 3 + 2];
      M += m; cx += m * i; cy += m * j; cz += m * k;
      if (i < i0) i0 = i; if (j < j0) j0 = j; if (k < k0) k0 = k; if (i > i1) i1 = i; if (j > j1) j1 = j; if (k > k1) k1 = k;
    }
    cx = cx / M * A; cy = cy / M * A; cz = cz / M * A;             // centre of mass in frame coordinates
    const loc = new Float32Array(n * 3);
    let Ixx = 0, Iyy = 0, Izz = 0, Ixy = 0, Ixz = 0, Iyz = 0;
    for (let v = 0; v < n; v++) {
      const m = MATS[s.mats[v] & 127].rho * A ** 3;
      const x = ints[v * 3] * A - cx, y = ints[v * 3 + 1] * A - cy, z = ints[v * 3 + 2] * A - cz;
      loc[v * 3] = x; loc[v * 3 + 1] = y; loc[v * 3 + 2] = z;
      Ixx += m * (y * y + z * z + A * A / 6); Iyy += m * (x * x + z * z + A * A / 6); Izz += m * (x * x + y * y + A * A / 6);
      Ixy -= m * x * y; Ixz -= m * x * z; Iyz -= m * y * z;
    }
    // invert the inertia tensor
    const a = Ixx, bq = Ixy, c = Ixz, d = Iyy, e = Iyz, f = Izz;
    const A0 = d * f - e * e, B0 = c * e - bq * f, C0 = bq * e - c * d, det = a * A0 + bq * B0 + c * C0;
    const I0 = new Float64Array([Ixx, Iyy, Izz, Ixy, Ixz, Iyz]);
    let rest = 0; for (let v = 0; v < n; v++) rest += (REST[s.mats[v] & 127] ?? .15) * MATS[s.mats[v] & 127].rho; let rsum = 0; for (let v = 0; v < n; v++) rsum += MATS[s.mats[v] & 127].rho;
    const iI = new Float64Array([A0 / det, B0 / det, C0 / det, B0 / det, (a * f - c * c) / det, (bq * c - a * e) / det, C0 / det, (bq * c - a * e) / det, (a * d - bq * bq) / det]);
    // lattice occupancy, in body coordinates
    const nx = i1 - i0 + 1, ny = j1 - j0 + 1, nz = k1 - k0 + 1, occ = new Int32Array(nx * ny * nz);
    for (let v = 0; v < n; v++) occ[(ints[v * 3] - i0) + nx * ((ints[v * 3 + 1] - j0) + ny * (ints[v * 3 + 2] - k0))] = v + 1;
    const b = into || {};
    Object.assign(b, {
      n, M, im: 1 / M, iI, I0, rest: rest / rsum, Iw: new Float64Array(9), loc, mats: s.mats, cols: s.cols, cells: s.cells, ints,
      lo: [i0 * A - cx, j0 * A - cy, k0 * A - cz], nx, ny, nz, occ, i0, j0, k0,
      qx: s.qx, qy: s.qy, qz: s.qz, qw: s.qw, x: 0, y: 0, z: 0, vx: 0, vy: 0, vz: 0, wx: s.wx || 0, wy: s.wy || 0, wz: s.wz || 0,
      px: 0, py: 0, pz: 0, pqx: 0, pqy: 0, pqz: 0, pqw: 1,
      sleep: false, still: 0, frozen: false, slowT: 0, restT: 0, hold: null, holdT: 0, partners: new Map(), anch: new Set(), joints: [], ld: new Map(), ldF: new Map(),
      aabb: new Float64Array(6), pts: null, home: null, age: 0, impactT: 0, fracT: 0, slot: -1, dirty: true, dead: false, ncontact: 0,
      wp: null, wpF: -1, i0o: 0, j0o: 0, k0o: 0, spallT: -9, rad: 0, v0: new Float64Array(6)
    });
    if (!into) b.id = nextId++;
    rot(b, cx, cy, cz);
    b.x = s.ox + RX; b.y = s.oy + RY; b.z = s.oz + RZ;
    // velocity of the frame at the centre of mass
    const vx = s.vx || 0, vy = s.vy || 0, vz = s.vz || 0, wx = b.wx, wy = b.wy, wz = b.wz;
    b.vx = vx + wy * RZ - wz * RY; b.vy = vy + wz * RX - wx * RZ; b.vz = vz + wx * RY - wy * RX;
    if (s.home) b.home = [b.x, b.y, b.z];
    // contact points: lattice corners on convex corners and edges of the voxel shape
    const pts = [], get = (i, j, k) => i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz && occ[i + nx * (j + ny * k)] > 0;
    for (let k = 0; k <= nz; k++) for (let j = 0; j <= ny; j++) for (let i = 0; i <= nx; i++) {
      let cnt = 0, sx = 0, sy = 0, sz = 0;
      for (let dk = -1; dk <= 0; dk++) for (let dj = -1; dj <= 0; dj++) for (let di = -1; di <= 0; di++)
        if (get(i + di, j + dj, k + dk)) { cnt++; sx += di + .5; sy += dj + .5; sz += dk + .5; }
      if (cnt < 1 || cnt > 3) continue;
      if (cnt === 2 && (i + j + k) % 2 && n > 6) continue;          // edges: every other lattice point is enough
      const l = Math.sqrt(sx * sx + sy * sy + sz * sz) || 1;
      pts.push(b.lo[0] + (i - .5) * A + sx / l * SHRINK, b.lo[1] + (j - .5) * A + sy / l * SHRINK, b.lo[2] + (k - .5) * A + sz / l * SHRINK);
    }
    // group the points in chunks of CK^3 lattice cells, each with its box (centre, half size) in body
    // coordinates: collision tests skip whole chunks that are nowhere near the other piece or the structure
    // (a big piece has thousands of points, and its box overlaps many others while only a corner touches)
    const CK = 4, ck = new Map();
    for (let p = 0; p < pts.length; p += 3) {
      const key = Math.floor((pts[p] - b.lo[0]) / (A * CK) + .5) + 1024 * (Math.floor((pts[p + 1] - b.lo[1]) / (A * CK) + .5) + 1024 * Math.floor((pts[p + 2] - b.lo[2]) / (A * CK) + .5));
      let l = ck.get(key); if (!l) ck.set(key, l = []); l.push(pts[p], pts[p + 1], pts[p + 2]);
    }
    const sorted = [], chunks = [];
    for (const l of ck.values()) {
      let x0 = 1e9, y0 = 1e9, z0 = 1e9, x1 = -1e9, y1 = -1e9, z1 = -1e9;
      for (let p = 0; p < l.length; p += 3) { x0 = Math.min(x0, l[p]); x1 = Math.max(x1, l[p]); y0 = Math.min(y0, l[p + 1]); y1 = Math.max(y1, l[p + 1]); z0 = Math.min(z0, l[p + 2]); z1 = Math.max(z1, l[p + 2]); }
      chunks.push(sorted.length, sorted.length + l.length, (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, (x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2);
      for (const v of l) sorted.push(v);
    }
    b.pts = Float32Array.from(sorted); b.wp = new Float64Array(sorted.length); b.wpF = -1;
    b.chunks = Float64Array.from(chunks); b.cbox = new Float64Array(chunks.length / 8 * 6);
    let r = 0; for (let v = 0; v < n; v++) r = Math.max(r, Math.sqrt((loc[v * 3]) * (loc[v * 3]) + (loc[v * 3 + 1]) * (loc[v * 3 + 1]) + (loc[v * 3 + 2]) * (loc[v * 3 + 2])));
    b.rad = r + A * .87;
    updIw(b);
    bounds(b, .05);
    if (!into) bodies.push(b);
    return b;
  }
  // remove voxels from a body (crushed material); the body keeps its motion. Returns false if nothing is left.
  function carve(b, gone) {
    const keep = [];
    for (let v = 0; v < b.n; v++) if (!gone.has(v)) keep.push(v);
    if (!keep.length) { removeBody(b); return false; }
    const n = keep.length, ints = new Int32Array(n * 3), mats = new Uint8Array(n), cols = new Float32Array(n * 3), cells = new Int32Array(n);
    keep.forEach((v, i) => {
      ints[i * 3] = b.ints[v * 3]; ints[i * 3 + 1] = b.ints[v * 3 + 1]; ints[i * 3 + 2] = b.ints[v * 3 + 2];
      mats[i] = b.mats[v]; cols[i * 3] = b.cols[v * 3]; cols[i * 3 + 1] = b.cols[v * 3 + 1]; cols[i * 3 + 2] = b.cols[v * 3 + 2]; cells[i] = b.cells[v];
    });
    // frame origin (lattice 0,0,0) in world, and its velocity
    const v0 = keep[0];
    rot(b, b.loc[v0 * 3] - b.ints[v0 * 3] * A, b.loc[v0 * 3 + 1] - b.ints[v0 * 3 + 1] * A, b.loc[v0 * 3 + 2] - b.ints[v0 * 3 + 2] * A);
    const ox = b.x + RX, oy = b.y + RY, oz = b.z + RZ;
    const vx = b.vx + b.wy * RZ - b.wz * RY, vy = b.vy + b.wz * RX - b.wx * RZ, vz = b.vz + b.wx * RY - b.wy * RX;
    const oldX = b.x, oldY = b.y, oldZ = b.z;
    const keepState = { id: b.id, partners: b.partners, anch: b.anch, joints: b.joints, ld: b.ld, ldF: b.ldF, home: b.home, age: b.age, impactT: b.impactT, hitT: b.hitT, fracT: b.fracT, slot: b.slot, sleep: false, aabb: b.aabb };
    makeBody({ ints, mats, cols, cells, qx: b.qx, qy: b.qy, qz: b.qz, qw: b.qw, ox, oy, oz, vx, vy, vz, wx: b.wx, wy: b.wy, wz: b.wz }, b);
    Object.assign(b, keepState);
    b.home = null; b.sv = (b.sv || 0) + 1;              // shape changed: its contacts are no longer valid
    // anchors expressed in this body's frame move with its centre of mass
    irot(b, b.x - oldX, b.y - oldY, b.z - oldZ);
    for (const j of b.joints) { const r = j.b1 === b ? j.r1 : j.r2; r[0] -= RX; r[1] -= RY; r[2] -= RZ; }
    return true;
  }
  function removeBody(b) {
    if (b.dead) return;
    b.dead = true;
    for (const j of b.joints.slice()) breakJoint(j, true);
    const i = bodies.indexOf(b); if (i >= 0) bodies.splice(i, 1);
  }
  // world position of voxel v of body b
  function voxelWorld(b, v) { rot(b, b.loc[v * 3], b.loc[v * 3 + 1], b.loc[v * 3 + 2]); return [b.x + RX, b.y + RY, b.z + RZ]; }
  function wake(b) { if (b.sleep) { b.sleep = false; b.still = 0; } b.frozen = false; b.slowT = b.restT = b.gstill = b.holdT = 0; b.hold = null; }

  // ---------- connections ----------
  /* bonds: array of { v (voxel index in b1), dir (0..5: +x,-x,+y,-y,+z,-z in b1's lattice), nt, nc, vs, mp, m (material id) }
     b2: other body or null (static structure). scells: static cells on the other side (for loads). */
  const DIRS = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
  function makeJoint(b1, b2, bonds, scells, tag) {
    let px = 0, py = 0, pz = 0, ax = 0, ay = 0, az = 0;
    for (const o of bonds) {
      const d = DIRS[o.dir];
      px += b1.loc[o.v * 3] + d[0] * A / 2; py += b1.loc[o.v * 3 + 1] + d[1] * A / 2; pz += b1.loc[o.v * 3 + 2] + d[2] * A / 2;
      ax += d[0]; ay += d[1]; az += d[2];
    }
    const nb = bonds.length;
    px /= nb; py /= nb; pz /= nb;
    let al = Math.sqrt(ax * ax + ay * ay + az * az);
    if (al < 1e-6) { const d = DIRS[bonds[0].dir]; ax = d[0]; ay = d[1]; az = d[2]; al = 1; }
    ax /= al; ay /= al; az /= al;
    // section: capacities summed over the bonds, levers measured in the joint plane
    let Nt = 0, Nc = 0, V = 0, Mp = 0, Mt = 0, T = 0, lever = 0, chi = 1, bax = 0, Ib = 0, Jp = 0, Emin = 1e13, rbSum = 0, crushN = 0;
    const du = [0, 0, 0, 0];
    for (const o of bonds) {
      const d = DIRS[o.dir];
      const rx = b1.loc[o.v * 3] + d[0] * A / 2 - px, ry = b1.loc[o.v * 3 + 1] + d[1] * A / 2 - py, rz = b1.loc[o.v * 3 + 2] + d[2] * A / 2 - pz;
      const along = rx * ax + ry * ay + rz * az, rho = Math.sqrt((rx - along * ax) * (rx - along * ax) + (ry - along * ay) * (ry - along * ay) + (rz - along * az) * (rz - along * az));
      Nt += o.nt; Nc += o.nc; V += o.vs; Mp += o.mp; Mt += o.nt * rho * .5; T += o.vs * (rho + .2 * A);
      lever = Math.max(lever, rho + A / 2);
      Ib += A * A * rho * rho / 2 + A ** 4 / 12; Jp += A * A * rho * rho + A ** 4 / 6; Emin = Math.min(Emin, MATS[o.m & 127]?.E || 30e9);
      if (o.chi && o.chi < chi) { chi = o.chi; bax = o.bax; }
      rbSum += RB[o.m & 127] || 0; if ((o.m & 127) !== 5 && (o.m & 127) !== 3) crushN++;
      const k = DUCT[o.m] || DUCT[1];
      for (let i = 0; i < 4; i++) du[i] = Math.max(du[i], k[i]);   // the most ductile part governs tearing
    }
    const j = {
      b1, b2, nb, tag,
      r1: [px, py, pz], r2: [0, 0, 0], ax: [ax, ay, az], qr: [0, 0, 0, 1],
      Nt, Nc, V, M0: Mp + Mt, T, lever, du, chi, bax, buckled: false,
      pt: 0, pc: 0, ps: 0, pr: 0, use: 0, fN: 0, broken: false, mUse: 0, weak: .55 + .9 * Math.random(),
      rb: rbSum / nb, crushable: crushN * 2 > nb, stage2: false, crushed: 0, noPartner: false,
      F: [0, 0, 0], M: [0, 0, 0], fs: [0, 0, 0], ms: [0, 0, 0], scells: scells || null, bonds
    };
    rot(b1, px, py, pz);
    const wx = b1.x + RX, wy = b1.y + RY, wz = b1.z + RZ;
    if (b2) {
      irot(b2, wx - b2.x, wy - b2.y, wz - b2.z); j.r2 = [RX, RY, RZ];
      // rest relative orientation: q2 = q1 * qr  ->  qr = conj(q1) * q2
      j.qr = qmul(-b1.qx, -b1.qy, -b1.qz, b1.qw, b2.qx, b2.qy, b2.qz, b2.qw);
      b1.partners.set(b2, (b1.partners.get(b2) || 0) + 1);
      b2.partners.set(b1, (b2.partners.get(b1) || 0) + 1);
      b2.joints.push(j);
    } else {
      j.r2 = [wx, wy, wz];
      j.qr = [-b1.qx, -b1.qy, -b1.qz, b1.qw];
      if (scells) for (const c of scells) b1.anch.add(c);
    }
    // spring compliances of the connection (1 / stiffness)
    const L = Math.min(6, Math.max(A, Math.hypot(...j.r1) + (b2 ? Math.hypot(...j.r2) : Math.hypot(...j.r1)))), Ab = nb * A * A, Gm = Emin / 2.4;
    j.cN = L / (Emin * Ab); j.cV = 1.2 * L / (Gm * Ab); j.cM = L / (Emin * Ib); j.cT = L / (Gm * Jp);
    j.fV = 0; j.mB = 0; j.mT = 0; j.ee = 0;
    b1.joints.push(j);
    joints.push(j);
    return j;
  }
  /* Post-buckling. The connection has reached the buckling load chi*fc*A of its column: the member bows
     out sideways, so its axial stiffness and strength drop to the post-buckling residual (about 30%, as
     in steel struts and slender masonry), its bending capacity collapses to that of the kinked section,
     and the rest orientation gets the kink, so the two pieces fold about it like a plastic hinge.
     bax: 0 bows along x, 2 along z (the weak direction found by the buckling check). */
  function buckle(j) {
    j.buckled = true; j.Nc *= .3; j.M0 *= .25; j.pc = 0;
    const bd = j.bax === 2 ? [0, 0, 1] : [1, 0, 0];
    // hinge axis = joint axis x bow direction, in body 1's frame (the bow direction is a world direction)
    irot(j.b1, bd[0], bd[1], bd[2]);
    const a = j.ax;
    let hx = a[1] * RZ - a[2] * RY, hy = a[2] * RX - a[0] * RZ, hz = a[0] * RY - a[1] * RX;
    const hl = Math.sqrt(hx * hx + hy * hy + hz * hz) || 1, s = (Math.random() < .5 ? -1 : 1) * Math.sin(.04), c = Math.cos(.04);
    hx *= s / hl; hy *= s / hl; hz *= s / hl;
    const q = j.qr;
    j.qr = qmul(hx, hy, hz, c, q[0], q[1], q[2], q[3]);
    j.kink = j.kink || 0; j.kink++;
    stats.buckled = (stats.buckled || 0) + 1;
    if (j.b1.sleep) wake(j.b1); if (j.b2 && j.b2.sleep) wake(j.b2);
  }
  function qmul(ax, ay, az, aw, bx, by, bz, bw) {
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz];
  }
  function breakJoint(j, silent) {
    if (j.broken) return;
    j.broken = true;
    const { b1, b2 } = j;
    const rm = (b, x) => { const i = b.joints.indexOf(x); if (i >= 0) b.joints.splice(i, 1); };
    rm(b1, j);
    if (b2) {
      rm(b2, j);
      if (!j.noPartner) unpartner(b1, b2);
      wake(b2);
    } else if (j.scells) {
      for (const c of j.scells) b1.anch.delete(c);
      for (const o of b1.joints) if (!o.b2 && o.scells) for (const c of o.scells) b1.anch.add(c);
    }
    wake(b1);
    const i = joints.indexOf(j); if (i >= 0) joints.splice(i, 1);
    if (!silent) broke.push(j);
  }
  function unpartner(b1, b2) {
    {
      const n = (b1.partners.get(b2) || 1) - 1;
      if (n > 0) { b1.partners.set(b2, n); b2.partners.set(b1, n); } else { b1.partners.delete(b2); b2.partners.delete(b1); }
    }
  }
  // the concrete of a connection has failed: the bars take over (see RB)
  function hinge(j, mode, silent) {
    if (j.stage2 || j.broken) return false;
    j.stage2 = true; j.mode1 = mode || 'cracked';
    const r = j.rb;
    j.Nt *= .6 * r; j.Nc *= .4; j.V *= .4; j.M0 *= .22 * r; j.T *= .2;
    j.pt = j.pc = j.ps = j.pr = 0; j.use = 0; j.crushed = 0; j.lpt = 0; j.lpr = 0; j.Dt = 0; j.Dr = 0; j.rate = 0;
    j.du = [.3 * r, Math.max(.04, j.du[1]), .2 * r, 1.1 * r];
    if (opt.crackSoft) { j.cN *= 4; j.cV *= 4; j.cM *= 8; j.cT *= 8; }
    // the cracked pieces may now touch and bear on each other across the hinge
    if (j.b2 && opt.hingeCollide) { unpartner(j.b1, j.b2); j.noPartner = true; }
    if (j.b2) wake(j.b2);
    wake(j.b1);
    if (!silent) events.push(['hinge', j]);
    return true;
  }
  let broke = [];

  // solve one connection for one substep (h2 = h*h)
  function solveJoint(j, h2) {
    const b1 = j.b1, b2 = j.b2;
    if (!act(b1) && !act(b2)) return;
    const soft = Math.max(.25, 1 - .6 * j.use);
    // ---- position: axial ----
    rot(b1, j.r1[0], j.r1[1], j.r1[2]); let r1x = RX, r1y = RY, r1z = RZ;
    let p2x, p2y, p2z, r2x = 0, r2y = 0, r2z = 0;
    if (b2) { rot(b2, j.r2[0], j.r2[1], j.r2[2]); r2x = RX; r2y = RY; r2z = RZ; p2x = b2.x + r2x; p2y = b2.y + r2y; p2z = b2.z + r2z; }
    else { p2x = j.r2[0]; p2y = j.r2[1]; p2z = j.r2[2]; }
    rot(b1, j.ax[0], j.ax[1], j.ax[2]); const nx = RX, ny = RY, nz = RZ;
    let dx = p2x - (b1.x + r1x), dy = p2y - (b1.y + r1y), dz = p2z - (b1.z + r1z);
    const ca = dx * nx + dy * ny + dz * nz;
    let w = wPos(b1, r1x, r1y, r1z, nx, ny, nz) + wPos(b2, r2x, r2y, r2z, nx, ny, nz);
    let fN = 0;
    const cs = opt.elastic ? 1 / (opt.stiff * h2) : 0;   // compliance / h^2 per unit of spring compliance
    if (w > 0 && Math.abs(ca) > 1e-9) {
      let lam = ca / (w + j.cN * cs);
      const cap = (ca > 0 ? j.Nt : j.Nc) * soft * h2;
      if (Math.abs(lam) > cap) {
        const keep = cap / Math.abs(lam), pl = ca * (1 - keep);
        plasticW += Math.abs(pl) * cap / h2;
        if (ca > 0) j.pt += pl; else { j.pc -= pl; if (j.chi < .97 && !j.buckled) buckle(j); }
        lam *= keep; shiftAnchor(j, pl * nx, pl * ny, pl * nz);
      }
      impulse(b1, r1x, r1y, r1z, lam * nx, lam * ny, lam * nz);
      impulse(b2, r2x, r2y, r2z, -lam * nx, -lam * ny, -lam * nz);
      fN = lam / h2;                                     // + tension
      j.fs[0] -= lam * nx; j.fs[1] -= lam * ny; j.fs[2] -= lam * nz;
    }
    // ---- position: shear ----
    rot(b1, j.r1[0], j.r1[1], j.r1[2]); r1x = RX; r1y = RY; r1z = RZ;
    if (b2) { rot(b2, j.r2[0], j.r2[1], j.r2[2]); r2x = RX; r2y = RY; r2z = RZ; p2x = b2.x + r2x; p2y = b2.y + r2y; p2z = b2.z + r2z; }
    else { p2x = j.r2[0]; p2y = j.r2[1]; p2z = j.r2[2]; }
    dx = p2x - (b1.x + r1x); dy = p2y - (b1.y + r1y); dz = p2z - (b1.z + r1z);
    const c2 = dx * nx + dy * ny + dz * nz;
    let tx = dx - c2 * nx, ty = dy - c2 * ny, tz = dz - c2 * nz;
    const s = Math.sqrt(tx * tx + ty * ty + tz * tz);
    if (s > 1e-9) {
      tx /= s; ty /= s; tz /= s;
      w = wPos(b1, r1x, r1y, r1z, tx, ty, tz) + wPos(b2, r2x, r2y, r2z, tx, ty, tz);
      if (w > 0) {
        let lam = s / (w + j.cV * cs);
        const cap = (j.V * soft + MU_J * Math.max(0, -fN)) * h2;
        if (lam > cap) { const pl = s * (1 - cap / lam); j.ps += pl; plasticW += pl * cap / h2; lam = cap; shiftAnchor(j, pl * tx, pl * ty, pl * tz); }
        j.fV = lam / h2;
        impulse(b1, r1x, r1y, r1z, lam * tx, lam * ty, lam * tz);
        impulse(b2, r2x, r2y, r2z, -lam * tx, -lam * ty, -lam * tz);
        j.fs[0] -= lam * tx; j.fs[1] -= lam * ty; j.fs[2] -= lam * tz;
      }
    }
    // ---- orientation: bending and torsion ----
    const qr = j.qr;
    // target orientation of body 2: t = q1 * qr
    const ax_ = b1.qx, ay_ = b1.qy, az_ = b1.qz, aw_ = b1.qw;
    const tx_ = aw_ * qr[0] + ax_ * qr[3] + ay_ * qr[2] - az_ * qr[1], ty_ = aw_ * qr[1] - ax_ * qr[2] + ay_ * qr[3] + az_ * qr[0];
    const tz_ = aw_ * qr[2] + ax_ * qr[1] - ay_ * qr[0] + az_ * qr[3], tw_ = aw_ * qr[3] - ax_ * qr[0] - ay_ * qr[1] - az_ * qr[2];
    const q2x = b2 ? -b2.qx : 0, q2y = b2 ? -b2.qy : 0, q2z = b2 ? -b2.qz : 0, q2w = b2 ? b2.qw : 1;
    // e = t * conj(q2): the rotation that takes body 2 to its target
    let ex = tw_ * q2x + tx_ * q2w + ty_ * q2z - tz_ * q2y, ey = tw_ * q2y - tx_ * q2z + ty_ * q2w + tz_ * q2x;
    let ez = tw_ * q2z + tx_ * q2y - ty_ * q2x + tz_ * q2w, ew = tw_ * q2w - tx_ * q2x - ty_ * q2y - tz_ * q2z;
    if (ew < 0) { ex = -ex; ey = -ey; ez = -ez; ew = -ew; }
    const sl = Math.sqrt(ex * ex + ey * ey + ez * ez);
    if (sl > 1e-10) {
      const ang = 2 * Math.atan2(sl, ew);
      const thx = ex / sl * ang, thy = ey / sl * ang, thz = ez / sl * ang;
      const ta = thx * nx + thy * ny + thz * nz;
      const ncomp = Math.min(j.Nc, Math.max(0, -fN));
      for (let part = 0; part < 2; part++) {
        // part 0: torsion about the joint axis; part 1: bending (rocking about the compressed edge adds capacity)
        const px = part ? thx - ta * nx : ta * nx, py = part ? thy - ta * ny : ta * ny, pz = part ? thz - ta * nz : ta * nz;
        const capM = part ? j.M0 * soft + ncomp * j.lever * (1 - ncomp / (j.Nc || 1)) : j.T * soft;
        if (part) j.mCap = capM;
        const a = Math.sqrt(px * px + py * py + pz * pz);
        if (a < 1e-10) continue;
        const ux = px / a, uy = py / a, uz = pz / a;
        w = wRot(b1, ux, uy, uz) + wRot(b2, ux, uy, uz);
        if (w <= 0) continue;
        let lam = a / (w + (part ? j.cM : j.cT) * cs);
        const cap = capM * h2;
        if (lam > cap) {
          const pl = a * (1 - cap / lam); j.pr += pl; plasticW += pl * cap / h2; lam = cap;
          // plastic hinge: the rest orientation turns toward the current one by the unresisted rotation
          // qr' = conj(q1) * Rot(-pl about u) * q1 * qr
          const sh = Math.sin(-pl / 2), ch = Math.cos(pl / 2), rx = ux * sh, ry = uy * sh, rz = uz * sh;
          const sx = ch * tx_ + rx * tw_ + ry * tz_ - rz * ty_, sy = ch * ty_ - rx * tz_ + ry * tw_ + rz * tx_;
          const sz = ch * tz_ + rx * ty_ - ry * tx_ + rz * tw_, sw = ch * tw_ - rx * tx_ - ry * ty_ - rz * tz_;
          const cx_ = -b1.qx, cy_ = -b1.qy, cz_ = -b1.qz, cw_ = b1.qw;
          qr[0] = cw_ * sx + cx_ * sw + cy_ * sz - cz_ * sy; qr[1] = cw_ * sy - cx_ * sz + cy_ * sw + cz_ * sx;
          qr[2] = cw_ * sz + cx_ * sy - cy_ * sx + cz_ * sw; qr[3] = cw_ * sw - cx_ * sx - cy_ * sy - cz_ * sz;
        }
        if (part) j.mB = lam / h2; else j.mT = lam / h2;
        angImpulse(b2, lam * ux, lam * uy, lam * uz);
        angImpulse(b1, -lam * ux, -lam * uy, -lam * uz);
        j.ms[0] += lam * ux; j.ms[1] += lam * uy; j.ms[2] += lam * uz;
      }
    }
    j.fN = fN;
    const d = j.du;
    // progressive crushing: a layer at a time (see CRUSH)
    if (j.crushable && !j.buckled && j.pc >= .75 * d[1] && j.crushed < CRUSH_MAX) {
      j.pc -= .75 * d[1]; j.crushed++; j.Nc *= .8; events.push(['crush', j]);
    }
    let u0 = j.pt / d[0], u3 = j.pr / d[3];
    if (j.stage2) {
      const dt_ = j.pt - j.lpt, dr_ = j.pr - j.lpr; j.lpt = j.pt; j.lpr = j.pr;
      if (dt_ > 0 || dr_ > 0) {
        const h = Math.sqrt(h2), rate = Math.max(dt_, dr_ * j.lever) / (LH * h), f = rateF(rate);
        j.rate = Math.max(j.rate * .9, rate); if (rate > stats.maxRate) stats.maxRate = rate;
        j.Dt += dt_ / (d[0] * f); j.Dr += dr_ / (d[3] * f);
      }
      u0 = j.Dt; u3 = j.Dr;
    }
    const u1 = j.pc / d[1], u2 = j.ps / d[2];
    j.use = Math.max(u0, u1, u2, u3);
    if (j.use >= 1) {
      const mode = j.use === u1 && !j.buckled ? 'crushed' : j.use === u1 ? 'buckled' : j.use === u0 ? 'torn' : j.use === u2 ? 'sheared' : 'hinge';
      if (j.rb > .3 && !j.stage2 && !j.buckled) hinge(j, mode); else { j.mode = j.stage2 ? (mode === 'crushed' ? 'crushed' : 'bars ruptured') : mode; breakJoint(j); }
    }
  }
  // yielding: the anchor on body 2 moves with the plastic deformation
  function shiftAnchor(j, x, y, z) {
    if (j.b2) { irot(j.b2, x, y, z); j.r2[0] -= RX; j.r2[1] -= RY; j.r2[2] -= RZ; }
    else { j.r2[0] -= x; j.r2[1] -= y; j.r2[2] -= z; }
  }

  // ---------- contacts ----------
  const cpool = [];
  let ncont = 0;
  const hits = [], HIT_V = .8;                               // impact records of the last step; closing speed that counts, m/s
  function addContact(a, b, cell, rax, ray, raz, rbx, rby, rbz, nx, ny, nz) {
    let c = cpool[ncont];
    if (!c) c = cpool[ncont] = { a: null, b: null, cell: -1, ra: [0, 0, 0], rb: [0, 0, 0], n: [0, 0, 0], lam: 0, vn0: 0, jv: 0 };
    ncont++;
    c.a = a; c.b = b; c.cell = cell; c.ra[0] = rax; c.ra[1] = ray; c.ra[2] = raz; c.rb[0] = rbx; c.rb[1] = rby; c.rb[2] = rbz;
    c.n[0] = nx; c.n[1] = ny; c.n[2] = nz; c.lam = 0; c.jv = 0; c.tol = Math.max(0, CT.d - .005);
    c.e = Math.min(a.rest, b ? b.rest : cell >= 0 ? (REST[env.mat?.(cell) & 127] ?? .15) : REST_GROUND);
    // approach speed at detection
    rot(a, rax, ray, raz);
    let vx = a.vx + a.wy * RZ - a.wz * RY, vy = a.vy + a.wz * RX - a.wx * RZ, vz = a.vz + a.wx * RY - a.wy * RX;
    if (b) { rot(b, rbx, rby, rbz); vx -= b.vx + b.wy * RZ - b.wz * RY; vy -= b.vy + b.wz * RX - b.wx * RZ; vz -= b.vz + b.wx * RY - b.wy * RX; }
    c.vn0 = vx * nx + vy * ny + vz * nz;
    c.sva = a.sv; c.svb = b ? b.sv : 0;
    return c;
  }
  // a contact kept for another step of the same frame: approach speed now, nothing carried yet
  function refreshContact(c) {
    const a = c.a, b = c.b, nx = c.n[0], ny = c.n[1], nz = c.n[2];
    rot(a, c.ra[0], c.ra[1], c.ra[2]);
    let vx = a.vx + a.wy * RZ - a.wz * RY, vy = a.vy + a.wz * RX - a.wx * RZ, vz = a.vz + a.wx * RY - a.wy * RX;
    if (b) { rot(b, c.rb[0], c.rb[1], c.rb[2]); vx -= b.vx + b.wy * RZ - b.wz * RY; vy -= b.vy + b.wz * RX - b.wx * RZ; vz -= b.vz + b.wx * RY - b.wy * RX; }
    c.vn0 = vx * nx + vy * ny + vz * nz; c.lam = 0; c.jv = 0;
  }
  // test a point (lattice units u,v,w relative to a lattice with occupancy fn occ(i,j,k): 0 empty, 1 solid)
  // returns 0 if no contact; else writes normal axis/sign and depth (m, + = penetrating) into CT
  const CT = { ax: 0, sg: 0, d: 0 };
  function latticeHit(u, v, w, occ, skin) {
    const i = Math.floor(u), j = Math.floor(v), k = Math.floor(w);
    const fx = u - i, fy = v - j, fz = w - k;
    if (occ(i, j, k) === 1) {
      let best = 1e9, ax = -1, sg = 0;
      if (fx < best && occ(i - 1, j, k) !== 1) { best = fx; ax = 0; sg = -1; }
      if (1 - fx < best && occ(i + 1, j, k) !== 1) { best = 1 - fx; ax = 0; sg = 1; }
      if (fy < best && occ(i, j - 1, k) !== 1) { best = fy; ax = 1; sg = -1; }
      if (1 - fy < best && occ(i, j + 1, k) !== 1) { best = 1 - fy; ax = 1; sg = 1; }
      if (fz < best && occ(i, j, k - 1) !== 1) { best = fz; ax = 2; sg = -1; }
      if (1 - fz < best && occ(i, j, k + 1) !== 1) { best = 1 - fz; ax = 2; sg = 1; }
      if (ax < 0) return 0;                               // deep inside: leave it to the neighbours
      CT.ax = ax; CT.sg = sg; CT.d = best * A; return 1;
    }
    // just outside: within the skin of a neighbouring solid face
    let best = skin, ax = -1, sg = 0;
    if (fx < best && occ(i - 1, j, k) === 1) { best = fx; ax = 0; sg = 1; }
    if (1 - fx < best && occ(i + 1, j, k) === 1) { best = 1 - fx; ax = 0; sg = -1; }
    if (fy < best && occ(i, j - 1, k) === 1) { best = fy; ax = 1; sg = 1; }
    if (1 - fy < best && occ(i, j + 1, k) === 1) { best = 1 - fy; ax = 1; sg = -1; }
    if (fz < best && occ(i, j, k - 1) === 1) { best = fz; ax = 2; sg = 1; }
    if (1 - fz < best && occ(i, j, k + 1) === 1) { best = 1 - fz; ax = 2; sg = -1; }
    if (ax < 0) return 0;
    CT.ax = ax; CT.sg = sg; CT.d = -best * A; return 1;
  }

  let env = null;                                        // static world: set by the app
  let curBody = null, curOther = null;
  const occStatic = (i, j, k) => {
    if (i < 0 || j < 0 || k < 0 || i >= W || j >= H || k >= D) return 0;
    const c = i + W * (j + H * k), s = env.solid(c);
    if (s === 1 && curBody.anch.has(c)) return 2;        // the piece's own supports: no contact
    return s;
  };
  const occBody = (i, j, k) => {
    const b = curOther;
    i -= b.i0o; j -= b.j0o; k -= b.k0o;
    if (i < 0 || j < 0 || k < 0 || i >= b.nx || j >= b.ny || k >= b.nz) return 0;
    return b.occ[i + b.nx * (j + b.ny * k)] > 0 ? 1 : 0;
  };

  // world bounding box of the body's local voxel box (centre c, half extents e) under rotation R: |R| e
  function bounds(b, pad) {
    const ex = b.nx * A / 2, ey = b.ny * A / 2, ez = b.nz * A / 2;
    const cxl = b.lo[0] + (b.nx - 1) * A / 2, cyl = b.lo[1] + (b.ny - 1) * A / 2, czl = b.lo[2] + (b.nz - 1) * A / 2;
    const x = b.qx, y = b.qy, z = b.qz, w = b.qw;
    const r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - z * w), r02 = 2 * (x * z + y * w);
    const r10 = 2 * (x * y + z * w), r11 = 1 - 2 * (x * x + z * z), r12 = 2 * (y * z - x * w);
    const r20 = 2 * (x * z - y * w), r21 = 2 * (y * z + x * w), r22 = 1 - 2 * (x * x + y * y);
    const wx = b.x + r00 * cxl + r01 * cyl + r02 * czl, wy = b.y + r10 * cxl + r11 * cyl + r12 * czl, wz = b.z + r20 * cxl + r21 * cyl + r22 * czl;
    const hx = Math.abs(r00) * ex + Math.abs(r01) * ey + Math.abs(r02) * ez + pad;
    const hy = Math.abs(r10) * ex + Math.abs(r11) * ey + Math.abs(r12) * ez + pad;
    const hz = Math.abs(r20) * ex + Math.abs(r21) * ey + Math.abs(r22) * ez + pad;
    b.aabb[0] = wx - hx; b.aabb[1] = wy - hy; b.aabb[2] = wz - hz; b.aabb[3] = wx + hx; b.aabb[4] = wy + hy; b.aabb[5] = wz + hz;
  }
  // contact points in world coordinates, computed once per frame per moving body (sleeping bodies keep theirs)
  let frameNo = 0;
  function worldPts(b) {
    // (a piece held still by a partial step keeps the ones from after it last moved, mvF)
    if (b.wpF === frameNo || (b.sleep && b.wpF >= 0) || (b.pin && b.wpF > (b.mvF || 0))) return b.wp;
    b.wpF = frameNo;
    const p = b.pts, o = b.wp;
    const x = b.qx, y = b.qy, z = b.qz, w = b.qw;
    const r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - z * w), r02 = 2 * (x * z + y * w);
    const r10 = 2 * (x * y + z * w), r11 = 1 - 2 * (x * x + z * z), r12 = 2 * (y * z - x * w);
    const r20 = 2 * (x * z - y * w), r21 = 2 * (y * z + x * w), r22 = 1 - 2 * (x * x + y * y);
    for (let i = 0; i < p.length; i += 3) {
      const a = p[i], c = p[i + 1], d = p[i + 2];
      o[i] = b.x + r00 * a + r01 * c + r02 * d; o[i + 1] = b.y + r10 * a + r11 * c + r12 * d; o[i + 2] = b.z + r20 * a + r21 * c + r22 * d;
    }
    // world boxes of the point chunks
    const C = b.chunks, cb = b.cbox;
    for (let q = 0, t = 0; q < C.length; q += 8, t += 6) {
      const a = C[q + 2], c = C[q + 3], d = C[q + 4], ex = C[q + 5], ey = C[q + 6], ez = C[q + 7];
      const wx = b.x + r00 * a + r01 * c + r02 * d, wy = b.y + r10 * a + r11 * c + r12 * d, wz = b.z + r20 * a + r21 * c + r22 * d;
      const hx = Math.abs(r00) * ex + Math.abs(r01) * ey + Math.abs(r02) * ez, hy = Math.abs(r10) * ex + Math.abs(r11) * ey + Math.abs(r12) * ez, hz = Math.abs(r20) * ex + Math.abs(r21) * ey + Math.abs(r22) * ez;
      cb[t] = wx - hx; cb[t + 1] = wy - hy; cb[t + 2] = wz - hz; cb[t + 3] = wx + hx; cb[t + 4] = wy + hy; cb[t + 5] = wz + hz;
    }
    return o;
  }
  // candidate contacts are gathered per partner, then reduced to a few well-spread ones
  // (the deepest first, then each next one as far as possible from those already taken)
  const cand = [];
  let ncand = 0;
  function pushCand(p, d, wx, wy, wz, sx, sy, sz, nx, ny, nz, cell) {
    let c = cand[ncand]; if (!c) c = cand[ncand] = {};
    ncand++;
    c.p = p; c.d = d; c.wx = wx; c.wy = wy; c.wz = wz; c.sx = sx; c.sy = sy; c.sz = sz; c.nx = nx; c.ny = ny; c.nz = nz; c.cell = cell; c.take = false; c.md = 1e9;
  }
  function reduce(K) {
    if (ncand <= K) { for (let i = 0; i < ncand; i++) cand[i].take = true; return; }
    let best = 0; for (let i = 1; i < ncand; i++) if (cand[i].d > cand[best].d) best = i;
    for (let k = 0; k < K; k++) {
      const s = cand[best]; s.take = true;
      let nb = -1, nd = -1;
      for (let i = 0; i < ncand; i++) {
        const c = cand[i]; if (c.take) continue;
        const dd = (c.wx - s.wx) ** 2 + (c.wy - s.wy) ** 2 + (c.wz - s.wz) ** 2 + (c.d > .01 ? 100 : 0);
        if (dd < c.md) c.md = dd;
        if (c.md > nd) { nd = c.md; nb = i; }
      }
      if (nb < 0) break;
      best = nb;
    }
  }
  function collide(a, dt) {
    if (a.colF !== frameNo) a.ncontact = 0;              // (kept contacts of a further step are already counted)
    a.colF = frameNo;
    const pts = a.pts, wp = worldPts(a), sp = Math.sqrt(a.vx * a.vx + a.vy * a.vy + a.vz * a.vz) + Math.sqrt(a.wx * a.wx + a.wy * a.wy + a.wz * a.wz) * a.rad;
    const skinM = Math.min(.45 * A, .03 + sp * dt * 1.2), skin = skinM / A;
    const bb = a.aabb;
    const nearStatic = env.anyStatic(bb[0] - skinM, bb[1] - skinM, bb[2] - skinM, bb[3] + skinM, bb[4] + skinM, bb[5] + skinM);
    const nearGround = bb[1] < skinM;
    if (!nearStatic && !nearGround) return;
    // ground first, then the standing structure
    const C = a.chunks, cb = a.cbox;
    for (let pass = 0; pass < 2; pass++) {
      if (pass ? !nearStatic : !nearGround) continue;
      ncand = 0;
      for (let q = 0, t = 0; q < C.length; q += 8, t += 6) {
      if (pass ? !env.anyStatic(cb[t] - skinM, cb[t + 1] - skinM, cb[t + 2] - skinM, cb[t + 3] + skinM, cb[t + 4] + skinM, cb[t + 5] + skinM) : cb[t + 1] >= skinM) continue;
      for (let p = C[q], pe = C[q + 1]; p < pe; p += 3) {
        const wx = wp[p], wy = wp[p + 1], wz = wp[p + 2];
        if (!pass) { if (wy < skinM) pushCand(p, -wy, wx, wy, wz, wx, 0, wz, 0, 1, 0, -1); continue; }
        if (wy < skinM) continue;
        const u = wx / A + W / 2, v = wy / A, w = wz / A + D / 2;
        curBody = a;
        const i = Math.floor(u), j = Math.floor(v), k = Math.floor(w);
        if (i >= 0 && j >= 0 && k >= 0 && i < W && j < H && k < D && env.solid(i + W * (j + H * k)) === 2) { env.glass(i + W * (j + H * k), a); continue; }
        if (!latticeHit(u, v, w, occStatic, skin)) continue;
        const nx = CT.ax === 0 ? CT.sg : 0, ny = CT.ax === 1 ? CT.sg : 0, nz = CT.ax === 2 ? CT.sg : 0, d = CT.d;
        const ci = d > 0 ? i : i - nx, cj = d > 0 ? j : j - ny, ck = d > 0 ? k : k - nz;     // the static cell that carries it
        pushCand(p, d, wx, wy, wz, wx + nx * d, wy + ny * d, wz + nz * d, nx, ny, nz, ci + W * (cj + H * ck));
      }
      }
      reduce(pass ? 6 : 5);
      for (let i = 0; i < ncand; i++) {
        const q = cand[i]; if (!q.take) continue;
        CT.d = q.d;
        const c = addContact(a, null, q.cell, pts[q.p], pts[q.p + 1], pts[q.p + 2], q.sx, q.sy, q.sz, q.nx, q.ny, q.nz);
        a.ncontact++;
      }
    }
  }
  function collidePair(a, b, dt) {
    // points of a inside b, then points of b inside a
    for (let pass = 0; pass < 2; pass++) {
      const P = pass ? b : a, Q = pass ? a : b;
      const sp = Math.sqrt((P.vx - Q.vx) * (P.vx - Q.vx) + (P.vy - Q.vy) * (P.vy - Q.vy) + (P.vz - Q.vz) * (P.vz - Q.vz)) + Math.sqrt(P.wx * P.wx + P.wy * P.wy + P.wz * P.wz) * P.rad + Math.sqrt(Q.wx * Q.wx + Q.wy * Q.wy + Q.wz * Q.wz) * Q.rad;
      const skinM = Math.min(.45 * A, .03 + sp * dt * 1.2), skin = skinM / A;
      curOther = Q; Q.i0o = 0; Q.j0o = 0; Q.k0o = 0;
      const pts = P.pts, wp = worldPts(P), pb = P.aabb, qb = Q.aabb;
      // only points inside the overlap of the two boxes can touch
      const x0 = Math.max(pb[0], qb[0]) - skinM, x1 = Math.min(pb[3], qb[3]) + skinM, y0 = Math.max(pb[1], qb[1]) - skinM;
      const y1 = Math.min(pb[4], qb[4]) + skinM, z0 = Math.max(pb[2], qb[2]) - skinM, z1 = Math.min(pb[5], qb[5]) + skinM;
      if (x0 > x1 || y0 > y1 || z0 > z1) continue;
      ncand = 0;
      const C = P.chunks, cb = P.cbox;
      // Q's rotation (world -> Q's frame is R^T), its lattice and occupancy, once for the pass
      const x = Q.qx, y = Q.qy, z = Q.qz, w4 = Q.qw;
      const r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - z * w4), r02 = 2 * (x * z + y * w4);
      const r10 = 2 * (x * y + z * w4), r11 = 1 - 2 * (x * x + z * z), r12 = 2 * (y * z - x * w4);
      const r20 = 2 * (x * z - y * w4), r21 = 2 * (y * z + x * w4), r22 = 1 - 2 * (x * x + y * y);
      const Qx = Q.x, Qy = Q.y, Qz = Q.z, lo0 = Q.lo[0], lo1 = Q.lo[1], lo2 = Q.lo[2], qnx = Q.nx, qny = Q.ny, qnz = Q.nz, qocc = Q.occ;
      const sk = skin + .001;
      for (let q = 0, t = 0; q < C.length; q += 8, t += 6) {
      if (cb[t] > x1 || cb[t + 3] < x0 || cb[t + 1] > y1 || cb[t + 4] < y0 || cb[t + 2] > z1 || cb[t + 5] < z0) continue;
      for (let p = C[q], pe = C[q + 1]; p < pe; p += 3) {
        const wx = wp[p], wy = wp[p + 1], wz = wp[p + 2];
        if (wx < x0 || wx > x1 || wy < y0 || wy > y1 || wz < z0 || wz > z1) continue;
        const qx = wx - Qx, qy = wy - Qy, qz = wz - Qz;
        const lx = r00 * qx + r10 * qy + r20 * qz, ly = r01 * qx + r11 * qy + r21 * qz, lz = r02 * qx + r12 * qy + r22 * qz;
        const u = (lx - lo0) / A + .5, v = (ly - lo1) / A + .5, w = (lz - lo2) / A + .5;
        // outside Q's lattice box by more than the skin: nothing to touch
        if (u < -sk || v < -sk || w < -sk || u > qnx + sk || v > qny + sk || w > qnz + sk) continue;
        // in an empty cell and further than the skin from all its faces: nothing to touch either
        const ci = Math.floor(u), cj = Math.floor(v), ck = Math.floor(w);
        const inside = ci >= 0 && cj >= 0 && ck >= 0 && ci < qnx && cj < qny && ck < qnz && qocc[ci + qnx * (cj + qny * ck)] > 0;
        if (!inside) { const fx = u - ci, fy = v - cj, fz = w - ck; if (fx > skin && fx < 1 - skin && fy > skin && fy < 1 - skin && fz > skin && fz < 1 - skin) continue; }
        if (!latticeHit(u, v, w, occBody, skin)) continue;
        const nlx = CT.ax === 0 ? CT.sg : 0, nly = CT.ax === 1 ? CT.sg : 0, nlz = CT.ax === 2 ? CT.sg : 0, d = CT.d;
        pushCand(p, d, wx, wy, wz, lx + nlx * d, ly + nly * d, lz + nlz * d, nlx, nly, nlz, -1);
      }
      }
      reduce(4);
      for (let i = 0; i < ncand; i++) {
        const q = cand[i]; if (!q.take) continue;
        rot(Q, q.nx, q.ny, q.nz); const nx = RX, ny = RY, nz = RZ;
        CT.d = q.d;
        addContact(P, Q, -1, pts[q.p], pts[q.p + 1], pts[q.p + 2], q.sx, q.sy, q.sz, nx, ny, nz);
        P.ncontact++; Q.ncontact++;
      }
    }
  }
  function solveContact(c, h) {
    const a = c.a, b = c.b;
    rot(a, c.ra[0], c.ra[1], c.ra[2]); const rax = RX, ray = RY, raz = RZ;
    let pbx, pby, pbz, rbx = 0, rby = 0, rbz = 0;
    if (b) { rot(b, c.rb[0], c.rb[1], c.rb[2]); rbx = RX; rby = RY; rbz = RZ; pbx = b.x + rbx; pby = b.y + rby; pbz = b.z + rbz; }
    else { pbx = c.rb[0]; pby = c.rb[1]; pbz = c.rb[2]; }
    const nx = c.n[0], ny = c.n[1], nz = c.n[2];
    let d = (pbx - a.x - rax) * nx + (pby - a.y - ray) * ny + (pbz - a.z - raz) * nz;
    // an overlap that was already there when the contact was found is pushed out at <= 1.5 m/s
    // (all at once would launch the piece); new penetration from motion is removed in full
    d -= c.tol; c.tol = Math.max(0, c.tol - 1.5 * h);
    if (d <= 0) { c.lam = 0; return; }
    const w = wPos(a, rax, ray, raz, nx, ny, nz) + wPos(b, rbx, rby, rbz, nx, ny, nz);
    if (w <= 0) return;
    const lam = d / w;
    impulse(a, rax, ray, raz, lam * nx, lam * ny, lam * nz);
    impulse(b, rbx, rby, rbz, -lam * nx, -lam * ny, -lam * nz);
    c.lam = lam;
    // static friction: undo the tangential slip of this substep if it needs less than mu_s * N
    rot(a, c.ra[0], c.ra[1], c.ra[2]); const ax2 = a.x + RX, ay2 = a.y + RY, az2 = a.z + RZ, r2x = RX, r2y = RY, r2z = RZ;
    rotPrev(a, c.ra[0], c.ra[1], c.ra[2]);
    let sx = ax2 - (a.px + RX), sy = ay2 - (a.py + RY), sz = az2 - (a.pz + RZ);
    if (act(b)) {
      rot(b, c.rb[0], c.rb[1], c.rb[2]); const bx2 = b.x + RX, by2 = b.y + RY, bz2 = b.z + RZ;
      rotPrev(b, c.rb[0], c.rb[1], c.rb[2]);
      sx -= bx2 - (b.px + RX); sy -= by2 - (b.py + RY); sz -= bz2 - (b.pz + RZ);
    }
    const sn = sx * nx + sy * ny + sz * nz;
    sx -= sn * nx; sy -= sn * ny; sz -= sn * nz;
    const sl = Math.sqrt(sx * sx + sy * sy + sz * sz);
    if (sl < 1e-9) return;
    const tx = sx / sl, ty = sy / sl, tz = sz / sl;
    const wt = wPos(a, r2x, r2y, r2z, tx, ty, tz) + wPos(b, rbx, rby, rbz, tx, ty, tz);
    if (wt <= 0) return;
    const lt = sl / wt;
    if (lt < MU_S * lam) { impulse(a, r2x, r2y, r2z, -lt * tx, -lt * ty, -lt * tz); impulse(b, rbx, rby, rbz, lt * tx, lt * ty, lt * tz); }
  }
  function contactVelocity(c, h) {
    if (c.lam <= 0) return;
    const a = c.a, b = c.b, nx = c.n[0], ny = c.n[1], nz = c.n[2];
    rot(a, c.ra[0], c.ra[1], c.ra[2]); const rax = RX, ray = RY, raz = RZ;
    let vx = a.vx + a.wy * raz - a.wz * ray, vy = a.vy + a.wz * rax - a.wx * raz, vz = a.vz + a.wx * ray - a.wy * rax;
    let rbx = 0, rby = 0, rbz = 0;
    if (b) {
      rot(b, c.rb[0], c.rb[1], c.rb[2]); rbx = RX; rby = RY; rbz = RZ;
      vx -= b.vx + b.wy * rbz - b.wz * rby; vy -= b.vy + b.wz * rbx - b.wx * rbz; vz -= b.vz + b.wx * rby - b.wy * rbx;
    }
    const vn = vx * nx + vy * ny + vz * nz;
    let tx = vx - vn * nx, ty = vy - vn * ny, tz = vz - vn * nz;
    const vt = Math.sqrt(tx * tx + ty * ty + tz * tz);
    if (vt > 1e-6) {
      tx /= vt; ty /= vt; tz /= vt;
      const wt = wPos(a, rax, ray, raz, tx, ty, tz) + wPos(b, rbx, rby, rbz, tx, ty, tz);
      if (wt > 0) {
        const jt = Math.min(MU_D * c.lam / h, vt / wt);
        velImpulse(a, rax, ray, raz, -jt * tx, -jt * ty, -jt * tz);
        velImpulse(b, rbx, rby, rbz, jt * tx, jt * ty, jt * tz);
      }
    }
    // restitution (concrete on concrete bounces little)
    // material restitution; harder impacts crush more and bounce less
    const e = c.vn0 < -1 ? Math.min(.9, c.e * opt.bounce / (1 - c.vn0 / 25)) : 0;
    const target = Math.max(-e * c.vn0, 0);
    const wn = wPos(a, rax, ray, raz, nx, ny, nz) + wPos(b, rbx, rby, rbz, nx, ny, nz);
    if (wn > 0 && vn < target) {
      const jn = (target - vn) / wn;
      velImpulse(a, rax, ray, raz, jn * nx, jn * ny, jn * nz);
      velImpulse(b, rbx, rby, rbz, -jn * nx, -jn * ny, -jn * nz);
      c.jv += jn;
    }
  }

  // ---------- islands and sleep ----------
  function find(p, i) { while (p[i] !== i) { p[i] = p[p[i]]; i = p[i]; } return i; }

  // ---------- one frame ----------
  const stats = { awake: 0, sleeping: 0, contacts: 0, joints: 0, ms: 0, substeps: 0, maxRate: 0 };
  /* part: step only some of the pieces. The frame of a collapse used to be split into up to 8 full steps
     whenever one piece moved fast (so that it cannot pass through a wall); every piece was stepped and
     collision-tested again for each. Now the sim steps the pieces that are fast near something, with what
     they are joined to, in the short steps, and the rest once ({ set, fast: true }: only the set moves;
     { set, fast: false }: all but the set). A piece held still (pin) is an obstacle like a sleeping one: it
     is collision-tested against and touched, and the momentum it is given goes to its velocity after the
     step instead of moving it at once. No joint links a moving piece to a held one (the set is closed under
     the joints between awake pieces). */
  function step(dt, reuse, part) {
    const t0 = performance.now();
    broke = []; frameNo++;
    if (part) for (const b of bodies) b.pin = part.fast ? !part.set.has(b) : part.set.has(b);
    for (let i = bodies.length - 1; i >= 0; i--) { const b = bodies[i]; if (b.y < -30) { removeBody(b); env.lost?.(b); } }
    const awake = bodies.filter(b => !b.sleep && !b.pin);
    const mech0 = mechE();
    for (const b of bodies) {
      if (b.sleep) { if (b.v0s) continue; b.v0s = 1; } else b.v0s = 0;        // a sleeping piece's is zero: set once
      const v = b.v0; v[0] = b.vx; v[1] = b.vy; v[2] = b.vz; v[3] = b.wx; v[4] = b.wy; v[5] = b.wz;
    }
    // ---- collision detection ----
    // reuse: a further step of the same frame (the frame was split because something moves fast). What was
    // found in the step before is kept where it cannot have changed: contacts with the ground or the
    // structure of a piece slower than vLim, and contacts between two pieces whose speed relative to each
    // other is below vLim (pieces falling together, a heap settling). vLim is what closes 2.5 cm in this
    // step, less than the 3 cm margin every search uses. Only the rest is searched again. Before, every
    // piece of a collapse was collision-tested again for every split of the frame.
    let fresh = null;
    const vLim = .025 / dt;
    const spd = b => Math.sqrt(b.vx * b.vx + b.vy * b.vy + b.vz * b.vz) + Math.sqrt(b.wx * b.wx + b.wy * b.wy + b.wz * b.wz) * b.rad;
    const rel = (a, b) => (b.sleep ? Math.sqrt(a.vx * a.vx + a.vy * a.vy + a.vz * a.vz) : Math.sqrt((a.vx - b.vx) * (a.vx - b.vx) + (a.vy - b.vy) * (a.vy - b.vy) + (a.vz - b.vz) * (a.vz - b.vz)))
      + Math.sqrt(a.wx * a.wx + a.wy * a.wy + a.wz * a.wz) * a.rad + (b.sleep ? 0 : Math.sqrt(b.wx * b.wx + b.wy * b.wy + b.wz * b.wz) * b.rad);
    if (reuse) {
      fresh = new Set();                                   // awake pieces not searched in the step before
      for (const b of awake) if (b.colF !== frameNo - 1) fresh.add(b);
      let k = 0;
      for (let c = 0; c < ncont; c++) {
        const ct = cpool[c], a = ct.a, b = ct.b;
        if (a.dead || fresh.has(a) || a.sv !== ct.sva) continue;
        if (b) { if (b.dead || fresh.has(b) || b.sv !== ct.svb || rel(a, b) >= vLim) continue; }
        else if (spd(a) >= vLim) continue;
        if (k !== c) { cpool[c] = cpool[k]; cpool[k] = ct; }
        k++;
      }
      ncont = k;
      for (const b of awake) if (!fresh.has(b)) { b.ncontact = 0; b.colF = frameNo; }
      for (let c = 0; c < ncont; c++) { const ct = cpool[c]; refreshContact(ct); ct.a.ncontact++; if (act(ct.b)) ct.b.ncontact++; }
    } else ncont = 0;
    for (const b of awake) {
      b.age += dt;
      bounds(b, .05 + Math.sqrt(b.vx * b.vx + b.vy * b.vy + b.vz * b.vz) * dt);
      if (!fresh || fresh.has(b) || spd(b) >= vLim) collide(b, dt);
    }
    // broad phase: spatial hash on 2 m cells of the moving pieces; each piece that does not move (asleep, or
    // held for this step) then looks up the cells it covers. (All pieces went into the hash before, and in a
    // collapse that has mostly come to rest every step sorted through hundreds of pairs of resting pieces.)
    const hash = new Map(), CS = 2, tested = new Set();
    const pair = (a, b) => {
      // in the step of the slow pieces the fast ones are left out: held, a small stone was a wall that a
      // heavy piece of a structure was pushed off by its whole overlap, through its joints (an arch fell
      // further); the fast piece meets them in its own steps, where it is the one that gives way
      if (part && !part.fast && (a.pin || b.pin)) return;
      const ab = a.aabb, bb = b.aabb;
      if (ab[0] > bb[3] || bb[0] > ab[3] || ab[1] > bb[4] || bb[1] > ab[4] || ab[2] > bb[5] || bb[2] > ab[5]) return;
      if (a.partners.has(b)) return;
      const key = a.id < b.id ? a.id * 1048576 + b.id : b.id * 1048576 + a.id;
      if (tested.has(key)) return;
      tested.add(key);
      if (fresh && !fresh.has(a) && !fresh.has(b) && rel(a, b) < vLim) return;
      collidePair(a, b, dt);
    };
    for (const b of awake) {
      const x0 = Math.floor(b.aabb[0] / CS), y0 = Math.floor(b.aabb[1] / CS), z0 = Math.floor(b.aabb[2] / CS);
      const x1 = Math.floor(b.aabb[3] / CS), y1 = Math.floor(b.aabb[4] / CS), z1 = Math.floor(b.aabb[5] / CS);
      for (let z = z0; z <= z1; z++) for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) {
        const k = (x + 512) + 1024 * ((y + 64) + 256 * (z + 512));
        let l = hash.get(k); if (!l) hash.set(k, l = []);
        l.push(b);
      }
    }
    for (const l of hash.values()) for (let i = 0; i < l.length; i++) for (let k = i + 1; k < l.length; k++) pair(l[i], l[k]);
    if (hash.size) for (const b of bodies) {
      if (act(b) || b.dead) continue;
      const x0 = Math.floor(b.aabb[0] / CS), y0 = Math.floor(b.aabb[1] / CS), z0 = Math.floor(b.aabb[2] / CS);
      const x1 = Math.floor(b.aabb[3] / CS), y1 = Math.floor(b.aabb[4] / CS), z1 = Math.floor(b.aabb[5] / CS);
      for (let z = z0; z <= z1; z++) for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) {
        const l = hash.get((x + 512) + 1024 * ((y + 64) + 256 * (z + 512)));
        if (l) for (const a of l) pair(a, b);
      }
    }
    const tC = performance.now();
    // ---- islands: joints tie a moving piece to its neighbours, which wakes them (sleeping: see below) ----
    // Only joints with a moving piece at one end (or both) join pieces into one island here, so waking
    // spreads from what moves rather than through a whole heap at once: a piece that moves joins its
    // neighbours to its island, which wakes them. For
    // waking, "moves" means it has speed: a piece just woken has none until something moves it, and counting
    // it as moving woke its neighbours, and theirs, through the whole heap.
    for (let i = 0; i < bodies.length; i++) bodies[i].bi = i;          // index of each piece, for the unions below
    const fastB = b => !b.sleep && (b.vx * b.vx + b.vy * b.vy + b.vz * b.vz > .02 || b.wx * b.wx + b.wy * b.wy + b.wz * b.wz > .04);
    const islands = (mov) => {
      const par = bodies.map((_, i) => i);
      for (const j of joints) if (j.b2 && (mov(j.b1) || mov(j.b2))) { const x = find(par, j.b1.bi), y = find(par, j.b2.bi); if (x !== y) par[x] = y; }
      return par;
    };
    let par = islands(fastB);
    // a sleeping piece is woken by a real hit (approach > 0.6 m/s), not by something resting on it;
    // settled rubble (frozen) only by a hard one (1.5 m/s), or as usual when what it lies on moves
    const moving = new Uint8Array(bodies.length);
    for (let c = 0; c < ncont; c++) {
      const ct = cpool[c];
      if (!ct.b) continue;
      const fast = (o) => o.vx * o.vx + o.vy * o.vy + o.vz * o.vz > .64;      // its support or neighbour is moving away
      if (ct.b.sleep && (ct.vn0 < (ct.b.frozen ? -1.5 : -.6) || fast(ct.a))) moving[find(par, ct.b.bi)] = 1;
      if (ct.a.sleep && (ct.vn0 < (ct.a.frozen ? -1.5 : -.6) || fast(ct.b))) moving[find(par, ct.a.bi)] = 1;
    }
    bodies.forEach((b, i) => { if (fastB(b)) moving[find(par, i)] = 1; });
    const woken = [];
    bodies.forEach((b, i) => { if (b.sleep && moving[find(par, i)]) { b.sleep = false; b.still = 0; b.frozen = false; b.slowT = b.restT = b.gstill = b.holdT = 0; b.hold = null; b.dirty = true; bounds(b, .05); woken.push(b); } });
    // A piece woken while the fast ones are held, joined to one of them, joins them: it is held now and moves
    // with them in their short steps. (Moving on its own it was tied to a held piece, as to the ground, and
    // in their steps they were tied to it: the joint between them took the whole fall and broke.)
    if (part && !part.fast) for (let q = 0; q < woken.length; q++) {
      const b = woken[q]; if (b.pin) continue;
      if (b.joints.some(j => !j.broken && j.b2 && (j.b1 === b ? j.b2 : j.b1).pin)) {
        b.pin = true; part.set.add(b);
        for (const j of b.joints) { const o = j.b1 === b ? j.b2 : j.b1; if (!j.broken && o && !o.pin && woken.includes(o)) woken.push(o); }
      }
    }
    for (const b of woken) if (!b.pin) collide(b, dt);    // (woken while held: it is collision-tested in its own step)
    const live = bodies.filter(b => !b.sleep && !b.pin);
    for (const b of live) b.mvF = frameNo;               // it moves in this step (see worldPts)
    const liveJ = joints.filter(j => act(j.b1) || act(j.b2));
    // ---- substeps ----
    const nsub = Math.max(2, Math.ceil(dt * (liveJ.length ? 180 : 150)), part && part.subs || 0), h = dt / nsub, h2 = h * h;
    for (const j of liveJ) { j.fs[0] = j.fs[1] = j.fs[2] = 0; j.ms[0] = j.ms[1] = j.ms[2] = 0; }
    const cf = new Float64Array(ncont);
    const tS0 = performance.now();
    for (let s = 0; s < nsub; s++) {
      for (const b of live) {
        b.px = b.x; b.py = b.y; b.pz = b.z; b.pqx = b.qx; b.pqy = b.qy; b.pqz = b.qz; b.pqw = b.qw;
        b.vy -= G * h;
        b.x += b.vx * h; b.y += b.vy * h; b.z += b.vz * h;
        rotate(b, b.wx * h, b.wy * h, b.wz * h);
        updIw(b);
      }
      for (const j of liveJ) if (!j.broken) solveJoint(j, h2);
      for (let c = 0; c < ncont; c++) { solveContact(cpool[c], h); cf[c] += cpool[c].lam; }
      for (const b of live) {
        b.vx = (b.x - b.px) / h; b.vy = (b.y - b.py) / h; b.vz = (b.z - b.pz) / h;
        // angular velocity from the orientation change
        let dx = b.qx * b.pqw - b.qw * b.pqx - b.qy * b.pqz + b.qz * b.pqy;
        let dy = b.qy * b.pqw - b.qw * b.pqy - b.qz * b.pqx + b.qx * b.pqz;
        let dz = b.qz * b.pqw - b.qw * b.pqz - b.qx * b.pqy + b.qy * b.pqx;
        const dw = b.qw * b.pqw + b.qx * b.pqx + b.qy * b.pqy + b.qz * b.pqz;
        const sg = dw < 0 ? -2 / h : 2 / h;
        b.wx = dx * sg; b.wy = dy * sg; b.wz = dz * sg;
      }
      for (let c = 0; c < ncont; c++) contactVelocity(cpool[c], h);
      for (const b of live) {
        const slow = b.ncontact > 0 && b.vx * b.vx + b.vy * b.vy + b.vz * b.vz < .25;
        const k = Math.exp(-(slow ? 3 : .08) * h); b.wx *= k; b.wy *= k; b.wz *= k;
        if (slow) { const kl = Math.exp(-1.5 * h); b.vx *= kl; b.vz *= kl; }
        const v = Math.sqrt(b.vx * b.vx + b.vy * b.vy + b.vz * b.vz); if (v > 60) { b.vx *= 60 / v; b.vy *= 60 / v; b.vz *= 60 / v; }
        const w = Math.sqrt(b.wx * b.wx + b.wy * b.wy + b.wz * b.wz); if (w > 25) { b.wx *= 25 / w; b.wy *= 25 / w; b.wz *= 25 / w; }
      }
    }
    const tS1 = performance.now();
    // momentum given to held pieces (normal impulse of each contact over the step) goes to their velocity
    for (let c = 0; c < ncont; c++) cpool[c].kf = 1;
    if (part) for (let c = 0; c < ncont; c++) {
      const ct = cpool[c], a = ct.a, b = ct.b;
      if (!b) continue;
      const pa = a.pin && !a.sleep && !a.dead, pb = b.pin && !b.sleep && !b.dead;
      if (pa === pb) continue;
      let J = cf[c] / h + ct.jv; if (!(J > 0)) continue;
      // the step took the held piece as immovable: of that impulse it gets the share it would have taken
      // moving (by the two generalised masses at the contact), or a light piece under a heavy one is shot away
      const o = pa ? a : b, m = pa ? b : a, nx = ct.n[0], ny = ct.n[1], nz = ct.n[2];
      rot(m, (pa ? ct.rb : ct.ra)[0], (pa ? ct.rb : ct.ra)[1], (pa ? ct.rb : ct.ra)[2]);
      const wm = wPos(m, RX, RY, RZ, nx, ny, nz);
      const r = pa ? ct.ra : ct.rb; rot(o, r[0], r[1], r[2]);
      { const cx = RY * nz - RZ * ny, cy = RZ * nx - RX * nz, cz = RX * ny - RY * nx, I = o.Iw;
        const wo = o.im + cx * (I[0] * cx + I[1] * cy + I[2] * cz) + cy * (I[3] * cx + I[4] * cy + I[5] * cz) + cz * (I[6] * cx + I[7] * cy + I[8] * cz);
        ct.kf = wm / (wm + wo); J *= ct.kf; }          // (kf: the impact reported below is scaled the same way)
      const s = pa ? J : -J, px = s * nx, py = s * ny, pz = s * nz;
      o.vx += px * o.im; o.vy += py * o.im; o.vz += pz * o.im;
      const cx = RY * pz - RZ * py, cy = RZ * px - RX * pz, cz = RX * py - RY * px, I = o.Iw;
      o.wx += I[0] * cx + I[1] * cy + I[2] * cz; o.wy += I[3] * cx + I[4] * cy + I[5] * cz; o.wz += I[6] * cx + I[7] * cy + I[8] * cz;
    }
    /* ---- impacts: every contact that closed faster than HIT_V, with the impulse it took (N s) ----
       The positional multipliers of XPBD are impulses times h, so the normal impulse over the frame is
       sum(lambda) / h, plus the restitution impulse. A resting contact closes at ~0 m/s and is never
       reported, however much it carries. */
    hits.length = 0;
    for (let c = 0; c < ncont; c++) {
      const ct = cpool[c];
      if (ct.vn0 > -HIT_V) continue;
      const J = (cf[c] / h + ct.jv) * ct.kf;
      if (J <= 0) continue;
      rot(ct.a, ct.ra[0], ct.ra[1], ct.ra[2]);
      hits.push({ a: ct.a, b: ct.b, cell: ct.cell, x: ct.a.x + RX, y: ct.a.y + RY, z: ct.a.z + RZ, nx: ct.n[0], ny: ct.n[1], nz: ct.n[2], vn: -ct.vn0, J });
    }
    // elastic energy stored in the connections: 1/2 F^2 / k for each spring
    if (opt.elastic) { const s = 1 / opt.stiff; for (const j of liveJ) if (!j.broken) j.ee = .5 * s * (j.fN * j.fN * j.cN + j.fV * j.fV * j.cV + j.mB * j.mB * j.cM + j.mT * j.mT * j.cT); }
    let ee = 0; for (const j of joints) ee += opt.elastic ? j.ee : 0;
    stepLoss += mech0 - mechE() - (ee - elPrev); elPrev = ee;
    stats.elastic = ee; stats.plasticW = plasticW; stats.stepLoss = stepLoss;
    // bending use of each working connection this frame (moment / plastic moment), for brittle breaks
    for (const j of liveJ) if (!j.broken) { const ms = j.ms; j.mUse = Math.sqrt(ms[0] * ms[0] + ms[1] * ms[1] + ms[2] * ms[2]) / (nsub * h2) / (j.mCap || j.M0 || 1); }
    // ---- forces passed to the static structure (smoothed) ----
    const beta = 1 - Math.exp(-dt / .15);
    for (const b of live) {
      b.ldF.clear();
    }
    for (let c = 0; c < ncont; c++) {
      const ct = cpool[c];
      if (ct.cell < 0 || cf[c] <= 0 || !act(ct.a)) continue;
      const f = cf[c] / nsub / h2;                        // average normal force this frame, N
      let v = ct.a.ldF.get(ct.cell); if (!v) ct.a.ldF.set(ct.cell, v = [0, 0, 0]);
      v[0] -= f * ct.n[0]; v[1] -= f * ct.n[1]; v[2] -= f * ct.n[2];
    }
    for (const b of live) {
      for (const [k, v] of b.ld) { const n = b.ldF.get(k); for (let i = 0; i < 3; i++) v[i] += beta * ((n ? n[i] : 0) - v[i]); if (!n && Math.abs(v[1]) + Math.abs(v[0]) + Math.abs(v[2]) < 50) b.ld.delete(k); }
      for (const [k, n] of b.ldF) if (!b.ld.has(k)) b.ld.set(k, n.map(x => x * beta));
    }
    for (const j of liveJ) if (!j.b2 && !j.broken) {
      for (let i = 0; i < 3; i++) { j.F[i] += beta * (j.fs[i] / nsub / h2 - j.F[i]); j.M[i] += beta * (j.ms[i] / nsub / h2 - j.M[i]); }
    }
    // ---- sleep ----
    // Loose rubble that has lain on something for a while stops being simulated (frozen): a loose piece
    // asleep for FREEZE_T, or one that has only crept or rocked (under 0.2 m/s) lying on something for
    // SETTLE_T. Frozen pieces wake only for a hard hit, a blast, or what they lie on moving or going; small
    // knocks around them no longer do. Only loose pieces: one still joined to others or to the structure is
    // part of what stands (or is slowly giving way), and is never frozen.
    // Staying put: a piece wedged in rubble can vibrate at 1 m/s for good (overlaps pushed apart every
    // substep) without going anywhere, so its speed never says it has stopped. holdT is how long it has
    // stayed within 5 cm and 6 degrees of where it was; over HOLD_T it counts as still, however it shakes.
    for (const b of live) {
      const r = b.hold;
      if (!r || (b.x - r[0]) ** 2 + (b.y - r[1]) ** 2 + (b.z - r[2]) ** 2 > .0025 || Math.abs(b.qx * r[3] + b.qy * r[4] + b.qz * r[5] + b.qw * r[6]) < .9988) {
        b.hold = [b.x, b.y, b.z, b.qx, b.qy, b.qz, b.qw]; b.holdT = 0;
      } else b.holdT += dt;
    }
    for (const b of live) {
      const v2 = b.vx * b.vx + b.vy * b.vy + b.vz * b.vz, w2 = b.wx * b.wx + b.wy * b.wy + b.wz * b.wz;
      b.still = v2 < .02 && w2 < .04 ? b.still + dt : 0;
      b.slowT = !b.joints.length && b.ncontact > 0 && v2 < .04 && w2 < .04 ? (b.slowT || 0) + dt : 0;
      if (b.slowT > SETTLE_T || (!b.joints.length && b.ncontact > 0 && b.holdT > HOLD_T)) { b.sleep = true; b.frozen = true; b.vx = b.vy = b.vz = b.wx = b.wy = b.wz = 0; }
      b.dirty = true;
    }
    if (!part || !part.fast) for (const b of bodies) {      // once a frame (the short steps of the fast pieces leave it out)
      if (b.joints.length) { b.frozen = false; b.restT = 0; continue; }
      if (b.sleep && !b.frozen && (b.restT = (b.restT || 0) + dt) > FREEZE_T) b.frozen = true;
    }
    // Going to sleep: awake pieces joined to each other sleep together, once every one of them is still.
    // (Before, each still piece could sleep on its own; at the start of a collapse the base of a structure
    // moves slowly, so its pieces fell asleep first, and asleep they hold like the ground: the building above
    // hung on them and stayed up.) Pieces already asleep are left out, so a heap need not wake as one.
    par = bodies.map((_, i) => i);
    for (const j of joints) if (j.b2 && !j.broken && act(j.b1) && act(j.b2)) { const x = find(par, j.b1.bi), y = find(par, j.b2.bi); if (x !== y) par[x] = y; }
    // A group counts as still when it moves as a whole hardly at all (mass-weighted mean speed under
    // 0.14 m/s, no piece over 0.5 m/s) for half a second: a few pieces jittering in a big jointed heap
    // no longer keep it awake for good, while a structure that has started to fall (its top moving fast)
    // stays awake.
    const nB = bodies.length, gM = new Float64Array(nB), gE = new Float64Array(nB), gMax = new Float64Array(nB);
    bodies.forEach((b, i) => {
      if (!act(b)) return;
      const r = find(par, i), v2 = b.holdT > HOLD_T ? 0 : b.vx * b.vx + b.vy * b.vy + b.vz * b.vz + .4 * b.rad * b.rad * (b.wx * b.wx + b.wy * b.wy + b.wz * b.wz);
      gM[r] += b.M; gE[r] += b.M * v2; if (v2 > gMax[r]) gMax[r] = v2;
    });
    bodies.forEach((b, i) => { if (!act(b)) return; const r = find(par, i); b.gstill = gE[r] < .02 * gM[r] && gMax[r] < .25 ? (b.gstill || 0) + dt : 0; });
    const ready = new Uint8Array(bodies.length).fill(1);
    bodies.forEach((b, i) => { if (act(b) && (b.gstill || 0) < .5) ready[find(par, i)] = 0; });
    bodies.forEach((b, i) => { if (act(b) && ready[find(par, i)]) { b.sleep = true; b.vx = b.vy = b.vz = b.wx = b.wy = b.wz = 0; } });
    stats.awake = bodies.filter(b => !b.sleep).length; stats.sleeping = bodies.length - stats.awake; stats.contacts = ncont; stats.joints = joints.length;
    if (part) for (const b of bodies) b.pin = false;
    stats.activeJoints = liveJ.length; stats.substeps = nsub; stats.ms = performance.now() - t0; stats.msCollide = tC - t0; stats.msSolve = tS1 - tS0;
    return broke;
  }

  // loads that the pieces put on the static structure: cell -> [fx,fy,fz,mx,my,mz]
  function staticLoads() {
    const out = new Map();
    const add = (c, f, m, s) => { let v = out.get(c); if (!v) out.set(c, v = [0, 0, 0, 0, 0, 0]); for (let i = 0; i < 3; i++) { v[i] += f[i] * s; if (m) v[3 + i] += m[i] * s; } };
    for (const b of bodies) for (const [c, f] of b.ld) add(c, f, null, 1);
    for (const j of joints) if (!j.b2 && j.scells && j.scells.length) { const s = 1 / j.scells.length; for (const c of j.scells) add(c, j.F, j.M, s); }
    return out;
  }

  // split a free body into parts (Voronoi on its voxels); returns the new bodies
  function split(b, parts, minN) {
    if (b.joints.length || b.n < 2 * minN) return null;
    const seeds = [];
    for (let s = 0; s < parts; s++) seeds.push((Math.random() * b.n) | 0);
    const grp = seeds.map(() => []);
    for (let v = 0; v < b.n; v++) {
      let best = 0, bd = 1e9;
      seeds.forEach((s, i) => { const d = (b.loc[v * 3] - b.loc[s * 3]) ** 2 + (b.loc[v * 3 + 1] - b.loc[s * 3 + 1]) ** 2 + (b.loc[v * 3 + 2] - b.loc[s * 3 + 2]) ** 2; if (d < bd) { bd = d; best = i; } });
      grp[best].push(v);
    }
    // merge groups that are too small into the largest
    grp.sort((x, y) => y.length - x.length);
    while (grp.length > 1 && grp[grp.length - 1].length < minN) grp[0].push(...grp.pop());
    if (grp.length < 2) return null;
    const out = [];
    for (const g of grp) {
      const n = g.length, ints = new Int32Array(n * 3), mats = new Uint8Array(n), cols = new Float32Array(n * 3), cells = new Int32Array(n);
      g.forEach((v, i) => {
        ints[i * 3] = b.ints[v * 3]; ints[i * 3 + 1] = b.ints[v * 3 + 1]; ints[i * 3 + 2] = b.ints[v * 3 + 2];
        mats[i] = b.mats[v]; cols[i * 3] = b.cols[v * 3]; cols[i * 3 + 1] = b.cols[v * 3 + 1]; cols[i * 3 + 2] = b.cols[v * 3 + 2]; cells[i] = b.cells[v];
      });
      // lattice (0,0,0) sits at local position loc[v] - ints[v]*A for any voxel v
      const v0 = 0;
      rot(b, b.loc[v0 * 3] - b.ints[v0 * 3] * A, b.loc[v0 * 3 + 1] - b.ints[v0 * 3 + 1] * A, b.loc[v0 * 3 + 2] - b.ints[v0 * 3 + 2] * A);
      const ox = b.x + RX, oy = b.y + RY, oz = b.z + RZ;
      // velocity at the frame origin: v + w x (o - x)
      const vx = b.vx + b.wy * RZ - b.wz * RY, vy = b.vy + b.wz * RX - b.wx * RZ, vz = b.vz + b.wx * RY - b.wy * RX;
      out.push(makeBody({ ints, mats, cols, cells, qx: b.qx, qy: b.qy, qz: b.qz, qw: b.qw, ox, oy, oz, vx, vy, vz, wx: b.wx, wy: b.wy, wz: b.wz }));
    }
    for (const nb of out) { nb.age = b.age; nb.fracT = 1; nb.hitT = b.hitT; }
    removeBody(b);
    return out;
  }

  /* Cut a body into the given groups of its voxels (arrays of voxel indices), each a new body with its own
     mass, centre of mass and inertia (makeBody computes them). vel(group, comX, comY, comZ) returns
     [vx, vy, vz, wx, wy, wz] for the new body's centre of mass, or null to keep the motion of the old body
     there (v + w x r). The old body is removed (its connections go silently: the caller remakes them). */
  function partition(b, groups, vel) {
    const out = [];
    for (const g of groups) {
      const n = g.length, ints = new Int32Array(n * 3), mats = new Uint8Array(n), cols = new Float32Array(n * 3), cells = new Int32Array(n);
      g.forEach((v, i) => {
        ints[i * 3] = b.ints[v * 3]; ints[i * 3 + 1] = b.ints[v * 3 + 1]; ints[i * 3 + 2] = b.ints[v * 3 + 2];
        mats[i] = b.mats[v]; cols[i * 3] = b.cols[v * 3]; cols[i * 3 + 1] = b.cols[v * 3 + 1]; cols[i * 3 + 2] = b.cols[v * 3 + 2]; cells[i] = b.cells[v];
      });
      rot(b, b.loc[g[0] * 3] - b.ints[g[0] * 3] * A, b.loc[g[0] * 3 + 1] - b.ints[g[0] * 3 + 1] * A, b.loc[g[0] * 3 + 2] - b.ints[g[0] * 3 + 2] * A);
      // the lattice origin of the group (same lattice as b): ints are kept, so lattice (0,0,0) is the same point
      const ox = b.x + RX, oy = b.y + RY, oz = b.z + RZ;
      const vx = b.vx + b.wy * RZ - b.wz * RY, vy = b.vy + b.wz * RX - b.wx * RZ, vz = b.vz + b.wx * RY - b.wy * RX;
      const nb = makeBody({ ints, mats, cols, cells, qx: b.qx, qy: b.qy, qz: b.qz, qw: b.qw, ox, oy, oz, vx, vy, vz, wx: b.wx, wy: b.wy, wz: b.wz });
      const u = vel && vel(g, nb.x, nb.y, nb.z);
      if (u) { nb.vx = u[0]; nb.vy = u[1]; nb.vz = u[2]; nb.wx = u[3]; nb.wy = u[4]; nb.wz = u[5]; }
      nb.age = b.age; nb.fracT = b.fracT; nb.spallT = b.spallT; nb.hitT = b.hitT;
      out.push(nb);
    }
    removeBody(b);
    return out;
  }

  // a free body whose voxels no longer all touch falls apart into its connected parts
  function splitComponents(b) {
    if (b.joints.length || b.n < 2) return null;
    const comp = new Int32Array(b.n).fill(-1), groups = [];
    const at = (i, j, k) => i < 0 || j < 0 || k < 0 || i >= b.nx || j >= b.ny || k >= b.nz ? 0 : b.occ[i + b.nx * (j + b.ny * k)];
    for (let s = 0; s < b.n; s++) {
      if (comp[s] >= 0) continue;
      const g = [s]; comp[s] = groups.length;
      for (let h = 0; h < g.length; h++) {
        const v = g[h], i = b.ints[v * 3] - b.i0, j = b.ints[v * 3 + 1] - b.j0, k = b.ints[v * 3 + 2] - b.k0;
        for (const [di, dj, dk] of DIRS) { const o = at(i + di, j + dj, k + dk) - 1; if (o >= 0 && comp[o] < 0) { comp[o] = groups.length; g.push(o); } }
      }
      groups.push(g);
    }
    if (groups.length < 2) return null;
    const out = [];
    for (const g of groups) {
      const n = g.length, ints = new Int32Array(n * 3), mats = new Uint8Array(n), cols = new Float32Array(n * 3), cells = new Int32Array(n);
      g.forEach((v, i) => {
        ints[i * 3] = b.ints[v * 3]; ints[i * 3 + 1] = b.ints[v * 3 + 1]; ints[i * 3 + 2] = b.ints[v * 3 + 2];
        mats[i] = b.mats[v]; cols[i * 3] = b.cols[v * 3]; cols[i * 3 + 1] = b.cols[v * 3 + 1]; cols[i * 3 + 2] = b.cols[v * 3 + 2]; cells[i] = b.cells[v];
      });
      rot(b, b.loc[0] - b.ints[0] * A, b.loc[1] - b.ints[1] * A, b.loc[2] - b.ints[2] * A);
      const ox = b.x + RX, oy = b.y + RY, oz = b.z + RZ;
      const vx = b.vx + b.wy * RZ - b.wz * RY, vy = b.vy + b.wz * RX - b.wx * RZ, vz = b.vz + b.wx * RY - b.wy * RX;
      out.push(makeBody({ ints, mats, cols, cells, qx: b.qx, qy: b.qy, qz: b.qz, qw: b.qw, ox, oy, oz, vx, vy, vz, wx: b.wx, wy: b.wy, wz: b.wz }));
    }
    for (const nb of out) { nb.age = b.age; nb.fracT = b.fracT; nb.spallT = b.spallT; nb.hitT = b.hitT; }
    removeBody(b);
    return out;
  }

  root.PHYS = {
    bodies, joints, stats, hits, makeBody, partition,
    // world positions of all current contact points (debug view)
    contactPoints(out, max) { let n = 0; for (let c = 0; c < ncont && n < max; c++) { const ct = cpool[c]; rot(ct.a, ct.ra[0], ct.ra[1], ct.ra[2]); out[n * 3] = ct.a.x + RX; out[n * 3 + 1] = ct.a.y + RY; out[n * 3 + 2] = ct.a.z + RZ; n++; } return n; }, removeBody, carve, makeJoint, breakJoint, velImpulse, step, staticLoads, split, splitComponents, voxelWorld, wake, rot, irot, get R() { return [RX, RY, RZ]; },
    // allocation-free versions for hot loops: result in o[0..2]
    rotTo(b, x, y, z, o) { rot(b, x, y, z); o[0] = RX; o[1] = RY; o[2] = RZ; },
    irotTo(b, x, y, z, o) { irot(b, x, y, z); o[0] = RX; o[1] = RY; o[2] = RZ; },
    setEnv(e) { env = e; },
    hinge, events,
    clear() { events.length = 0; bodies.length = 0; joints.length = 0; stats.buckled = 0; plasticW = 0; stats.plasticW = 0; stats.elastic = 0; stepLoss = 0; elPrev = 0; stats.stepLoss = 0; },
    opt,
    // kinetic energy of a body: translation plus rotation (1/2 w.I.w in body axes), J
    kinetic(b) { irot(b, b.wx, b.wy, b.wz); const I = b.I0, x = RX, y = RY, z = RZ; return .5 * b.M * (b.vx * b.vx + b.vy * b.vy + b.vz * b.vz) + .5 * (I[0] * x * x + I[1] * y * y + I[2] * z * z + 2 * (I[3] * x * y + I[4] * x * z + I[5] * y * z)); },
    wakeBox(x0, y0, z0, x1, y1, z1) { for (const b of bodies) if (b.sleep && b.x + b.rad > x0 && b.x - b.rad < x1 && b.y + b.rad > y0 && b.y - b.rad < y1 && b.z + b.rad > z0 && b.z - b.rad < z1) { wake(b); b.dirty = true; } },
    DUCT
  };
})(typeof self !== 'undefined' ? self : this);
