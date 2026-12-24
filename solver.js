/* Structural solver: linear-elastic static analysis of the voxel structure.

   Model: every solid voxel is a node with 6 degrees of freedom (3 displacements, 3 rotations).
   Each pair of face-adjacent bonded voxels is joined by a 3D Timoshenko beam element of length a
   and square a x a section, so the lattice carries axial force, shear in two planes, bending about
   two axes and torsion, as in a frame/grillage analysis. Materials meeting at a joint act in
   series. Voxels on the ground are held by fixed foundation beams.

   Poisson effect: a lattice of independent bonds has none (a bar pulled along x does not get thinner).
   Each voxel therefore also carries a volumetric term 1/2 kappa a^3 (ex + ey + ez)^2 in the strains its
   intact bonds give it, and intact bonds carry E/(1+nu) axially; kappa depends on how many directions
   the voxel has bonds in, so that a bar gets E (uniaxial stress), a one-voxel wall or slab gets
   E/(1-nu^2) in its plane (plane stress) and a solid block the full 3D law (lambda + 2 mu, lambda).

   Loads: self-weight of every voxel (rho * a^3 * g) times a load factor, plus the forces and
   moments that debris and hanging pieces (simulated in physics.js) put on the structure.

   Solve K u = f by preconditioned conjugate gradients (matrix-free). The preconditioner is
   block-Jacobi (exact inverse of each node's 6x6 block) plus a coarse correction in which the
   structure is cut into blocks of voxels that may each move as a rigid body (6 modes per block);
   that coarse problem is solved exactly, which removes the slow global bending modes.

   Checks per joint, from the end forces: extreme-fibre normal stress N/A +- (|My|+|Mz|)/S against
   tensile and compressive strength, and shear 1.5 V/A + T/(0.208 a^3) against shear strength.
   Utilisation = worst ratio. Joints above 1 fail. */
(function (root) {
  const inWorker = typeof WorkerGlobalScope !== 'undefined' && self instanceof WorkerGlobalScope;
  if (inWorker) importScripts('structures.js' + self.location.search);
  const { A: a, W, H, D, N, RUBBLE, MATS, I } = root.VOX;
  // Shear stiffness of a bond. In a wall or slab several voxels thick, pure shear of the material puts half the
  // shear strain on the bonds along x and half on those along y, and each face passes its shear through one bond,
  // so for the lattice to have the material's shear modulus G a bond needs shear stiffness 2 G a, i.e. 1 + PHI = E/(2G)
  // = 1 + NU. (The single-beam value PHI = 12 E I / (kappa G A a^2) = 2(1 + NU)/kappa left walls and slabs about
  // 3x too soft in shear; a chain of single voxels barely notices either way, under 0.3% at length 15 x depth.)
  const G = 9.81, NU = 0.2, PHI = NU;
  const Ia = a ** 4 / 12, Ja = 0.1406 * a ** 4;
  // per unit Young's modulus
  const cEA = a * a / a, cGJ = Ja / (2 * (1 + NU)) / a;
  const K1 = 12 * Ia / (a ** 3 * (1 + PHI)), K2 = 6 * Ia / (a * a * (1 + PHI));
  const K3 = (4 + PHI) * Ia / (a * (1 + PHI)), K4 = (2 - PHI) * Ia / (a * (1 + PHI));
  const AREA = a * a, SMOD = a ** 3 / 6, STOR = 0.208 * a ** 3;
  const AX = 1 / (1 + NU);                         // axial share of an intact bond (2 mu = E / (1 + nu))
  // volumetric modulus kappa / E for a voxel with bonds in 1, 2 or 3 directions (see the Poisson note above)
  const KAPPA = [0, NU / (1 + NU), NU / (1 - NU * NU), NU / ((1 + NU) * (1 - 2 * NU))];
  let CB = 8;                                       // coarse block edge, in voxels (8: half the time of 6 to the same answer)
  const NS = m => (m & 127) === 3 || (m & 127) === 12;   // non-structural cladding (glass, sheet): weight only, hung on its host

  // joint state bits in brk[cell], per positive direction d = 0 (x), 1 (y), 2 (z):
  //   1 << d  broken (no connection)      8 << d  cracked / plastic hinge (compression and some shear only)
  const CRACK_BEND = 0.05;                          // bending/torsion stiffness left in a cracked joint
  const ROT_CAP = 0.03;                             // plastic rotation capacity of a hinge, radians
  const OPEN_CAP = 0.015;                           // a no-tension joint that opens wider than this (m) has come apart
  const MU = 0.6;                                   // friction coefficient for shear across a joint under compression
  const DEF_CAP = 0.03;                             // a joint deformed more than 3 cm (net of rigid rotation) has failed:
                                                    // elastic joints move < 1 mm, so this only fires in a mechanism
  const health = (hl, c) => hl ? Math.max(.05, hl[c] / 255) : 1;
  function props(m, h = 1) {
    const p = MATS[m & 127];
    if (m & RUBBLE) return { E: p.E * 0.1, ft: 2e4, fc: p.fc * 0.5 * h, fs: 1e5, rho: p.rho, brittle: true, tres: 0 };
    return { E: p.E * (.3 + .7 * h), ft: p.ft * h, fc: p.fc * h, fs: p.fs * h, rho: p.rho, brittle: p.id === 3, tres: p.tres };
  }

  let prevMap = new Int32Array(N).fill(-1), prevU = null;
  // which cracked joints of a no-tension material were pulled open in the last solve (same bit layout as brk 1<<d)
  const openBits = new Uint8Array(N);

  function analyse(mat, brk, opt) {
    const t0 = performance.now();
    const lf = opt.lf || 1, tol = opt.tol || 1e-4, maxIt = opt.maxIt || 2000, hl = opt.health, etol = opt.etol || 0;
    // ---- nodes: everything bonded to the ground ----
    const map = new Int32Array(N).fill(-1), cells = [];
    if (opt.cb) CB = opt.cb;
    // rubble heaped on the ground carries nothing but itself straight into the ground: leave it out
    const skip = new Uint8Array(N);
    let heaped = 0;
    for (let z = 0; z < D; z++) for (let x = 0; x < W; x++) for (let y = 0; y < H; y++) {
      const c = I(x, y, z);
      if (!(mat[c] & RUBBLE)) break;
      skip[c] = 1; heaped++;
    }
    for (let z = 0; z < D; z++) for (let x = 0; x < W; x++) { const c = I(x, 0, z); if (mat[c] && !NS(mat[c]) && !skip[c]) { map[c] = cells.length; cells.push(c); } }
    for (let h = 0; h < cells.length; h++) {
      const c = cells[h], x = c % W, y = ((c / W) | 0) % H, z = (c / (W * H)) | 0;
      const nb = (ok, d) => { if (ok && mat[d] && !NS(mat[d]) && !skip[d] && map[d] < 0) { map[d] = cells.length; cells.push(d); } };
      nb(x < W - 1 && !(brk[c] & 1), c + 1); nb(x > 0 && !(brk[c - 1] & 1), c - 1);
      nb(y < H - 1 && !(brk[c] & 2), c + W); nb(y > 0 && !(brk[c - W] & 2), c - W);
      nb(z < D - 1 && !(brk[c] & 4), c + W * H); nb(z > 0 && !(brk[c - W * H] & 4), c - W * H);
    }
    const nn = cells.length, nd = nn * 6;
    // ---- elements ----
    const bA = [], bB = [], bX = [], bE = [], bEb = [], bCr = [];
    const gN = [], gE = [];
    for (let k = 0; k < nn; k++) {
      const c = cells[k], x = c % W, y = ((c / W) | 0) % H, z = (c / (W * H)) | 0, pa = props(mat[c], health(hl, c));
      const add = (ok, bit, d, ax) => {
        if (!ok || (brk[c] & bit) || map[d] < 0) return;
        const pb = props(mat[d], health(hl, d)), e = 2 * pa.E * pb.E / (pa.E + pb.E), cr = (brk[c] & (bit << 3)) ? 1 : 0;
        // cracked: reinforced sections keep about half their axial stiffness; no-tension materials lose it while open
        let ea = e * AX;
        if (cr) ea = Math.min(pa.tres, pb.tres) > 0 ? e * 0.5 : (openBits[c] & bit) ? e * 1e-3 : e;
        bA.push(k); bB.push(map[d]); bX.push(ax); bE.push(ea); bEb.push(cr ? e * CRACK_BEND : e); bCr.push(cr);
      };
      add(x < W - 1, 1, c + 1, 0); add(y < H - 1, 2, c + W, 1); add(z < D - 1, 4, c + W * H, 2);
      if (y === 0) { gN.push(k); gE.push(pa.E); }
    }
    const nb = bA.length, ng = gN.length;
    // ---- buckling: reduction factor chi of the column each node belongs to ----
    const chiN = new Float32Array(nn).fill(1), chiAx = new Uint8Array(nn), chiDone = new Uint8Array(nn);
    const inModel = q => map[q] >= 0, bondOk = (lo, ax) => !(brk[lo] & (1 << ax)), matOf = q => mat[q], hpOf = q => health(hl, q);
    for (let k = 0; k < nn; k++) {
      if (chiDone[k]) continue;
      const col = root.VOX.column(cells[k], inModel, bondOk, matOf, hpOf);
      if (!col) { chiDone[k] = 1; continue; }
      for (const q of col.cells) { const kk = map[q]; if (kk >= 0 && !chiDone[kk]) { chiDone[kk] = 1; chiN[kk] = col.chi; chiAx[kk] = col.axis; } }
      chiDone[k] = 1; chiN[k] = Math.min(chiN[k], col.chi);
    }
    const BA = Int32Array.from(bA), BB = Int32Array.from(bB), BX = Uint8Array.from(bX), BE = Float64Array.from(bE), BEb = Float64Array.from(bEb), BCr = Uint8Array.from(bCr);
    const GN = Int32Array.from(gN), GE = Float64Array.from(gE);
    // ---- Poisson: each node's neighbours through intact bonds, per direction: [lower, upper] node index,
    // -1 none, -2 the ground (fixed); and kappa a^3 for the node ----
    const PN = new Int32Array(nn * 6).fill(-1), PK = new Float64Array(nn);
    for (let b = 0; b < bA.length; b++) if (!bCr[b]) { PN[bA[b] * 6 + bX[b] * 2 + 1] = bB[b]; PN[bB[b] * 6 + bX[b] * 2] = bA[b]; }
    for (let g = 0; g < gN.length; g++) PN[gN[g] * 6 + 2] = -2;
    // A direction takes part only where the node is bonded on both sides: a face is free to move along its
    // normal (no stress across a free surface), which a one-sided strain cannot express (a two-voxel slab
    // could not thin where it is stretched and thicken where it is compressed). A node bonded on one side
    // only in every direction (the end of a bar) keeps those directions.
    for (let k = 0; k < nn; k++) {
      const o = k * 6; let both = 0, one = 0;
      for (let d = 0; d < 3; d++) { const L = PN[o + d * 2] !== -1, R = PN[o + d * 2 + 1] !== -1; if (L && R) both++; else if (L || R) one++; }
      if (both) for (let d = 0; d < 3; d++) if (PN[o + d * 2] === -1 || PN[o + d * 2 + 1] === -1) PN[o + d * 2] = PN[o + d * 2 + 1] = -1;
      PK[k] = KAPPA[both || one] * props(mat[cells[k]], health(hl, cells[k])).E * a ** 3;
    }
    // trace of the strain at node k (sum of its normal strains along x, y, z)
    const ia2 = 1 / (2 * a), ia1 = 1 / a;
    function trace(x, k) {
      let t = 0;
      for (let d = 0, o = k * 6; d < 3; d++) {
        const L = PN[o + d * 2], R = PN[o + d * 2 + 1];
        if (R >= 0) t += L >= 0 ? (x[R * 6 + d] - x[L * 6 + d]) * ia2 : L === -2 ? x[R * 6 + d] * ia2 : (x[R * 6 + d] - x[o + d]) * ia1;
        else if (L !== -1) t += (x[o + d] - (L >= 0 ? x[L * 6 + d] : 0)) * ia1;
      }
      return t;
    }
    // forces of the volumetric terms: y += dW/du, W = 1/2 sum PK t^2
    function poisson(x, y) {
      for (let k = 0; k < nn; k++) {
        const f = PK[k] * trace(x, k); if (!f) continue;
        for (let d = 0, o = k * 6; d < 3; d++) {
          const L = PN[o + d * 2], R = PN[o + d * 2 + 1];
          if (R >= 0) {
            if (L !== -1) { y[R * 6 + d] += f * ia2; if (L >= 0) y[L * 6 + d] -= f * ia2; }
            else { y[R * 6 + d] += f * ia1; y[o + d] -= f * ia1; }
          } else if (L !== -1) { y[o + d] += f * ia1; if (L >= 0) y[L * 6 + d] -= f * ia1; }
        }
      }
    }

    // ---- loads ----
    const f = new Float64Array(nd);
    let weight = 0;
    for (let k = 0; k < nn; k++) { const w = MATS[mat[cells[k]] & 127].rho * a ** 3 * G * lf; f[k * 6 + 1] = -w; weight += w; }
    // cladding: each panel cell hangs on the structure above it (or, failing that, rests on what is below)
    let clad = 0;
    for (let c = 0; c < N; c++) {
      if (!mat[c] || !NS(mat[c])) continue;
      let host = -1;
      for (let d = c + W, s = 0; s < H && d < N; d += W, s++) { if (!mat[d] || brk[d - W] & 2) break; if (!NS(mat[d])) { host = map[d]; break; } }
      if (host < 0) for (let d = c - W, s = 0; s < H && d >= 0; d -= W, s++) { if (!mat[d] || brk[d] & 2) break; if (!NS(mat[d])) { host = map[d]; break; } }
      if (host < 0) continue;
      const w = MATS[mat[c] & 127].rho * a ** 3 * G * lf; f[host * 6 + 1] -= w; weight += w; clad++;
    }
    // loads from moving and resting debris, and from pieces hanging on the structure (forces and moments)
    let extW = 0;
    if (opt.ext) {
      const ec = opt.ext.cells, ef = opt.ext.f;
      for (let i = 0; i < ec.length; i++) {
        const k = map[ec[i]]; if (k < 0) continue;
        for (let d = 0; d < 6; d++) f[k * 6 + d] += ef[i * 6 + d];
        extW -= ef[i * 6 + 1];
      }
    }

    // apply one beam (node ia lower, ic upper along axis p). ia < 0 means fixed ground.
    function beam(x, y, ia, ic, p, ea, e) {
      const q = (p + 1) % 3, r = (p + 2) % 3;
      const xa = i => ia < 0 ? 0 : x[ia + i];
      let d = x[ic + p] - xa(p), F = ea * cEA * d;
      if (ia >= 0) y[ia + p] -= F; y[ic + p] += F;
      d = x[ic + 3 + p] - xa(3 + p); F = e * cGJ * d;
      if (ia >= 0) y[ia + 3 + p] -= F; y[ic + 3 + p] += F;
      let du = xa(q) - x[ic + q], ta = xa(3 + r), tc = x[ic + 3 + r];
      F = e * (K1 * du + K2 * (ta + tc));
      if (ia >= 0) { y[ia + q] += F; y[ia + 3 + r] += e * (K2 * du + K3 * ta + K4 * tc); }
      y[ic + q] -= F; y[ic + 3 + r] += e * (K2 * du + K4 * ta + K3 * tc);
      du = xa(r) - x[ic + r]; ta = xa(3 + q); tc = x[ic + 3 + q];
      F = e * (K1 * du - K2 * (ta + tc));
      if (ia >= 0) { y[ia + r] += F; y[ia + 3 + q] += e * (-K2 * du + K3 * ta + K4 * tc); }
      y[ic + r] -= F; y[ic + 3 + q] += e * (-K2 * du + K4 * ta + K3 * tc);
    }
    // faster specialised loop for the free-free beams (the hot path)
    function KxFast(x, y) {
      y.fill(0);
      for (let b = 0; b < nb; b++) {
        const p = BX[b], q = p === 2 ? 0 : p + 1, r = p === 0 ? 2 : p - 1, e = BEb[b], ia = BA[b] * 6, ic = BB[b] * 6;
        let F = BE[b] * cEA * (x[ic + p] - x[ia + p]); y[ia + p] -= F; y[ic + p] += F;
        F = e * cGJ * (x[ic + 3 + p] - x[ia + 3 + p]); y[ia + 3 + p] -= F; y[ic + 3 + p] += F;
        let du = x[ia + q] - x[ic + q], ta = x[ia + 3 + r], tc = x[ic + 3 + r];
        F = e * (K1 * du + K2 * (ta + tc)); y[ia + q] += F; y[ic + q] -= F;
        y[ia + 3 + r] += e * (K2 * du + K3 * ta + K4 * tc); y[ic + 3 + r] += e * (K2 * du + K4 * ta + K3 * tc);
        du = x[ia + r] - x[ic + r]; ta = x[ia + 3 + q]; tc = x[ic + 3 + q];
        F = e * (K1 * du - K2 * (ta + tc)); y[ia + r] += F; y[ic + r] -= F;
        y[ia + 3 + q] += e * (-K2 * du + K3 * ta + K4 * tc); y[ic + 3 + q] += e * (-K2 * du + K4 * ta + K3 * tc);
      }
      for (let g = 0; g < ng; g++) beam(x, y, -1, GN[g] * 6, 1, GE[g] * AX, GE[g]);
      poisson(x, y);
    }

    // ---- block-Jacobi preconditioner: invert each node's 6x6 diagonal block ----
    const Dg = new Float64Array(nn * 36);
    const addBlock = (k, p, ea, e, upper) => {
      const q = (p + 1) % 3, r = (p + 2) % 3, o = k * 36, s = upper ? -1 : 1, M = (i, j, v) => { Dg[o + i * 6 + j] += v; };
      M(p, p, ea * cEA); M(3 + p, 3 + p, e * cGJ);
      M(q, q, e * K1); M(q, 3 + r, s * e * K2); M(3 + r, q, s * e * K2); M(3 + r, 3 + r, e * K3);
      M(r, r, e * K1); M(r, 3 + q, -s * e * K2); M(3 + q, r, -s * e * K2); M(3 + q, 3 + q, e * K3);
    };
    for (let b = 0; b < nb; b++) { addBlock(BA[b], BX[b], BE[b], BEb[b], false); addBlock(BB[b], BX[b], BE[b], BEb[b], true); }
    for (let g = 0; g < ng; g++) addBlock(GN[g], 1, GE[g] * AX, GE[g], true);
    // the volumetric terms' share of each node's own 6x6 block: PK c_i c_j for the coefficients c of
    // that node's displacements in each term
    {
      const cn = [], cd = [], cc = [];
      for (let k = 0; k < nn; k++) {
        cn.length = cd.length = cc.length = 0;
        for (let d = 0, o = k * 6; d < 3; d++) {
          const L = PN[o + d * 2], R = PN[o + d * 2 + 1];
          if (R >= 0) { if (L !== -1) { cn.push(R); cd.push(d); cc.push(ia2); if (L >= 0) { cn.push(L); cd.push(d); cc.push(-ia2); } } else { cn.push(R, k); cd.push(d, d); cc.push(ia1, -ia1); } }
          else if (L !== -1) { cn.push(k); cd.push(d); cc.push(ia1); if (L >= 0) { cn.push(L); cd.push(d); cc.push(-ia1); } }
        }
        for (let i = 0; i < cn.length; i++) for (let j = 0; j < cn.length; j++) if (cn[i] === cn[j]) Dg[cn[i] * 36 + cd[i] * 6 + cd[j]] += PK[k] * cc[i] * cc[j];
      }
    }
    const Minv = new Float64Array(nn * 36);
    for (let k = 0; k < nn; k++) invert6(Dg, Minv, k * 36);

    // ---- coarse space: rigid-body modes of CB^3 voxel blocks ----
    // Blocks are numbered along the structure's longest axis, so the coarse matrix is banded
    // (a block only couples to its 26 neighbours) and a band Cholesky factorises it cheaply.
    const bkey = new Int32Array(nn), seen = new Map(), bl = [];
    for (let k = 0; k < nn; k++) {
      const c = cells[k], bx = ((c % W) / CB) | 0, by = ((((c / W) | 0) % H) / CB) | 0, bz = (((c / (W * H)) | 0) / CB) | 0;
      const key = bx + 64 * (by + 64 * bz);
      bkey[k] = key;
      if (!seen.has(key)) { seen.set(key, bl.length); bl.push([bx, by, bz]); }
    }
    {
      // reverse Cuthill-McKee on the block adjacency graph keeps the coarse matrix's band narrow
      const idx = new Map(); bl.forEach((t, i) => idx.set(t[0] + 64 * (t[1] + 64 * t[2]), i));
      const adj = bl.map(t => {
        const o = [];
        for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
          if (!dx && !dy && !dz) continue;
          const j = idx.get((t[0] + dx) + 64 * ((t[1] + dy) + 64 * (t[2] + dz))); if (j !== undefined) o.push(j);
        }
        return o;
      });
      const done = new Uint8Array(bl.length), order = [];
      while (order.length < bl.length) {
        let s = -1; for (let i = 0; i < bl.length; i++) if (!done[i] && (s < 0 || adj[i].length < adj[s].length)) s = i;
        done[s] = 1; order.push(s);
        for (let h = order.length - 1; h < order.length; h++) {
          const nbrs = adj[order[h]].filter(j => !done[j]).sort((x, y) => adj[x].length - adj[y].length);
          for (const j of nbrs) { done[j] = 1; order.push(j); }
        }
      }
      order.reverse();
      // compare with plain ordering along the longest axis; keep whichever has the narrower band
      const ext = [0, 1, 2].map(d => { let lo = 1e9, hi = -1e9; for (const t of bl) { lo = Math.min(lo, t[d]); hi = Math.max(hi, t[d]); } return hi - lo; });
      const ax = [0, 1, 2].sort((i, j) => ext[j] - ext[i]);
      const order2 = bl.map((_, i) => i).sort((i, j) => (bl[i][ax[0]] - bl[j][ax[0]]) || (bl[i][ax[1]] - bl[j][ax[1]]) || (bl[i][ax[2]] - bl[j][ax[2]]));
      const band = ord => { const pos = new Int32Array(ord.length); ord.forEach((b, i) => pos[b] = i); let w = 0; adj.forEach((o, i) => { for (const j of o) w = Math.max(w, Math.abs(pos[i] - pos[j])); }); return w; };
      const best = band(order) <= band(order2) ? order : order2;
      const sorted = best.map(i => bl[i]); bl.length = 0; bl.push(...sorted);
    }
    const bmap = new Map();
    bl.forEach((t, i) => bmap.set(t[0] + 64 * (t[1] + 64 * t[2]), i));
    const nbk = bl.length, nc = nbk * 6;
    const blk = new Int32Array(nn), cnt = new Float64Array(nbk * 4);
    for (let k = 0; k < nn; k++) {
      const id = bmap.get(bkey[k]), c = cells[k];
      blk[k] = id; cnt[id * 4] += c % W; cnt[id * 4 + 1] += ((c / W) | 0) % H; cnt[id * 4 + 2] += (c / (W * H)) | 0; cnt[id * 4 + 3]++;
    }
    const rel = new Float64Array(nn * 3);            // node position relative to its block centre, metres
    for (let k = 0; k < nn; k++) {
      const c = cells[k], o = blk[k] * 4, n0 = cnt[o + 3];
      rel[k * 3] = (c % W - cnt[o] / n0) * a; rel[k * 3 + 1] = (((c / W) | 0) % H - cnt[o + 1] / n0) * a; rel[k * 3 + 2] = (((c / (W * H)) | 0) - cnt[o + 2] / n0) * a;
    }
    // P maps coarse (block translation t, rotation w) to node dofs: u = t + w x r, theta = w
    const prolong = (cv, out) => {
      for (let k = 0; k < nn; k++) {
        const o = blk[k] * 6, t = k * 6, rx = rel[k * 3], ry = rel[k * 3 + 1], rz = rel[k * 3 + 2];
        const wx = cv[o + 3], wy = cv[o + 4], wz = cv[o + 5];
        out[t] = cv[o] + wy * rz - wz * ry; out[t + 1] = cv[o + 1] + wz * rx - wx * rz; out[t + 2] = cv[o + 2] + wx * ry - wy * rx;
        out[t + 3] = wx; out[t + 4] = wy; out[t + 5] = wz;
      }
    };
    const restrict = (v, cv) => {
      cv.fill(0);
      for (let k = 0; k < nn; k++) {
        const o = blk[k] * 6, t = k * 6, rx = rel[k * 3], ry = rel[k * 3 + 1], rz = rel[k * 3 + 2];
        const fx = v[t], fy = v[t + 1], fz = v[t + 2];
        cv[o] += fx; cv[o + 1] += fy; cv[o + 2] += fz;
        cv[o + 3] += v[t + 3] + ry * fz - rz * fy; cv[o + 4] += v[t + 4] + rz * fx - rx * fz; cv[o + 5] += v[t + 5] + rx * fy - ry * fx;
      }
    };
    const nbrs = i => {                                // block ids of i and its neighbours
      const t = bl[i], out = [];
      for (let dz = -1; dz <= 1; dz++) for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
        const j = bmap.get((t[0] + dx) + 64 * ((t[1] + dy) + 64 * (t[2] + dz)));
        if (j !== undefined) out.push(j);
      }
      return out;
    };
    let coarse = null;
    if (nc > 0) {
      let bwb = 0;
      const nb_ = [];
      for (let i = 0; i < nbk; i++) { nb_.push(nbrs(i)); for (const j of nb_[i]) bwb = Math.max(bwb, Math.abs(i - j)); }
      const bw = bwb * 6 + 5, w2 = 2 * bw + 1;
      if (nc * w2 <= 4e7) {
        // Ac = P^T K P, probed through the matrix-free operator; blocks coloured mod 3 per axis so
        // one K product serves every block of a colour
        const colour = new Int32Array(nbk);
        for (let i = 0; i < nbk; i++) colour[i] = (bl[i][0] % 3) + 3 * (bl[i][1] % 3) + 9 * (bl[i][2] % 3);
        const Ab = new Float64Array(nc * w2), cv = new Float64Array(nc), pu = new Float64Array(nd), ku = new Float64Array(nd), rc = new Float64Array(nc);
        const put = (i, j, v) => { Ab[i * w2 + (j - i + bw)] += v; };
        const probed = new Int32Array(nbk);
        for (let col = 0; col < 27; col++) {
          let any = false;
          for (let i = 0; i < nbk; i++) {
            probed[i] = -1;
            for (const j of nb_[i]) if (colour[j] === col) probed[i] = j;
            if (colour[i] === col) any = true;
          }
          if (!any) continue;
          for (let m = 0; m < 6; m++) {
            cv.fill(0);
            for (let i = 0; i < nbk; i++) if (colour[i] === col) cv[i * 6 + m] = 1;
            prolong(cv, pu); KxFast(pu, ku);
            for (let k = 0; k < nn; k++) {
              const ib = blk[k], jb = probed[ib];
              if (jb < 0) continue;
              const t = k * 6, rx = rel[k * 3], ry = rel[k * 3 + 1], rz = rel[k * 3 + 2];
              const fx = ku[t], fy = ku[t + 1], fz = ku[t + 2], row = ib * 6, cj = jb * 6 + m;
              put(row, cj, fx); put(row + 1, cj, fy); put(row + 2, cj, fz);
              put(row + 3, cj, ku[t + 3] + ry * fz - rz * fy);
              put(row + 4, cj, ku[t + 4] + rz * fx - rx * fz);
              put(row + 5, cj, ku[t + 5] + rx * fy - ry * fx);
            }
          }
        }
        // symmetrise into a lower band, regularise blocks that are mechanisms, factor
        const Lb = new Float64Array(nc * (bw + 1));
        let dmax = 0;
        for (let i = 0; i < nc; i++) dmax = Math.max(dmax, Ab[i * w2 + bw]);
        for (let i = 0; i < nc; i++) for (let j = Math.max(0, i - bw); j <= i; j++) {
          let v = .5 * (Ab[i * w2 + (j - i + bw)] + Ab[j * w2 + (i - j + bw)]);
          if (i === j) v += 1e-9 * dmax + (v <= 0 ? dmax : 0);
          Lb[i * (bw + 1) + (i - j)] = v;
        }
        if (bandCholesky(Lb, nc, bw)) coarse = { Lb, bw, rc };
      }
    }
    const tmp = new Float64Array(nd);
    function precond(rv, z) {
      for (let k = 0, o = 0, t = 0; k < nn; k++, o += 36, t += 6) {
        const r0 = rv[t], r1 = rv[t + 1], r2 = rv[t + 2], r3 = rv[t + 3], r4 = rv[t + 4], r5 = rv[t + 5];
        for (let i = 0, q = o; i < 6; i++, q += 6) z[t + i] = Minv[q] * r0 + Minv[q + 1] * r1 + Minv[q + 2] * r2 + Minv[q + 3] * r3 + Minv[q + 4] * r4 + Minv[q + 5] * r5;
      }
      if (coarse) {
        restrict(rv, coarse.rc); bandSolve(coarse.Lb, nc, coarse.bw, coarse.rc); prolong(coarse.rc, tmp);
        for (let i = 0; i < nd; i++) z[i] += tmp[i];
      }
    }

    // ---- PCG ----
    const u = new Float64Array(nd), rv = new Float64Array(nd), z = new Float64Array(nd), pv = new Float64Array(nd), Ap = new Float64Array(nd);
    if (prevU) for (let k = 0; k < nn; k++) { const j = prevMap[cells[k]]; if (j >= 0) for (let i = 0; i < 6; i++) u[k * 6 + i] = prevU[j * 6 + i]; }
    KxFast(u, Ap);
    let fn = 0, r0 = 0; for (let i = 0; i < nd; i++) { rv[i] = f[i] - Ap[i]; fn += f[i] * f[i]; r0 += rv[i] * rv[i]; }
    // previous solution is a worse start than zero (its energy is above zero's)
    if (r0 > fn || dot(f, u, nd) + dot(rv, u, nd) < 0) { u.fill(0); rv.set(f); }
    fn = Math.sqrt(fn) || 1;
    const u0 = u.slice();
    precond(rv, z); pv.set(z);
    let rz = dot(rv, z, nd), it = 0, res = norm(rv, nd) / fn;
    const tBuild = performance.now();
    let msK = 0, msP = 0, tq;
    // A badly conditioned model (open no-tension joints keep 0.1% of their stiffness, hinges 5%) can make
    // CG drift. Keep the best iterate, fall back to a simpler preconditioner if it blows up, and say whether
    // the result can be trusted.
    // "Best" is judged by the energy 1/2 u.Ku - f.u, which conjugate gradients lowers at every step as long
    // as the preconditioner is sound; the residual norm can rise for hundreds of steps while the solution
    // gets better (a slab hanging on a few cracked bonds does that), so judging by it threw progress away.
    const energy = () => -.5 * (dot(f, u, nd) + dot(rv, u, nd));
    const best = new Float64Array(nd); best.set(u);
    let bestRes = res, bestE = energy(), noCoarse = false, eConv = false;
    // Stop also when the energy has stopped falling: its fall over the last EW steps, relative to the
    // energy, below etol. The residual norm is a poor guide in these models (a few nearly loose parts
    // keep it high long after the forces everywhere else have settled), the energy is what CG minimises.
    const EW = 20, eh = new Float64Array(EW);
    while (res > tol && it < maxIt && !eConv) {
      tq = performance.now();
      KxFast(pv, Ap);
      msK += performance.now() - tq;
      const alpha = rz / dot(pv, Ap, nd);
      // one pass: update u and r, and the residual norm and the energy -1/2 (f.u + r.u) with them
      let rr = 0, eu = 0;
      for (let i = 0; i < nd; i++) { const ui = u[i] += alpha * pv[i], ri = rv[i] -= alpha * Ap[i]; rr += ri * ri; eu += (f[i] + ri) * ui; }
      it++;
      res = Math.sqrt(rr) / fn;
      if (opt.progress && it % 20 === 0) opt.progress(it, res);
      const e = -.5 * eu;
      if (etol && it > EW && !noCoarse && eh[it % EW] - e < etol * Math.abs(e)) eConv = true;
      eh[it % EW] = e;
      if (e <= bestE) { bestE = e; bestRes = res; best.set(u); }
      else if (!(e - bestE < 1e-6 * Math.abs(bestE) + 1e-12) || !(res < 1e4 * bestRes)) {
        // blowing up (or NaN): the two-level preconditioner has gone bad on this model; go on from the best
        // point with the plain block-Jacobi one (always positive definite), or stop if that already failed
        if (!coarse || noCoarse) break;
        noCoarse = true; coarse = null; u.set(best); KxFast(u, Ap);
        for (let i = 0; i < nd; i++) rv[i] = f[i] - Ap[i];
        res = bestRes; bestE = energy(); precond(rv, z); pv.set(z); rz = dot(rv, z, nd); continue;
      }
      tq = performance.now();
      precond(rv, z);
      msP += performance.now() - tq;
      const rz2 = dot(rv, z, nd), beta = rz2 / rz; rz = rz2;
      for (let i = 0; i < nd; i++) pv[i] = z[i] + beta * pv[i];
    }
    if (bestE < energy()) { u.set(best); res = bestRes; }
    const converged = res <= Math.max(10 * tol, 5e-3) || eConv;
    // even an unconverged solution is a far better start for the next solve than zero
    prevMap = map; prevU = u;
    // stopped on the energy while some part is still moving from where this solve started (a nearly loose
    // part hardly changes the energy of the whole building): say so, so the caller solves again from here
    let moved = 0, umax = 0;
    for (let k = 0; k < nn; k++) {
      const t = k * 6;
      moved = Math.max(moved, Math.hypot(u[t] - u0[t], u[t + 1] - u0[t + 1], u[t + 2] - u0[t + 2]));
      umax = Math.max(umax, Math.hypot(u[t], u[t + 1], u[t + 2]));
    }
    const unsettled = eConv && res > 10 * tol && moved > Math.max(5e-4, .03 * umax);

    // ---- member forces and checks ----
    const nodeU = new Float32Array(nn), nodeMode = new Uint8Array(nn), nodeF = new Float32Array(nn * 4);
    const fails = [];
    const PF = new Float64Array(nn); for (let k = 0; k < nn; k++) PF[k] = PK[k] * trace(u, k);
    // coefficient of node j's displacement along d in node k's strain trace (j = -2: the ground)
    const coefP = (k, d, j) => {
      const L = PN[k * 6 + d * 2], R = PN[k * 6 + d * 2 + 1];
      if (R >= 0 && L !== -1) return j === R ? ia2 : j === L ? -ia2 : 0;
      if (R >= 0) return j === R ? ia1 : 0;
      if (L !== -1) return j === L ? -ia1 : 0;
      return 0;
    };
    let reaction = 0, worst = 0, worstMode = 0, worstCell = -1, nCracked = 0;
    // modes: 1 axial tension, 2 bending tension, 3 compression/crushing, 4 shear/torsion, 5 hinge rotation,
    //        6 joint pulled apart, 7 excessive deformation (part of a collapse mechanism), 8 column buckling
    // actions: 1 crack (joint becomes a hinge), 2 break, 3 mechanism (the part starts to move: handed to the dynamics)
    const check = (k1, k2, ia, ic, p, ea, e, cr, pa, pb, cellLo, bit) => {
      // compression along a column is limited by buckling: chi * fc
      const chi = p === 1 ? Math.min(k1 >= 0 ? chiN[k1] : 1, chiN[k2]) : 1;
      const q = (p + 1) % 3, r = (p + 2) % 3, xa = i => ia < 0 ? 0 : u[ia + i];
      const ft = Math.min(pa.ft, pb.ft), fc = Math.min(pa.fc, pb.fc), fs = Math.min(pa.fs, pb.fs);
      let Nf = ea * cEA * (u[ic + p] - xa(p));                        // + tension
      // volumetric (Poisson) part of the force across this joint: what the terms of the nodes on one side
      // put on the node on the other side (they reach one node each way; the ground has no term of its own)
      if (!cr) Nf += (k1 >= 0 ? PF[k1] * coefP(k1, p, k2) : 0) - PF[k2] * coefP(k2, p, k1 >= 0 ? k1 : -2);
      const T = e * cGJ * (u[ic + 3 + p] - xa(3 + p));
      let du = xa(q) - u[ic + q], ta = xa(3 + r), tc = u[ic + 3 + r];
      // bending moment at the joint face (the beam's midpoint): the part of the end moments that comes
      // from shear (V L / 2, antisymmetric) is a lattice artefact and is left out
      const Vq = e * (K1 * du + K2 * (ta + tc)), rotR = tc - ta;
      const Mr = Math.abs(e * (K3 - K4) * rotR) / 2;
      du = xa(r) - u[ic + r]; ta = xa(3 + q); tc = u[ic + 3 + q];
      const Vr = e * (K1 * du - K2 * (ta + tc)), rotQ = tc - ta;
      const Mq = Math.abs(e * (K3 - K4) * rotQ) / 2;
      // joint deformation with the rigid-body rotation taken out: stretch along the axis, and shear slip
      const dP = u[ic + p] - xa(p);
      const dQ = (u[ic + q] - xa(q)) - a * (xa(3 + r) + u[ic + 3 + r]) / 2;
      const dR = (u[ic + r] - xa(r)) + a * (xa(3 + q) + u[ic + 3 + q]) / 2;
      const u7 = Math.hypot(dP, dQ, dR) / DEF_CAP;
      const sb = (Mq + Mr) / SMOD, sn = Nf / AREA;
      const tau = 1.5 * Math.hypot(Vq, Vr) / AREA + Math.abs(T) / STOR;
      let ut, mode, act;
      const fric = MU * Math.max(0, -sn);                               // Mohr-Coulomb: compression adds shear capacity
      if (!cr) {
        const ub = Math.max(0, -sn) / (chi * fc);                       // axial compression against buckling
        const u1 = (sn + sb) / ft, u3 = (-sn > 0 ? -sn / chi : -sn) / fc + sb / fc, u4 = tau / (fs + fric);
        ut = u1; mode = sb > Math.abs(sn) ? 2 : 1;
        if (u3 > ut) { ut = u3; mode = chi < .97 && ub > .5 * u3 ? 8 : 3; }
        if (u4 > ut) { ut = u4; mode = 4; }
        act = mode <= 2 && !pa.brittle && !pb.brittle ? 1 : mode === 8 ? 3 : 2;
      } else {
        nCracked++;
        // cracked section: tension only through the reinforcement (if any), otherwise the joint just opens;
        // compression on about half the section; shear by friction and dowel action; limited hinge rotation
        const tres = Math.min(pa.tres, pb.tres), open = u[ic + p] - xa(p);
        if (bit) { if (tres === 0 && Nf > 0) openBits[cellLo] |= bit; else openBits[cellLo] &= ~bit; }
        const u1 = tres > 0 ? Math.max(0, sn) / (tres * ft) : Math.max(0, open) / OPEN_CAP;
        const u3 = 2 * Math.max(0, -sn) / (chi * fc), u4 = tau / (0.3 * fs + fric), u5 = Math.hypot(rotQ, rotR) / ROT_CAP;
        ut = u1; mode = tres > 0 ? 1 : 6;
        if (u3 > ut) { ut = u3; mode = chi < .97 ? 8 : 3; }
        if (u4 > ut) { ut = u4; mode = 4; }
        if (u5 > ut) { ut = u5; mode = 5; }
        act = mode === 5 || mode === 8 ? 3 : 2;
      }
      if (u7 > ut) { ut = u7; mode = 7; act = 3; }
      for (const k of [k1, k2]) if (k >= 0 && ut > nodeU[k]) {
        nodeU[k] = ut; nodeMode[k] = mode;
        nodeF[k * 4] = Nf; nodeF[k * 4 + 1] = Math.hypot(Vq, Vr); nodeF[k * 4 + 2] = Math.hypot(Mq, Mr); nodeF[k * 4 + 3] = T;
      }
      if (ut > worst) { worst = ut; worstMode = mode; worstCell = cellLo; }
      if (ut > 1 && bit) fails.push(ut, cellLo, bit, act, mode);
      return Nf;
    };
    for (let b = 0; b < nb; b++) {
      const ka = BA[b], kb = BB[b], ca = cells[ka], cb = cells[kb];
      check(ka, kb, ka * 6, kb * 6, BX[b], BE[b], BEb[b], BCr[b], props(mat[ca], health(hl, ca)), props(mat[cb], health(hl, cb)), ca, 1 << BX[b]);
    }
    for (let g = 0; g < ng; g++) {
      const k = GN[g], pa = props(mat[cells[k]], health(hl, cells[k]));
      reaction -= check(-1, k, -1, k * 6, 1, GE[g] * AX, GE[g], 0, pa, pa, cells[k], 0); // foundations do not fail
    }
    let maxDisp = 0;
    const disp = new Float32Array(nn * 3);
    for (let k = 0; k < nn; k++) {
      disp[k * 3] = u[k * 6]; disp[k * 3 + 1] = u[k * 6 + 1]; disp[k * 3 + 2] = u[k * 6 + 2];
      maxDisp = Math.max(maxDisp, Math.hypot(u[k * 6], u[k * 6 + 1], u[k * 6 + 2]));
    }
    // most critical joints first
    const order = [];
    for (let i = 0; i < fails.length; i += 5) order.push(i);
    order.sort((x, y) => fails[y] - fails[x]);
    const n = order.length, failCell = new Int32Array(n), failBit = new Uint8Array(n), failU = new Float32Array(n), failAct = new Uint8Array(n), failMode = new Uint8Array(n);
    order.forEach((i, j) => { failU[j] = fails[i]; failCell[j] = fails[i + 1]; failBit[j] = fails[i + 2]; failAct[j] = fails[i + 3]; failMode[j] = fails[i + 4]; });
    return {
      cells: Int32Array.from(cells), util: nodeU, mode: nodeMode, forces: nodeF, disp, chi: chiN, bax: chiAx,
      failCell, failBit, failU, failAct, failMode,
      stats: { nodes: nn, beams: nb + ng, cracked: nCracked, clad, heaped, dof: nd, coarse: coarse ? nc : 0, it, res, converged, noCoarse, weight, extW, reaction, maxDisp, minChi: chiN.reduce((m, x) => Math.min(m, x), 1), worst, worstMode, worstCell,
        msBuild: tBuild - t0, msSolve: performance.now() - tBuild, msK, msP, energy: bestE, eConv, unsettled, moved }
    };
  }

  function dot(x, y, n) { let s = 0; for (let i = 0; i < n; i++) s += x[i] * y[i]; return s; }
  function norm(x, n) { return Math.sqrt(dot(x, x, n)); }
  function invert6(src, dst, o) {
    const m = new Float64Array(72);
    for (let i = 0; i < 6; i++) { for (let j = 0; j < 6; j++) m[i * 12 + j] = src[o + i * 6 + j]; m[i * 12 + 6 + i] = 1; }
    for (let c = 0; c < 6; c++) {
      let piv = c; for (let i = c + 1; i < 6; i++) if (Math.abs(m[i * 12 + c]) > Math.abs(m[piv * 12 + c])) piv = i;
      if (piv !== c) for (let j = 0; j < 12; j++) { const t = m[c * 12 + j]; m[c * 12 + j] = m[piv * 12 + j]; m[piv * 12 + j] = t; }
      const d = m[c * 12 + c] || 1e-30;
      for (let j = 0; j < 12; j++) m[c * 12 + j] /= d;
      for (let i = 0; i < 6; i++) if (i !== c) { const fct = m[i * 12 + c]; if (fct) for (let j = 0; j < 12; j++) m[i * 12 + j] -= fct * m[c * 12 + j]; }
    }
    for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) dst[o + i * 6 + j] = m[i * 12 + 6 + j];
  }
  // lower band Cholesky in place: L[i*(b+1) + (i-j)] holds entry (i, j) for i-b <= j <= i
  function bandCholesky(L, n, b) {
    const w = b + 1;
    for (let i = 0; i < n; i++) {
      const ri = i * w;
      for (let j = Math.max(0, i - b); j <= i; j++) {
        const rj = j * w;
        let s = L[ri + i - j];
        for (let k = Math.max(0, i - b); k < j; k++) s -= L[ri + i - k] * L[rj + j - k];
        if (i === j) { if (s <= 0) return false; L[ri] = Math.sqrt(s); }
        else L[ri + i - j] = s / L[rj];
      }
    }
    return true;
  }
  function bandSolve(L, n, b, x) {
    const w = b + 1;
    for (let i = 0; i < n; i++) { const ri = i * w; let s = x[i]; for (let k = Math.max(0, i - b); k < i; k++) s -= L[ri + i - k] * x[k]; x[i] = s / L[ri]; }
    // back substitution with L^T, by rows of L so memory is read in order (by columns it was 4x slower)
    for (let i = n - 1; i >= 0; i--) { const ri = i * w, xi = x[i] /= L[ri], k0 = Math.max(0, i - b); for (let k = k0; k < i; k++) x[k] -= L[ri + i - k] * xi; }
  }

  root.StructSolver = { analyse, reset() { prevMap.fill(-1); prevU = null; openBits.fill(0); } };

  if (inWorker) {
    self.onmessage = e => {
      const m = e.data;
      if (m.type === 'reset') { root.StructSolver.reset(); return; }
      if (m.type !== 'solve') return;
      const r = analyse(m.mat, m.brk, { lf: m.lf, tol: m.tol, maxIt: m.maxIt, etol: m.etol, health: m.health, ext: m.ext, progress: (it, res) => self.postMessage({ type: 'progress', id: m.id, it, res }) });
      self.postMessage({ type: 'result', id: m.id, ...r }, [r.cells.buffer, r.util.buffer, r.mode.buffer, r.forces.buffer, r.disp.buffer, r.chi.buffer, r.bax.buffer, r.failCell.buffer, r.failBit.buffer, r.failU.buffer, r.failAct.buffer, r.failMode.buffer]);
    };
  }
})(typeof self !== 'undefined' ? self : this);
