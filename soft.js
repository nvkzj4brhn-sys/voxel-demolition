/* Software renderer, used when the browser cannot start WebGL.
   Draws the same scene from the same data: every voxel instance (static, moving, particles) is a box given by
   its instance matrix and colour. Each box is projected once (centre and three half-axes, which is linear),
   its three faces that look toward the camera are rasterised as two triangles each into a pixel buffer with
   a depth buffer (1/w, so no sorting is needed), with flat lighting from the sky and the sun. Blasts are drawn
   on top as glowing discs. It renders at a reduced resolution and the canvas scales it up. */
(function (root) {
  'use strict';
  function SoftRenderer(underCanvas) {
    const cv = document.createElement('canvas');
    cv.style.pointerEvents = 'none';                       // the WebGL canvas below keeps the mouse (orbit controls)
    underCanvas.after(cv);
    const ctx = cv.getContext('2d');
    let Wp = 0, Hp = 0, img = null, px = null, zb = null;
    const off = document.createElement('canvas'), octx = off.getContext('2d');   // the rasterised voxels, composited over the ground
    const PV = new Float64Array(16), M = new Float64Array(16);
    const L = (() => { const l = Math.hypot(40, 70, 24); return [40 / l, 70 / l, 24 / l]; })();

    function setSize(w, h) {
      const s = Math.min(1, 900 / w, 640 / h) * Math.min(devicePixelRatio || 1, 1);
      Wp = Math.max(160, Math.round(w * s)); Hp = Math.max(120, Math.round(h * s));
      cv.width = Wp; cv.height = Hp; off.width = Wp; off.height = Hp;
      img = ctx.createImageData(Wp, Hp); px = new Uint32Array(img.data.buffer); zb = new Float32Array(Wp * Hp);
    }

    // column-major 4x4 multiply: out = a * b
    function mul(out, a, b) {
      for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
        out[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
      }
    }
    const pack = (r, g, b) => (255 << 24) | (Math.min(255, b * 255) << 16) | (Math.min(255, g * 255) << 8) | Math.min(255, r * 255);
    const shade = (nx, ny, nz) => .42 + .3 * (.5 + .5 * ny) + .62 * Math.max(0, nx * L[0] + ny * L[1] + nz * L[2]);

    // triangle in screen space (x, y, inverse depth), flat colour, depth test
    function tri(x0, y0, z0, x1, y1, z1, x2, y2, z2, col) {
      let minX = Math.max(0, Math.floor(Math.min(x0, x1, x2))), maxX = Math.min(Wp - 1, Math.ceil(Math.max(x0, x1, x2)));
      let minY = Math.max(0, Math.floor(Math.min(y0, y1, y2))), maxY = Math.min(Hp - 1, Math.ceil(Math.max(y0, y1, y2)));
      if (minX > maxX || minY > maxY) return;
      const area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
      if (Math.abs(area) < 1e-9) return;
      const ia = 1 / area;
      // edge functions w0 (opposite v0), w1, w2 evaluated at pixel centres, stepped incrementally
      const a0 = (y1 - y2) * ia, b0 = (x2 - x1) * ia, a1 = (y2 - y0) * ia, b1 = (x0 - x2) * ia;
      const sx = minX + .5, sy = minY + .5;
      let r0 = ((x1 - sx) * (y2 - sy) - (x2 - sx) * (y1 - sy)) * ia;
      let r1 = ((x2 - sx) * (y0 - sy) - (x0 - sx) * (y2 - sy)) * ia;
      const e = -1e-4;
      for (let y = minY; y <= maxY; y++) {
        let w0 = r0, w1 = r1, o = y * Wp + minX;
        for (let x = minX; x <= maxX; x++, o++, w0 += a0, w1 += a1) {
          const w2 = 1 - w0 - w1;
          if (w0 < e || w1 < e || w2 < e) continue;
          const z = w0 * z0 + w1 * z1 + w2 * z2;
          if (z > zb[o]) { zb[o] = z; px[o] = col; }
        }
        r0 += b0; r1 += b1;
      }
    }
    function dot(x, y, z, col) {
      const ix = x | 0, iy = y | 0;
      if (ix < 0 || iy < 0 || ix >= Wp || iy >= Hp) return;
      const o = iy * Wp + ix;
      if (z > zb[o]) { zb[o] = z; px[o] = col; }
    }

    // screen positions of the 4 corners of a face, from clip-space corners
    const SX = new Float64Array(4), SY = new Float64Array(4), SZ = new Float64Array(4);
    // a face that crosses the near plane (a wall beside you in the first-person view) is cut at it
    const NEAR = .06, PX = new Float64Array(8), PY = new Float64Array(8), PW = new Float64Array(8);
    function clipped(cx, cy, cw, col) {
      let n = 0;
      for (let i = 0; i < 4; i++) {
        const j = (i + 1) & 3, a = cw[i] >= NEAR, b = cw[j] >= NEAR;
        if (a) { PX[n] = cx[i]; PY[n] = cy[i]; PW[n] = cw[i]; n++; }
        if (a !== b) { const t = (NEAR - cw[i]) / (cw[j] - cw[i]); PX[n] = cx[i] + t * (cx[j] - cx[i]); PY[n] = cy[i] + t * (cy[j] - cy[i]); PW[n] = NEAR; n++; }
      }
      if (n < 3) return;
      for (let i = 0; i < n; i++) { const iw = 1 / PW[i]; PX[i] = (PX[i] * iw * .5 + .5) * Wp; PY[i] = (.5 - PY[i] * iw * .5) * Hp; PW[i] = iw; }
      for (let i = 1; i < n - 1; i++) tri(PX[0], PY[0], PW[0], PX[i], PY[i], PW[i], PX[i + 1], PY[i + 1], PW[i + 1], col);
    }
    function quad(cx, cy, cw, col) {
      // cx, cy, cw: arrays of 4 clip coordinates (x, y, w)
      if (cw[0] < .15 || cw[1] < .15 || cw[2] < .15 || cw[3] < .15) { clipped(cx, cy, cw, col); return; }
      for (let i = 0; i < 4; i++) {
        const w = cw[i];
        const iw = 1 / w;
        SX[i] = (cx[i] * iw * .5 + .5) * Wp; SY[i] = (.5 - cy[i] * iw * .5) * Hp; SZ[i] = iw;
      }
      const bw = Math.max(SX[0], SX[1], SX[2], SX[3]) - Math.min(SX[0], SX[1], SX[2], SX[3]);
      const bh = Math.max(SY[0], SY[1], SY[2], SY[3]) - Math.min(SY[0], SY[1], SY[2], SY[3]);
      if (bw < 1.2 && bh < 1.2) { dot((SX[0] + SX[2]) / 2, (SY[0] + SY[2]) / 2, Math.max(SZ[0], SZ[2]), col); return; }
      tri(SX[0], SY[0], SZ[0], SX[1], SY[1], SZ[1], SX[2], SY[2], SZ[2], col);
      tri(SX[0], SY[0], SZ[0], SX[2], SY[2], SZ[2], SX[3], SY[3], SZ[3], col);
    }

    const QX = new Float64Array(4), QY = new Float64Array(4), QW = new Float64Array(4);
    const SG = [[1, 1], [1, -1], [-1, -1], [-1, 1]];
    // one instanced box mesh: geometry is a cube of edge a, each instance its matrix and colour
    function drawInstanced(mesh, a, camX, camY, camZ) {
      const n = mesh.count, ma = mesh.instanceMatrix.array, ca = mesh.instanceColor ? mesh.instanceColor.array : null;
      const h = a / 2, P = PV;
      const ax = [0, 0, 0], cl = [0, 0, 0, 0], X = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
      for (let i = 0; i < n; i++) {
        const o = i * 16;
        if (ma[o + 15] === 0) continue;                    // free slot
        const tx = ma[o + 12], ty = ma[o + 13], tz = ma[o + 14];
        // clip coordinates of the centre (x, y, w) and of the three half axes
        const Cx = P[0] * tx + P[4] * ty + P[8] * tz + P[12], Cy = P[1] * tx + P[5] * ty + P[9] * tz + P[13], Cw = P[3] * tx + P[7] * ty + P[11] * tz + P[15];
        if (Cw < -1) continue;
        for (let k = 0; k < 3; k++) {
          const vx = ma[o + k * 4] * h, vy = ma[o + k * 4 + 1] * h, vz = ma[o + k * 4 + 2] * h;
          X[k][0] = P[0] * vx + P[4] * vy + P[8] * vz; X[k][1] = P[1] * vx + P[5] * vy + P[9] * vz; X[k][2] = P[3] * vx + P[7] * vy + P[11] * vz;
        }
        // cull boxes behind the camera and off screen (with a margin of the box size)
        const rr = Math.abs(X[0][2]) + Math.abs(X[1][2]) + Math.abs(X[2][2]);
        if (Cw + rr < NEAR) continue;
        const ext = Math.abs(X[0][0]) + Math.abs(X[1][0]) + Math.abs(X[2][0]) + Math.abs(X[0][1]) + Math.abs(X[1][1]) + Math.abs(X[2][1]);
        if (Math.abs(Cx) > Cw + ext + rr || Math.abs(Cy) > Cw + ext + rr) continue;
        const r = ca ? ca[i * 3] : .7, g = ca ? ca[i * 3 + 1] : .7, b = ca ? ca[i * 3 + 2] : .7;
        for (let k = 0; k < 3; k++) {
          const ux = ma[o + k * 4], uy = ma[o + k * 4 + 1], uz = ma[o + k * 4 + 2];
          const s = ux * (camX - tx) + uy * (camY - ty) + uz * (camZ - tz) >= 0 ? 1 : -1;
          const k1 = (k + 1) % 3, k2 = (k + 2) % 3;
          for (let q = 0; q < 4; q++) {
            const s1 = SG[q][0], s2 = SG[q][1];
            QX[q] = Cx + s * X[k][0] + s1 * X[k1][0] + s2 * X[k2][0];
            QY[q] = Cy + s * X[k][1] + s1 * X[k1][1] + s2 * X[k2][1];
            QW[q] = Cw + s * X[k][2] + s1 * X[k1][2] + s2 * X[k2][2];
          }
          const ul = Math.hypot(ux, uy, uz) || 1, f = shade(s * ux / ul, s * uy / ul, s * uz / ul);
          quad(QX, QY, QW, pack(r * f, g * f, b * f));
        }
      }
    }

    // a flat polygon on the ground, clipped against the near plane
    function groundQuad(x0, z0, x1, z1, y, rgb) {
      let poly = [[x0, z0], [x1, z0], [x1, z1], [x0, z1]].map(([x, z]) => {
        const P = PV; return [P[0] * x + P[4] * y + P[8] * z + P[12], P[1] * x + P[5] * y + P[9] * z + P[13], P[3] * x + P[7] * y + P[11] * z + P[15]];
      });
      const near = .2, out = [];
      for (let i = 0; i < poly.length; i++) {
        const a = poly[i], b = poly[(i + 1) % poly.length];
        if (a[2] >= near) out.push(a);
        if ((a[2] >= near) !== (b[2] >= near)) { const t = (near - a[2]) / (b[2] - a[2]); out.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), near]); }
      }
      if (out.length < 3) return;
      const f = shade(0, 1, 0);
      ctx.fillStyle = `rgb(${Math.min(255, rgb[0] * f * 255) | 0},${Math.min(255, rgb[1] * f * 255) | 0},${Math.min(255, rgb[2] * f * 255) | 0})`;
      ctx.beginPath();
      out.forEach(([x, y, w], i) => { const sx = (x / w * .5 + .5) * Wp, sy = (.5 - y / w * .5) * Hp; if (i) ctx.lineTo(sx, sy); else ctx.moveTo(sx, sy); });
      ctx.closePath(); ctx.fill();
    }
    // instanced triangle meshes (debris chunks): geometry deduplicated into vertices and triangles once
    const geoCache = new WeakMap();
    function prepGeo(g) {
      let r = geoCache.get(g); if (r) return r;
      const p = g.attributes.position, key = new Map(), V = [], T = [];
      for (let i = 0; i < p.count; i++) {
        const k = `${p.getX(i).toFixed(4)},${p.getY(i).toFixed(4)},${p.getZ(i).toFixed(4)}`;
        let id = key.get(k); if (id === undefined) { id = V.length / 3; key.set(k, id); V.push(p.getX(i), p.getY(i), p.getZ(i)); }
        T.push(id);
      }
      r = { V: Float64Array.from(V), T: Int32Array.from(T), nv: V.length / 3 };
      geoCache.set(g, r); return r;
    }
    const GX = new Float64Array(64), GY = new Float64Array(64), GZ = new Float64Array(64), GW = new Float64Array(64);
    function drawGeo(mesh, geo) {
      const g = prepGeo(geo), n = mesh.count, ma = mesh.instanceMatrix.array, ca = mesh.instanceColor.array, P = PV, V = g.V, T = g.T;
      const p5 = Math.abs(P[5]) + Math.abs(P[4]) + Math.abs(P[6]);
      for (let i = 0; i < n; i++) {
        const o = i * 16, tx = ma[o + 12], ty = ma[o + 13], tz = ma[o + 14];
        const Cx = P[0] * tx + P[4] * ty + P[8] * tz + P[12], Cy = P[1] * tx + P[5] * ty + P[9] * tz + P[13], Cw = P[3] * tx + P[7] * ty + P[11] * tz + P[15];
        if (Cw < .5 || Math.abs(Cx) > Cw * 1.1 || Math.abs(Cy) > Cw * 1.1) continue;
        const sz = Math.max(Math.hypot(ma[o], ma[o + 1], ma[o + 2]), Math.hypot(ma[o + 4], ma[o + 5], ma[o + 6]), Math.hypot(ma[o + 8], ma[o + 9], ma[o + 10]));
        const r = ca[i * 3], gg = ca[i * 3 + 1], b = ca[i * 3 + 2];
        const pr = sz * p5 / Cw * Hp * .5;                 // radius on screen, px
        if (pr < 1.3) { const f = .9; dot((Cx / Cw * .5 + .5) * Wp, (.5 - Cy / Cw * .5) * Hp, 1 / Cw, pack(r * f, gg * f, b * f)); continue; }
        for (let v = 0; v < g.nv; v++) {
          const lx = V[v * 3], ly = V[v * 3 + 1], lz = V[v * 3 + 2];
          const wx = ma[o] * lx + ma[o + 4] * ly + ma[o + 8] * lz + tx, wy = ma[o + 1] * lx + ma[o + 5] * ly + ma[o + 9] * lz + ty, wz = ma[o + 2] * lx + ma[o + 6] * ly + ma[o + 10] * lz + tz;
          GX[v] = wx; GY[v] = wy; GZ[v] = wz;
          GW[v] = P[3] * wx + P[7] * wy + P[11] * wz + P[15];
        }
        for (let t = 0; t < T.length; t += 3) {
          const a = T[t], bb = T[t + 1], c = T[t + 2];
          if (GW[a] < .15 || GW[bb] < .15 || GW[c] < .15) continue;
          const ax = (P[0] * GX[a] + P[4] * GY[a] + P[8] * GZ[a] + P[12]) / GW[a], ay = (P[1] * GX[a] + P[5] * GY[a] + P[9] * GZ[a] + P[13]) / GW[a];
          const bx = (P[0] * GX[bb] + P[4] * GY[bb] + P[8] * GZ[bb] + P[12]) / GW[bb], by = (P[1] * GX[bb] + P[5] * GY[bb] + P[9] * GZ[bb] + P[13]) / GW[bb];
          const cx = (P[0] * GX[c] + P[4] * GY[c] + P[8] * GZ[c] + P[12]) / GW[c], cy = (P[1] * GX[c] + P[5] * GY[c] + P[9] * GZ[c] + P[13]) / GW[c];
          if ((bx - ax) * (cy - ay) - (cx - ax) * (by - ay) <= 0) continue;    // facing away
          // face normal in world space
          const ux = GX[bb] - GX[a], uy = GY[bb] - GY[a], uz = GZ[bb] - GZ[a], vx = GX[c] - GX[a], vy = GY[c] - GY[a], vz = GZ[c] - GZ[a];
          let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx; const nl = Math.hypot(nx, ny, nz) || 1;
          const f = shade(nx / nl, ny / nl, nz / nl);
          tri((ax * .5 + .5) * Wp, (.5 - ay * .5) * Hp, 1 / GW[a], (bx * .5 + .5) * Wp, (.5 - by * .5) * Hp, 1 / GW[bb], (cx * .5 + .5) * Wp, (.5 - cy * .5) * Hp, 1 / GW[c], pack(r * f, gg * f, b * f));
        }
      }
    }

    const hex = c => [(c >> 16 & 255) / 255, (c >> 8 & 255) / 255, (c & 255) / 255];
    // o: { camera, world, meshes: [[mesh, edge]], ground: [[x0, z0, x1, z1, y, colour]], glows: [{x, y, z, r, a}] }
    function render(o) {
      if (!img) return;
      const cam = o.camera, world = o.world;
      cam.updateMatrixWorld(); world.updateMatrixWorld();
      mul(M, cam.projectionMatrix.elements, cam.matrixWorldInverse.elements);
      mul(PV, M, world.matrixWorld.elements);
      const wp = world.position;
      const camX = cam.position.x - wp.x, camY = cam.position.y - wp.y, camZ = cam.position.z - wp.z;
      px.fill(0); zb.fill(0);
      ctx.clearRect(0, 0, Wp, Hp);
      for (const g of o.ground) groundQuad(g[0], g[1], g[2], g[3], g[4], hex(g[5]));
      for (const [mesh, a] of o.meshes) if (mesh.visible !== false && mesh.count) drawInstanced(mesh, a, camX, camY, camZ);
      for (const [mesh, geo] of o.geoMeshes || []) if (mesh.count) drawGeo(mesh, geo);
      octx.putImageData(img, 0, 0);
      ctx.drawImage(off, 0, 0);
      // dust: soft translucent discs (no depth test; the newest on top)
      const d = o.dust;
      if (d && d.n) {
        const step = Math.max(1, Math.ceil(d.n / 1500)), pf = cam.projectionMatrix.elements[5] * Hp * .25;
        for (let i = 0; i < d.n; i += step) {
          const x = d.pos[i * 3], y = d.pos[i * 3 + 1], z = d.pos[i * 3 + 2], P = PV;
          const w = P[3] * x + P[7] * y + P[11] * z + P[15]; if (w < .5) continue;
          const sx = ((P[0] * x + P[4] * y + P[8] * z + P[12]) / w * .5 + .5) * Wp, sy = (.5 - (P[1] * x + P[5] * y + P[9] * z + P[13]) / w * .5) * Hp;
          const rr = Math.max(1, d.size[i] * pf / w), a = d.alpha[i] * .55 * Math.min(1, step / 1.5 + .4);
          if (sx < -rr || sy < -rr || sx > Wp + rr || sy > Hp + rr || a < .01) continue;
          const c = d.col;
          ctx.fillStyle = `rgba(${c[i * 3] * 255 | 0},${c[i * 3 + 1] * 255 | 0},${c[i * 3 + 2] * 255 | 0},${a.toFixed(3)})`;
          ctx.beginPath(); ctx.arc(sx, sy, rr, 0, 6.2832); ctx.fill();
        }
      }
      // shockwave view: additive glowing discs, hidden where the scene is nearer (depth test at the centre)
      const sh = o.shock;
      if (sh && sh.n) {
        ctx.save(); ctx.globalCompositeOperation = 'lighter';
        const step = Math.max(1, Math.ceil(sh.n / 5000)), pf = cam.projectionMatrix.elements[5] * Hp * .25;
        for (let i = 0; i < sh.n; i += step) {
          const x = sh.pos[i * 3], y = sh.pos[i * 3 + 1], z = sh.pos[i * 3 + 2], P = PV;
          const w = P[3] * x + P[7] * y + P[11] * z + P[15]; if (w < .5) continue;
          const sx = ((P[0] * x + P[4] * y + P[8] * z + P[12]) / w * .5 + .5) * Wp, sy = (.5 - (P[1] * x + P[5] * y + P[9] * z + P[13]) / w * .5) * Hp;
          const ix = sx | 0, iy = sy | 0;
          if (ix < 0 || iy < 0 || ix >= Wp || iy >= Hp) continue;
          if (zb[iy * Wp + ix] > 1 / w * 1.002) continue;
          const rr = Math.max(1, sh.size[i] * pf / w * .8), a = Math.min(1, sh.alpha[i] * .7 * Math.min(2.5, step));
          if (a < .01) continue;
          const c = sh.col;
          ctx.fillStyle = `rgba(${c[i * 3] * 255 | 0},${c[i * 3 + 1] * 255 | 0},${c[i * 3 + 2] * 255 | 0},${a.toFixed(3)})`;
          ctx.beginPath(); ctx.arc(sx, sy, rr, 0, 6.2832); ctx.fill();
        }
        ctx.restore();
      }
      // blasts: additive glowing discs
      if (o.glows.length) {
        ctx.save(); ctx.globalCompositeOperation = 'lighter';
        for (const g of o.glows) {
          const P = PV, x = P[0] * g.x + P[4] * g.y + P[8] * g.z + P[12], y = P[1] * g.x + P[5] * g.y + P[9] * g.z + P[13], w = P[3] * g.x + P[7] * g.y + P[11] * g.z + P[15];
          if (w < .5) continue;
          const sx = (x / w * .5 + .5) * Wp, sy = (.5 - y / w * .5) * Hp, sr = g.r * cam.projectionMatrix.elements[5] / w * Hp * .5;
          const gr = ctx.createRadialGradient(sx, sy, 0, sx, sy, Math.max(1, sr));
          gr.addColorStop(0, `rgba(255,220,150,${g.a})`); gr.addColorStop(.5, `rgba(255,150,60,${g.a * .6})`); gr.addColorStop(1, 'rgba(255,100,30,0)');
          ctx.fillStyle = gr; ctx.beginPath(); ctx.arc(sx, sy, Math.max(1, sr), 0, 6.2832); ctx.fill();
        }
        ctx.restore();
      }
    }
    return { setSize, render, canvas: cv };
  }
  root.SoftRenderer = SoftRenderer;
})(self);
