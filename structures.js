/* Materials and structures, in real units (metres, kg, pascals).
   Every voxel is a cube of side A metres. A voxel stands for a piece of a real building element,
   so density, stiffness and strengths are "effective" values for what such a piece contains
   (e.g. a steel box-column cell is mostly air; a timber-floor cell is joists plus boards). */
(function (root) {
  const A = 0.5;                       // voxel edge, metres
  const W = 128, H = 96, D = 128;      // grid: 64 m x 48 m x 64 m
  const N = W * H * D;
  const RUBBLE = 0x80;                 // flag bit: settled debris, bonded by contact only

  // rho kg/m3, E Pa, ft tension / fc compression / fs shear strength Pa, hp = blast hit points,
  // tres = share of tensile strength left after cracking (reinforcement); 0 = no-tension material
  const MATS = [null,
    { id: 1, n: 'Reinforced concrete', tres: 0.5, c: 0xb3aea3, rho: 2400, E: 30e9, ft: 4.5e6, fc: 30e6, fs: 3.5e6, hp: 1.0,
      note: 'C30 concrete with ~1% rebar; tension is the rebar yield share' },
    { id: 2, n: 'Brick masonry', tres: 0, c: 0xb5563b, rho: 1900, E: 5e9, ft: 0.25e6, fc: 8e6, fs: 0.6e6, hp: 0.6,
      note: 'Fired clay brick in lime-cement mortar; weak in tension' },
    { id: 3, n: 'Glass curtain wall', tres: 0, c: 0x8fd0e4, rho: 60, E: 0.4e9, ft: 0.6e6, fc: 4e6, fs: 0.3e6, hp: 0.12,
      note: 'Glazed panel on flexible fixings, ~30 kg per m2 of facade' },
    { id: 4, n: 'Timber floor', tres: 0.3, c: 0xa06f42, rho: 150, E: 3e9, ft: 5e6, fc: 5e6, fs: 0.6e6, hp: 0.4,
      note: 'Joists and boards; C24 timber at ~27% fill' },
    { id: 5, n: 'Steel column', tres: 0.8, c: 0x4d5965, rho: 1500, E: 38e9, ft: 47e6, fc: 47e6, fs: 27e6, hp: 2.4,
      note: 'S275 box section, 25 mm walls (19% steel by area)' },
    { id: 6, n: 'Timber roof', tres: 0.3, c: 0x5d3a2d, rho: 250, E: 2e9, ft: 3e6, fc: 3e6, fs: 0.4e6, hp: 0.35,
      note: 'Rafters, battens and clay tiles' },
    { id: 7, n: 'Stone masonry', tres: 0, c: 0x8f8b80, rho: 2500, E: 20e9, ft: 0.4e6, fc: 25e6, fs: 1.0e6, hp: 1.4,
      note: 'Dressed limestone blocks in lime mortar' },
    { id: 8, n: 'Rubble fill', tres: 0, c: 0x7d7262, rho: 2000, E: 6e9, ft: 0.1e6, fc: 6e6, fs: 0.3e6, hp: 0.8,
      note: 'Rubble masonry fill between the spandrel walls; carries no tension once cracked' },
    { id: 9, n: 'Precast concrete panel', tres: 0.3, c: 0xc4bdab, rho: 2400, E: 25e9, ft: 3e6, fc: 25e6, fs: 2.5e6, hp: 0.9,
      note: 'Factory-cast wall or floor panel with a light steel mesh (large-panel system)' },
    { id: 10, n: 'Panel joint (grout)', tres: 0.1, c: 0x8c877c, rho: 2200, E: 8e9, ft: 0.4e6, fc: 12e6, fs: 0.5e6, hp: 0.5,
      note: 'Grouted seam between precast panels, held by a few welded tie plates: the weak link' },
    { id: 11, n: 'Steel truss member', tres: 0.3, c: 0x506e80, rho: 300, E: 8e9, ft: 4e6, fc: 4e6, fs: 2e6, hp: 1.2,
      note: 'Rolled steel angles and channels: truss chords, purlins, rails and bracing (a chord of two angles carries about 1 MN in a 0.5 m voxel; light members that bend and tear long before a rolled column does)' },
    { id: 12, n: 'Sheet cladding', tres: 0.8, c: 0x7e98ab, rho: 40, E: 0.5e9, ft: 1e6, fc: 0.5e6, fs: 0.5e6, hp: 0.15,
      note: 'Profiled steel sheet on purlins and rails, ~20 kg per m2: weight only, it carries nothing' },
    { id: 13, n: 'Heavy timber (glulam)', tres: 0.3, c: 0x9a6a3c, rho: 480, E: 11e9, ft: 12e6, fc: 22e6, fs: 2.5e6, hp: 0.6,
      note: 'Solid glulam or oak posts, beams and braces; strong along the grain, its joints weak in tension' }];

  const I = (x, y, z) => x + W * (y + H * z);
  const inb = (x, y, z) => x >= 0 && y >= 0 && z >= 0 && x < W && y < H && z < D;
  // world metres <-> cells. World origin is the grid's centre on the ground.
  const toCell = (wx, wy, wz) => [Math.floor(wx / A + W / 2), Math.floor(wy / A), Math.floor(wz / A + D / 2)];
  const cellCentre = (x, y, z) => [(x + .5 - W / 2) * A, (y + .5) * A, (z + .5 - D / 2) * A];

  // Fill every cell whose centre lies inside the box [x0,x1) x [y0,y1) x [z0,z1), given in metres.
  function makeBuilder(mat) {
    const box = (x0, y0, z0, x1, y1, z1, m) => {
      const [a0, b0, c0] = toCell(x0 + A / 2, y0 + A / 2, z0 + A / 2);
      const [a1, b1, c1] = toCell(x1 - A / 2, y1 - A / 2, z1 - A / 2);
      for (let z = Math.max(0, c0); z <= Math.min(D - 1, c1); z++)
        for (let y = Math.max(0, b0); y <= Math.min(H - 1, b1); y++)
          for (let x = Math.max(0, a0); x <= Math.min(W - 1, a1); x++) mat[I(x, y, z)] = m;
    };
    const cell = (wx, wy, wz, m) => { const [x, y, z] = toCell(wx, wy, wz); if (inb(x, y, z)) mat[I(x, y, z)] = m; };
    // a straight member between two cells (given by their lower corners, metres) as a staircase of voxels
    // that each share a face with the next, so it is one connected member
    const cellsOf = (x0, y0, z0, x1, y1, z1) => {
      const a = toCell(x0 + A / 4, y0 + A / 4, z0 + A / 4), b = toCell(x1 + A / 4, y1 + A / 4, z1 + A / 4), out = [a.slice()];
      const p = a.slice(), n = [0, 1, 2].map(k => Math.abs(b[k] - a[k])), sg = [0, 1, 2].map(k => Math.sign(b[k] - a[k]));
      while (p[0] !== b[0] || p[1] !== b[1] || p[2] !== b[2]) {
        let best = -1, bt = 9;
        for (let k = 0; k < 3; k++) { if (p[k] === b[k]) continue; const t = Math.abs(p[k] + sg[k] - a[k]) / n[k]; if (t < bt) { bt = t; best = k; } }
        p[best] += sg[best]; out.push(p.slice());
      }
      return out;
    };
    const line = (x0, y0, z0, x1, y1, z1, m) => { for (const [x, y, z] of cellsOf(x0, y0, z0, x1, y1, z1)) if (inb(x, y, z)) mat[I(x, y, z)] = m; };
    return { box, cell, line, cellsOf };
  }

  const PRESETS = {
    tower: {
      name: 'Office tower',
      info: '10 storeys, 35 m. Reinforced-concrete slabs (0.5 m) and core, steel perimeter columns, glass curtain wall.',
      build(mat) {
        const { box } = makeBuilder(mat);
        const s = 6, sh = 3.5, floors = 10;
        box(-s, 0, -s, s, .5, s, 1);                                   // ground slab
        for (let k = 1; k <= floors; k++) box(-s, k * sh - .5, -s, s, k * sh, s, 1);
        const colX = [-6, -2, 1.5, 5.5];
        for (let k = 0; k < floors; k++) {
          const y0 = k * sh + (k ? 0 : .5), y1 = (k + 1) * sh - .5;
          // curtain wall around the perimeter
          box(-s, y0, -s, s, y1, -s + .5, 3); box(-s, y0, s - .5, s, y1, s, 3);
          box(-s, y0, -s, -s + .5, y1, s, 3); box(s - .5, y0, -s, s, y1, s, 3);
          // steel columns on the perimeter
          for (const x of colX) for (const z of colX) if (x === -6 || x === 5.5 || z === -6 || z === 5.5) box(x, y0, z, x + .5, y1, z + .5, 5);
          // concrete core, 3.5 m square, door opening each floor
          box(-1.75, y0, -1.75, 1.75, y1, -1.25, 1); box(-1.75, y0, 1.25, 1.75, y1, 1.75, 1);
          box(-1.75, y0, -1.75, -1.25, y1, 1.75, 1); box(1.25, y0, -1.75, 1.75, y1, 1.75, 1);
          box(-.5, y0, -1.75, .5, Math.min(y1, y0 + 2.5), -1.25, 0);
        }
        box(-s, floors * sh, -s, s, floors * sh + 1, -s + .5, 1); box(-s, floors * sh, s - .5, s, floors * sh + 1, s, 1);
        box(-s, floors * sh, -s, -s + .5, floors * sh + 1, s, 1); box(s - .5, floors * sh, -s, s, floors * sh + 1, s, 1);
      }
    },
    house: {
      name: 'Brick house',
      info: 'Two storeys, 12 x 8 m. Brick walls on a concrete slab, concrete lintels over openings, timber floor and roof.',
      build(mat) {
        const { box } = makeBuilder(mat);
        const x0 = -6, x1 = 6, z0 = -4, z1 = 4, h = 6;
        box(x0, 0, z0, x1, .5, z1, 1);
        // outer walls and one internal cross wall
        box(x0, .5, z0, x1, h, z0 + .5, 2); box(x0, .5, z1 - .5, x1, h, z1, 2);
        box(x0, .5, z0, x0 + .5, h, z1, 2); box(x1 - .5, .5, z0, x1, h, z1, 2);
        box(-.25, .5, z0, .25, h, z1, 2);
        box(-.25, .5, -1, .25, 2.5, 0, 0);                              // internal doorway
        box(-.25, 2.5, -1.5, .25, 3, .5, 1);
        // openings with concrete lintels
        const holes = [];
        for (const wx of [-4.5, -2, 2, 4.5]) for (const y of [1.5, 4]) holes.push([wx, y]);
        for (const [wx, y] of holes) for (const [za, zb] of [[z0, z0 + .5], [z1 - .5, z1]]) {
          if (za === z0 && y === 1.5 && wx === 2) { box(1.5, .5, za, 3, 3, zb, 0); box(1, 3, za, 3.5, 3.5, zb, 1); continue; } // front door
          box(wx - .5, y, za, wx + .5, y + 1.5, zb, 0); box(wx - 1, y + 1.5, za, wx + 1, y + 2, zb, 1);
        }
        for (const wz of [-2, 2]) for (const [xa, xb] of [[x0, x0 + .5], [x1 - .5, x1]]) { box(xa, 4, wz - .5, xb, 5.5, wz + .5, 0); box(xa, 5.5, wz - 1, xb, 6, wz + 1, 1); }
        box(x0 + .5, 3, z0 + .5, x1 - .5, 3.5, z1 - .5, 4);           // first floor
        // gable roof: timber, stepping in 0.5 m per 0.5 m rise, brick gable ends
        for (let k = 0; ; k++) {
          const za = z0 - .5 + k * .5, zb = z1 + .5 - k * .5, y = h + k * .5;
          if (zb - za < 1) { box(x0 - .5, y, za, x1 + .5, y + .5, zb, 6); break; }
          box(x0 - .5, y, za, x1 + .5, y + .5, za + 1, 6); box(x0 - .5, y, zb - 1, x1 + .5, y + .5, zb, 6);
          box(x0, y, za + 1, x0 + .5, y + .5, zb - 1, 2); box(x1 - .5, y, za + 1, x1, y + .5, zb - 1, 2);
        }
        box(3.5, .5, z1 - .5, 4.5, h + 4.5, z1 + .5, 2);                // chimney on the back wall
      }
    },
    bridge: {
      name: 'Stone arch bridge',
      info: 'Three masonry arches (14.5, 17 and 14.5 m), stone ring and spandrel walls, rubble fill, 6 m roadway.',
      build(mat) {
        const { box } = makeBuilder(mat);
        const zw = 3, deck = 13;
        const zs = [-zw, zw];
        box(-30, 0, -zw - .5, -26, deck, zw + .5, 7); box(26, 0, -zw - .5, 30, deck, zw + .5, 7);       // abutments
        box(-11.5, 0, -zw - .5, -8.5, deck, zw + .5, 7); box(8.5, 0, -zw - .5, 11.5, deck, zw + .5, 7); // piers
        const spans = [[-26, -11.5], [-8.5, 8.5], [11.5, 26]], spring = 2, ring = 1;
        for (const [xa, xb] of spans) {
          const xc = (xa + xb) / 2, R = (xb - xa) / 2;
          for (let x = xa + A / 2; x < xb; x += A) {
            const intr = spring + Math.sqrt(Math.max(0, R * R - (x - xc) ** 2));
            const ext = spring + Math.sqrt(Math.max(0, (R + ring) ** 2 - (x - xc) ** 2));
            for (let y = A / 2; y < deck; y += A) {
              if (y < intr) continue;
              const isRing = y < ext || x - xa < ring || xb - x < ring;
              for (let z = -zw - .5 + A / 2; z < zw + .5; z += A) {
                const edge = z < -zw + A || z > zw - A;
                box(x - A / 2, y - A / 2, z - A / 2, x + A / 2, y + A / 2, z + A / 2, isRing || edge ? 7 : 8);
              }
            }
          }
        }
        box(-30, deck - .5, -zw - .5, 30, deck, zw + .5, 1);            // concrete road slab
        for (const z of zs) box(-30, deck, z < 0 ? z - .5 : z, 30, deck + 1, z < 0 ? z : z + .5, 7); // parapets
      }
    },
    soviet: {
      name: 'Soviet panel block',
      info: '9 storeys, 28 m long, four flats of two bays per floor behind solid party walls. Precast large-panel system (1960s–80s): transverse concrete wall panels every 3.5 m carry precast floor panels that rest on them; panels are joined only by grouted seams with a few welded ties, so losing one wall panel can bring down the floors above it (progressive collapse, as at Ronan Point). Self-supporting facade panels, cantilever balconies.',
      build(mat) {
        const { box } = makeBuilder(mat);
        const x0 = -14, x1 = 14.5, z0 = -6, z1 = 6, sh = 3, floors = 9, bay = 3.5;
        const walls = []; for (let i = 0; i <= 8; i++) walls.push(x0 + i * bay);
        box(x0 - .5, 0, z0 - 1, x1 + .5, .5, z1 + 1, 1);                       // cast-in-place foundation slab
        for (let k = 0; k < floors; k++) {
          const yb = k * sh + .5, yt = (k + 1) * sh;
          // transverse load-bearing wall panels, two per wall line and storey with a grouted seam between them
          walls.forEach((xw, i) => {
            box(xw, yb, z0, xw + .5, yt, z1, 9);
            box(xw, yb, 0, xw + .5, yt, .5, 10);
            // flats are two bays wide: a doorway in the wall inside each flat; the party walls between
            // flats (every second wall line) are solid, so each flat is its own closed room
            if (i % 2) box(xw, yb, 2, xw + .5, yb + 2, 3, 0);
          });
          // facade panels between the wall lines, grouted to each other at the wall lines; a window per bay
          for (const [za, zb] of [[z0 - .5, z0], [z1, z1 + .5]]) {
            box(x0, yb, za, x1, yt, zb, 9);
            for (const xw of walls) box(xw, yb, za, xw + .5, yt, zb, 10);
            for (let i = 0; i < 8; i++) {
              const door = k === 0 && za < 0 && (i === 2 || i === 5);
              box(walls[i] + 1, door ? yb : yb + .5, za, walls[i] + 2.5, yb + 2, zb, door ? 0 : 3);
            }
          }
          // floor panels spanning between the wall lines; seams over each wall (platform joint) and at mid-depth
          box(x0, yt, z0 - .5, x1, yt + .5, z1 + .5, 9);
          for (const xw of walls) box(xw, yt, z0 - .5, xw + .5, yt + .5, z1 + .5, 10);
          box(x0, yt, 0, x1, yt + .5, .5, 10);
          // storey-high facade panels: a horizontal grouted joint where they meet the floor, so the facade is
          // a stack of separate panels and not one solid wall that could bridge over a lost wall panel
          box(x0, yt, z0 - .5, x1, yt + .5, z0, 10);
          box(x0, yt, z1, x1, yt + .5, z1 + .5, 10);
          // cantilever balconies on the south side, a light steel balustrade
          if (k < floors - 1) for (const i of [1, 3, 5, 7]) {
            box(walls[i] + .5, yt, z1 + .5, walls[i + 1], yt + .5, z1 + 1.5, 9);
            box(walls[i] + .5, yt + .5, z1 + 1, walls[i + 1], yt + 1.5, z1 + 1.5, 12);
          }
        }
        const top = floors * sh + .5;
        box(x0, top, z0 - .5, x1, top + .5, z0, 9); box(x0, top, z1, x1, top + .5, z1 + .5, 9);   // parapet
        for (const xw of walls) { box(xw, top, z0 - .5, xw + .5, top + .5, z0, 10); box(xw, top, z1, xw + .5, top + .5, z1 + .5, 10); }   // its seams
        box(-1.75, top, -2, 1.75, top + 2.5, 2, 9);                              // lift machine room
        box(-1.25, top, -1.5, 1.25, top + 2, 1.5, 0);
      }
    },
    warehouse: {
      name: 'Steel portal-frame warehouse',
      info: '40 x 20 m single-storey hall, 8.5 m to the eaves. Steel portal frames every 5 m: columns rigidly joined to lattice roof trusses, so the frame carries the roof by bending at the knees. Purlins and side rails carry thin sheet cladding, which carries nothing but its own weight; X-bracing in the end bays keeps it from racking.',
      build(mat) {
        const { box, line, cellsOf } = makeBuilder(mat);
        const fx = []; for (let i = 0; i <= 8; i++) fx.push(-20 + i * 5);
        // the top chord's profile (z, y) from eave to ridge to eave, as connected cells
        const chord = [...cellsOf(0, 8.5, -10, 0, 10.5, -.5), ...cellsOf(0, 10.5, 0, 0, 8.5, 9.5)].map(([, y, z]) => [y, z]);
        const roofAt = new Map(); for (const [y, z] of chord) roofAt.set(z, Math.max(roofAt.get(z) ?? 0, y));
        const cy = y => (y + .5) * A, cz = z => (z + .5 - D / 2) * A;
        // cladding first, so the frames overwrite it where they meet
        for (const [y, z] of chord) box(-20.5, cy(y + 2) - .25, cz(z) - .25, 21, cy(y + 2) + .25, cz(z) + .25, 12);        // roof sheets
        box(-20.5, 0, -10.5, 21, 9, -10, 12); box(-20.5, 0, 10, 21, 9, 10.5, 12);                                        // side walls
        for (const [z, y] of roofAt) for (const xg of [-20.5, 20.5]) box(xg, 0, cz(z) - .25, xg + .5, cy(y + 2) + .25, cz(z) + .25, 12);   // gables
        box(20.5, 0, -3, 21, 5, 3, 0);                                         // roller door
        box(-6, 0, 10, -4.5, 2.5, 10.5, 0);                                    // personnel door
        for (const x of fx) {
          box(x - .5, 0, -10.5, x + 1, .5, -9, 1); box(x - .5, 0, 9, x + 1, .5, 10.5, 1);   // pad foundations
          box(x, .5, -10, x + .5, 8.5, -9.5, 5); box(x, .5, 9.5, x + .5, 8.5, 10, 5);     // columns
          box(x, 8.5, -10, x + .5, 9, 10, 11);                                  // bottom chord (tie)
          for (const [y, z] of chord) box(x, cy(y) - .25, cz(z) - .25, x + .5, cy(y) + .25, cz(z) + .25, 11);   // top chord
          for (let zv = -7.5; zv <= 7.5; zv += 2.5) {                            // verticals and diagonals
            const zc = Math.round((zv / A) + D / 2), yt = roofAt.get(zc) ?? 17;
            line(x, 9, zv, x, cy(yt) - .25, zv, 11);
            const zn = zv + (zv < 0 ? -2.5 : 2.5), zcn = Math.round(zn / A + D / 2), ytn = roofAt.get(zcn) ?? 17;
            if (Math.abs(zn) <= 10) line(x, 9, zv, x, cy(ytn) - .25, zn, 11);
          }
        }
        // purlins along the roof, side rails along the walls, X-bracing in the end bays
        for (const [z, y] of roofAt) { const zm = cz(z) - .25; if (Math.abs(zm / 2.5 - Math.round(zm / 2.5)) < .01) box(-20, cy(y + 1) - .25, zm, 20.5, cy(y + 1) + .25, zm + .5, 11); }
        for (const y of [3, 6]) { box(-20, y, -10, 20.5, y + .5, -9.5, 11); box(-20, y, 9.5, 20.5, y + .5, 10, 11); }
        for (const [xa, xb] of [[-19.5, -15.5], [15.5, 19.5]]) for (const z of [-10, 9.5]) { line(xa, .5, z, xb, 8, z, 11); line(xb, .5, z, xa, 8, z, 11); }
      }
    },
    carpark: {
      name: 'Flat-slab car park',
      info: '4 decks, 32 x 17 m. Reinforced-concrete flat slabs 0.5 m thick sit straight on 1 m columns on a 7.5 m grid, with no beams: round each column the slab can punch through (punching shear), and a lost column leaves a 15 m span. Ramps between the decks, concrete edge upstands, a stair and lift core for sideways stability.',
      build(mat) {
        const { box } = makeBuilder(mat);
        const xs = [-15, -7.5, 0, 7.5, 15], zs = [-7.5, 0, 7.5], sh = 3, lv = 4;
        for (const x of xs) for (const z of zs) { box(x - 1, 0, z - 1, x + 1, .5, z + 1, 1); box(x - .5, .5, z - .5, x + .5, lv * sh - .5, z + .5, 1); }
        // ramps alternate between the two bays at x 7.5..15 (north, then south); a deck has a hole where a ramp arrives
        const bayA = [.5, 7], bayB = [-7, -.5];
        for (let k = 1; k <= lv; k++) {
          const y = k * sh - .5;
          box(-16, y, -8.5, 16, y + .5, 8.5, 1);
          const [za, zb] = k % 2 ? bayA : bayB;
          if (k < lv) {
            box(8, y, za, 14.5, y + .5, zb, 0);                                  // ramp arrives here
            const ylo = k === 1 ? 0 : (k - 1) * sh, yhi = y;
            for (let x = 8; x < 14.5; x += .5) {
              const yr = Math.round((ylo + (yhi - ylo) * (x - 7.5) / 7) * 2) / 2;
              box(x, Math.max(0, yr - .5), za, x + .5, yr + .5, zb, 1);
            }
          }
          // edge upstands 1 m high (crash barriers)
          box(-16, y + .5, -8.5, 16, y + 1.5, -8, 1); box(-16, y + .5, 8, 16, y + 1.5, 8.5, 1);
          box(-16, y + .5, -8, -15.5, y + 1.5, 8, 1); box(15.5, y + .5, -8, 16, y + 1.5, 8, 1);
        }
        box(15.5, .5, .5, 16, 1.5, 7, 0);                                         // entry gap for the first ramp
        // stair and lift core on the west end
        box(-19.5, 0, -2.5, -16, lv * sh + 2.5, 2.5, 1);
        box(-19, .5, -2, -16.5, lv * sh + 2, 2, 0);
        for (let k = 0; k <= lv; k++) box(-16.5, k * sh + (k ? 0 : .5), -1, -16, k * sh + 2.5, 1, 0);   // doors to each deck
      }
    },
    chimney: {
      name: 'Brick factory chimney',
      info: '42 m industrial chimney: a tapered hollow brick shaft 5.5 m across at the base and 2.5 m at the top, its wall 1.5 m thick at the base and 0.5 m at the top, on a brick plinth, with a flue from a brick boiler house. It carries only its own weight; it is slender and weak in tension, so it is felled by cutting or blasting a wedge out of one side of its base.',
      build(mat) {
        const { box, cell } = makeBuilder(mat);
        const base = 3, top = 42, r0 = 2.75, r1 = 1.25, t0 = 1.5, t1 = .5;
        box(-3.5, 0, -3.5, 3.5, base, 3.5, 2);
        for (let y = A / 2; y < top; y += A) {
          const f = Math.max(0, (y - base) / (top - base)), ro = r0 + (r1 - r0) * f, ri = ro - (t0 + (t1 - t0) * f);
          const rr = y < base ? 1.25 : ri;
          for (let x = -3.25; x <= 3.25; x += A) for (let z = -3.25; z <= 3.25; z += A) {
            const d = Math.hypot(x, z);
            if (d < rr) cell(x, y, z, 0);
            else if (y >= base && d <= ro) cell(x, y, z, 2);
          }
        }
        for (let x = -1.75; x <= 1.75; x += A) for (let z = -1.75; z <= 1.75; z += A) { const d = Math.hypot(x, z); if (d <= 1.75 && d > 1) cell(x, top + .25, z, 2); }   // cap
        box(3.5, 0, -1.5, 8, 3, 1.5, 2); box(1, .5, -1, 8, 2.5, 1, 0);         // flue duct into the base
        // boiler house
        const bx0 = 8, bx1 = 18, bz = 5, bh = 6;
        box(bx0, 0, -bz, bx1, .5, bz, 1);
        box(bx0, .5, -bz, bx1, bh, -bz + .5, 2); box(bx0, .5, bz - .5, bx1, bh, bz, 2);
        box(bx0, .5, -bz, bx0 + .5, bh, bz, 2); box(bx1 - .5, .5, -bz, bx1, bh, bz, 2);
        box(bx0, .5, -1, bx0 + .5, 2.5, 1, 0);
        for (const x of [10, 13, 16]) for (const z of [-bz, bz - .5]) { box(x - .5, 2, z, x + .5, 4.5, z + .5, 3); box(x - 1, 4.5, z, x + 1, 5, z + .5, 1); }
        box(bx1 - .5, .5, -2, bx1, 3.5, 0, 0);
        box(bx0, bh, -bz, bx1, bh + .5, bz, 4);
      }
    },
    barn: {
      name: 'Timber post-and-beam barn',
      info: '24 x 12 m barn. Heavy glulam posts on stone pads carry tie beams, wall plates and a 45° rafter roof with a timber hayloft; knee braces at every post keep the frame square. Timber is strong along the grain but its pegged joints are weak in tension, so it racks over sideways when posts or braces go.',
      build(mat) {
        const { box, line, cellsOf } = makeBuilder(mat);
        const xs = [-12, -8, -4, 0, 4, 8, 11.5], ze = 6, eave = 5, ridge = 11.5;
        // roof boards and tiles: the rafter profile one voxel up, along the whole barn
        const raf = [...cellsOf(0, eave, -ze - .5, 0, ridge, -.5), ...cellsOf(0, ridge, 0, 0, eave, ze)].map(([, y, z]) => [y, z]);
        const cy = y => (y + .5) * A, cz = z => (z + .5 - D / 2) * A;
        for (const [y, z] of raf) box(-12.5, cy(y + 1) - .25, cz(z) - .25, 12.5, cy(y + 1) + .25, cz(z) + .25, 6);
        // board walls (light) and gables, with openings
        box(-12, .5, -ze, 12, eave, -ze + .5, 4); box(-12, .5, ze - .5, 12, eave, ze, 4);
        const gh = new Map(); for (const [y, z] of raf) gh.set(z, Math.max(gh.get(z) ?? 0, y));
        for (const [z, y] of gh) if (Math.abs(cz(z)) < ze) for (const xg of [-12, 11.5]) box(xg, .5, cz(z) - .25, xg + .5, cy(y) + .25, cz(z) + .25, 4);
        box(-12, .5, -2.5, -11.5, 4.5, 2.5, 0);                                 // barn doors
        box(-12, 6, -1, -11.5, 7.5, 1, 0);                                     // hay door
        for (const x of [-6, 2, 6]) for (const z of [-ze, ze - .5]) box(x, 2.5, z, x + 1, 3.5, z + .5, 0);
        for (const x of xs) {
          for (const z of [-ze, ze - .5, -2, 1.5]) {
            box(x - .25, 0, z - .25, x + .75, .5, z + .75, 7);                 // stone pads
            box(x, .5, z, x + .5, z === -2 || z === 1.5 ? 3 : eave, z + .5, 13);   // posts
          }
          box(x, eave, -ze, x + .5, eave + .5, ze, 13);                        // tie beam
          for (const [y, z] of raf) box(x, cy(y) - .25, cz(z) - .25, x + .5, cy(y) + .25, cz(z) + .25, 13);   // rafters
          // knee braces post to tie beam, both sides
          line(x, 3.5, -ze + .5, x, eave - .5, -ze + 1.5, 13); line(x, 3.5, ze - 1, x, eave - .5, ze - 2, 13);
        }
        // wall plates, ridge beam, purlins, braces post to plate along the walls
        box(-12, eave, -ze, 12, eave + .5, -ze + .5, 13); box(-12, eave, ze - .5, 12, eave + .5, ze, 13);
        box(-12, ridge, -.5, 12, ridge + .5, .5, 13);
        for (const zp of [-3, 3]) { const zc = Math.round(zp / A + D / 2), y = gh.get(zc); if (y != null) box(-12, cy(y) - .25, zp, 12, cy(y) + .25, zp + .5, 13); }
        for (let i = 0; i < xs.length - 1; i++) for (const z of [-ze, ze - .5]) { line(xs[i] + .5, 3.5, z, xs[i] + 1.5, eave - .5, z, 13); line(xs[i + 1] - .5, 3.5, z, xs[i + 1] - 1.5, eave - .5, z, 13); }
        // hayloft: beams on the inner posts and a board floor over half the barn
        box(-12, 3, -2, 12, 3.5, -1.5, 13); box(-12, 3, 1.5, 12, 3.5, 2, 13);
        box(-12, 3.5, -ze + .5, 0, 4, ze - .5, 4);
      }
    },
    castle: {
      name: 'Stone keep',
      info: 'Medieval keep, 14 m square and 18 m tall, 1.5 m stone walls, timber floors, crenellated top.',
      build(mat) {
        const { box, cell } = makeBuilder(mat);
        const s = 7, t = 1.5, h = 18;
        box(-s, 0, -s, s, h, s, 7);
        box(-s + t, .5, -s + t, s - t, h, s - t, 0);
        box(-1, 0, -s, 1, 3, -s + t, 0);                               // gate
        for (let x = -1.25; x < 1.25; x += .5) { const yy = 3 + Math.sqrt(Math.max(0, 1.5 * 1.5 - x * x)) * .7; box(x, 3, -s, x + .5, yy, -s + t, 0); }
        for (const y of [6, 12]) box(-s + t, y, -s + t, s - t, y + .5, s - t, 4);
        for (const y of [4, 8.5, 14]) for (const v of [-3.5, 3]) {     // arrow slits
          box(v, y, -s, v + .5, y + 2, -s + t, 0); box(v, y, s - t, v + .5, y + 2, s, 0);
          box(-s, y, v, -s + t, y + 2, v + .5, 0); box(s - t, y, v, s, y + 2, v + .5, 0);
        }
        for (let x = -s; x < s; x += 1) for (const z of [-s, s - .5]) { cell(x + .25, h + .25, z + .25, 7); cell(z + .25, h + .25, x + .25, 7); }
        box(-s + t, h - .5, -s + t, s - t, h, s - t, 4);
      }
    }
  };

  /* Buckling of compression members (Eurocode 3 / Eurocode 2 style column curves).
     A column is a vertical run of voxels whose horizontal section (contiguous bonded voxels along x and
     along z, at the same height) stays the same; it is braced where it meets something wider (a slab,
     a beam, a wall) and free where it simply ends. For buckling sideways along an axis the section depth
     is t = (voxels along that axis) * A and the radius of gyration r = t / sqrt(12).
       slenderness   lambda = K L / r        K = 0.85 braced at both ends (slab joints), 2.1 with a free end
       Euler stress  sigma_cr = pi^2 E / lambda^2
       relative      lbar = sqrt(fc / sigma_cr)
       reduction     chi = 1 / (Phi + sqrt(Phi^2 - lbar^2)),  Phi = 0.5 (1 + alpha (lbar - 0.2) + lbar^2)
     alpha is the imperfection factor of the buckling curve (steel/timber 0.34, concrete/masonry 0.49).
     The member's compression capacity is chi * fc * area. Walls (long in one direction) can only buckle
     out of plane; plates (wide both ways) do not buckle as columns.
     solid(c): a structural voxel is there; bond(lo, axis): the bond from lo toward +axis is intact;
     matOf(c): material id; hp(c): health 0..1. */
  const ALPHA = { 1: .49, 2: .49, 3: .49, 4: .34, 5: .34, 6: .34, 7: .49, 8: .76, 9: .49, 10: .49, 11: .34, 12: .34, 13: .34 };
  const WIDE = 8;
  // radius of gyration of the real section relative to a solid square of the same size (steel: box section)
  const RG = { 5: Math.SQRT2, 11: 1.6 };                                   // 4 m or more along an axis: braced in that direction
  function column(c, solid, bond, matOf, hp) {
    const xOf = q => q % W, yOf = q => ((q / W) | 0) % H, zOf = q => (q / (W * H)) | 0, ST = [1, W, W * H];
    const run = (q, ax) => {
      let n = 1, d = q;
      const pos = ax === 0 ? xOf : zOf, max = ax === 0 ? W : D, s = ST[ax];
      while (n < 16 && pos(d) < max - 1 && bond(d, ax) && solid(d + s)) { d += s; n++; }
      d = q;
      while (n < 16 && pos(d) > 0 && bond(d - s, ax) && solid(d - s)) { d -= s; n++; }
      return n;
    };
    const tx = run(c, 0), tz = run(c, 2);
    if (tx >= WIDE && tz >= WIDE) return null;
    const wider = q => run(q, 0) > tx || run(q, 2) > tz;
    const cells = [c];
    let top = c, topFree = true;
    while (cells.length < 80 && yOf(top) < H - 1 && bond(top, 1) && solid(top + W)) {
      if (wider(top + W)) { topFree = false; break; }
      top += W; cells.push(top);
    }
    let bot = c, botFree = true;
    while (cells.length < 80) {
      if (yOf(bot) === 0) { botFree = false; break; }                // on the foundation
      if (!bond(bot - W, 1) || !solid(bot - W)) break;
      if (wider(bot - W)) { botFree = false; break; }
      bot -= W; cells.push(bot);
    }
    if (topFree && botFree) return null;                              // not standing on anything: not a column
    const m = MATS[matOf(c) & 127], h = hp(c);
    if (!m) return null;
    const E = m.E * (.3 + .7 * h), fc = m.fc * h, alpha = ALPHA[m.id] || .49;
    const K = topFree || botFree ? 2.1 : .85, L = cells.length * A;
    let chi = 1, lam = 0, axis = -1;
    for (const [ax, t] of [[0, tx], [2, tz]]) {
      if (t >= WIDE) continue;
      const l = K * L / (t * A / Math.sqrt(12) * (RG[m.id] || 1));
      const lb = Math.sqrt(fc / (Math.PI * Math.PI * E / (l * l)));
      const Phi = .5 * (1 + alpha * (lb - .2) + lb * lb);
      const x = lb <= .2 ? 1 : Math.min(1, 1 / (Phi + Math.sqrt(Phi * Phi - lb * lb)));
      if (axis < 0 || x < chi) { chi = x; axis = ax; }
      lam = Math.max(lam, l);
    }
    return { chi, lam, L, K, axis, cells, tx, tz };
  }

  // coefficient of restitution of each material in an impact (how much of the closing speed comes back):
  // concrete and masonry crack and crush and bounce little, steel and timber spring back more
  const REST = { 1: .15, 2: .1, 3: .05, 4: .35, 5: .45, 6: .35, 7: .2, 8: .05, 9: .15, 10: .08, 11: .4, 12: .3, 13: .35 }, REST_GROUND = .25;
  root.VOX = { A, W, H, D, N, RUBBLE, MATS, PRESETS, I, inb, toCell, cellCentre, column, REST, REST_GROUND };
})(typeof self !== 'undefined' ? self : this);
