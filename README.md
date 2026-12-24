# Voxel demolition sandbox

A browser sandbox for structural collapse. Buildings are made of 0.5 m voxels. A structural solver works out the load in every bond, bonds that are overloaded crack or break, and the pieces that come loose fall as rigid bodies that hit, fracture and pile up as rubble.

No build step and no install: it is plain JavaScript files served as a static site.

## Running it

Open `index.html` through a web server. Opening it straight from disk (`file://`) does not work, because the simulation runs in Web Workers.

```bash
python3 -m http.server 8000
```

Then go to http://localhost:8000.

On GitHub Pages: Settings → Pages → Deploy from a branch → `main`, folder `/ (root)`.

It needs an internet connection the first time: three.js 0.128 comes from the jsDelivr CDN and the font from Google Fonts. Without WebGL the scene is drawn by a built-in software renderer, with simpler lighting and no shadows.

## What is simulated

- **Structure**: every voxel is a node with 6 degrees of freedom; neighbouring voxels are joined by 3D Timoshenko beam elements, solved by preconditioned conjugate gradients with a rigid-block coarse level (`solver.js`). Each joint is checked for tension, compression, shear and torsion; columns are checked for buckling.
- **Cracking**: joints crack into hinges before they break; reinforced concrete keeps part of its strength through the bars; masonry opens under tension.
- **Loose pieces**: rigid bodies with breakable joints between them (`physics.js`), impact fracture, and small debris (`debris.js`, run in its own worker).
- **Blasts**: charges you can place, a pressure field that spreads through rooms and out of openings, and shockwaves.
- **Nine buildings**: office tower, brick house, stone arch bridge, Soviet panel block, steel portal warehouse, flat-slab car park, brick chimney, timber barn and a stone keep (`structures.js`).

## Controls

| Key | Action |
|---|---|
| Drag / right-drag / scroll | Orbit / pan / zoom |
| 1 / 2 / 3 / 4 | Tools: charge, cut, inspect, place charges |
| Enter | Fire the placed charges |
| Z / X | Undo the last placed charge / clear all charges |
| R | Rebuild |
| Space | Slow motion |
| V | Change view (stress, pressure, shockwave, damage, speed, slices) |
| D | Show deflection ×100 |
| F | Fracture settings |
| G | Debug view |
| C / P | Record / replay (Esc goes back to live) |
| B | First-person mode: WASD to move, mouse to look, 1–9 for weapons and tools, Esc to leave |

## Files

| File | Role |
|---|---|
| `index.html` | Page, interface and styles |
| `app.js` | Rendering, input, interface and first-person mode (main thread) |
| `sim.js` | The simulation (Web Worker) |
| `solver.js` | Structural solver (nested worker) |
| `physics.js` | Rigid bodies and joints |
| `debris.js`, `debrisw.js` | Small debris and its worker |
| `soft.js` | Software renderer used without WebGL |
| `structures.js` | Materials and the buildings |

## Accuracy

The elastic solver was checked against theory:

- a cantilever 15 times as long as it is deep deflects within 0.6% of Timoshenko beam theory with 1, 2 or 4 voxels through its depth, and its peak stress is within 2.6%;
- deep beams (length 1 to 4 times the depth), where shear matters, deflect within 5% of Timoshenko theory;
- a portal frame comes within 4.5% of an exact frame analysis;
- simply supported slabs 2 and 4 voxels thick come within 4% of plate theory, including the Poisson effect (each voxel carries a volumetric term, so material pulled one way gets thinner the other ways). Slabs one voxel thick have no Poisson effect in bending and come out about 8% stiff in the test, partly from the supports.

The energy panel balances what went in (explosives, weapons, gravity) against motion, elastic energy, plastic work, cracks and heat, and shows any excess in red.

Strengths, cracking and collapse are engineering approximations meant to look and behave plausibly, not a design tool.
