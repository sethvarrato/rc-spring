# Compliant Spring Designer

A browser tool for designing **3D-printed compliant suspension springs** for the Team 23 RC car (Junior Design reverse-engineering project). Each corner of the car hangs on a printed swing-arm bogie, and the springs are printed flexures pinned between the chassis and the bogie. The tool sizes a spring, predicts how the car will sit and move, checks the printed part against PLA/PETG limits, and exports the profile for CAD.

It is a static site with no build step and no dependencies, so it runs straight from GitHub Pages.

## Features (v1 — core)

- **Shape library:** V (single fold), zig-zag, meander/serpentine, C-arc/Ω loop, diamond (double V), and custom centreline points (your V1 sketch is a preset). Options include filleted bends, a constant-stress taper (h ∝ √offset), width, and eye size.
- **Large-deflection solver:** a 2D co-rotational beam FE model under displacement control, with Winkler curved-beam stresses at the bends.
- **Suspension kinematics:** bogie pivot, motion ratio, wheel load from virtual work, static equilibrium for front and rear, sag, ride height compared with CAD, wheel rate, ride frequency, the over-centre (toggle) limit, and bump capacity.
- **Checks:** creep stress while parked, peak stress at bump, stress-limited travel, self-contact, clearance to deck/bogie/tub, clevis fit, eye wall, print thickness, out-of-plane ratio, and heat warning.
- **Fit free length:** sets the unloaded pin distance so the heavier axle sits at the target ride height.
- **Explorer:** sweeps about 470 shapes, fits each one, screens them with the linear model, ranks them, and re-checks the leaders with the nonlinear solver.
- **Hand calcs tab:** Castigliano stiffness, closed-form V, motion ratio, required force, Winkler factors, an energy/volume feasibility check, and ride frequency, all with live numbers for reports.
- **Export:** DXF (R12: centreline, profile, holes; mm) for an Onshape/SolidWorks sketch, 1:1 SVG, design JSON save/load, and a share link.
- **Units:** mm/N/MPa with an in/lbf/psi toggle.

Planned next: calibration from hanging-weight tests, CSV/PDF report export, 3D preview and STL export.

## Using it

1. Open the GitHub Pages site (or `index.html` through any local web server, see below).
2. Enter the weighed car mass, choose a shape (or run **Explorer**), and press **Fit free length to ride height**.
3. Check the side view at Static / Stress limit / Bump, and read the **Checks** list.
4. Use **Export → DXF**, import it into a sketch, and extrude the `PROFILE` layer to the spring width. Print flat.

### Hosting on GitHub Pages

Settings → Pages → *Deploy from a branch* → `main` / `(root)`. The page is served at `https://<user>.github.io/rc-spring/`.

### Running locally

ES modules need a server (opening the file directly won't work):

```bash
python3 -m http.server 8000
```

Then open <http://localhost:8000>.

### Tests

```bash
node tests/run.mjs
```

The tests check the solver against closed-form results: Castigliano V-spring stiffness and stress, a semicircular ring, a diamond with rigid (clamped) eyes, Winkler factors from Shigley, and a finite-difference check of the co-rotational stiffness matrix.

## Model summary

| Item | Approach |
|---|---|
| Spring | Planar beam pinned at both eyes, so a two-force member. Moment at any point is F·y, where y is the distance from the pin line. |
| Solver | Co-rotational Euler–Bernoulli beam elements (Crisfield), Newton–Raphson, displacement control, banded solver with RCM ordering |
| Stress | N/A ± M·c/I on straight runs. Winkler curved-beam formula in bends (the inside of the bend is the critical point). |
| Kinematics | Bogie = rigid arm about the hinge pin. Wheel load = F_spring·(dL/dθ)/(dz_wheel/dθ). |
| Materials | Typical values for printed PLA/PETG. Allowables are fractions of strength: creep (static), peak (bump). Edit these or calibrate them. |
| Geometry defaults | Measured from `RC_Assembly.obj`. Hinge at origin, bogie pin (42, 10), chassis pin (70, 40), kingpin x = 82, deck at z = 45, bogie top at z = 5 (mm). The rear is a mirror. |

### Limitations

In-plane analysis only (twisting is flagged through the width/thickness ratio). Creep and fatigue are allowable-based, not modelled over time. Clearance checks use simplified keep-out planes. Material data are typical values, not measurements, so calibrate them before trusting absolute numbers.

## Layout

```
index.html            page shell
src/css/style.css     styles (light/dark)
src/js/fem.js         co-rotational beam solver, curved-beam stress
src/js/shapes.js      shape generators, fillet path builder, mesher
src/js/geometry.js    bogie kinematics, CAD defaults
src/js/analysis.js    spring + suspension coupling, checks, free-length fit
src/js/explorer.js    design sweep and ranking
src/js/materials.js   material data and allowables
src/js/export.js      DXF / SVG export
src/js/plot.js        SVG charts
src/js/app.js         UI
tests/run.mjs         validation tests
```
