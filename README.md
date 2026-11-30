# Compliant Spring Designer

A browser tool for designing **3D-printed compliant suspension springs** for the Team 23 RC car (Junior Design reverse-engineering project). Each corner of the car hangs on a printed swing-arm bogie, and the springs are printed flexures pinned between the chassis and the bogie. The tool sizes a spring, predicts how the car will sit and move, checks the printed part against PLA/PETG limits, and exports the profile for CAD.

It is a static site with no build step and no dependencies, so it runs straight from GitHub Pages.

## Features

- **Shape library:** V (single fold), zig-zag, meander/serpentine, C-arc/Ω loop, diamond (double V), and custom centreline points (your V1 sketch is a preset). Options include filleted bends (radius given at the **inner edge**, as filleted in CAD, or at the centreline), a constant-stress taper (h ∝ √offset), width, and eye size.
- **Large-deflection solver:** a 2D co-rotational beam FE model under displacement control, with Winkler curved-beam stresses at the bends.
- **Suspension kinematics:** bogie pivot, motion ratio, wheel load from virtual work, static equilibrium for front and rear, sag, ride height compared with CAD, wheel rate, ride frequency, over-centre limit, **bump capacity**, and hard contacts (motor mount or a tab against the deck, a chassis tab against the bogie).
- **Mount optimizer:** searches chassis-tab and bogie-tab positions (with tab clash checks through the travel), designs a spring for each of the best layouts, and lets you apply one with a click. You can also **drag the pins** in the side view.
- **Checks:** creep stress while parked, stress at the bump stop (a stop is recommended where the stress limit is reached), self-contact, clearance, clevis fit, eye wall, print thickness, out-of-plane ratio, heat, and **paper-clip pin** bending/bearing/hole slop.
- **Car mass slider:** set it once the car is weighed.
- **Fit free length:** sets the unloaded pin distance so the heavier axle sits at the target ride height.
- **Explorer:** sweeps about 470 shapes, fits and screens each one with the linear model, ranks them, and re-checks the leaders with the nonlinear solver.
- **Calibrate:** enter hanging-weight (or compression) test readings. The tool fits the printed material's E exactly (forces scale with E at a fixed displacement, even at large deflection), optionally estimates strength from a break load, and applies the result as a custom material.
- **3D view:** a dependency-free canvas renderer of the chassis, bogie, wheels, both springs and the pins at any pose, plus a spring-only view.
- **Exports:** watertight **STL** (binary, mm, print-ready), DXF (R12: centreline, profile, holes) for a CAD sketch, 1:1 SVG, **CSV** (inputs, results, checks, full force/stress curve), a printable **report** (Save as PDF: side views, 3D view, tables, checks, charts, hand calcs), design JSON save/load, and a share link.
- **Hand calcs tab:** Castigliano stiffness, closed-form V, motion ratio, required force, Winkler factors, an energy/volume feasibility check, ride frequency, and pin bending, all with live numbers.
- **Units:** mm/N/MPa with an in/lbf/psi toggle.

## Using it

1. Open the GitHub Pages site (or `index.html` through any local web server, see below).
2. Set the car mass slider to the weighed mass, and enter the measured paper-clip wire diameter under **Pins**.
3. Run the **Mount optimizer** (or drag the pins) to place the tabs, then pick or **Explore** a spring and press **Fit free length to ride height**.
4. Check the side view and the 3D view at Static / Bump stop, and read the **Checks** list.
5. Export the **STL** to print (flat), or the **DXF** to edit in CAD. Use **Report** or **CSV** for the biweekly reports.
6. Test the printed spring with weights and enter the readings on the **Calibrate** tab.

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

The tests check the solver against closed-form results: Castigliano V-spring stiffness and stress, a semicircular ring, a diamond with rigid (clamped) eyes, Winkler factors from Shigley, and a finite-difference check of the co-rotational stiffness matrix. They also check that the STL solid of every shape (plain and tapered) is watertight, and that calibration recovers a known E from synthetic tension and compression tests.

## Model summary

| Item | Approach |
|---|---|
| Spring | Planar beam pinned at both eyes, so a two-force member. Moment at any point is F·y, where y is the distance from the pin line. |
| Solver | Co-rotational Euler–Bernoulli beam elements (Crisfield), Newton–Raphson, displacement control, banded solver with RCM ordering |
| Stress | N/A ± M·c/I on straight runs. Winkler curved-beam formula in bends (the inside of the bend is the critical point). |
| Kinematics | Bogie = rigid arm about the hinge pin. Wheel load = F_spring·(dL/dθ)/(dz_wheel/dθ). |
| Materials | Typical values for printed PLA/PETG. Allowables are fractions of strength: creep (static), peak (bump). Edit these or calibrate them. |
| Pins | Paper-clip wire (default 0.9 mm, yield ≈ 450 MPa), simply supported across the clevis (gap + tab thickness), eye load spread over the spring width. |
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
src/js/solid.js       watertight solid (ribbons + eye rings), extrusion, binary STL
src/js/mounts.js      tab-position optimizer
src/js/calibrate.js   material fit from weight tests
src/js/viewer3d.js    canvas 3D viewer and assembly scene
src/js/report.js      CSV and printable report
src/js/plot.js        SVG charts
src/js/app.js         UI
tests/run.mjs         validation tests
```
