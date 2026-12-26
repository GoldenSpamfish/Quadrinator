# Will the shaper be easy to tune?

`python fea/shaper/view.py` solves the four-corner machine and rewrites the Shaper view.

1. `reduce.py` meshes each CAD part and keeps its lowest shapes plus its exact response at every joint. It rejects a mesh that resists being moved as a rigid body.
2. `machine.py` joins four corners with real screw, rail, belt, motor and foot stiffness. Values and sources are at the top. Trial changes: `Machine(...).scale(beam=(3, 1.5))`, or `USE = "MGW9H"` for another root rail.
3. `klip.py` gives the response to Klipper's own shaper code. Set `KLIPPER` to a clone of github.com/Klipper3d/klipper.

4. `handcalc.py` repeats four of the numbers with pencil-and-paper formulas. They show in the view beside the solved ones.

Needs gmsh, pypardiso, scipy, fast_simplification, SolidCraft and VeriMent on the path. The first run takes about 10 minutes, later ones reuse unchanged parts.

Not measured: damping (4%), foot rubber, infill stiffness. Check against an accelerometer on the first corner.
