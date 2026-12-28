# Capability · Cubic edge grading

Build the isolated fork with `scripts/build-iga.sh` in a fresh parent
directory. See [Hex20](HEX20.md) for the separate FEM mesher.
The two methods use the same named design faces. Imported boundaries
without a constructive source cannot supply either native volume map.

In Mesh → IGA or the static step, choose the spacing and grading. Solve
uses the stored values. The default stays uniform. In `mesh.iga`, the
`resolve` values are

* `uniform` for uniform spans
* `steps` for the previous loaded upper shoulder mode
* `clamps` for borders of surfaces with all three components prescribed
* `reentrant` for inside steps and concave vertical edges
* `edges` for the union of the last two sets

The named support must match whole caps or aligned side regions. Clamp-only
grading rejects a selection with no fully restrained face. Knot insertion
does not edit the body. The additional height knots propagate across
columns, and neighbouring volumes keep their shared displacement traces.

## Slot integration check

Open the supplied blind slot project. Use millimetres, aluminium with
E = 70,000 MPa and Poisson ratio 0.33, fixed F3:side, 1 MPa on F1:+x
and no gravity. Set the Side step to 4 mm and Clamp edges. Save, reopen
and solve. For an explicit probe send the following to solve.static.iga

```json
{"step":"Side","spacing":4.0,"resolve":"clamps","at":[[80,0,0]]}
```

The force was (−500, 0, 0) N. On 24 volumes, 12,560 spans and 79,110
unknowns, the probe magnitude was 0.002695801 mm and strain energy was
0.394044035 N mm. The three requested limits are respectively fewer
than 134,838 unknowns, more than 0.0023319 mm and more than 0.38717 N mm.
These checks do not establish convergence in stress or displacement.
The project stores the step settings. Recompute the IGA field after reopening.

## Native volumes and ordered floor finishes

In the static step, choose IGA and then Native volumes · uniform or
Native volumes · clamp edges. These modes are saved as native_uniform
and native_clamps. They opt a sharp design into the tensor parent solver.
The previous sharp settings still run the column solver. Selecting a
native mode never silently falls back to another solver. A saved step
with a new option needs this fork. The result summary identifies the
volume solver as parents or columns.

On a supported SolidCraft finish history, Uniform and Clamp edges retain
their existing parent behavior too. Rebuild the sharp source and replay the
terminal fillet or chamfer operations on named edges. Adjacent walls can
be selected together. Separate operations may not touch a previously
treated corner. Require constant positive millimetre dimensions and a
single common floor height. Imported solids remain ineligible. The command
checks the design, support and pressure geometry before assembly.

The native solver grades the neighbor underneath the clamp and transfers
only support stations across a second interface. Exposed ends of a
partially fixed face get full-multiplicity knots. A certified isolated
simple vertex uses transformed quadrature. Its parent index and parameters
are reported in singular_span_vertices. The sampled maximum is not a
stress estimate at such a point.

For this path select a single fixed geometry face, one distinct face with
normal pressure and one isotropic material. Choose Uniform or Clamps.
Other data return an error. The sharp-column path keeps its existing
loads and restraint options. Select the face that remains after the round,
not the curved blend. A seam between named wall fragments becomes an
analysis cut in the original parent parameter. The automatic transfer
uses the contour coordinate preserved by the floor operation. Host
identity, orientation, proximity, area, integrated normal and first moment
are checked before the solve. No CAD block is created by a mesh setting.

Uniform keeps the support limits. Clamps adds three nested quarter-step
levels near the boundary of the fixed region. The material and load are
read from the current step on each run. A change in the fixed set
therefore moves the refinement. Stresses at a transition from fixed to
free may keep increasing. Use displacement, energy and probes offset
from the edge and check refinement sensitivity.

Save with embedded geometry to share the study. Reopening retains the
settings and named selections. Run Solve again for live probes and plots.

Use `python3 scripts/check-rounded-iga.py path/to/fieldcraft-cli path/to/studies`
on the three public embedded studies. The half-wall check samples both
fragments on opposite sides of the host seam. The separate Rust test
`partial_clamp_ends_inside_a_single_span` exercises a limit strictly
inside an original span, with no corresponding CAD knot.

To create all three studies directly from the public SolidCraft histories,
use a **new** study directory and put `solidcraft-cli` on PATH. The script
creates the CAD designs, assigns face sets through the modeling commands,
saves the steps and then opens the embedded files from a different folder.

```sh
python3 scripts/check-rounded-iga.py target/debug/fieldcraft-cli demo --make-from ../SolidCraftTrivariate
```


Run the additional stored-step regressions in a fresh directory.

```sh
python3 scripts/check-rounded-iga.py target/debug/fieldcraft-cli demo-junctions --junctions --make-from ../SolidCraftTrivariate
```

The sharp clamp regression uses a nonaffine target of 0.392 to 0.395
N mm, a corner displacement check and reaction balance. Separate checks
exercise a mixed miter, opposite round ends and consecutive operations on
one floor and on different recesses. All use ordinary face selections.
The previous R1 regression tracks the corrected standalone solver.
No peak-stress or mesh-convergence criterion is inferred.
