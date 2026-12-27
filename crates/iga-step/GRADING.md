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

## Closed floor rounds

The optional parent path accepts a single terminal SolidCraft fillet on
a supported smooth floor loop. The history must contain one named edge,
a constant literal radius in millimetres and an unambiguous owning floor.
Imported solids still cannot select IGA. The presence of a final fillet
only makes the history a candidate. Its native construction, orientation,
span regularity and agreement with the active design are checked at solve.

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
