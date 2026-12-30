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

In the static step, choose IGA and a Native volumes setting. The saved
values are `native_uniform`, `native_clamps` and `native_edges`. The last
one includes clamp grading and adds grading where a partial contact
terminates on a continuing wall. A cut inside one identically restrained
Cartesian plane does not need its own cluster. Full-edge classification
and loaded-step grading in the original column settings differ. Keep
those settings when reopening a study that depends on their behavior.
The result summary identifies the volume solver as parents or columns.
There is no automatic switch on failure.

For intersecting bottoms and tilted cylindrical walls, follow the
[native face selection guide](../../docs/iga.md). Choose the named design
face even when it covers multiple volume sides. The display tessellation
checks the selection. It neither supplies load integration points nor
changes the spline spacing. A cylindrical support can be fixed. A plane
of symmetry still requires a coordinate normal.

On a supported SolidCraft finish history, Uniform and Clamp edges retain
their existing parent behavior too. Rebuild the sharp source and replay
the terminal fillet or chamfer operations on named edges. A profile can
have upright rounds followed by a floor finish. A single terminal finish
can cross connected coplanar caps or lie at a boss foot. Remote levels
must clear the treatment band. See [the adapter guide](../../docs/iga.md)
for geometry restrictions, separated Cartesian drills and admitted perpendicular crossings.

The native solver grades the neighbor underneath the clamp and transfers
selected refinement stations across a second interface. Exposed ends of
a partially fixed face get full-multiplicity knots. A certified isolated
simple vertex uses transformed quadrature. Its parent index and parameters
are reported in singular_span_vertices. The sampled maximum is not a
stress estimate at such a point.

Use one isotropic material. Whole geometry faces accept prescribed
Cartesian components, including nonzero translations. Symmetry and
frictionless supports require a verified coordinate plane. Combine
pressures, distributed forces, tractions and gravity on the same step.
A driven displacement can supply the work without a surface load.
The study must restrain every rigid motion. Select the face that
remains after the round to support the original wall.
A seam between named wall fragments becomes an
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

### Refining a loaded face

In the static step or **Mesh → IGA**, choose **Native volumes · loaded
face edges** (`native_loads`) and enter a spacing. Two successive
bisections of the adjacent spans concentrate knots at the load boundary
and on volumes touching that boundary. The support still uses its full
prescribed region, including any required spline breaks. This setting
does not add the separate support grading. Uniform remains the default.

Use this setting when a pressure, traction or distributed force ends on
a small part of the surface. The rest of the model may still need a
smaller spacing. It can cost more than reducing the spacing on a model
with many loaded faces. Compare two spacings and check the resultant
and the stored energy. A point stress at a load discontinuity may
remain sensitive to resolution.

At least one surface load is required. Gravity can accompany it. For
gravity alone use the uniform or support options. Use this fork to
reopen a study saved with this additional grading choice.

## Native edge grading

The native_edges option includes sharp inward edges remaining after a
finish, in addition to partial-contact shoulders. The command warns when
its final knot vectors match native_clamps at the same actual spacing.
This can also occur on a convex body or when the supports already grade
every detected station. Neither outcome certifies stress convergence.
