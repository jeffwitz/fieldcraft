# Static analysis on spline volumes

Experimental fork of FieldCraft 0.11.0 at e0652cf. The IGA adapter lives in the personal fork. The spline solver stays in
[SolidCraftTrivariate](https://github.com/jeffwitz/SolidCraftTrivariate/tree/73dc33b5e50dbddfc5011b1ff2e44b3f154859b5/tools/column-elasticity).

## Build in a fresh directory

Use the usual FieldCraft prerequisites. For a review build, set FIELDCRAFT_REF to the head branch shown on the pull request. The helper fetches the pinned solver
as a sibling of the checkout and refuses a different existing revision.

```sh
git clone --branch "${FIELDCRAFT_REF:-main}" --single-branch https://github.com/jeffwitz/fieldcraft.git
cd fieldcraft
./scripts/build-iga.sh --release
./target/release/fieldcraft
```

## Native volumes with several supports and loads

Choose **Native volumes · uniform**, **Native volumes · clamp edges** or
**Native volumes · clamp edges and shoulders** (`native_uniform`,
`native_clamps`, `native_edges`). The additional **Native volumes · loaded face edges**
choice is described [below](#refining-a-loaded-face). `native_edges` adds knots
at shoulders where an interface ends within a continuing face. Automatic cuts
inside one prescribed Cartesian plane do not require edge grading. For a terminal
edge treatment, a nonvertical tool or several tool directions,
**Uniform** and **Clamp edges** use the parent solver automatically.
The column options for a loaded step or general re-entrant edges
refuse on these histories. Native shoulder grading covers the end of
a partial interface on a continuing face. Select a
native mode explicitly to use the same analysis on sharp vertical
columns. The stored grading remains unchanged. Check `volume_solver` in
the reply for `parents`. The table below describes the original column
solver on sharp vertical designs.

* Restrain any number of whole faces, including adjoining faces. Choose fixed, Cartesian displacement components, symmetry or frictionless support on an axis plane. A nonzero displacement can drive an otherwise unloaded study. Multiple face sets and
  several active boundary conditions are allowed. A shared constrained
  coefficient contributes to one reaction, in face tag order. Use the
  sum for a group of touching restraints. `results.reactions` reports
  discrete forces by face or set. Support moments are unavailable.
* Activate independent pressures, global tractions, total forces and
  gravity on the same static step. A positive pressure acts inward.
  A total force applies once across all faces in its set, distributed
  by integrated native area. Loads can overlap each other. Gravity
  acts on the whole body and requires positive density.
* Keep the same whole-face restrictions as for columns. A load on
  a fully prescribed face, a conflicting shared displacement, a
  per-node force, an ambiguous selection or missing driving data refuses
  this solve. Zero applied work also refuses. No method fallback.
* Solve checks the complete geometry and each selected region, including
  the force and moment of each surface load. Resolve the study again
  after reopening a project. No local stress qualification is implied.

Run `cargo test --locked -p fieldcraft-engine --lib iga_native_load`
for the command regressions. They include an embedded study with two
pocket walls fixed, unequal pressures, one force shared by two outer
faces and gravity. The volume reference integrates the analytic pocket
section through the four floor rounds.

## Terminal edge treatments on native parents

Save the SolidCraft design after editing. Keep the two face names
and a point on each selected edge in the construction history. In
FieldCraft open the **design**, create the material, section, sets and
step, and select **IGA Mesh** for that step. A standalone STEP import
does not contain these operations and cannot select IGA. The optional
**Volumes IGA** command in the SolidCraft plugin lets you inspect
the companion separately. The solver always rebuilds from the actual
open design, even when a companion export exists.

The engine uses the kernel's common terminal selection. It can keep a
compact upright or floor edit or resolve the same named operation on a
temporary analysis layer. An open selection around an extrusion tries
local placement first. Other supported cases include multiple bevels
meeting at a vertex and an edge ending on a continuing support with a
declared isolated singularity. Analysis cells are never written back
to the CAD model. Unknown owners, stale witnesses, incompatible
treatments, unresolved seams and insufficient geometric proofs refuse.
The admission tests concern supported faces and incidence, not the
number or names of features in a drawing.

Run this group to include the heavier command tests for both the
history and its loaded static step.

```sh
cargo test --locked -p fieldcraft-engine --lib iga_native_ -- --include-ignored --test-threads=1
```

### What the solver uses

The normal build enables shared edge layers. The former Cargo switch
`edge-layers` is accepted for old build scripts and has no effect.
The step summary records `construction` and `volume_solver`. A temporary
layer view reports `edge_layers` and `parents`. The usual choices of
spacing and grading still apply. The model editor never changes
a FEM step into an IGA step automatically.

Native volumes use at least cubic displacement in each direction and
retain higher geometric degrees through eight where they occur.
The setting reply gives the minimum degree. After the solve, `degree`
is the maximum in use. `degree_range` and `gauss_order_range` report
the actual extrema across parents. The Results panel also shows these
ranges with the live IGA face map. Base spacing is the effective target
before local grading and knot insertion. Each active face reports its own
minimum and maximum degree over both tangents of all its selected trace
windows. Omit the direction normal to each window, even on a curved face.
The `results.iga.faces` command returns that interval as
`trace_degree_range` and the target as `spacing` in display units.
Without a region filter the reply also returns `windows`, one compact
address per active region. Join a selected face to these rows using
`regions` in the same solve. To locate its trace on a companion generated
from the same history, use the parent ID, axis, upper or lower side and
both rational parameter intervals. A seam between named faces can
subdivide an original rectangle. A region number alone is local to the
solve. Never use it to index another export. Request the region page to
see the knots and coefficients.

A high degree on one parent does
not raise the field or quadrature on its neighbours. Separately, a
parent with a certified isolated vertex zero receives at least order 12
and its direct trace neighbours at least 10. This reduces local integration
error without adding unknowns. Stress at the excluded vertex itself
remains undefined.

A closing angle of an extruded line and arc or two arcs can have a
simple determinant zero along the contact. The native solver requires
a verified exterior rail, uses two integration sectors and raises the
Gauss order to at least 16 on its parent. The summary reports
`tangent_rail` and lists the closed intervals in `singular_span_rails`.
Each entry gives a parent index and both endpoints in parent coordinates.
Several intervals can belong to one physical rail. The support and load
still come from the selected design faces.

On the rail, point queries and paths retain displacement. Stress and
von Mises return null, including both endpoints. No strip around the
contact is removed. A finite reading near a tangent does not establish
stress convergence.

The engine verifies the reconstructed solid, named regions, loads and
reactions. Select full planar, cylindrical, conical, spherical or toroidal
faces for supported native loads, including faces generated by the
finish operation. Identity precedes geometric matching. All selected
pieces must have an unambiguous complete cover. The pressure acts on
the actual patch normals. A toroidal or conical pressure resultant
uses the oriented projected area. Do not compare it with pressure
times the scalar curved area.

The command regressions exercise independent pressure resultants on a
cone and a torus, through a bore, an ending, a rib foot and meeting
bevels. Run them with the group above. A successful force and energy
check does not establish a converged peak stress. Stress at an isolated
singular vertex is undefined. A sharp edge of a fixed face can still
concentrate stress even after a nearby edge is rounded.

## CAD face to analysis map

Use the existing CAD face selector to define a support or surface load.
All native volume options build a map for those active faces when solving.
The Results panel shows the role, incident span count and control count
per face. The same summary is available under `face_map` in the step reply.
A face may own several patches or only part of one. Counts are unions
within each face. Avoid adding counts across faces since they can share
controls, spans and independent unknowns.

To inspect the stored result without solving again use
`results.iga.faces`. For example, on a solved step named Load:

```json
{"command":"results.iga.faces","params":{"step":"Load"}}
```

* Pass `face` to select one name from the returned list. With `region`
  set to one of the returned IDs, the reply includes a `trace` with
  parent ID, side, exact restricted domain in ascending tangent-axis order,
  degrees, knot vectors and shape. All indices start at zero.
* A span start s on an axis of degree p denotes the interval between knots
  s+p and s+p+1. Intersect the two tangent intervals with the domain.
  `controls` contains active parent-local indices with last axis fastest,
  rational weights, control coordinates and solution coefficients.
  A displacement coefficient generally differs from the field evaluated
  at the control point. Use a physical probe for the latter.
* `component_rows` gives the X, Y and Z reductions separately. Where these differ, `row` is null. Otherwise `row` gives pairs of vector slot and multiplier. Slots below
  `prescribed` refer to support translations in the order of the
  `support` indices in the face list. The others refer to free vectors.
  The same control can be constrained by a neighboring support. A free
  vector can enter many rows. These slots and ranges belong to this
  solution only.
* A loaded control's `area` is the integral of its rational basis on
  that restricted region. `vector_area` integrates the same basis times
  the outward unit normal. For pressure, multiply the latter by minus
  the pressure. For a prescribed total force multiply by the scalar
  weight divided by the combined area of the load set. The solver applies
  the transpose of the row transformation, including constrained reactions.
  Supports without load integrals return null weights. All areas and
  lengths in the reply use the project's display system.
* If `trace.next` is non-null, pass it as `offset` for the same face and
  region. Each page returns up to 128 spans and 128 controls. One list
  can end earlier. Reopening a project or changing a step requires
  a fresh solve. Obsolete results and mismatched face-region pairs
  are refused.

The adapter groups the selected host facets by tag and the native records
by construction owner before checking orientation, proximity, area and
moments. Facets are verification witnesses. The native parametric domains
and actual analysis knots determine the transfer. No mapping is inferred
from display nodes, a bare STEP or the mesh of another solver.

## Transverse bores on native parents

Uniform and Clamp edges choose native parents for transverse axes
and terminal edge treatments. Native volumes also lets you request
the parent solver on a sharp vertical design. Axis-aligned boxes and
parallel cylinder tools can be drawn along X, Y or Z in either direction. A single active
tool direction determines the construction frame. Suppressed tools are
ignored. Match topological seams in that frame. Evaluate geometry checks,
named face selection, supports, forces, pressure and gravity in the original
world frame. Through and blind walls still require complete matching regions.
Mesh-only and history-free geometry stay ineligible.

With two signed Cartesian directions the native route can also join two
subhistories on a clear plane through rectangular stock. The solids keep
the original feature IDs. The stock boundary on the internal plane is
removed, and every new interface is checked in exact arithmetic. Select
whole faces as usual. A split through a native trace needs a verified
parameter window on every affected parent.
The stock can include a local box extension on either side.

For crossing and oblique cuts use **IGA** on an editable design. Select the face remaining after both cuts. Use its
usual geometry set for a pressure or support. The native solver shares
displacement traces across internal interfaces. The solve summary exposes
`construction` and `face_map`. Use `results.iga.faces` with the step, face
and one of its listed region indices to inspect the analysis controls.

* For a perpendicular pair in a box, the kernel first uses the exact
  equal-radius through construction when applicable. Synchronized profile
  sections also support two blind cuts whose floors meet. The two
  remaining bottoms retain independent feature identities. A blind end
  wholly inside a through void has no loadable bottom.
* Compatible rectangular margins of the original stock and complete
  circular openings can carry terminal rounds or bevels. Independent
  selections may have different offsets and operations. Each generated
  face keeps the owning operation. A contact needs a full free strip,
  verified traces, positive depth and a resolved selection. An end
  swallowed by a crossing is never extended into a fictitious face.
* One inclined through drill can cut two opposite stock faces
  (`oblique_drill`). Two through drills can enter different pairs of
  opposite faces (`oblique_pair`). Their axes need not intersect or be
  perpendicular. The complete openings and the internal section grid
  must fit the stock. Both ends of each tool must clear the material.
* Side breakouts, tilted blind tools, unresolved tangencies, finishes
  cutting through a crossing, incomplete coverage and arbitrary spline
  histories remain unsupported. Any reported `profile_bound_mm` concerns
  the generating profiles. It does not bound motion of an intersection
  curve or local stress error.

### Rounded sketch profiles and the host check

The paired kernel can reconcile two incident sketch endpoints whose
radii differ by at most one millionth of the smaller radius. Both indexed
endpoints stay fixed. The kernel also bounds the complete circular sweep.
The IGA step summary and the native Hex20 command return any nonempty
`profile_bound_mm` and a warning. A bound on the profile is separate from
the host comparison and from discretization error.

A rotated arc can have its coordinate extremum between the original
sampling stations. When the sampled bounds disagree, the adapter extracts
the exposed parts of the spline faces, subdivides their positive-weight
Bézier controls and adds six extreme surface witnesses. It retains all
original witnesses, the same chord tolerance, the volume checks and the
individual distance checks against host triangles. A control hull is used
only to guide the search. An exhausted refinement budget is a refusal.
This is a numerical host consistency check.

### Changes in height at a tangent edge

The paired standard build uses the same construction as the SolidCraft
**Volumes IGA** command. No extra build switch or setup is necessary.
Open the editable design, select faces by name and choose **Native
volumes · uniform**, or open the saved IGA study and run **Solve**.
Selected sketch tangencies can determine the initial layout. The
kernel verifies the named curves, their finite contacts and the active
material. It can also recover an exposed wall after an ordinary layout
refusal. The placement is settled before verifying the study. A
failed seam, geometry check, face selection or analysis cannot trigger
a second attempt. The original switches remain accepted for old build
scripts. The Hex20 and STEP input contracts are unchanged.

For `construction = column_transition`, read the warning before
interpreting the result. The contact count and squared bound now refer
to movements of section endpoints. They do not measure error in stress.
The summary lists `sketch_contacts` for witnessed constraints. A pair
of selected curve names refers to a sketch joint. A line and guide
refer to a material circle verified against that sketch. Keep selecting
the original design faces for loads and supports.

An interior contact can have a nonempty `radius_bound_mm` while
`displaced_contacts` is zero. In that case the analysis copy changes
the radius of one complete circular support with fixed centre and
line endpoints. The separate `profile_bound_mm` is the maximum across
profile corrections. A bounded contact still requires agreement with
the saved body before solving.

The separate `guide_supports` record measures the rebuilt part.
A construction circle may move when SolidCraft solves the sketch,
while the additive feature keeps its original radius and centre.
Each `line` and `guide` keeps the source operation names in
`sketch_contacts`. The two `*_origin` fields of the support record
identify the material sources. SolidCraft history resolves all their
current `line_faces` and `cylinder_faces`, even when the kernel kept a
coplanar predecessor as an alias or split a side. These names do not
change which faces a load or a support acts on.

For `measured`, the interval `clearance_mm` gives the minimum and maximum
signed distance from the cylinder axis to each underlying plane minus
the radius. Positive means a gap, negative means the plane intersects
the cylinder. These are floating-point measurements of the infinite
supports. They cannot establish where two trimmed faces meet.
`line_error_mm` measures the larger endpoint distance to the material
plane. `cylinder_error_mm` adds radial and centre differences. If
either exceeds `limit_mm` from the kernel the solve returns an error.
This is a local verification against the analysis construction.
`radius_bound_mm` separately covers the change from the written
timeline. Neither value bounds the error in a stress reading.

An absent or ambiguous material identity, a virtual edit or missing
analytic geometry leaves the record unresolved, with a warning and no
distance. The usual host volume, bounds, surface and selection checks
remain in force. The guided replay below requires measured supports for
all its line and circle guides.

A rational tangency can need no movement and still have isolated
singular vertices. Inspect `singular_span_vertices` and the range of
integration orders. The solver cannot return stress at those vertices.
Check both directions of material agreement independently, including
the recorded endpoint changes. Matching the host volume, bounds and
sampled surface alone cannot prove containment or injectivity.

These tests check named annular pressure surfaces, resultant loads and
reactions. They do not establish local stress accuracy. A saved study
retains its design and settings. Reopening it and running Solve needs
a compatible build. The study has no separate route selector.
See the [kernel construction and independent checks](https://github.com/jeffwitz/SolidCraftTrivariate/blob/73dc33b5e50dbddfc5011b1ff2e44b3f154859b5/docs/capabilities/solidcraft-column-timeline.md).

### Guided studies

Use the paired sketch folders containing the editable design, study
definition and independent geometry measurements. Recreate each study
from its SolidCraft design, then repeat with the saved study.

~~~sh
python3 scripts/check-sketch-guides.py /path/to/fieldcraft-cli /path/to/sketches --both
~~~

The default rebuilds from the drawing. Use `--saved` for the embedded
study only. With `--both` the two sets of reported values must also
agree exactly on the same runner. Both modes verify the embedded
drawing byte for byte and run Solve without the external file. They
check selected face areas, reactions, material volume, degree,
displacement, energy, sketch relations and the profile bound.
Only uniform compression on straight sections has an analytical
energy check. Use `--keep NEW_FOLDER` for the studies
and solve summaries.

For revisions of one design, add `--update-study /path/to/initial.fc`.
On a separate copy of the input study the script calls `geometry.open`
with `model=keep` and embeds the changed drawing. The journal must
contain exactly the previous study and this one command. It then
opens the revised study without either input in the run directory.
All readings including the selected areas and resulting force must
agree with a fresh calculation of the revised design. This check is
independent of how the original study was set up.

To regenerate the guide controls, run the paired kernel's
`tests/regressions/plane_partition/contact_guides.py` with its native
history executable, plugin component and a new output directory.
Use the same directory as `$GUEST` below. Build the small OCCT helper
from that kernel and use an empty location for the study set. The
example assumes OCCT 7.6 development headers in the Debian location.

~~~sh
WORK=$(mktemp -d)
export WORK
(cd "$KERNEL/benchmarks/fem-reference-parts" && python3 -B - <<'PY'
from build_tools import occt
from pathlib import Path
import os
occt("c++", "/usr/include/opencascade", Path(os.environ["WORK"]) / "material")
PY
)
python3 scripts/check-sketch-guides.py "$CLI" "$WORK/studies" \
  --from-guest "$GUEST" --material "$WORK/material" --both
~~~

The preparation uses `geometry.export.step` before assigning any sets.
OCCT inventories the original named surfaces and their areas. The
fixture class consists of one vertical body with horizontal faces
on both extreme planes. The test selects all such faces by height and
rejects mixed names. It loads the kernel's receipt separately to test
transfer of sketch identities and bounds. That part checks agreement
with the kernel and uses no independent geometry oracle.

### Tangent sketch replay

Use the paired kernel's `tests/regressions/plane_partition/contact_profiles.py`
to generate nine subdirectories with editable SolidCraft designs. Run

~~~sh
python3 scripts/check-tangent-iga.py /path/to/fieldcraft-cli /path/to/drawings
~~~

Each run opens a design, selects its end faces, saves an embedded study
and reopens it before solving. For a directory of saved studies use
`--saved`. The latter requires `SHAPE_ANGLE/SHAPE_ANGLE.fc` and also
compares embedded drawing bytes if a sibling `.sc` is present.

The test checks the work and resultant of unit compression with zero
Poisson ratio. Five displacement probes along the entire first contact
must agree with the affine field. Five stress and von Mises readings must
remain unavailable there. Four interior probes check that the exclusion
does not extend to an adjacent strip. This is a command-path regression.
It does not qualify stress for other loading or geometry.

### Bounded line and circle intersections

The native parent solver and the Hex20 command also report
`displaced_contacts` and `contact_bound_mm2`. The latter is the exact
rational upper bound on the largest squared contact displacement in
square millimetres. It is absent or null when no contact moved.
The movement warning applies to surviving boundaries. Erased construction
intersections need no displacement record. To obtain a length take
the square root of the rational value. Do not combine this with the
sketch radius bound by taking their maximum.

The strict column solver and SolidCraft snapshot keep their own refusals.
FieldCraft still verifies the active body against the design and resolves
the selected faces before solving. Loading a bare STEP gives no native
construction history.

On native steps the automatic chord for B-rep verification takes the
smallest cylinder, sphere or minor torus radius into account even at
coarse knot spacing. A user-specified chord still takes precedence.
During a check followed by a solve the engine can reuse the same
verification surface for the identical in-memory design and chord.
Even a one-unit change in the last place of the chord forces a rebuild.
Changing the design, including a split or rename, invalidates the key.
There is one such surface across session snapshots. The selected sets,
loads, constraints, body agreement checks and solve are computed anew.
The mesh surface hierarchy filters the triangles whose closed bounding
boxes can meet each native witness. The same distance test and all
witnesses are retained. Area, vector area and
centroid checks remain mandatory. If these checks fail, inspect the
named fragment and the reported native and faceted measures before
changing the study.

Run `cargo test --locked -p fieldcraft-engine --lib -- --ignored iga_native_crossing_ iga_native_oblique_`
to exercise the engine on the feature commands. The tests use separate
volume integrals and reaction balance. In the two-bottom test, independent
areas predict the two reaction components. The wall tests inspect actual
control traces. The analysis copy may replace backing prisms by section
fans. Original CAD identities are kept.

The original column
solver and the Hex20 generator still require their existing vertical frame.
To exercise a stored native step with the bore clamped, run

```sh
cargo test --locked -p fieldcraft-engine --lib iga_native_cross_drill_with_world_loads -- --ignored
```

## Which geometry enables IGA?

A standalone B-rep supplies selectable CAD faces for the FEM and grid
workflows. It supplies no trivariate parameterization. Opening STEP or
IGES wraps the imported boundary in a timeline. An Import operation
still supplies no construction recipe, including inside a saved project.

The editor omits the IGA choice and explains why. The Mesh and Solve
commands, step creation and step edits enforce the same source restriction.
Replacing the source of a stored IGA step blocks Solve until the user
restores a constructive source or explicitly selects another method.
No automatic change of solver or loss of face sets.

One rebuilt SolidCraft body with active sketch, box, cylinder and
extrusion operations can be a candidate. This quick source check
precedes volume construction. The solve still has to build and verify
the trivariate body against its B-rep and resolve the selected faces.

## From the window

1. Open a single-body SolidCraft design with its construction history.
   Define a solid section with one linear isotropic material.
2. Select **Faces** on the design, create named sets and use the standard
   loads and boundary conditions on them. Keep the same sets, material,
   solid section and active conditions when changing the analysis method.
3. Create a static step. **Mesh → IGA** selects IGA with minimum degree three.
   Each direction retains any higher native degree through eight. Edit knot
   spacing in the display length unit. Blank starts at the diagonal divided
   by 24. For native volumes the solver estimates the matrix size from
   overlapping spline supports. Automatic sizing doubles this spacing
   while the estimate reaches the sparse block budget and a base grid
   can be coarsened. The result reports the actual spacing and warns if
   it changed. Prescribed spacing is never coarsened. A grid with too
   many independent interior pairs is refused before the solve.
   After enforcing inter-volume continuity and prescribed displacements,
   the solver also checks the actual matrix pattern before integration.
   If a budget message reports too many stiffness blocks, try a larger
   spacing or reduce the grading. Changing one spacing can alter several
   neighbouring grids, so counts may vary non-monotonically. This check
   does not predict the memory needed for factorisation.
   Verify convergence even if the automatic size fits.
   **Uniform** works with any supported load. **At loaded steps**
   grades towards an inner corner below a loaded upper level. The same
   settings are in **Steps → Edit → Static solver**. On a multi-step
   model select the step explicitly. The saved method controls Solve.
4. Save to a **new** .fc file. Use **Solve**. For a one-off run use
   **Solve Static IGA** from the command search.
   The one-off command does not change the stored method.
5. Inspect displacement, probe the sampled surface and export support
   reactions. The display triangles are a sampling surface. Sharp
   re-entrant stress peaks are unqualified. Recompute after changing
   the design, loads or method, and after reopening a project.

### Sending updates from SolidCraft

Start the paired launcher from the kernel's
[design handoff](https://github.com/jeffwitz/SolidCraftTrivariate/blob/73dc33b5e50dbddfc5011b1ff2e44b3f154859b5/docs/capabilities/fieldcraft-handoff.md).
In **Model** choose **FieldCraft** to open the first study. Define its
conditions in FieldCraft using the normal face sets. After editing a
dimension in SolidCraft, send the design again. The same window opens
the revised design with the standard `geometry.open` keep policy. The
previous solution becomes unavailable. Review stale sets, check the
model and press **Solve**. **Open a new study** opens a different window
and moves the link there. An unrelated project or a closed study is
never selected automatically. **Volumes IGA** in SolidCraft only
exports the local volume companion.

The launcher alone supplies `--solidcraft-session` and an inherited
input stream to the paired child. An update names a generated folder
under that private session, never a command or an arbitrary path. The
desktop waits for jobs and prompts to finish and checks the active
document before opening the fixed design file. This path requires no
control port. It rebuilds and verifies the design on the receiving side.
It cannot verify an unsaved remote boundary independently of that replay.

### Automation

For an existing step named Load in a millimetre project, these commands
choose the same settings as the step editor and run the stored method.

```json
[
  {"command":"mesh.iga","params":{"step":"Load","spacing":4,"resolve":"steps"}},
  {"command":"model.check","params":{}},
  {"command":"solve.run","params":{}}
]
```

Other methods are `{"type":"mesh"}` and
`{"type":"grid","cell_size":2,"degree":2}`. Old files default to mesh.
The stock reader may reject files with new method fields. The method is
saved with the model. The sampled solution lives in the current session.

### What the step uses

| Model data | Cubic IGA |
| --- | --- |
| Geometry | One regular vertical column body from SolidCraft history. Whole horizontal or vertical planar faces and cylinders parallel to Z. |
| Material | One solid section, isotropic linear elasticity. Gravity requires positive mass density. Additional nonlinear material curves have no effect in a linear solve and trigger a warning. |
| Restraints | Fixed, prescribed global translation components including nonzero values, symmetry and frictionless supports on axis-normal planes. |
| Loads | Inward pressure, uniform vector traction, total force spread over each selection's native area, uniform gravity. Multiple active loads superpose. |
| Resolution | Cubic spline spans inside the existing volumes. Shared displacement traces. Mesh seeds, facet chord tolerance and deformation display scale do not prescribe IGA spacing. |
| Results | Displacement, stress, probes, deformation, reactions by face and CSV. Shared constrained components are assigned once. Display facets sample the field. |

**Check Model** resolves active model data and face sets on IGA-only
studies without requiring FEM elements. The stage checklist is lighter.
Solve checks history reconstruction, lineage, face area, oriented area,
centroid, host volume, bounds, sampled boundary distances and restraint.
A successful setup check cannot certify these. Mixed studies retain FEM
diagnostics. The solve summary includes volumes, tensor knot spans and
unknowns. A graphical knot grid and free local sizing are still open.

There is no automatic conversion of an orphan mesh, STEP alone, nodes,
rotations, arbitrary oblique symmetry, partial face selections, contact,
nonlinear steps or several materials. No solver fallback. A re-entrant
edge stress peak is not qualified. The stock application is unchanged.

### When a cut extends an existing planar face

A single face can be longer than the feature that supplied its name.
If the initial selection covers only part of its area, FieldCraft can
follow an exact edge of the native shell to a planar neighbour with
the same outward direction and construction role. It starts with the
feature named by SolidCraft. Every additional region must fit the
selected trim and the union must pass the area, orientation and first
moment checks. A second selection cannot consume that region again.
The pressure integral and the displacement constraint use this same
list. In the result panel, check the area of the whole named face.

Disconnected pieces that happen to lie in the same plane do not gain
ownership. A missing seed, an uncertain continuation or an unsupported
curved union can still require a new selection.

A cylindrical wall near a tiny piece of a blind end can be closer
than the display tolerance. Each native witness has to agree with the
analytic normal of the requested plane, cylinder, cone, sphere or torus.
The oriented triangles still determine which side contains material.
An undefined normal, a duplicate owner or a failed integral check refuses
the selection.

### Maximum displacement on the exterior

With parent volumes, the IGA face map shows the greatest displacement
magnitude found on the exterior spline faces and the location of that
point in the selected display units. The colour scale and node markers
still describe samples used to draw the model. The number in the face
map can exceed the colour scale when the maximum lies between samples.

In the step summary, `max_displacement.method` is `native_exterior`.
Use `at` to probe the point. The result also includes the displacement
vector, parent, region, local parameters, numerical upper estimate,
relative search gap and completion flag. The face is null if its host
identity cannot be verified. For a limited search the panel shows the
gap, and the reported value is an evaluated point. The gap says how far
the search got on the current solution. Assess physical convergence by
refining the analysis. `sampled_max_displacement` preserves the old plot
measurement. Column studies use their original sampled maximum.

Stress is still sampled. At an isolated singular vertex a displacement
can be defined even when a stress probe has no value. A high stress near a
sharp edge or the boundary of a clamp calls for probes at fixed physical
distances and a refinement study.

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

### Reading across an interface

A path and its reverse visit the same physical stations, in opposite
order. The common path utility removes consecutive duplicate vertices,
orders the walk before accumulating lengths and mirrors retraced paths.
Distances still start at the supplied first point. Constant coordinates
and the two given endpoints are preserved. No new geometric tolerance
is involved.

An IGA path queries the native solution in the reference solid. Where
displacement traces meet continuously their gradients can differ. A
stress at that location comes from one inverse address. Reversing the
path must not switch sides because of rounding in the station positions.
To inspect the jump itself, evaluate at two distinct positions just
inside the two neighbouring volumes. A singular vertex or a gap can
still have no stress reading. The station rule leaves the displacement
basis, assembly, support constraints and actual jump unchanged.

### Boundary readings

The display samples the tessellated design with its own chord envelope.
For each result sample, divide the effective base spacing by the
largest displacement degree at its actual parent address. The smaller
target at an edge's endpoints drives its display subdivision. A high
degree on a distant parent cannot change that local target. Conforming
splits can still affect neighbours. Extra splits respond to stress
contrast. These operations only sample the solved field.
`surface_readings.refinement_limit` is null when that process completed.
Otherwise it reports the cap on added refinement, in total points or
rounds. A pre-existing design triangulation above the point cap is
retained. A cap applies to the picture and does not change quadrature,
the solution or the displacement search in the native basis.

The IGA legend gives locations on that undeformed surface in the current
display units. Click a maximum or minimum to open its surface sample.
Amplifying displacement moves the marker and leaves the reference
coordinates unchanged. The internal label still identifies the row
for export. It has no meaning as a spline knot or a control point.
When an inverse step hits a span limit, the solver can retry on
the limiting face or edge in physical space. It checks the recovered
point against the rational volume using the same allowed distance.
Point requests and native paths use the tighter physical query envelope.
A point just inside a hole can have no result even where a display
triangle runs across it. The reply reports `surface_readings` with
`with_stress`, `displacement_only` and `unresolved` counts. Their sum
is `samples`. An inverse miss leaves the sample blank and raises a warning.
At a declared isolated zero, displacement has a value but stress and
von Mises are undefined. The probe explicitly marks the stress as
undefined. A missing displacement instead gives an unavailable
result. The same rule applies to point requests and
paths through that location. The face map keeps its native parameter
windows regardless of the diagnostic triangles.

When the Inspector shares a side column with Results, initial heights
leave room for the reply or properties. Controls and the complete IGA
face list scroll. Separate panels and the user's dragged split keep
their existing behaviour.


## Certified planar section route

For an admitted vertical planar SolidCraft history with no terminal floor edit, the native IGA command first tries the certified section-layout builder. The solve reply reports `construction: "section_layout"` and the certified `profile_bound_mm`. Histories outside that admission, and histories with a terminal floor edit, continue through the existing construction route. If a planar history is admitted by the reader but its section build fails, the existing route is explicit in the reply as `section_layout_fallback`.

Select supports and surface loads through the usual named CAD face sets. The selected host face remains the identity. Source-curve lineage narrows candidate IGA regions for generated side faces, then the adapter verifies the candidates against the selected face's support, oriented surface facets, area, vector area and first moment. Caps and regions without complete source lineage are resolved against all native patches using the same checks. A host face can map to multiple IGA regions; the live `face_map` lists those region IDs. Pressures use the verified native patches and displacement or force constraints use their mapped traces. The adapter does not invent a face identity from proximity or area.

The route requires the open SolidCraft design history. A STEP-only B-rep import remains ineligible for native IGA.

The command regression runs the certified build with an end-face clamp, a pressure on a cap and a total force on a side face, then checks the reported route and all three face-to-region mappings:

```sh
cargo test --locked -p fieldcraft-engine --lib iga_section_layout_maps_selected_brep_faces_to_native_regions
```
