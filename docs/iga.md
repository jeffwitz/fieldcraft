# Static analysis on spline volumes

Experimental fork of FieldCraft 0.11.0 at e0652cf. The IGA adapter lives in the personal fork. The spline solver stays in
[SolidCraftTrivariate](https://github.com/jeffwitz/SolidCraftTrivariate/tree/33484249a2ba1bb7c60f5011388760b5b35ea912/tools/column-elasticity).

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

Choose **Native volumes · uniform**, **Native volumes · clamp edges** or **Native volumes · clamp edges and shoulders**
(`native_uniform`, `native_clamps`, `native_edges`). The last option adds knots
at shoulders where an interface ends within a continuing face. Automatic cuts
inside one prescribed Cartesian plane do not require edge grading. Supported terminal edge finishes
also select the parent solver with `uniform` or `clamps`. Check
`volume_solver` in the reply for `parents`. The table below describes the
original column solver on sharp designs.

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

Keep both named faces and the point on the edge in SolidCraft history.
The native adapter can replay a whole straight stock edge, vertical
profile corners followed by a floor finish, and a single finish along
connected coplanar floors or at the foot of a cylindrical boss. Other
recesses must clear the band. The named support and active wall must
match the same connected chain. Changing a name, losing the witness
or adding an unsupported crossing can invalidate the construction.

Run this group to include the heavier command tests for both the
history and its loaded static step.

```sh
cargo test --locked -p fieldcraft-engine --lib iga_native_ -- --include-ignored --test-threads=1
```

### Optional review build for shared edge layers

Build with `./scripts/build-iga.sh --release --features fieldcraft-engine/edge-layers`.
This Cargo feature is off by default. It replaces only terminal finish replay
in the native analysis adapter. It does not change the stored CAD, IGA grading
choices, or sharp models. Use the same named sets and `solve.run`. Check for
`construction = edge_layers` and `volume_solver = parents` in the summary.
An unsupported history in this review build returns an error without silently
switching to an older builder.

The kernel restores the sharp body in world space, resolves both incident
feature names and the point on each crease, and prepares temporary parents.
The review budget is 4096 cells. The supported histories use boxes and
cylinders and orthogonal finish profiles. Unsupported runouts and triple
bevels refuse. The exact trace and local orientation checks do not prove
global coverage on arbitrary designs. The adapter still compares the
active host geometry and verifies the selected faces, loads and reactions.
Partial host selections must have a matching complete region cover.
This is an experimental route for review, without stress qualification.

The following test replays the original CAD operations, sets a named
support and pressure, solves and verifies volume, reaction and energy.
It includes successive vertical and floor rounds and a chamfered bore.

```sh
cargo test --locked -p fieldcraft-engine --lib --features edge-layers \
  iga_native_named_stock_and_pocket_finishes -- --ignored --nocapture --test-threads=1
```

For the shared-layer build, a 30 mm native uniform setting, a fixed
negative X stock face and 0.25 MPa on the positive Y stock face gave
the following command checks. Each integrated volume agreed with the
analytic section integral within 0.0001 mm³ and the Y reaction was
200 N within 0.00001 N. These coarse checks do not establish convergence.

| Operation | Free unknowns | Volume in mm³ |
|---|---:|---:|
| Whole straight fillet | 1080 | 39982.831853 |
| Vertical pocket rounds | 4497 | 35282.407105 |
| Vertical rounds followed by a floor round | 7812 | 35306.384414 |
| Bore chamfer | 4143 | 37963.200763 |

With the same feature the existing `iga_native_connected_cap_finishes`
command test also passed for a cylindrical boss foot, two different
pocket depths, and an L pocket. The default build passed the three
original fillet cases separately. All these checks use the engine
directly. The graphical front end has not been exercised for this build.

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

Use a native option above. Axis-aligned boxes and parallel cylinder
tools can be drawn along X, Y or Z in either direction. A single active
tool direction determines the construction frame. Suppressed tools are
ignored. Match topological seams in that frame. Evaluate geometry checks,
named face selection, supports, forces, pressure and gravity in the original
world frame. Through and blind walls still require complete matching regions.
Mesh-only and history-free geometry stay ineligible.

With two signed Cartesian directions the native route can also join two
subhistories on a clear plane through rectangular stock. The solids keep
the original feature IDs. The stock boundary on the internal plane is
removed, and every new interface is checked in exact arithmetic. Select
whole faces as usual. A split face that cuts through a native trace refuses.
The stock can include a local box extension on either side.

For crossing and oblique cuts use **IGA → Native volumes** on an
editable design. Select the face remaining after both cuts. Use its
usual geometry set for a pressure or support. The native solver shares
displacement traces across internal interfaces. The solve summary exposes
`construction` and `face_map`. Use `results.iga.faces` with the step, face
and one of its listed region indices to inspect the analysis controls.

* For a perpendicular pair in a box, the kernel first uses the exact
  equal-radius through construction when applicable. Synchronized profile
  sections also support two blind cuts whose floors meet. The two
  remaining bottoms retain independent feature identities. With a single
  blind cutter the floor must still reach beyond the through drill.
* One inclined through drill can cut two opposite stock faces
  (`oblique_drill`). Two through drills can enter different pairs of
  opposite faces (`oblique_pair`). Their axes need not intersect or be
  perpendicular. The complete openings and the internal section grid
  must fit the stock. Both ends of each tool must clear the material.
* Side breakouts, tilted blind tools, unresolved tangencies, transverse
  finishes, incomplete face coverage and arbitrary attached spline
  histories remain unsupported. Any reported `profile_bound_mm` concerns
  the generating profiles. It does not bound motion of an intersection
  curve or local stress error.

On native steps the automatic chord for B-rep verification takes the
smallest cylinder radius into account even at coarse knot spacing. A
user-specified chord still takes precedence. Area, vector area and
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
3. Create a static step. **Mesh → IGA** selects cubic IGA and edits knot
   spacing in the display length unit. Blank uses the diagonal divided by
   24. **Uniform** works with any supported load. **At loaded steps**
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
