# Capability · Trivariate Hex20

On the isolated fork, open one constructive vertical-column design and use
Mesh → Trivariate Hex20. Enter a target length in the model's length units.
Use a mesh static step for Solve. Geometry sets remain in the model.
The independent method does not consume edge seeds. Imported B-rep alone
cannot supply the required parent maps.

The optional command mesh.hex.native propagates exact oriented windows,
then moves shared quadratic planar lattice points on the disposable mesh.
It keeps lateral boundaries fixed. Four updates of mean strip length
alternate with minimization of the squared symmetric Dirichlet energy.
Subdivision counts use the moved charts. Every candidate must pass the
FieldCraft full-element determinant check, interior face count, boundary
ownership and shared midside checks. Try at most four halvings after a
failed full move. Retain the native grid if neither minimum scaled Jacobian
nor maximum edge ratio improves. Refuse an unverified mesh atomically.
A size is a target. Budget limits, unsupported orientations, ambiguous
feature lineage or a failed host check can refuse a mesh. The numerical
mesh is an approximation of the native rational design.

The 19 public vertical histories at 6 mm gave 20,434 accepted elements.
Three retained their native mesh. Four elements of the blind obround slot
had scaled Jacobian below 0.2. See native-hex.csv. Reproduce with
cargo run -p fieldcraft-iga-step --example native_hex -- HISTORIES
where HISTORIES are the 19 exports in the sibling closed_arc_columns corpus
excluding the two transverse controls. This uses the FieldCraft quality
library directly. The desktop integration check covers one plate only.

On the counterbored plate, clamp F1:-z and apply 1 MPa on F3:bottom.
Use isotropic steel, 210,000 MPa and Poisson ratio 0.3. The same geometry
sets, material, step and Solve action were used for both meshes. Half the
assembled load work is strain energy for this particular linear model.

| Mesh | Elements | Free equations | Energy (N mm) | Nodal peak (mm) |
|---|---:|---:|---:|---:|
| Tet10, 3 mm | 14,023 | 62,304 | 0.00034412672 | 0.00001810816 |
| Hex20, 6 mm | 1,477 | 19,128 | 0.00032639352 | 0.00001777318 |

This exercise checks the application workflow. No convergence or local
stress claim. Design, displacement trace space and IGA defaults stay intact.

## Host face correction

The element-only check above missed seven failures in mesh.hex.native
at 6 mm and six at 3 mm. Transfer vertical edges shared by distinct
host tags of the same operation to analysis windows before closure.
Use the parent of the declared exterior region, numerical inversion
on each lateral span and a dyadic station for an interior event.
Verify all eight nodes, orientation and closest face at the Quad8
centre. Refuse missing coverage, ambiguous ownership or invalid elements.
Cubic analysis splits selected walls at the same stations, including
a partial selection. Two fixed pieces share the endpoint displacement.

Reproduce with `cargo run -p fieldcraft-engine --example check -- all HISTORY`
on each vertical export. Use `pick HISTORY FACES LOAD` with these arguments
for the uniform and clamp-graded checks. Quote the face names in the shell.

| History | Fixed faces | Pressure |
|---|---|---|
| blind_obround_slot | F4:side#[F2:+y],F4:side#[F2:-y] | F1:+x |
| blind_obround_slot | F4:side#[F2:-y] | F1:+x |
| rounded_plate_center_hole | F6:side#[F1:+x] | F1:+z |
| rounded_pocket_blind | F7:side#[F3:+y],F7:side#[F2:+x] | F1:+z |

All 38 mesh commands and eight IGA solves passed. The old CSV describes
only unpartitioned input. The command now generates 20,816 and 129,168
elements respectively. 10 and 62 slot elements have a scaled Jacobian
below 0.2. These are integration checks, not convergence measurements.

## Edge grading

In the Trivariate Hex20 dialog use Uniform (the default), Clamp edges,
Re-entrant edges or Clamps and re-entrant edges. Choose a static step
for the clamp modes and use fully restrained geometry faces. One to
three edge levels quarter the adjacent interval recursively. Choose
the mesh method on the step for a Hex20 solve. An IGA step still uses
its own knot settings. Imported B-rep does not enable these native modes.

Detect changes in restraint across an exterior edge, and concavity
from the two incident design tangents and outward normals. Mark each
transverse strip at the appropriate end and propagate using directed
corner pairs, including reversed parameterisations. This keeps both
corners and midsides conforming. A division may cross many blocks and
increase the aspect ratio. Inspect mesh quality after grading. The
existing budget, ownership, orientation and element checks still apply.
No change to the CAD solid or geometric tolerance. A failed operation
leaves the previous mesh intact.

The command data in [command-hex.csv](command-hex.csv) include host
face resolution. Run the command example above on the 19 vertical
exports. Use the same model with a fixed base, unit pressure on the
shoulder, and a single inside edge level for the plate check.

```sh
cargo run -p fieldcraft-engine --example check -- grade "$HISTORY" F1:-z F3:bottom 6 reentrant 1 solve
cargo test -p fieldcraft-engine --lib native_hex
cargo test -p fieldcraft-iga-step --lib reverse_graded_strip
```

The plate check gave 3,744 elements, 47,736 free equations and
0.000347907145 N mm. The automated SolidCraft to FieldCraft desktop
check used both kinds of edges on the slot at 6 mm with one level.
It gave 4,812 elements, 71,646 free equations and 0.385896798 N mm.
All elements passed validity checks. Twenty elements fell below 0.2
scaled Jacobian. These checks cover operation of the commands only.

A saved Hex20 project can include results. Grid and IGA fields remain
session data in the existing file format. Run Solve again after opening
these studies. Saving now reports which results the file can keep.
