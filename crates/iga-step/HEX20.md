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
