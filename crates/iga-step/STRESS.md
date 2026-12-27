# Stress inspection

For a live static IGA solution, use Results → Path and enter points in
the undeformed design. The engine retains the displacement field in
memory until the solution is released. It evaluates displacement and
Cauchy stress at each station directly from the spline solution.
`results.path` labels this mode `native_iga`. Null stations break the
line. There is no element number or FEM natural coordinate. Re-solve
after opening a document that only retains sampled results.
A surface click picks the displayed triangle. Use explicit coordinates
inside the material when comparing methods near a curved boundary.
A stress sample at a patch interface uses the evaluator's side.
Probe on both sides when checking a jump.

The display uses extra field evaluations where edge stresses differ
strongly, subject to the existing sampling budget. This does not refine
the analysis space. Every peak is a maximum over the sampled field.
A nodal FEM maximum and an IGA surface maximum can represent different
stations and different recoveries of stress.

The Von Mises panel retains the raw peak. **99% area** sets a colour
limit using the reference triangles and linear interpolation of their
scalar values. It includes a triangle in proportion to its area, even
in a locally refined region. Values above the limit share one colour.
**Full** resets the range. Neither action modifies the tensor, reported
extrema, path values or solver. This percentile is a display control
only. Never use it to qualify a component.

Keep the load and restraint sets explicit. Compare fixed spatial paths,
energy, displacement and reaction balance as the discretisation changes.
Concentrations may remain at the end of a support after rounding a corner.
Moving the support makes a separate study. A conventional design with
an unsupported finish remains eligible for standard FEM only.
