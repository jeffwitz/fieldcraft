# Static analysis on spline volumes

Experimental fork of FieldCraft 0.11.0 at e0652cf. The supplied FieldCraft
prototype is adapted in this branch. The column solver stays in
[SolidCraftTrivariate](https://github.com/jeffwitz/SolidCraftTrivariate/tree/474be081ea428eb8c1e5b9d030f7e6286afbc0a7/tools/column-elasticity).

## Build in a fresh directory

Use the usual FieldCraft prerequisites. The helper fetches the pinned solver
as a sibling of the checkout and refuses a different existing revision.

```sh
git clone --branch review/iga-integration --single-branch https://github.com/jeffwitz/fieldcraft.git
cd fieldcraft
./scripts/build-iga.sh --release
./target/release/fieldcraft
```

## From the window

1. Open a single-body SolidCraft design with its construction history.
   Define a solid section with one linear isotropic material.
2. Select whole horizontal faces. Fix one set and apply pressure,
   uniform traction or a total force to another.
3. Create a static step. Activate the support and load. In **Static solver**
   choose **IGA · spline volumes**, set the knot spacing in the project's
   length unit and choose the grading. **At loaded steps** targets one
   loaded upper level. Use **Uniform** otherwise.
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
  {"command":"model.step.edit","params":{"name":"Load","method":{"type":"iga","spacing":4,"resolve":"steps"}}},
  {"command":"solve.run","params":{}}
]
```

Other methods are `{"type":"mesh"}` and
`{"type":"grid","cell_size":2,"degree":2}`. Old files default to mesh.
The stock reader may reject files with new method fields. The method is
saved with the model. The sampled solution lives in the current session.

### Limits

One vertical column body from the native history, full clamps, whole
horizontal face sets, no displaced contacts or bonds. The adapter checks
feature identity, areas and first moments along with model volume, bounds
and sampled boundary distances. It integrates total forces on the loaded
native caps. Pressure acts inward. No gravity, lateral or cylindrical
supports, symmetry, or nonlinear analysis in this method. No automatic
fallback to another solver.
