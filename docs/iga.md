# Static analysis on spline volumes

Experimental fork of FieldCraft 0.11.0 at e0652cf. The supplied FieldCraft
prototype is adapted in this branch. The column solver stays in
[SolidCraftTrivariate](https://github.com/jeffwitz/SolidCraftTrivariate/tree/5dca24899f7777623efaddef819b933692ffe181/tools/column-elasticity).

## Build in a fresh directory

Use the usual FieldCraft prerequisites. The helper fetches the pinned solver
as a sibling of the checkout and refuses a different existing revision.

```sh
git clone --branch review/iga-source --single-branch https://github.com/jeffwitz/fieldcraft.git
cd fieldcraft
./scripts/build-iga.sh --release
./target/release/fieldcraft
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
