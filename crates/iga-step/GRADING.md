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
