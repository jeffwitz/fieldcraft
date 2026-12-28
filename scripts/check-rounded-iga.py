"""Replay public embedded studies using the normal stored-step command.

Usage: python3 check-rounded-iga.py PATH_TO_FIELDCRAFT_CLI STUDY_DIRECTORY
The directory contains slot.fc, pocket.fc and half.fc. --saved checks
existing JSON replies instead of rerunning the solver. Use --junctions for
the sharp, mixedloop, pairseq, sequence and opposite studies.
"""
import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile
import zipfile


CASES = {
    "slot": ("F3:side", 24),
    "pocket": ("F3:-y", 28),
    "half": ("F4:side#[F2:+y]", 24),
    "sharp": ("F3:side", 24),
    "pairseq": ("F1:-x", 5),
    "mixedloop": ("F1:-x", 8),
    "sequence": ("F1:-x", 40),
    "opposite": ("F1:-x", 5),
}


def settings(name):
    if name == "sharp":
        return "native_clamps", 12
    if name in ("pairseq", "mixedloop", "sequence", "opposite"):
        return "native_uniform", 30
    return "clamps", 12


def make(cli, directory, source, names):
    """Build only the public regression inputs. Refuse an existing folder."""
    directory.mkdir()
    histories = source / "tests/regressions/closed_arc_columns/cases"
    examples = {
        "slot": ("blind_obround_slot", [("fillet", [[35, 20, 4]])]),
        "sharp": ("blind_obround_slot", []),
        "pocket": ("rounded_pocket_blind", [("fillet", [[40, 11, 4]])]),
        "mixedloop": ("pocket_one_rounded_corner", [
            ("fillet", [[20,25,4],[40,35,4],[60,25,4],[58,15,4],[56,13,4]])]),
        "opposite": ("rectangular_floor", [("fillet", [[20,25,4]]), ("fillet", [[60,25,4]])]),
        "pairseq": ("rectangular_floor", [("fillet", [[20,25,4]]), ("chamfer", [[60,25,4]])]),
        "sequence": ("counterbored_plate", [("fillet", [[15,10,5]]), ("chamfer", [[15,40,5]])]),
    }
    for name in names:
        if name == "half":
            continue
        recipe, operations = examples[name]
        base = histories.parents[1] if recipe == "rectangular_floor" else histories
        script = json.loads((base / (recipe + ".export.json")).read_text())["script"]
        for i, (kind, seeds) in enumerate(operations):
            size = "radius" if kind == "fillet" else "distance"
            script["commands"].append({"command": "solid." + kind, "params": {
                "body": "Body1", "edges": seeds, size: "0.5 mm" if name == "opposite" and i else "1 mm", "tangent_chain": True,
            }})
        path = directory / (name + ".json")
        path.write_text(json.dumps(script))
        subprocess.run(["solidcraft-cli", "run", path.name, "--save", name + ".sc",
                        "--quiet"], cwd=directory, check=True)
    for name in names:
        face, _ = CASES[name]
        mode, spacing = settings(name)
        script = []

        def add(command, **params):
            script.append({"command": command, "params": params})

        add("geometry.open", path="slot.sc" if name == "half" else name + ".sc")
        add("model.set.create", name="Part", geometry=[{"body": "Body1"}])
        for group, tag in (("Clamped", face), ("Loaded", "F1:+x")):
            add("model.set.create", name=group, geometry=[{"body": "Body1", "face": tag}])
        add("model.material.create", name="Aluminium", density=2.7e-9,
            elastic={"type": "isotropic", "young": 70000, "poisson": 0.33})
        add("model.section.create", name="Solid", material="Aluminium", set="Part", kind={"type": "solid"})
        add("model.boundary_condition.create", name="Clamp", target={"set": "Clamped"}, type="fixed")
        add("model.load.create", name="Pressure", set="Loaded", type="pressure", magnitude=1)
        add("model.step.create", name="Side", loads=["Pressure"], boundary_conditions=["Clamp"],
            procedure={"type": "static"})
        add("model.step.edit", name="Side", method={"type": "iga", "spacing": spacing, "resolve": mode})
        add("file.save_as", geometry="embed", path=name + ".fc")
        path = directory / (name + "-setup.json")
        path.write_text(json.dumps(script))
        subprocess.check_output([cli.resolve(), "run", path.name], cwd=directory)



def commands(path):
    script = [
        {"command": "file.open", "params": {"path": str(path.resolve())}},
        {"command": "geometry.bodies", "params": {}},
        {"command": "solve.run", "params": {}},
    ]
    paths = [("von_mises", [80, 0, 0], [80, 0, 2])]
    if path.stem == "half":
        paths.extend(("displacement", [53, y, 6], [53, y, 8]) for y in (29, 21))
    for field, a, b in paths:
        script.append({"command": "results.path", "params": {
            "field": field, "points": [a, b], "samples": 3,
        }})
    return script


def verify(path, replies):
    with zipfile.ZipFile(path) as study:
        assert any(p.startswith("geometry/") and p.endswith(".sc") for p in study.namelist())
        model = json.loads(study.read("model.json"))
        method = model["steps"][0]["method"]
        mode, spacing = settings(path.stem)
        assert method == {"type": "iga", "resolve": mode, "spacing": spacing / 1000}
    index = next(i for i, row in enumerate(replies) if isinstance(row, dict) and isinstance(row.get("steps"), list))
    step, = replies[index]["steps"]
    result = step["summary"]
    face, parents = CASES[path.stem]
    assert result["method"] == "iga" and result["resolve"] == mode
    assert result["volume_solver"] == "parents"
    if path.stem == "sharp":
        assert 0.392 < result["strain_energy"] < 0.395
        assert 0.0025 < result["max_displacement"]["value"] < 0.0028
    if path.stem == "mixedloop":
        assert len(result["singular_span_vertices"]) == 1
    assert result["volumes"] == parents
    assert result["unknowns"] > 0 and result["strain_energy"] > 0
    assert math.dist(result["applied_total"], [-500, 0, 0]) < 1e-5
    assert math.dist(result["reaction_total"], [500, 0, 0]) < 1e-5
    reaction, = result["reactions"]
    assert reaction["face"] == face
    assert all(map(math.isfinite, replies[index+1]["values"]))
    if path.stem == "half":
        fixed, free = [row["values"] for row in replies[index+2:]]
        assert max(map(abs, fixed)) < 1e-10
        assert min(free) > 1e-8
    if path.stem == "slot":
        # Regression against the standalone Rust solution, not a FEM oracle.
        assert math.isclose(result["strain_energy"], 0.45404291850566775, rel_tol=1e-7)
        assert math.isclose(result["max_displacement"]["value"], 0.006460237680826088, rel_tol=1e-7)
    print(path.stem, face, result["volumes"], result["unknowns"],
          result["strain_energy"], result["max_displacement"]["value"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cli", type=Path)
    parser.add_argument("studies", type=Path)
    parser.add_argument("--saved", type=Path)
    parser.add_argument("--make-from", type=Path, help="build fresh public inputs from a sibling SolidCraftTrivariate checkout")
    parser.add_argument("--junctions", action="store_true", help="run the native clamp and intersecting or successive finishes")
    args = parser.parse_args()
    names = ("sharp", "mixedloop", "pairseq", "sequence", "opposite") if args.junctions else ("slot", "pocket", "half")
    if args.make_from:
        make(args.cli, args.studies, args.make_from, names)
    for name in names:
        path = args.studies / (name + ".fc")
        if args.saved:
            replies = json.loads((args.saved / (name + ".out")).read_text())
        else:
            with tempfile.TemporaryDirectory() as work:
                script = Path(work) / "solve.json"
                script.write_text(json.dumps(commands(path)))
                replies = json.loads(subprocess.check_output(
                    [args.cli.resolve(), "run", script, "--results"], cwd=work))
        verify(path, replies)


if __name__ == "__main__":
    main()
