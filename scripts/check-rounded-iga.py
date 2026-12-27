"""Replay the three public embedded studies using the normal stored-step command.

Usage: python3 check-rounded-iga.py PATH_TO_FIELDCRAFT_CLI STUDY_DIRECTORY
The directory contains slot.fc, pocket.fc and half.fc. --saved checks
existing JSON replies instead of rerunning the solver.
"""
import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile
import zipfile


def make(cli, directory, source):
    """Build only the public regression inputs. Refuse an existing folder."""
    directory.mkdir()
    histories = source / "tests/regressions/closed_arc_columns/cases"
    for name, recipe, seed in (
        ("slot", "blind_obround_slot", [35, 20, 4]),
        ("pocket", "rounded_pocket_blind", [40, 11, 4]),
    ):
        script = json.loads((histories / (recipe + ".export.json")).read_text())["script"]
        script["commands"].append({"command": "solid.fillet", "params": {
            "body": "Body1", "edges": [seed], "radius": "1 mm", "tangent_chain": True,
        }})
        path = directory / (name + ".json")
        path.write_text(json.dumps(script))
        subprocess.run(["solidcraft-cli", "run", path.name, "--save", name + ".sc",
                        "--quiet"], cwd=directory, check=True)
    for name, face in (("slot", "F3:side"), ("pocket", "F3:-y"), ("half", "F4:side#[F2:+y]")):
        script = []

        def add(command, **params):
            script.append({"command": command, "params": params})

        add("geometry.open", path="pocket.sc" if name == "pocket" else "slot.sc")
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
        add("model.step.edit", name="Side", method={"type": "iga", "spacing": 12, "resolve": "clamps"})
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
        assert method == {"type": "iga", "resolve": "clamps", "spacing": 0.012}
    index = next(i for i, row in enumerate(replies) if isinstance(row, dict) and isinstance(row.get("steps"), list))
    step, = replies[index]["steps"]
    result = step["summary"]
    face, parents = {
        "slot": ("F3:side", 24),
        "pocket": ("F3:-y", 28),
        "half": ("F4:side#[F2:+y]", 24),
    }[path.stem]
    assert result["method"] == "iga" and result["resolve"] == "clamps"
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
        assert math.isclose(result["strain_energy"], 0.4539405738115914, rel_tol=1e-7)
        assert math.isclose(result["max_displacement"]["value"], 0.006460832030281483, rel_tol=1e-7)
    print(path.stem, face, result["volumes"], result["unknowns"],
          result["strain_energy"], result["max_displacement"]["value"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cli", type=Path)
    parser.add_argument("studies", type=Path)
    parser.add_argument("--saved", type=Path)
    parser.add_argument("--make-from", type=Path, help="build fresh public inputs from a sibling SolidCraftTrivariate checkout")
    args = parser.parse_args()
    if args.make_from:
        make(args.cli, args.studies, args.make_from)
    for name in ("slot", "pocket", "half"):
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
