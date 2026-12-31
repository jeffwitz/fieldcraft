"""Replay a saved trivariate drawing and its named supports with the real CLI.

The case folder contains an editable .sc drawing, case.json with the face names,
and oracle.json from the host volume and the independent STEP face inventory.
Use --saved to reopen the included .fc directly. No mesh, result file,
absolute source path or precomputed native body is used.
"""

from argparse import ArgumentParser
from fractions import Fraction
import json
from hashlib import sha256
from math import dist, fsum, isfinite
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZipFile


def require(good, what):
    if not good:
        raise ValueError(what)


def call(cli, root, name, commands):
    path = root / (name + ".json")
    path.write_text(json.dumps(commands))
    p = subprocess.run(
        [cli, "run", "--results", path.name],
        cwd=root,
        text=True,
        capture_output=True,
        timeout=900,
    )
    require(p.returncode == 0, p.stderr[-1300:] or p.stdout[-512:])
    result = json.loads(p.stdout)
    require(len(result) == len(commands), "incomplete command sequence")
    return result


def cmd(key, **params):
    return {"command": key, "params": params}


def read(path):
    return json.loads(path.read_bytes())


def setup(cli, root, draw, study, case):
    (settings,) = case["iga"]
    young = case["young"]
    nu = case["poisson"]
    commands = [
        cmd("geometry.open", path=draw.name),
        cmd("model.set.create", name="Part", geometry=[dict(body="Body1")]),
    ]
    for key in ("BASE", "TOP"):
        surfaces = [dict(body="Body1", face=f) for f in case["sets"][key]]
        commands.append(cmd("model.set.create", name=key, geometry=surfaces))
    commands.extend(
        [
            cmd(
                "model.material.create",
                name="M",
                elastic=dict(type="isotropic", young=young, poisson=nu),
            ),
            cmd(
                "model.section.create",
                name="Solid",
                material="M",
                set="Part",
                kind=dict(type="solid"),
            ),
            cmd(
                "model.boundary_condition.create",
                name="Fixed",
                target=dict(set="BASE"),
                type="displacement",
                values=[0, 0, 0, None, None, None],
            ),
            cmd(
                "model.load.create",
                name="Load",
                set="TOP",
                type="pressure",
                magnitude=1.0,
            ),
            cmd(
                "model.step.create",
                name="Compression",
                procedure=dict(type="static"),
                loads=["Load"],
                boundary_conditions=["Fixed"],
            ),
            cmd("mesh.iga", step="Compression", **settings),
            cmd("file.save_as", geometry="embed", path=study.name),
        ]
    )
    call(cli, root, "setup", commands)


def reference_faces(tool, path, host):
    """Extreme planes of the named STEP, independent of the IGA face map."""
    out = subprocess.run(
        [tool, "--faces", path], capture_output=True, check=True, text=True, timeout=90
    )
    rows = []
    for line in out.stdout.splitlines():
        area, _, _, z, label = line.split("\t")
        require(label and float(area) > 0, "unnamed or empty STEP face")
        rows.append((float(area), float(z), label))
    lo, hi = (host["bbox"][end][2] for end in ("min", "max"))
    height = hi - lo
    require(height > 0, "empty body")
    sets, areas = {}, {}
    for key, z in (("BASE", lo), ("TOP", hi)):
        # In a straight extrusion a positive-area face whose centroid is
        # on a supporting plane is entirely on it. Refuse mixed names.
        labels = sorted({n for _, h, n in rows if abs(h - z) < 1e-8 * height})
        require(labels, "empty extreme plane")
        sets[key] = labels
        for label in labels:
            require(label not in areas, "face occurs on both supports")
            hits = [(a, h) for a, h, n in rows if n == label]
            require(all(abs(h - z) < 1e-8 * height for a, h in hits), "mixed face")
            areas[label] = fsum(a for a, _ in hits)
    base, top = (fsum(areas[k] for k in labels) for labels in sets.values())
    uniform = (
        abs(base / top - 1) < 1e-8 and abs(top * height / host["volume_mm3"] - 1) < 1e-8
    )
    return height, sets, areas, uniform


def prepare(cli, tool, source, output):
    """Convert one real SolidCraft guest control into an embedded FieldCraft study."""
    name = source.name
    native = source / "native"
    timeline = read(source / "source.json")
    require(timeline == read(native / "placed.timeline.json"), "different history")
    (body,) = read(source / "host.json")["bodies"]
    overview = (native / "overview.tsv").read_text().strip().split("\t")
    require(len(overview) == 7, "unexpected kernel receipt")
    records = read(native / "sketch-contacts.json")
    require(records, "no verified sketch contacts")
    with TemporaryDirectory() as work:
        root = Path(work)
        drawing = root / (name + ".sc")
        study = root / (name + ".fc")
        shutil.copyfile(source / drawing.name, drawing)
        # Name the faces before assigning sets so they keep their original names.
        step = root / "original.step"
        call(
            cli,
            root,
            "inspect",
            [
                cmd("geometry.open", path=drawing.name),
                cmd("geometry.export.step", path=step.name),
            ],
        )
        height, sets, areas, uniform = reference_faces(tool, step, body)
        case = dict(
            name=name,
            sets=sets,
            young=210000.0,
            poisson=0.0,
            points=[],
            steps=[
                dict(
                    name="Compression",
                    supports=[dict(set="BASE", values=[0, 0, 0])],
                    loads=[dict(set="TOP", pressure=1.0)],
                )
            ],
            iga=[dict(spacing=height * 1.125, resolve="native_uniform")],
        )
        oracle = dict(
            volume_mm3=body["volume_mm3"],
            areas_mm2=areas,
            constant_section=uniform,
            sha256=sha256(drawing.read_bytes()).hexdigest(),
            sketch_contacts=records,
            profile_bound_mm=None if overview[-1] == "-" else overview[-1],
        )
        setup(cli, root, drawing, study, case)
        output.mkdir()
        for path in (drawing, study):
            shutil.copyfile(path, output / path.name)
        for key, value in (("case", case), ("oracle", oracle)):
            (output / (key + ".json")).write_text(
                json.dumps(value, indent=2, allow_nan=False) + "\n"
            )


def measured_guides(raw, contacts):
    """Check correspondence independently of the face sets for the load."""
    guides = [row for row in contacts if "guide" in row]
    require(isinstance(raw, list) and len(raw) == len(guides), "guide support count")
    for pair, row in zip(guides, raw, strict=True):
        require(
            (pair["line"], pair["guide"]) == (row["line"], row["guide"]),
            "different guide",
        )
        require(row["state"] == "measured", "unresolved analytic supports")
        for field, role in [("line", "line"), ("cylinder", "disk")]:
            owner = pair[role + "_operation"]
            require(owner.startswith("feature-"), "operation syntax")
            operation = owner.removeprefix("feature-")
            face = row[field + "_origin"]
            root, sep, kind = face.partition(":")
            require(
                operation.isdigit()
                and root == "F" + operation
                and sep
                and kind.split(":")[0] == "side",
                "support owner",
            )
            parts = row[field + "_faces"]
            require(
                parts
                and all(isinstance(s, str) and s for s in parts)
                and parts == sorted(set(parts)),
                "support faces",
            )
        require(
            set(row["line_faces"]).isdisjoint(row["cylinder_faces"]),
            "ambiguous supports",
        )
        limit = row["limit_mm"]
        bound = float(Fraction(pair["support_limit_mm2"]))
        require(
            isfinite(limit)
            and limit > 0
            and abs(limit * limit - bound) <= 1e-12 * bound,
            "declared limit",
        )
        for field in ("line_error_mm", "cylinder_error_mm"):
            require(0 <= row[field] <= limit, field)
        left, right = row["clearance_mm"]
        require(
            isfinite(left) and isfinite(right) and left <= right, "support clearance"
        )
    return raw


def check(summary, case, ref):
    r = summary
    require(r["step"] == "Compression" and r["method"] == "iga", "wrong step method")
    require(r["resolve"] == case["iga"][0]["resolve"], "wrong refinement")
    require(
        r["volume_solver"] == "parents" and min(r["degree_range"]) >= 2,
        "wrong displacement space",
    )
    require(abs(r["spacing"] / case["iga"][0]["spacing"] - 1) < 1e-10, "spacing")
    require(abs(r["volume"] / ref["volume_mm3"] - 1) < 1e-6, "volume against host")
    mapping = [f for f in r["face_map"] if f["regions"]]
    require(len(mapping) == len(ref["areas_mm2"]), "duplicate or missing face record")
    by_name = {f["face"]: f for f in mapping}
    require(by_name.keys() == ref["areas_mm2"].keys(), "missing named face")
    for f, area in ref["areas_mm2"].items():
        row = by_name[f]
        require(abs(row["area"] / area - 1) < 1e-6, "selected area " + f)
        require(row["spans"] > 0 and row["controls"] > 0, "missing trace " + f)
        require(
            (row["support"] is not None) == (f in case["sets"]["BASE"]), "support " + f
        )
        if row["support"] is not None:
            require(row["free_vectors"] == 0, "free base trace")
    force = fsum(ref["areas_mm2"][f] for f in case["sets"]["TOP"])
    for key, sign in [("applied_total", -1), ("reaction_total", 1)]:
        require(dist(r[key], [0, 0, sign * force]) <= 1e-6 * force, key)
    require(
        {v["face"] for v in r["reactions"]} == set(case["sets"]["BASE"]),
        "reaction surfaces",
    )
    require(isfinite(r["strain_energy"]) and r["strain_energy"] > 0, "strain energy")
    require(
        isfinite(r["max_displacement"]["value"]) and r["max_displacement"]["value"] > 0,
        "displacement",
    )
    contacts = r["sketch_contacts"]
    require(isinstance(contacts, list), "missing sketch evidence")
    # Receipt produced from the exact same timeline by the paired kernel.
    require(contacts == ref["sketch_contacts"], "different sketch contacts")
    require(
        r["profile_bound_mm"] == ref["profile_bound_mm"],
        "different profile envelope",
    )
    for record in contacts:
        require(isinstance(record["exact"], bool), "missing exactness")
        if "radius_bound_mm" in record:
            require(
                not record["exact"]
                and 0
                < Fraction(record["radius_bound_mm"])
                <= Fraction(r["profile_bound_mm"]),
                "undeclared radial change",
            )
            require(
                not r["displaced_contacts"] and r["contact_bound_mm2"] is None,
                "ambiguous displacement",
            )
            require(
                any("radius_bound_mm" in s for s in r["warnings"]), "no radius warning"
            )
    if ref["constant_section"]:
        require(
            abs(2 * case["young"] * r["strain_energy"] / r["volume"] - 1) < 1e-6,
            "energy of uniform compression",
        )
    return dict(
        name=case["name"],
        construction=r["construction"],
        parents=r["volumes"],
        dofs=r["unknowns"],
        force=force,
        area_mm2={k: v["area"] for k, v in by_name.items()},
        volume=r["volume"],
        energy=r["strain_energy"],
        displacement=r["max_displacement"]["value"],
        applied=r["applied_total"],
        reactions=r["reaction_total"],
        profile=r["profile_bound_mm"],
        adjustment=r["contact_bound_mm2"],
        moved=r["displaced_contacts"],
        contacts=contacts,
        material=measured_guides(r["guide_supports"], contacts),
        vertices=len(r["singular_span_vertices"]),
        rails=len(r["singular_span_rails"]),
    )


def update(cli, root, drawing, study, original):
    def journal(path):
        with ZipFile(path) as archive:
            return json.loads(archive.read("journal.json"))

    source = root / ("initial-" + study.name)
    shutil.copyfile(original, source)
    replace = cmd("geometry.open", path=drawing.name, model="keep")
    _, info, _ = call(
        cli,
        root,
        "change",
        [
            cmd("file.open", path=source.name),
            replace,
            cmd("file.save_as", geometry="embed", results=False, path=study.name),
        ],
    )
    require(info["model"] == "kept" and info["related"], "different study")
    require(
        not info["errors"]
        and not info["mismatched"]
        and not any(info["stale"].values()),
        "stale geometry after update",
    )
    expected = journal(source)
    expected["commands"].append(replace)
    require(journal(study) == expected, "study definition changed during replacement")
    source.unlink()


def replay(cli, files, saved, keep=None, original=None):
    k = files.name
    case = read(files / "case.json")
    oracle = read(files / "oracle.json")
    require(k == case["name"], "drawing identity")
    require(case["sets"].keys() == {"BASE", "TOP"}, "unexpected sets")
    require(
        case["steps"]
        == [
            dict(
                name="Compression",
                supports=[dict(set="BASE", values=[0, 0, 0])],
                loads=[dict(set="TOP", pressure=1.0)],
            )
        ],
        "unexpected study",
    )
    with TemporaryDirectory() as tmp:
        root = Path(tmp)
        drawing = root / (k + ".sc")
        study = root / (k + ".fc")
        shutil.copyfile(files / drawing.name, drawing)
        require(
            sha256(drawing.read_bytes()).hexdigest() == oracle["sha256"],
            "edited drawing",
        )
        if original:
            update(cli, root, drawing, study, original)
        elif saved:
            shutil.copyfile(files / study.name, study)
        else:
            setup(cli, root, drawing, study, case)
        with ZipFile(study) as z:
            design = json.loads(z.read("fieldcraft.json"))["geometry"]["design"]
            require(
                z.read(design["embedded"]) == drawing.read_bytes(), "different drawing"
            )
        # From this point on the solver must read the self-contained document.
        drawing.rename(drawing.with_suffix(".source"))
        opened, run = call(
            cli, root, "solve", [cmd("file.open", path=study.name), cmd("solve.run")]
        )
        require(
            not opened["mismatched"] and not any(opened["stale"].values()),
            "stale study",
        )
        (step,) = run["steps"]
        summary = step["summary"]
        record = check(summary, case, oracle)
        if keep:
            folder = keep / k
            folder.mkdir()
            shutil.copyfile(study, folder / study.name)
            (folder / "summary.json").write_text(json.dumps(summary, allow_nan=False))
        return record


if __name__ == "__main__":
    p = ArgumentParser(description=__doc__)
    p.add_argument("cli", type=Path)
    p.add_argument("files", type=Path)
    p.add_argument("names", nargs="*")
    source = p.add_mutually_exclusive_group()
    source.add_argument(
        "--saved", action="store_true", help="use the saved study directly"
    )
    source.add_argument(
        "--both",
        action="store_true",
        help="compare results from the drawing and the saved study",
    )
    p.add_argument(
        "--from-guest",
        type=Path,
        help="read the case directories generated by contact_guides.py and create a fresh study folder",
    )
    p.add_argument(
        "--material",
        type=Path,
        help="kernel OCCT helper for the STEP inventory, needed with --from-guest",
    )
    p.add_argument(
        "--update-study",
        type=Path,
        help="also load this earlier study and replace only its drawing in keep mode",
    )
    p.add_argument("--keep", type=Path)
    args = p.parse_args()
    keep = args.keep
    if keep:
        keep.mkdir()
        if args.update_study:
            (keep / "updated").mkdir()
        if args.both:
            (keep / "saved").mkdir()
            (keep / "rebuilt").mkdir()
    if bool(args.from_guest) != bool(args.material):
        p.error("--from-guest and --material are used together")
    if args.from_guest:
        cli = args.cli.resolve(strict=True)
        tool = args.material.resolve(strict=True)
        root = args.from_guest.resolve(strict=True)
        names = args.names or sorted(q.parent.name for q in root.glob("*/source.json"))
        require(names, "no guest controls")
        args.files.mkdir()
        for name in names:
            require(
                Path(name).name == name and name not in ("", ".", ".."), "case name"
            )
            prepare(cli, tool, root / name, args.files / name)
    folder = args.files.resolve(strict=True)
    names = args.names or sorted(q.parent.name for q in folder.glob("*/case.json"))
    require(names, "no drawings")
    failed = []
    for name in names:
        try:
            require(
                Path(name).name == name and name not in ("", ".", ".."), "case name"
            )
            cli = args.cli.resolve(strict=True)
            data = replay(
                cli,
                folder / name,
                args.saved,
                keep / "rebuilt" if keep and args.both else keep,
            )
            if args.both:
                other = replay(
                    cli, folder / name, True, keep / "saved" if keep else None
                )
                require(
                    data == other,
                    f"saved and rebuilt results differ in {[k for k in data if data[k] != other[k]]}",
                )
            if args.update_study:
                updated = replay(
                    cli,
                    folder / name,
                    False,
                    keep / "updated" if keep else None,
                    args.update_study,
                )
                require(
                    data == updated,
                    f"updated study differs in {[k for k in data if data[k] != updated[k]]}",
                )
            print(json.dumps(data, allow_nan=False), flush=True)
        except Exception as exc:
            print(name, repr(exc), flush=True)
            failed.append(name)
    if failed:
        raise SystemExit("Failed: " + ", ".join(failed))
