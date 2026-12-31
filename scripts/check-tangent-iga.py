#!/usr/bin/env python3
"""Replay extruded closing angles with the release CLI and analytic compression.

Give an input folder with SHAPE_ANGLE/SHAPE_ANGLE.sc documents from
contact_profiles.py in the paired kernel, or use --saved to read .fc
projects containing those designs without making a new model.
"""
from argparse import ArgumentParser
import json
from math import cos, dist, pi, radians, sin
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZipFile


def require(good, what):
    if not good:
        raise ValueError(what)


def call(cli, root, name, commands):
    path = root / (name + ".json")
    path.write_text(json.dumps(commands))
    p = subprocess.run([cli, "run", "--results", path.name], cwd=root,
                       text=True, capture_output=True, timeout=1800)
    require(p.returncode == 0, p.stderr[-1600:])
    result = json.loads(p.stdout)
    require(len(result) == len(commands), "incomplete command sequence")
    return result


def cmd(key, **params):
    return {"command": key, "params": params}


def make(cli, root, drawing, study):
    call(cli, root, "setup", [
        cmd("geometry.open", path=str(drawing.resolve(strict=True))),
        cmd("model.set.create", name="Part", geometry=[dict(body="Body1")]),
        cmd("model.set.create", name="BASE", geometry=[dict(body="Body1", face="F2:start")]),
        cmd("model.set.create", name="TOP", geometry=[dict(body="Body1", face="F2:top")]),
        cmd("model.material.create", name="Material",
            elastic=dict(type="isotropic", young=210000., poisson=0.)),
        cmd("model.section.create", name="Solid", material="Material",
            set="Part", kind=dict(type="solid")),
        cmd("model.boundary_condition.create", name="Fixed", target=dict(set="BASE"),
            type="displacement", values=[0, 0, 0, None, None, None]),
        cmd("model.load.create", name="Load", set="TOP", type="pressure", magnitude=1.),
        cmd("model.step.create", name="Compression", procedure=dict(type="static"),
            loads=["Load"], boundary_conditions=["Fixed"]),
        cmd("mesh.iga", step="Compression", spacing=13.5, resolve="native_uniform"),
        cmd("file.save_as", geometry="embed", path=study.name),
    ])


def replay(cli, root, files, shape, angle, saved):
    k = f"{shape}_{angle}"
    drawing = files / k / (k + ".sc")
    study = root / (k + ".fc")
    if saved:
        study.write_bytes((files / k / study.name).read_bytes())
    else:
        make(cli, root, drawing, study)
    with ZipFile(study) as z:
        design = json.loads(z.read("fieldcraft.json"))["geometry"]["design"]
        blob = z.read(design["embedded"])
        if drawing.exists():
            require(blob == drawing.read_bytes(), "stale embedded drawing")

    def plot(field, points):
        return cmd("results.path", step="Compression", field=field, points=points, samples=5)

    # The axis is exactly the first line of tangency. The second probe
    # follows a ray inside the material from 0.25 to 1 mm off that line.
    axis = [[0., 0., 0.], [0., 0., 12.]]
    a = radians(angle)
    ray = [[0., 0., 6.], [cos(a) - .004 * sin(a), sin(a) + .004 * cos(a), 6.]]
    opened, run, u, s, vm, local = call(cli, root, "solve", [
        cmd("file.open", path=study.name), cmd("solve.run"),
        plot("displacement_z", axis), plot("stress_zz", axis),
        plot("von_mises", axis), plot("stress_zz", ray),
    ])
    require(not opened["mismatched"] and not any(opened["stale"].values()), "stale study")
    require(len(run["steps"]) == 1, "wrong study")
    r = run["steps"][0]["summary"]
    require(r["step"] == "Compression" and r["method"] == "iga", "wrong step method")
    require(r["construction"] == "tangent_rail" and r["volume_solver"] == "parents", "wrong geometry")
    require(r["singular_span_rails"] and not r["singular_span_vertices"], "missing rail")
    require(r["gauss_order_range"][1] >= 16, "quadrature")
    require(any("tangent rail" in w for w in r["warnings"]), "missing warning")
    require(r["displaced_contacts"] == 0, "moved endpoint")
    require((r["profile_bound_mm"] is not None) == (angle == 17), "profile correction")
    require({v["face"] for v in r["face_map"] if v["regions"]} == {"F2:start", "F2:top"}, "lost face")
    width = 15 if shape == "biarc" else 9
    cut = 81 + {"rail": 0, "twins": 81, "biarc": 36}[shape]
    area = 43 * width - pi / 4 * cut
    for field, sign in (("applied_total", -1), ("reaction_total", 1)):
        require(dist(r[field], [0, 0, sign * area]) < 1e-6 * area, field)
    require(abs(r["volume"] / (12 * area) - 1) < 1e-6, "volume")
    require(abs(r["strain_energy"] * 420000 / r["volume"] - 1) < 1e-7, "work")
    for result in (u, s, vm, local):
        require(result["evaluation"] == "native_iga" and len(result["values"]) == 5, "reading")
    require(s["values"] == vm["values"] == [None] * 5, "stress on a rail")
    for i, value in enumerate(u["values"]):
        require(abs(value + 3 * i / 210000) < 1e-10, "lost displacement")
    require(local["values"][0] is None, "false stress")
    require(all(abs(v + 1.) < 1e-5 for v in local["values"][1:]), "stress inside the strip")
    return dict(name=k, unknowns=r["unknowns"], energy=r["strain_energy"],
                area=area, volume=r["volume"], rails=len(r["singular_span_rails"]),
                displacement=u["values"], stress=s["values"], mises=vm["values"],
                interior=local["values"], profile_bound_mm=r["profile_bound_mm"])


if __name__ == "__main__":
    p = ArgumentParser(description=__doc__)
    p.add_argument("cli", type=Path)
    p.add_argument("files", type=Path)
    p.add_argument("--saved", action="store_true")
    args = p.parse_args()
    for shape in ("rail", "twins", "biarc"):
        for angle in (0, 17, 90):
            with TemporaryDirectory() as tmp:
                try:
                    data = replay(args.cli.resolve(strict=True), Path(tmp), args.files,
                                  shape, angle, args.saved)
                except Exception as exc:
                    raise RuntimeError(f"{shape}_{angle}: {exc}") from exc
                print(json.dumps(data, allow_nan=False), flush=True)
