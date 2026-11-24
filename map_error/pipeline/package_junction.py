# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python package_junction.py <junction_name> <dest.zip> [--report REPORT.md]

Bundles one junction's results into a compact zip: report, figures, Unity renders, exported scenes, channel maps
as gain matrices (plus simulator-format CSVs for baseline and free space), link analyses, radio-map grids, and
simulator results with the conflict pair's channel events and trajectories extracted from every run (the full
per-run folders are several GB). DATA_GUIDE.md inside the zip documents every file.
"""

import argparse
import csv
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "out"


def copy(src, dst):
    if src.is_dir():
        shutil.copytree(src, dst, dirs_exist_ok=True)
    elif src.exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)


def extract_pair(sim_dir, dst_dir, pair=("0", "1")):

    runs = list(csv.DictReader(open(sim_dir / "runs.csv", newline="")))
    dst_dir.mkdir(parents=True, exist_ok=True)
    with open(dst_dir / "pair_channel_events.csv", "w", newline="") as fe, open(
        dst_dir / "pair_trajectories.csv", "w", newline=""
    ) as ft:
        we = wt = None
        for r in runs:
            d = sim_dir / r["result_dir"]
            tag = {
                "scenario": r["scenario"],
                "variant": r["variant"],
                "seed": r["seed"],
            }
            if (d / "channel_events.csv").exists():
                for e in csv.DictReader(open(d / "channel_events.csv", newline="")):
                    if {e["sender_id"], e["receiver_id"]} == set(pair):
                        if we is None:
                            we = csv.DictWriter(fe, fieldnames=list(tag) + list(e))
                            we.writeheader()
                        we.writerow({**tag, **e})
            if (d / "trajectories.csv").exists():
                for t in csv.DictReader(open(d / "trajectories.csv", newline="")):
                    if t["vehicle_id"] in pair:
                        t = {
                            k: v
                            for k, v in t.items()
                            if k not in ("latitude", "longitude")
                        }
                        if wt is None:
                            wt = csv.DictWriter(ft, fieldnames=list(tag) + list(t))
                            wt.writeheader()
                        wt.writerow({**tag, **t})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("junction")
    ap.add_argument("dest", type=Path)
    ap.add_argument(
        "--report", type=Path, help="text report to put at the top of the zip"
    )
    a = ap.parse_args()
    J = OUT / "junctions" / a.junction
    stage = OUT / f"package_{a.junction}"
    if stage.exists():
        shutil.rmtree(stage)
    (stage / "figures").mkdir(parents=True)

    subprocess.run(
        [
            sys.executable,
            str(HERE / "report_figures.py"),
            str(OUT / "junctions"),
            str(OUT / "sim"),
            str(stage / "figures" / "summary"),
            "--junctions",
            a.junction,
        ],
        check=True,
    )
    if a.report:
        copy(a.report, stage / a.report.name)
    copy(OUT / "DATA_GUIDE.md", stage / "DATA_GUIDE.md")
    copy(J / "views", stage / "figures" / "unity_renders")
    for p in (J / "radiomaps").glob("*.png"):
        copy(p, stage / "figures" / "radio_maps" / p.name)
    for p in (OUT / "figures" / "m2").glob(f"{a.junction}_*"):
        copy(p, stage / "figures" / "rt_selfcheck" / p.name)

    data = stage / "data"
    for sub, name in (("cm", "channel_maps"), ("cm_rich", "channel_maps_diffraction")):
        for p in sorted((J / sub).glob("*.npz")):
            copy(p, data / name / p.name)
    for n in ("baseline", "freespace"):
        copy(J / "cm" / f"{n}.csv", data / "channel_maps" / f"{n}.csv")
    for p in sorted(J.glob("analysis*")):
        for f in ("per_variant.csv", "pooled.csv", "deltas.npz"):
            copy(p / f, data / "link_analysis" / p.name / f)
    for p in (J / "radiomaps").glob("grid_*.npz"):
        copy(p, data / "radio_map_grids" / p.name)
    copy(J / "scene_baseline", data / "scenes" / "baseline")
    copy(J / "scenes", data / "scenes" / "variants")
    for f in ("plan.json", "job.json", "unity_site.json"):
        copy(J / f, data / "unity" / f)
    copy(J / "views" / "poses.json", data / "unity" / "poses.json")

    for tag in ("m3", "m2"):
        sim = OUT / "sim" / f"{tag}_{a.junction}"
        if not sim.exists():
            continue
        for f in (
            "runs.csv",
            "summary.csv",
            "summary_pooled.csv",
            "link_metrics.csv",
            "sim_paired.csv",
            "sim_pooled.csv",
            "spec.toml",
        ):
            copy(sim / f, data / f"simulator_{tag}" / f)
        extract_pair(sim, data / f"simulator_{tag}")

    a.dest.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(a.dest, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for p in sorted(stage.rglob("*")):
            if p.is_file():
                z.write(p, Path(f"map_error_{a.junction}") / p.relative_to(stage))
    size = a.dest.stat().st_size / 2**20
    raw = sum(p.stat().st_size for p in stage.rglob("*") if p.is_file()) / 2**20
    print(f"{a.dest}: {size:.0f} MB zipped ({raw:.0f} MB unpacked)")


if __name__ == "__main__":
    main()
