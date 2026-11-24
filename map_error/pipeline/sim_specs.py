# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python sim_specs.py <junction_dir> <spec_out.toml> [--seeds 5] [--cm cm]

Harness spec (experiments/run_experiments.py) for the junction's mined scenarios: the responsive driver with
spatial-replay on the baseline map, on the free-space map, and on every perturbed map in <junction_dir>/cm.
Base flags follow experiments/specs/mined_conflicts_rit.toml, with channel logs on for link metrics.
"""

import argparse
import json
import os
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("junction_dir", type=Path)
    ap.add_argument("spec", type=Path)
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--cm", default="cm", help="channel-map folder under the junction")
    a = ap.parse_args()
    plan = json.load(open(a.junction_dir / "plan.json"))
    cm = (a.junction_dir / a.cm).resolve()
    configs = [
        os.path.relpath(
            REPO / "scenarios/mined/rit" / sc / "scenario.conf", a.spec.parent.resolve()
        ).replace("\\", "/")
        for sc in plan["scenarios"]
    ]
    names = ["baseline", "freespace"] + [v["name"] for v in plan["variants"]]
    lines = [
        f'name = "{a.spec.stem}"',
        "configs = [" + ", ".join(f'"{c}"' for c in configs) + "]",
        f"seeds = {{ start = 1, count = {a.seeds} }}",
        "pair = [0, 1]",
        "",
        "[base]",
        "unsafe-vehicle = 1",
        'car-following-model = "W99"',
        "state-log-interval = 100",
        "trajectory-log-interval = 50",
        'channel-log = "full"',
        "reactive-v2x = true",
        'channel-model = "spatial-replay"',
        "",
    ]
    for n in names:
        csv = (cm / f"{n}.csv").as_posix()
        if not (cm / f"{n}.csv").exists():
            raise SystemExit(f"missing channel map {csv}")
        lines += [
            "[[variants]]",
            f'name = "{n}"',
            f'flags = {{ channel-map-csv = "{csv}" }}',
            "",
        ]
    a.spec.parent.mkdir(parents=True, exist_ok=True)
    a.spec.write_text("\n".join(lines))
    print(f"{len(names)} arms x {len(configs)} scenarios x {a.seeds} seeds -> {a.spec}")


if __name__ == "__main__":
    main()
