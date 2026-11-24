#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Run a compact sensitivity analysis for RECAST responsive safety behavior."""

from __future__ import annotations

import argparse
import csv
import math
import shutil
import subprocess
import time
from pathlib import Path
from xml.etree import ElementTree as ET


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_APP = REPO_ROOT / "build-release" / "app"
DEFAULT_SCENARIO = REPO_ROOT / "results" / "mined-conflict-set-broad" / "scenarios" / "candidate_009" / "scenario.sumocfg"
DEFAULT_RESULTS = REPO_ROOT / "results" / "responsiveness-sensitivity-c8"

CRITICAL_TCA_S = 4.0
CRITICAL_DCA_M = 8.0


def parse_float(value: str, default: float = math.nan) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def read_metadata(run_dir: Path) -> dict[str, str]:
    return {row.get("parameter", ""): row.get("value", "") for row in read_csv(run_dir / "metadata.csv")}


def resolve_sumo_inputs(sumocfg: Path) -> tuple[Path, Path]:
    root = ET.parse(sumocfg).getroot()
    net_node = root.find(".//net-file")
    route_node = root.find(".//route-files")
    if net_node is None or route_node is None:
        raise SystemExit(f"Could not find net-file/route-files in {sumocfg}")
    net_file = Path(net_node.attrib["value"])
    route_file = Path(route_node.attrib["value"])
    if not net_file.is_absolute():
        net_file = sumocfg.parent / net_file
    if not route_file.is_absolute():
        route_file = sumocfg.parent / route_file
    return net_file.resolve(), route_file.resolve()


def vehicle_numeric_id(element: ET.Element) -> int:
    raw = element.attrib.get("id", "")
    if raw.startswith("veh"):
        raw = raw[3:]
    try:
        return int(raw)
    except ValueError:
        return 10**9


def build_density_variant(base_sumocfg: Path, output_dir: Path, background_count: int) -> Path:
    net_file, route_file = resolve_sumo_inputs(base_sumocfg)
    variant_dir = output_dir / f"density_{background_count:02d}"
    variant_dir.mkdir(parents=True, exist_ok=True)
    routes_out = variant_dir / "routes.rou.xml"
    sumocfg_out = variant_dir / "scenario.sumocfg"

    tree = ET.parse(route_file)
    root = tree.getroot()
    background_elements = [
        el for el in root
        if el.tag in {"vehicle", "trip"} and vehicle_numeric_id(el) >= 2
    ]
    keep_background_ids = {
        el.attrib.get("id", "")
        for el in sorted(background_elements, key=vehicle_numeric_id)[:background_count]
    }
    keep_route_ids = {
        el.attrib.get("route", "")
        for el in background_elements
        if el.attrib.get("id", "") in keep_background_ids and el.attrib.get("route")
    }
    keep_route_ids.update({"cross_a", "cross_b"})

    filtered = ET.Element(root.tag, root.attrib)
    for el in root:
        if el.tag == "vType":
            filtered.append(el)
        elif el.tag == "route":
            if el.attrib.get("id", "") in keep_route_ids:
                filtered.append(el)
        elif el.tag in {"vehicle", "trip"}:
            vid = vehicle_numeric_id(el)
            if vid < 2 or el.attrib.get("id", "") in keep_background_ids:
                filtered.append(el)
        else:
            filtered.append(el)

    ET.indent(ET.ElementTree(filtered), space="  ")
    ET.ElementTree(filtered).write(routes_out, encoding="UTF-8", xml_declaration=True)

    cfg = ET.Element("sumoConfiguration")
    input_node = ET.SubElement(cfg, "input")
    ET.SubElement(input_node, "net-file", {"value": str(net_file)})
    ET.SubElement(input_node, "route-files", {"value": str(routes_out)})
    time_node = ET.SubElement(cfg, "time")
    ET.SubElement(time_node, "begin", {"value": "0"})
    ET.SubElement(time_node, "end", {"value": "30"})
    processing = ET.SubElement(cfg, "processing")
    ET.SubElement(processing, "ignore-route-errors", {"value": "true"})
    ET.SubElement(processing, "collision.action", {"value": "warn"})
    ET.SubElement(processing, "collision.check-junctions", {"value": "true"})
    report = ET.SubElement(cfg, "report")
    ET.SubElement(report, "verbose", {"value": "false"})
    ET.SubElement(report, "no-step-log", {"value": "true"})
    ET.indent(ET.ElementTree(cfg), space="  ")
    ET.ElementTree(cfg).write(sumocfg_out, encoding="UTF-8", xml_declaration=True)
    return sumocfg_out


def run_app(app: Path, sumocfg: Path, results_root: Path, run_name: str, params: dict, args: argparse.Namespace) -> Path:
    before = set(results_root.glob("*"))
    cmd = [
        str(app),
        "-t", str(args.duration_ms),
        "--sumo", "-p", str(sumocfg),
        "--seed", str(args.seed),
        "--framework-mode", "repaired-shadow",
        "--delay-min", "50",
        "--delay-max", "500",
        "--pen-rate", str(params["pen_rate"]),
        "--reactive-reaction-delay", str(params["reaction_delay_ms"]),
        "--reactive-crossing-dca", str(params["crossing_dca_m"]),
        "--reactive-crossing-tca", str(params["crossing_tca_s"]),
        "--reactive-crossing-decel", str(params["crossing_decel_mps2"]),
        "--run-name", run_name,
        "--results-root", str(results_root),
        "--trajectory-log-interval", str(args.log_interval_ms),
        "--state-log-interval", str(args.log_interval_ms),
        "--unsafe-vehicle", "1",
    ]
    completed = subprocess.run(cmd, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if completed.returncode != 0:
        raise RuntimeError(f"Run failed for {run_name}\n{completed.stdout}")
    after = set(results_root.glob("*"))
    new_dirs = sorted(after - before, key=lambda p: p.stat().st_mtime)
    if not new_dirs:
        candidates = sorted(results_root.glob(f"*{run_name}*"), key=lambda p: p.stat().st_mtime)
        if not candidates:
            raise RuntimeError(f"Could not locate result directory for {run_name}")
        return candidates[-1]
    return new_dirs[-1]


def focal_safety_metrics(run_dir: Path) -> dict[str, float]:
    rows = []
    for row in read_csv(run_dir / "safety_events.csv"):
        if {row.get("ego_id"), row.get("other_id")} != {"0", "1"}:
            continue
        t = parse_float(row.get("time"))
        tca = parse_float(row.get("tca_s"))
        dca = parse_float(row.get("dca_m"))
        if math.isfinite(t):
            rows.append({"time": t, "tca": tca, "dca": dca})
    times = sorted({row["time"] for row in rows})
    dt = 0.0
    if len(times) > 1:
        diffs = [b - a for a, b in zip(times, times[1:]) if b > a]
        if diffs:
            dt = sorted(diffs)[len(diffs) // 2]
    critical = [
        row for row in rows
        if math.isfinite(row["tca"])
        and math.isfinite(row["dca"])
        and 0.0 < row["tca"] <= CRITICAL_TCA_S
        and row["dca"] <= CRITICAL_DCA_M
    ]
    finite_dca = [row["dca"] for row in rows if math.isfinite(row["dca"])]
    finite_tca = [row["tca"] for row in rows if math.isfinite(row["tca"]) and row["tca"] > 0.0]
    return {
        "critical_exposure_s": len(critical) * dt if dt > 0 else math.nan,
        "critical_rows": len(critical),
        "min_dca_m": min(finite_dca) if finite_dca else math.nan,
        "min_tca_s": min(finite_tca) if finite_tca else math.nan,
    }


def summarize_run(run_dir: Path, params: dict, sweep: str, value: str) -> dict:
    metadata = read_metadata(run_dir)
    metrics = focal_safety_metrics(run_dir)
    successes = parse_float(metadata.get("v2v_delivery_successes", ""))
    drops = parse_float(metadata.get("v2v_delivery_drops", ""))
    attempts = successes + drops
    success_rate = successes / attempts if attempts > 0.0 else math.nan
    return {
        "sweep": sweep,
        "value": value,
        "run_dir": str(run_dir),
        "background_vehicles": params["background_vehicles"],
        "pen_rate": params["pen_rate"],
        "reaction_delay_ms": params["reaction_delay_ms"],
        "crossing_dca_m": params["crossing_dca_m"],
        "crossing_tca_s": params["crossing_tca_s"],
        "crossing_decel_mps2": params["crossing_decel_mps2"],
        "critical_exposure_s": metrics["critical_exposure_s"],
        "min_dca_m": metrics["min_dca_m"],
        "min_tca_s": metrics["min_tca_s"],
        "control_successes": metadata.get("control_successes", ""),
        "slow_down_requests": metadata.get("slow_down_requests", ""),
        "v2v_delivery_successes": metadata.get("v2v_delivery_successes", ""),
        "v2v_delivery_drops": metadata.get("v2v_delivery_drops", ""),
        "v2x_success_rate": success_rate,
        "min_vehicle_distance_m": metadata.get("min_vehicle_distance_m", ""),
    }


def markdown_table(rows: list[dict]) -> str:
    cols = [
        "sweep", "value", "background_vehicles", "pen_rate", "reaction_delay_ms",
        "crossing_dca_m", "crossing_decel_mps2", "critical_exposure_s",
        "min_dca_m", "control_successes", "v2v_delivery_successes",
    ]
    lines = ["| " + " | ".join(cols) + " |", "| " + " | ".join(["---"] * len(cols)) + " |"]
    for row in rows:
        vals = []
        for col in cols:
            val = row[col]
            if isinstance(val, float):
                vals.append(f"{val:.3f}" if math.isfinite(val) else "nan")
            else:
                vals.append(str(val))
        lines.append("| " + " | ".join(vals) + " |")
    return "\n".join(lines)


def paper_markdown_table(rows: list[dict]) -> str:
    headers = [
        "Sweep",
        "Value",
        "Density",
        "Penetration",
        "Reaction delay",
        "Envelope DCA",
        "Braking decel.",
        "Exposure duration",
        "Min DCA",
        "Control interventions",
        "V2X success rate",
        "V2X successes",
    ]
    lines = ["| " + " | ".join(headers) + " |", "| " + " | ".join(["---"] * len(headers)) + " |"]
    for row in rows:
        success_rate = row.get("v2x_success_rate", math.nan)
        values = [
            str(row["sweep"]).replace("_", " "),
            str(row["value"]),
            f'{row["background_vehicles"]} bg',
            f'{float(row["pen_rate"]):.2f}',
            f'{int(row["reaction_delay_ms"])} ms',
            f'{float(row["crossing_dca_m"]):.0f} m',
            f'{float(row["crossing_decel_mps2"]):.0f} m/s^2',
            f'{float(row["critical_exposure_s"]):.2f} s',
            f'{float(row["min_dca_m"]):.2f} m',
            str(row["control_successes"]),
            f'{success_rate:.1%}' if math.isfinite(success_rate) else "n/a",
            str(row["v2v_delivery_successes"]),
        ]
        lines.append("| " + " | ".join(values) + " |")
    return "\n".join(lines)


def write_outputs(results_root: Path, rows: list[dict]) -> None:
    csv_path = results_root / "sensitivity_summary.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    md = "# Responsiveness Sensitivity Analysis\n\n"
    md += f"Scenario: C8/candidate_009. Critical metric definition: TCA <= {CRITICAL_TCA_S:g}s and DCA <= {CRITICAL_DCA_M:g}m.\n\n"
    md += markdown_table(rows) + "\n"
    md_path = results_root / "sensitivity_summary.md"
    md_path.write_text(md)

    paper_md = "# Local Sensitivity Analysis for Representative High-Risk Scenario C8\n\n"
    paper_md += (
        "This single-scenario sensitivity analysis varies one parameter at a time around the C8 baseline. "
        f"`Exposure duration` is the amount of simulation time that the focal pair spends inside the critical envelope "
        f"defined by TCA <= {CRITICAL_TCA_S:g} s and DCA <= {CRITICAL_DCA_M:g} m. "
        "`Control interventions` counts successful evasive-control commands issued by RECAST. "
        "`V2X success rate` is successful V2X deliveries divided by total delivery attempts in that run; raw successes are shown only as supporting context because opportunity count changes with traffic density and penetration.\n\n"
    )
    paper_md += paper_markdown_table(rows) + "\n\n"
    paper_md += (
        "Interpretation: the C8 outcome is stable across moderate penetration, threshold, braking, and density changes. "
        "At very low penetration, RECAST exposes a failure regime in which sparse V2X coverage provides insufficient warning propagation; "
        "above 50% penetration, the outcome stabilizes near the baseline. Broader multi-scenario sensitivity is left separate from this local C8 analysis.\n"
    )
    paper_md_path = results_root / "sensitivity_table_for_paper.md"
    paper_md_path.write_text(paper_md)
    print(f"Wrote {csv_path}")
    print(f"Wrote {md_path}")
    print(f"Wrote {paper_md_path}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--app", type=Path, default=DEFAULT_APP)
    parser.add_argument("--base-sumocfg", type=Path, default=DEFAULT_SCENARIO)
    parser.add_argument("--results-root", type=Path, default=DEFAULT_RESULTS)
    parser.add_argument("--duration-ms", type=int, default=8001)
    parser.add_argument("--seed", type=int, default=12345)
    parser.add_argument("--log-interval-ms", type=int, default=50)
    parser.add_argument("--force", action="store_true", help="Delete the previous results root before running.")
    parser.add_argument("--refresh-only", action="store_true", help="Regenerate tables from an existing sensitivity_summary.csv.")
    args = parser.parse_args()

    if args.refresh_only:
        rows = read_csv(args.results_root / "sensitivity_summary.csv")
        for row in rows:
            for key in [
                "background_vehicles", "reaction_delay_ms", "control_successes",
                "slow_down_requests", "v2v_delivery_successes", "v2v_delivery_drops",
            ]:
                row[key] = int(float(row[key])) if str(row.get(key, "")).strip() else 0
            for key in [
                "pen_rate", "crossing_dca_m", "crossing_tca_s", "crossing_decel_mps2",
                "critical_exposure_s", "min_dca_m", "min_tca_s", "min_vehicle_distance_m",
            ]:
                row[key] = parse_float(row.get(key, ""))
            successes = parse_float(row.get("v2v_delivery_successes", ""))
            drops = parse_float(row.get("v2v_delivery_drops", ""))
            attempts = successes + drops
            row["v2x_success_rate"] = successes / attempts if attempts > 0.0 else math.nan
        write_outputs(args.results_root, rows)
        return 0

    if args.force and args.results_root.exists():
        shutil.rmtree(args.results_root)
    args.results_root.mkdir(parents=True, exist_ok=True)
    scenario_dir = args.results_root / "scenario-variants"
    runs_root = args.results_root / "runs"
    runs_root.mkdir(parents=True, exist_ok=True)

    defaults = {
        "background_vehicles": 20,
        "pen_rate": 1.0,
        "reaction_delay_ms": 0,
        "crossing_dca_m": 20.0,
        "crossing_tca_s": 4.0,
        "crossing_decel_mps2": 9.0,
    }
    sweeps = [
        ("baseline", "default", {}),
        *[("v2x_penetration", str(v), {"pen_rate": v}) for v in [0.25, 0.5, 0.75, 1.0]],
        *[("reaction_delay", str(v), {"reaction_delay_ms": v}) for v in [0, 250, 500, 1000]],
        *[("braking_threshold", str(v), {"crossing_dca_m": v}) for v in [12.0, 16.0, 20.0, 24.0]],
        *[("braking_deceleration", str(v), {"crossing_decel_mps2": v}) for v in [5.0, 7.0, 9.0, 11.0]],
        *[("traffic_density", str(v), {"background_vehicles": v}) for v in [0, 8, 20]],
    ]

    route_variants: dict[int, Path] = {}
    rows = []
    for idx, (sweep, value, override) in enumerate(sweeps):
        params = dict(defaults)
        params.update(override)
        bg = int(params["background_vehicles"])
        if bg not in route_variants:
            route_variants[bg] = build_density_variant(args.base_sumocfg.resolve(), scenario_dir, bg)
        run_name = f"{idx:02d}-{sweep}-{value}".replace(".", "p")
        print(f"[{idx + 1}/{len(sweeps)}] {sweep}={value}")
        started = time.time()
        run_dir = run_app(args.app.resolve(), route_variants[bg], runs_root, run_name, params, args)
        row = summarize_run(run_dir, params, sweep, value)
        row["runtime_s"] = round(time.time() - started, 3)
        rows.append(row)

    write_outputs(args.results_root, rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
