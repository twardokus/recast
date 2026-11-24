#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Responsive SUMO/TraCI baseline: closed-loop V2V without RECAST.

A conventional TraCI coupling of the kind used in Veins-style studies, kept
independent of the RECAST simulator: SUMO is stepped through TraCI at a
typical 0.1 s step, every equipped vehicle broadcasts a BSM at 10 Hz, and
reception is decided by a simple channel (every packet delivered, or a unit
disk of fixed range). There is no sidelink MAC (SPS), no 1609.2 security, no
ray tracing, and no state estimation.

Drivers respond to received BSMs with the same rules as RECAST's responsive
arms (SimManager::detectBsmThreat / updateV2XAlerts), so a comparison with
RECAST holds the driver response fixed and varies only the coupling and the
communication model:

  * threats: same-lane TTC <= 4 s within 40 m; crossing TCA <= 4 s and
    DCA <= 20 m within 90 m; BSMs older than 300 ms are ignored, fresher ones
    are dead-reckoned by their age
  * reaction: lognormal(0.17, 0.44) clamped to [0.5, 3.31] s, plus the age
    term for a 30-year-old driver (+0.03 s); or a fixed delay. The draws use
    Python's generator, so they match RECAST's in distribution, not per run
  * braking: the deceleration needed to avoid the conflict, clamped to
    [3.4 m/s^2, the vehicle type's emergencyDecel], held 3 s after the last
    threat, released 1 s after a threat clears without a brake

The command line mirrors the RECAST app's (--path, --seed, -t, --results-root,
--run-name, and the flags below), and the outputs (metadata.csv,
trajectories.csv, safety_events.csv, collisions.csv, alert_events.csv,
emergency_braking.csv) use RECAST's formats, so experiments/run_experiments.py
can run it as a variant (`app = ...` in the variant) and compare_arms.py can
pair it with RECAST arms. RECAST-only flags listed in IGNORED_FLAGS are
accepted and ignored so a spec's [base] can be shared.

Usage:
    python3 scripts/traci_responsive_baseline.py --path scenarios/mined/rit/C01/scenario.conf \
        --seed 1 --unsafe-vehicle 1 --car-following-model W99 --reactive-v2x \
        --results-root /tmp/out --run-name run
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import random
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

SUMO_HOME = Path(os.environ.get("SUMO_HOME", Path.home() / "sumo"))
sys.path.append(str(SUMO_HOME / "tools"))
import traci  # noqa: E402

# RECAST flags that have no meaning here (estimator, measurement, and log settings).
IGNORED_FLAGS = ("--state-log-interval", "--channel-log")

SPEED_MODE_REGARD_MAX_DECEL = 1 << 2

# Alert geometry (SimManager::detectBsmThreat).
FORWARD_GAP_LIMIT_M = 40.0
FORWARD_HEADING_TOLERANCE_DEG = 20.0
FORWARD_LATERAL_LIMIT_M = 1.8
MIN_FORWARD_CLOSING_MPS = 0.75
FORWARD_STOP_BUFFER_M = 7.0
CROSSING_MIN_SPEED_MPS = 2.0
CROSSING_RANGE_LIMIT_M = 90.0
MIN_CROSSING_ANGLE_DEG = 35.0
MAX_CROSSING_ANGLE_DEG = 145.0
CLEARANCE_RANGE_M = 30.0
MOVING_SPEED_MPS = 0.5

# Alert pipeline timing and driver model (SimManager defaults, driver_behavior.hpp).
ALERT_HOLD_S = 3.0
ALERT_CLEAR_S = 1.0
PRIORITY_RECHECK_S = 0.2
COMFORTABLE_DECEL = 3.4
REACTION_LOG_MEAN, REACTION_LOG_STD = 0.17, 0.44
REACTION_MIN_S, REACTION_MAX_S = 0.5, 3.31
AGE_TERM_S = 0.03  # driver aged 30-54; RECAST's default age is 30

# Safety metrics (SimManager::updateSafetyMetrics).
METRIC_TTC_S = 4.0
METRIC_TCA_S = 4.0
METRIC_DCA_M = 8.0
SAME_LANE_GAP_LIMIT_M = 40.0
CLOSE_CALL_M = 30.0
SAFETY_LOG_RANGE_M = 100.0
EMERGENCY_BRAKE_FRACTION = 0.8


def velocity(speed: float, heading_deg: float) -> tuple[float, float]:
    """SUMO angle: degrees clockwise from north."""
    h = math.radians(heading_deg)
    return speed * math.sin(h), speed * math.cos(h)


def heading_difference(a: float, b: float) -> float:
    d = math.fmod(abs(a - b), 360.0)
    return 360.0 - d if d > 180.0 else d


def keyed_uniform(seed: int, key: int) -> float:
    return random.Random(f"{seed}:{key}").random()


@dataclass
class State:
    id: int
    x: float
    y: float
    speed: float
    heading: float
    accel: float
    lane: str
    edge: str
    lane_pos: float
    emergency_decel: float

    @property
    def vx(self) -> float:
        return velocity(self.speed, self.heading)[0]

    @property
    def vy(self) -> float:
        return velocity(self.speed, self.heading)[1]


@dataclass
class Bsm:
    time: float
    x: float
    y: float
    speed: float
    heading: float


@dataclass
class Threat:
    other_id: int
    forward: bool
    time_to_conflict: float
    required_decel: float
    target_speed: float
    bsm_age: float
    dca: float = -1.0


@dataclass
class AlertState:
    rng: random.Random
    fixed_reaction: float | None = None
    warned: bool = False
    warned_at: float = 0.0
    reaction: float = 0.0
    braking: bool = False
    commanded_decel: float = 0.0
    hold_until: float = 0.0
    last_threat: float = -math.inf

    def notify_warning(self, now: float) -> None:
        if self.fixed_reaction is not None:
            self.reaction = self.fixed_reaction
        else:
            base = min(max(self.rng.lognormvariate(REACTION_LOG_MEAN, REACTION_LOG_STD), REACTION_MIN_S),
                       REACTION_MAX_S)
            self.reaction = base + AGE_TERM_S
        self.warned, self.warned_at = True, now

    def can_brake(self, now: float) -> bool:
        return self.warned and now - self.warned_at >= self.reaction


@dataclass
class Braking:
    target_speed: float
    decel: float
    original_speed_mode: int


@dataclass
class Counters:
    alerts_issued: int = 0
    alert_brakes: int = 0
    alert_escalations: int = 0
    alert_releases: int = 0
    emergency_brake_events: int = 0
    collisions: int = 0
    hazard_onsets: int = 0
    critical_exposure_s: float = 0.0
    min_crossing_dca_m: float = math.inf
    min_crossing_tca_s: float = math.inf
    min_ttc_s: float = math.inf
    vehicle_seconds: float = 0.0
    v2v_delivery_attempts: int = 0
    v2v_delivery_successes: int = 0
    emergency_braking_vehicles: set[int] = field(default_factory=set)


def detect_threat(ego: State, neighbors: dict[int, Bsm], now: float, args: argparse.Namespace) -> Threat | None:
    ego_vx, ego_vy = velocity(ego.speed, ego.heading)
    dir_x, dir_y = velocity(1.0, ego.heading)
    best: Threat | None = None
    for other_id, bsm in neighbors.items():
        age = now - bsm.time
        if other_id == ego.id or age < 0 or age > args.bsm_max_age / 1000.0 + 1e-9:
            continue
        ovx, ovy = velocity(bsm.speed, bsm.heading)
        rx, ry = bsm.x + ovx * age - ego.x, bsm.y + ovy * age - ego.y
        diff = heading_difference(bsm.heading, ego.heading)
        candidate = None
        if diff <= FORWARD_HEADING_TOLERANCE_DEG:
            longitudinal = rx * dir_x + ry * dir_y
            lateral = abs(dir_x * ry - dir_y * rx)
            if 0.0 < longitudinal <= FORWARD_GAP_LIMIT_M and lateral <= FORWARD_LATERAL_LIMIT_M:
                other_along = ovx * dir_x + ovy * dir_y
                closing = ego.speed - other_along
                if closing >= MIN_FORWARD_CLOSING_MPS and longitudinal / closing <= args.reactive_same_lane_ttc:
                    room = max(longitudinal - FORWARD_STOP_BUFFER_M, 0.5)
                    candidate = Threat(other_id, True, longitudinal / closing, closing * closing / (2.0 * room),
                                       max(0.0, other_along), age)
        elif (MIN_CROSSING_ANGLE_DEG <= diff <= MAX_CROSSING_ANGLE_DEG and ego.speed >= CROSSING_MIN_SPEED_MPS
              and bsm.speed >= CROSSING_MIN_SPEED_MPS and math.hypot(rx, ry) <= CROSSING_RANGE_LIMIT_M):
            dvx, dvy = ovx - ego_vx, ovy - ego_vy
            vv = dvx * dvx + dvy * dvy
            if vv > 1e-6:
                tca = -(rx * dvx + ry * dvy) / vv
                if 0.0 <= tca <= args.reactive_crossing_tca:
                    dca = math.hypot(rx + dvx * tca, ry + dvy * tca)
                    if dca <= args.reactive_crossing_dca:
                        candidate = Threat(other_id, False, tca, ego.speed / (2.0 * max(tca, 0.1)), 0.0, age, dca)
        if candidate and (best is None or candidate.time_to_conflict < best.time_to_conflict):
            best = candidate
    return best


def crossing_vehicle_has_priority(ego: State, neighbors: dict[int, Bsm], now: float, max_age: float) -> bool:
    dir_x, dir_y = velocity(1.0, ego.heading)
    for other_id, bsm in neighbors.items():
        age = now - bsm.time
        if other_id == ego.id or age < 0 or age > max_age + 1e-9:
            continue
        if not MIN_CROSSING_ANGLE_DEG <= heading_difference(bsm.heading, ego.heading) <= MAX_CROSSING_ANGLE_DEG:
            continue
        ovx, ovy = velocity(bsm.speed, bsm.heading)
        rx, ry = bsm.x + ovx * age - ego.x, bsm.y + ovy * age - ego.y
        if math.hypot(rx, ry) > CLEARANCE_RANGE_M or rx * dir_x + ry * dir_y <= 0.0:
            continue
        if bsm.speed >= MOVING_SPEED_MPS or other_id < ego.id:
            return True
    return False


def read_scenario(path: Path) -> dict[str, str]:
    values = {}
    for line in path.read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if "=" in line:
            key, value = (part.strip() for part in line.split("=", 1))
            values[key] = value
    return values


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--path", type=Path, required=True, help="scenario.conf (scenario_type = sumo)")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("-t", dest="duration_ms", type=int, help="duration in ms (default: the scenario's)")
    parser.add_argument("--results-root", type=Path, required=True)
    parser.add_argument("--run-name", default="run")
    parser.add_argument("--sumo-route-file", help="route file relative to the scenario, replacing its routes")
    parser.add_argument("--unsafe-vehicle", type=int, help="ignores right-of-way and V2V warnings")
    parser.add_argument("--car-following-model", help="SUMO --default.carfollowmodel, e.g. W99")
    parser.add_argument("--reactive-v2x", action="store_true", help="drivers respond to received BSMs")
    parser.add_argument("--channel-model", choices=("disk", "ideal"), default="disk")
    parser.add_argument("--disk-range", type=float, default=300.0, help="unit-disk reception range in m")
    parser.add_argument("--step-length", type=float, default=0.1, help="SUMO step in s (TraCI default practice)")
    parser.add_argument("--pen-rate", type=float, default=1.0, help="fraction of vehicles with V2X")
    parser.add_argument("--bsm-max-age", type=int, default=300, help="ms")
    parser.add_argument("--reaction-model", choices=("human", "fixed"), default="human",
                        help="human: sampled reaction time; fixed: --reactive-reaction-delay")
    parser.add_argument("--reactive-reaction-delay", type=int, default=0, help="ms, with --reaction-model fixed")
    parser.add_argument("--reactive-same-lane-ttc", type=float, default=4.0)
    parser.add_argument("--reactive-crossing-tca", type=float, default=4.0)
    parser.add_argument("--reactive-crossing-dca", type=float, default=20.0)
    parser.add_argument("--trajectory-log-interval", type=int, default=100, help="ms; rounded up to the step")
    for flag in IGNORED_FLAGS:
        parser.add_argument(flag, help=argparse.SUPPRESS)
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    wall_start = time.monotonic()
    scenario = read_scenario(args.path)
    if scenario.get("scenario_type") != "sumo":
        raise SystemExit("only SUMO scenarios are supported")
    sumocfg = (args.path.parent / scenario["scenario_path"]).resolve()
    duration_s = (args.duration_ms if args.duration_ms is not None else int(scenario["duration"])) / 1000.0
    dt = args.step_length
    log_every = max(1, round(args.trajectory_log_interval / 1000.0 / dt))

    out_dir = args.results_root / f"{time.strftime('%Y-%m-%d_%H-%M-%S')}_{args.run_name}"
    out_dir.mkdir(parents=True)

    cmd = [str(SUMO_HOME / "bin" / "sumo"), "-c", str(sumocfg), "--step-length", f"{dt:g}",
           "--seed", str(args.seed), "--collision.action", "warn", "--collision.check-junctions", "true",
           "--no-step-log", "true", "--no-warnings", "true"]
    if args.car_following_model:
        cmd += ["--default.carfollowmodel", args.car_following_model]
    if args.sumo_route_file:
        route = (sumocfg.parent / args.sumo_route_file).resolve()
        if not route.exists():
            raise SystemExit(f"route file not found: {route}")
        cmd += ["--route-files", str(route)]
    traci.start(cmd)

    counters = Counters()
    rng_offsets = random.Random(args.seed + 3)
    next_bsm: dict[int, float] = {}
    equipped: dict[int, bool] = {}
    neighbors: dict[int, dict[int, Bsm]] = {}
    alerts: dict[int, AlertState] = {}
    braking: dict[int, Braking] = {}
    emergency_now: set[int] = set()
    colliding_pairs: set[tuple[int, int]] = set()
    active_hazards: set[tuple[int, int, bool]] = set()
    rows = {"trajectories": [], "safety_events": [], "collisions": [], "alert_events": [], "emergency_braking": []}

    def log_alert(now: float, ego_id: int, threat: Threat | None, event: str, decel: float = 0.0) -> None:
        rows["alert_events"].append({
            "time": f"{now:.3f}", "ego_id": ego_id, "other_id": threat.other_id if threat else "",
            "kind": ("forward" if threat.forward else "crossing") if threat else "", "event": event,
            "time_to_conflict_s": f"{threat.time_to_conflict:.4f}" if threat else "",
            "dca_m": f"{threat.dca:.4f}" if threat else "", "decel": f"{decel:.3f}",
            "bsm_age_s": f"{threat.bsm_age:.3f}" if threat else ""})

    def start_braking(vid: int, decel: float, target_speed: float) -> None:
        sumo_id = f"veh{vid}"
        decel = min(decel, traci.vehicle.getEmergencyDecel(sumo_id))
        original = braking[vid].original_speed_mode if vid in braking else traci.vehicle.getSpeedMode(sumo_id)
        traci.vehicle.setSpeedMode(sumo_id, original & ~SPEED_MODE_REGARD_MAX_DECEL)
        braking[vid] = Braking(max(0.0, target_speed), decel, original)

    def release_braking(vid: int) -> None:
        sumo_id = f"veh{vid}"
        if vid in braking:
            traci.vehicle.setSpeedMode(sumo_id, braking.pop(vid).original_speed_mode)
        traci.vehicle.setSpeed(sumo_id, -1.0)

    step = 0
    while traci.simulation.getTime() < duration_s - 1e-9:
        traci.simulationStep()
        step += 1
        now = traci.simulation.getTime()

        for sumo_id in traci.simulation.getDepartedIDList():
            vid = int(sumo_id[3:])
            if vid == args.unsafe_vehicle:
                traci.vehicle.setSpeedMode(sumo_id, 0)
            equipped[vid] = args.pen_rate >= 1.0 or keyed_uniform(args.seed, vid) < args.pen_rate
            next_bsm[vid] = now + rng_offsets.randint(0, 100) / 1000.0
            neighbors[vid] = {}
        for sumo_id in traci.simulation.getArrivedIDList():
            vid = int(sumo_id[3:])
            for table in (next_bsm, neighbors, alerts, braking):
                table.pop(vid, None)
            for table in neighbors.values():
                table.pop(vid, None)

        states: list[State] = []
        for sumo_id in traci.vehicle.getIDList():
            x, y = traci.vehicle.getPosition(sumo_id)
            states.append(State(int(sumo_id[3:]), x, y, traci.vehicle.getSpeed(sumo_id),
                                traci.vehicle.getAngle(sumo_id), traci.vehicle.getAcceleration(sumo_id),
                                traci.vehicle.getLaneID(sumo_id), traci.vehicle.getRoadID(sumo_id),
                                traci.vehicle.getLanePosition(sumo_id), traci.vehicle.getEmergencyDecel(sumo_id)))
        by_id = {s.id: s for s in states}
        counters.vehicle_seconds += dt * len(states)

        # Collisions, counted once per contiguous contact.
        pairs_now = set()
        for c in traci.simulation.getCollisions():
            key = tuple(sorted((int(c.collider[3:]), int(c.victim[3:]))))
            pairs_now.add(key)
            if key not in colliding_pairs:
                counters.collisions += 1
                rows["collisions"].append({"time": f"{now:.3f}", "collider_id": c.collider[3:],
                                           "victim_id": c.victim[3:], "type": c.type, "lane": c.lane,
                                           "collider_speed": c.colliderSpeed, "victim_speed": c.victimSpeed})
        colliding_pairs = pairs_now

        # Emergency braking onsets.
        braking_now = set()
        for s in states:
            threshold = EMERGENCY_BRAKE_FRACTION * s.emergency_decel
            if s.emergency_decel > 0 and s.accel <= -threshold:
                braking_now.add(s.id)
                if s.id not in emergency_now:
                    counters.emergency_brake_events += 1
                    counters.emergency_braking_vehicles.add(s.id)
                    rows["emergency_braking"].append({"time": f"{now:.3f}", "vehicle_id": s.id,
                                                      "acceleration": f"{s.accel:.4f}", "threshold": f"{-threshold:.4f}"})
        emergency_now = braking_now

        # BSM broadcast and reception.
        for s in states:
            if not equipped.get(s.id) or next_bsm.get(s.id, math.inf) > now + 1e-9:
                continue
            next_bsm[s.id] += 0.1
            for r in states:
                if r.id == s.id or not equipped.get(r.id):
                    continue
                counters.v2v_delivery_attempts += 1
                if args.channel_model == "ideal" or math.hypot(r.x - s.x, r.y - s.y) <= args.disk_range:
                    counters.v2v_delivery_successes += 1
                    neighbors[r.id][s.id] = Bsm(now, s.x, s.y, s.speed, s.heading)

        # Driver response to received BSMs.
        if args.reactive_v2x:
            max_age = args.bsm_max_age / 1000.0
            for ego in states:
                if not equipped.get(ego.id) or ego.id == args.unsafe_vehicle:
                    continue
                state = alerts.setdefault(ego.id, AlertState(
                    random.Random(f"driver:{args.seed}:{ego.id}"),
                    args.reactive_reaction_delay / 1000.0 if args.reaction_model == "fixed" else None))
                threat = detect_threat(ego, neighbors[ego.id], now, args)
                if threat:
                    state.last_threat = now
                    if not state.warned:
                        state.notify_warning(now)
                        counters.alerts_issued += 1
                        log_alert(now, ego.id, threat, "warned")
                    if state.can_brake(now):
                        decel = min(max(threat.required_decel, COMFORTABLE_DECEL),
                                    max(COMFORTABLE_DECEL, ego.emergency_decel))
                        escalate = state.braking and decel > state.commanded_decel + 0.5
                        if not state.braking or escalate:
                            start_braking(ego.id, decel, threat.target_speed)
                            if escalate:
                                counters.alert_escalations += 1
                                log_alert(now, ego.id, threat, "escalate", decel)
                            else:
                                counters.alert_brakes += 1
                                log_alert(now, ego.id, threat, "brake", decel)
                            state.braking, state.commanded_decel = True, decel
                        state.hold_until = now + ALERT_HOLD_S
                elif state.braking and now >= state.hold_until and \
                        crossing_vehicle_has_priority(ego, neighbors[ego.id], now, max_age):
                    state.hold_until = now + PRIORITY_RECHECK_S
                elif state.braking and now >= state.hold_until:
                    release_braking(ego.id)
                    counters.alert_releases += 1
                    log_alert(now, ego.id, None, "release")
                    state.braking = state.warned = False
                    state.commanded_decel = 0.0
                elif not state.braking and state.warned and now - state.last_threat >= ALERT_CLEAR_S:
                    state.warned = False

        # Ramp active braking at the commanded rate.
        for vid, b in braking.items():
            speed = by_id[vid].speed if vid in by_id else 0.0
            traci.vehicle.setSpeed(f"veh{vid}", max(b.target_speed, speed - b.decel * dt)
                                   if speed > b.target_speed else b.target_speed)

        if step % log_every:
            continue
        interval = log_every * dt
        for s in states:
            rows["trajectories"].append({"time": f"{now:.3f}", "vehicle_id": s.id, "sim_x": f"{s.x:.3f}",
                                         "sim_y": f"{s.y:.3f}", "edge_id": s.edge, "lane_id": s.lane,
                                         "lane_pos": f"{s.lane_pos:.3f}", "speed": f"{s.speed:.4f}",
                                         "heading": f"{s.heading:.4f}"})
        hazards_now = set()
        for i, a in enumerate(states):
            for b in states[i + 1:]:
                dx, dy = b.x - a.x, b.y - a.y
                distance = math.hypot(dx, dy)
                if distance <= 1e-6:
                    continue
                dvx, dvy = b.vx - a.vx, b.vy - a.vy
                closing = max(0.0, -(dx * dvx + dy * dvy) / distance)
                ttc = distance / closing if closing > 1e-6 else -1.0
                vv = dvx * dvx + dvy * dvy
                tca = dca = -1.0
                if vv > 1e-6:
                    tca = -(dx * dvx + dy * dvy) / vv
                    dca = math.hypot(dx + dvx * tca, dy + dvy * tca)
                same_lane = bool(a.lane) and a.lane == b.lane
                av, bv = math.hypot(a.vx, a.vy), math.hypot(b.vx, b.vy)
                angle = 0.0 if av < 1e-6 or bv < 1e-6 else math.degrees(
                    math.acos(max(-1.0, min(1.0, (a.vx * b.vx + a.vy * b.vy) / (av * bv)))))
                crossing = (not same_lane and a.edge and b.edge and a.edge != b.edge
                            and MIN_CROSSING_ANGLE_DEG <= angle <= MAX_CROSSING_ANGLE_DEG)
                hazard = distance < CLOSE_CALL_M
                relation = "same_lane" if same_lane else "proximity"
                ego_id, other_id = max(a.id, b.id), min(a.id, b.id)
                if same_lane and a.lane_pos != b.lane_pos:
                    follower, leader = (a, b) if b.lane_pos > a.lane_pos else (b, a)
                    gap = leader.lane_pos - follower.lane_pos
                    lane_closing = follower.speed - leader.speed
                    ego_id, other_id = follower.id, leader.id
                    if gap <= SAME_LANE_GAP_LIMIT_M and lane_closing >= MIN_FORWARD_CLOSING_MPS \
                            and gap / lane_closing <= METRIC_TTC_S:
                        hazard = True
                elif crossing:
                    relation = "crossing"
                    if distance <= CROSSING_RANGE_LIMIT_M and 0.0 <= tca <= METRIC_TCA_S and dca >= 0.0:
                        counters.min_crossing_tca_s = min(counters.min_crossing_tca_s, tca)
                        counters.min_crossing_dca_m = min(counters.min_crossing_dca_m, dca)
                        if dca <= METRIC_DCA_M:
                            hazard = True
                if ttc > 0.0:
                    counters.min_ttc_s = min(counters.min_ttc_s, ttc)
                if hazard:
                    key = (ego_id, other_id, same_lane)
                    hazards_now.add(key)
                    if key not in active_hazards:
                        counters.hazard_onsets += 1
                    counters.critical_exposure_s += interval
                if distance > SAFETY_LOG_RANGE_M and not hazard:
                    continue
                bsm = neighbors.get(ego_id, {}).get(other_id)
                fresh = bsm is not None and 0 <= now - bsm.time <= args.bsm_max_age / 1000.0 + 1e-9
                rows["safety_events"].append({
                    "time": f"{now:.3f}", "ego_id": ego_id, "other_id": other_id, "relation": relation,
                    "distance_m": f"{distance:.4f}", "ttc_s": f"{ttc:.4f}", "tca_s": f"{tca:.4f}",
                    "dca_m": f"{dca:.4f}", "closing_speed_mps": f"{closing:.4f}",
                    "crossing_angle_deg": f"{angle:.3f}", "same_lane": int(same_lane), "hazard": int(hazard),
                    "communication_available": int(fresh)})
        active_hazards = hazards_now

    traci.close()

    for name, data in rows.items():
        with (out_dir / f"{name}.csv").open("w", newline="") as f:
            fields = list(data[0]) if data else {
                "collisions": ["time", "collider_id", "victim_id", "type", "lane", "collider_speed", "victim_speed"],
                "emergency_braking": ["time", "vehicle_id", "acceleration", "threshold"],
            }.get(name, ["time"])
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(data)

    def finite(value: float) -> object:
        return value if math.isfinite(value) else ""

    metadata = {
        "result_dir": out_dir, "framework": "traci_baseline", "scenario_path": sumocfg,
        "sumo_route_file": args.sumo_route_file or "", "seed": args.seed, "step_length_s": dt,
        "car_following_model": args.car_following_model or "", "reactive_v2x": int(args.reactive_v2x),
        "channel_model": args.channel_model, "disk_range_m": args.disk_range, "v2x_penetration": args.pen_rate,
        "bsm_max_age_ms": args.bsm_max_age, "reaction_model": args.reaction_model,
        "reactive_reaction_delay_ms": args.reactive_reaction_delay, "unsafe_vehicle": "" if args.unsafe_vehicle is None else args.unsafe_vehicle,
        "duration_s": duration_s, "alerts_issued": counters.alerts_issued, "alerts_ignored": 0,
        "alert_brakes": counters.alert_brakes, "alert_escalations": counters.alert_escalations,
        "alert_releases": counters.alert_releases, "emergency_brake_events": counters.emergency_brake_events,
        "emergency_braking_vehicles": len(counters.emergency_braking_vehicles),
        "collisions": counters.collisions, "hazard_onsets": counters.hazard_onsets,
        "critical_exposure_s": round(counters.critical_exposure_s, 6),
        "min_crossing_dca_m": finite(counters.min_crossing_dca_m),
        "min_crossing_tca_s": finite(counters.min_crossing_tca_s), "min_ttc_s": finite(counters.min_ttc_s),
        "vehicle_seconds": round(counters.vehicle_seconds, 6),
        "v2v_delivery_attempts": counters.v2v_delivery_attempts,
        "v2v_delivery_successes": counters.v2v_delivery_successes,
        "v2v_delivery_drops": counters.v2v_delivery_attempts - counters.v2v_delivery_successes,
        "wall_clock_s": round(time.monotonic() - wall_start, 3),
    }
    with (out_dir / "metadata.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["parameter", "value"])
        writer.writerows(metadata.items())
    print(f"results: {out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
