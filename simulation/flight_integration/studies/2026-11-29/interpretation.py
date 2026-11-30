"""Build decision tables from complete routes and retain setup failures separately."""

from collections import Counter
from statistics import mean, median

from history import rows


def comparison_tables(assets):
    def read(name):
        path = assets / name
        return rows(path) if path.is_file() else []

    def fmt(records, field, multiplier=1):
        values = [float(r[field]) * multiplier for r in records if r.get(field)]
        return f"{mean(values):.1f}" if values else "—"

    flights = read("flight-summary.csv")
    by_case = {r["case"]: r for r in flights}
    pairs = read("feedforward-pairs.csv")
    actuation = {r["case"]: r for r in read("actuation-proxies.csv")}
    speed_rows = []
    for speed in ("0.2", "0.3", "0.4"):
        matches = [r for r in flights if r["name"] == "energy-proxy-" + speed]
        if not matches:
            continue
        complete = [r for r in matches if r["passed"] == "True"]
        proxy = [actuation[r["case"]] for r in complete if r["case"] in actuation]
        speed_rows.append(
            f"| {speed} | {len(complete)}/{len(matches)} | {fmt(complete, 'reverse_sil_rms_m', 100)} | {fmt(complete, 'route_gap_rms_m', 100)} | {fmt(complete, 'duration_s')} | {fmt(proxy, 'collective_command_seconds')} |"
        )
    lines = [
        "## Flight decisions and measured tradeoffs",
        "",
        "### Horizontal speed",
        "",
        "The paired shuttle used the same 2.4 m northbound leg, return, takeoff, landing and sensor seed at each speed. Each row represents one fresh flight. Motor-command seconds integrate the three commanded motor values over the airborne interval.",
        "",
        "| Speed (m/s) | Completed | Reverse SIL tracking RMS (cm) | Route model–SIL RMS (cm) | Duration (s) | Motor-command seconds |",
        "|---:|---:|---:|---:|---:|---:|",
        *speed_rows,
        "",
        "### Horizontal velocity feedforward",
        "",
        "Each geometry used two held-out sensor seeds. The table includes only pairs in which both routes completed. It gives the mean of the per-flight RMS values. The vertical-only route is a control because horizontal feedforward is zero there. No candidate changed either the production PX4 guidance or the companion allocation settings.",
        "",
        "| Route | Complete pairs / tested | Baseline SIL tracking RMS (cm) | Feedforward SIL tracking RMS (cm) | Baseline duration (s) | Feedforward duration (s) |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for name in ("fast", "mirror", "vertical", "diagonal"):
        all_pairs = [r for r in pairs if r["route"] == name]
        good = [
            r
            for r in all_pairs
            if r["baseline_passed"] == r["candidate_passed"] == "True"
        ]
        lines.append(
            f"| {name} | {len(good)}/{len(all_pairs)} | {fmt(good, 'baseline_sil_rms_m', 100)} | {fmt(good, 'candidate_sil_rms_m', 100)} | {fmt(good, 'baseline_s')} | {fmt(good, 'candidate_s')} |"
        )
    replay = read("observed-velocity-replay.csv")
    if replay:
        lines += [
            "",
            "The main flight table uses the nominal position-and-yaw replay. A second theoretical run used the horizontal velocity setpoint observed in the PX4 ULog for each of the sixteen flights. Both models sampled the same held position and yaw. Missing velocity and stale ULog samples used zero feedforward. The boot-to-host clock offset is the median telemetry offset. The sampled ULog limits the precision of setpoint change times.",
            "",
            "| Fast reverse, two seeds | SIL to reference (cm) | Theory to reference (cm) | Model–SIL agreement (cm) |",
            "|---|---:|---:|---:|",
        ]
        for mode in ("base", "candidate"):
            good = [
                r
                for r in replay
                if r["case"].startswith("ff-fast-" + mode + "-")
                and r["phase"] == "reverse"
            ]
            lines.append(
                f"| {mode} | {fmt(good, 'sil_tracking_rms_m', 100)} | {fmt(good, 'model_tracking_rms_m', 100)} | {fmt(good, 'model_sil_rms_m', 100)} |"
            )
        lines += [
            "",
            "On the fast return, feedforward improved tracking in both systems. The standalone guidance predicted more improvement than PX4 delivered. The vertical control flights had zero horizontal feedforward throughout. [Observed-velocity replays](sil_extended_experiments/observed-velocity-replay.csv)",
        ]
    if any(r["name"].startswith("continuous-") for r in flights):
        lines += [
            "",
            "### Continuous paths and allocator input timing",
            "",
            "Each curve ran in both orientations with sensor seed 103. Stop runs required a measured hold at each endpoint. Fly-through runs scheduled the first seven passages by time and required a measured hold at the eighth. The table gives the mean of complete-route position RMS values against the commanded path. The last column compares the trajectories directly. All three columns use the same overlapping samples. The standalone replay uses nominal sensor timing. [Aligned curve trajectories](sil_extended_experiments/curve-traces.csv)",
            "",
            "| Case | Complete / attempted | SIL tracking (cm) | Theory tracking (cm) | Model–SIL separation (cm) |",
            "|---|---:|---:|---:|---:|",
        ]
        groups = [
            (
                f"{curve}, {mode}",
                [f"continuous-{curve}-{sign}-{mode}" for sign in (-1, 1)],
            )
            for curve in ("circle", "eight")
            for mode in ("stop", "fly")
        ]
        groups += [
            (f"{source} input, {delay}", [f"allocator-age-{source}{suffix}"])
            for source in ("state", "target")
            for suffix, delay in (("", "30 ms"), ("-jitter", "alternating 0 and 60 ms"))
        ]
        for label, names in groups:
            group = [r for r in flights if r["name"] in names]
            good = [r for r in group if r["passed"] == "True"]
            lines.append(
                f"| {label} | {len(good)}/{len(group)} | {fmt(good, 'route_sil_rms_m', 100)} | {fmt(good, 'route_theory_rms_m', 100)} | {fmt(good, 'route_gap_rms_m', 100)} |"
            )
        timing = read("solver-input-timing.csv")
        if timing:
            lines += [
                "",
                "The allocator records the PX4 boot timestamps used by each transmitted solve. Subtracting the oldest state timestamp from the oldest target timestamp gives a positive value when the state is older. Percentiles cover transmitted solves during the route, including any completed prefix. [Source timestamp comparison](sil_extended_experiments/solver-input-timing.csv)",
                "",
                "| Case | Transmitted solves | 10th / median / 90th percentile (ms) |",
                "|---|---:|---:|",
            ]
            for row in timing:
                values = " / ".join(
                    f"{float(row[f'target_minus_state_p{q}_ms']):.0f}"
                    for q in (10, 50, 90)
                )
                lines.append(
                    f"| {row['case']} | {row['transmitted_solves']} | {values} |"
                )
        passage = read("scheduled-passages.csv")
        wrong = [r for r in passage if r["held_instead"]]
        repeats = [r for r in passage if r["repeat_of"] in {x["case"] for x in wrong}]
        if wrong:
            checked = sum(
                r["passed"] == "True" and r["scheduled"] == r["timed"] for r in repeats
            )
            lines += [
                "",
                f"In {len(wrong)} earlier flights, a scheduled passage became a measured hold when the decimal endpoint fell either side of the floating-point equality check. The study harness now compares endpoints with a 1e-12 m tolerance. The measured-arrival radius remains 0.055 m. Of {len(repeats)} same-seed repetitions, {checked} completed with every scheduled passage recorded as timed. [Per-flight passage audit](sil_extended_experiments/scheduled-passages.csv)",
            ]
    phases = {(r["case"], r["phase"]): r for r in read("phase-summary.csv")}
    directions = read("directional-legs.csv")
    lines += [
        "",
        "### Body direction in SIL and theory",
        "",
        "A 180° launch-heading reversal and reversed order of the world-frame legs give each completed flight one forward and one rearward sample at 0.40 m/s. Columns are medians of leg RMS values. Model–SIL agreement measures the separation of the two trajectories on the same reference.",
        "",
        "| Direction of motion in body frame | Legs | SIL to reference (cm) | Theory to reference (cm) | Model–SIL agreement (cm) |",
        "|---|---:|---:|---:|---:|",
    ]
    for direction in ("forward", "rearward"):
        group = [
            phases[(r["case"], r["leg"])]
            for r in directions
            if r["body_direction"] == direction
        ]
        cells = [
            f"{100 * median(float(r[k]) for r in group):.1f}" if group else "—"
            for k in ("sil_rms_m", "theory_rms_m", "gap_rms_m")
        ]
        lines.append(f"| {direction} | {len(group)} | " + " | ".join(cells) + " |")
    each = {}
    for r in directions:
        each.setdefault(r["case"], {})[r["body_direction"]] = float(r["sil_rms_m"])
    complete = [v for v in each.values() if len(v) == 2]
    if complete:
        gaps = [100 * (v["rearward"] - v["forward"]) for v in complete]
        lines += [
            "",
            f"Rearward flight had higher SIL tracking RMS in {sum(x > 0 for x in gaps)}/{len(gaps)} matched flights. The paired increase ranged from {min(gaps):.1f} to {max(gaps):.1f} cm.",
        ]
    lines += [
        "",
        "### Wind and gusts",
        "",
        "Two opposite ground tracks used the same launch heading. The NED wind direction is fixed for both flights. The return leg reverses the sign of along-track wind. RMS and duration cover complete routes. Individual prefixes and matched-disturbance theory results are available in the CSVs.",
        "",
        "| Air motion in NED | Completed | Route SIL tracking RMS (cm) | Duration (s) |",
        "|---|---:|---:|---:|",
    ]
    for prefix, label in [
        ("still", "Still air"),
        ("head", "2 m/s south"),
        ("tail", "2 m/s north"),
        ("cross", "2 m/s east"),
        ("gust", "East–west sinusoid, 2 m/s peak"),
    ]:
        group = [
            r
            for r in flights
            if r["name"] in (f"plant-{prefix}-north", f"plant-{prefix}-south")
        ]
        good = [r for r in group if r["passed"] == "True"]
        lines.append(
            f"| {label} | {len(good)}/{len(group)} | {fmt(good, 'route_sil_rms_m', 100)} | {fmt(good, 'duration_s')} |"
        )
    pad = [
        r
        for r in read("wind-pad-observations.csv")
        if r["route_started"] == "False"
        and "after-hover" not in r["case"]
        and "four-contacts" not in r["case"]
    ]
    if pad:
        lines += [
            "",
            f"{len(pad)} wind trials stopped before the route started. Peak absolute roll on the pad ranged from {min(float(r['peak_abs_roll_deg']) for r in pad):.1f}° to {max(float(r['peak_abs_roll_deg']) for r in pad):.1f}° in those trials. [Gazebo pad motion and final preflight diagnostic](sil_extended_experiments/wind-pad-observations.csv)",
        ]
    follow_wind = [r for r in flights if r["name"].endswith("-after-hover")]
    if follow_wind:
        lines += [
            "",
            "For conditions that stopped on the pad, an additional run enabled the identical wind only after Gazebo truth satisfied the existing hover-arrival check. The actuator limits, wind amplitude and PX4 arming checks remained fixed. The plugin recorded the actual wind-onset time for the theoretical replay.",
            "",
            "| Wind case after hover | Completed | Last phase | Route SIL RMS (cm), complete only |",
            "|---|---|---|---:|",
        ]
        for r in follow_wind:
            lines.append(
                f"| {r['case']} | {r['passed']} | {r['last_phase']} | {fmt([r] if r['passed'] == 'True' else [], 'route_sil_rms_m', 100)} |"
            )
    feet = [r for r in flights if r["name"].endswith("-four-contacts")]
    if feet:
        lines += [
            "",
            "The standard synthetic airframe rests on one 0.25 m radius collision sphere. A separate contact-geometry comparison added four small 0.025 m radius feet at ±0.18 m longitudinal and ±0.12 m lateral distance. All four soles were tangent to the original pad level. The vehicle inertia, aerodynamic forces, wind from startup and controller settings were identical. These are study dimensions. The aircraft landing-gear dimensions have not been measured.",
            "",
            "| 2 m/s wind with four added contacts | Route started | Completed | Last phase | Peak pad roll (°) |",
            "|---|---|---|---|---:|",
        ]
        measured_pad = {r["case"]: r for r in read("wind-pad-observations.csv")}
        for r in feet:
            v = measured_pad.get(r["case"], {})
            peak = float(v["peak_abs_roll_deg"]) if v else None
            lines.append(
                f"| {r['case']} | {v.get('route_started', '—')} | {r['passed']} | {r['last_phase']} | {f'{peak:.2f}' if peak is not None else '—'} |"
            )
    fault = read("fault-summary.csv")
    lines += [
        "",
        "### Interrupted signals",
        "",
        "The route driver interrupted either the allocator process or the stream of position setpoints to PX4. PX4 can continue producing internal demands during a brief external setpoint interruption. Durations below are measured on the host. A sampled reason code is evidence that the fault occurred. A sparse shell observation can miss a transient.",
        "",
        "| Interrupted source | Nominal (ms) | Stimulus recorded / attempts | Observed range (ms) | Reason 4 observed | Landing verified | Disarm verified |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for which in ("allocator", "target"):
        for ms in (160, 320):
            group = [
                r
                for r in fault
                if r["which"] == which
                and round(1000 * float(r["duration"])) == ms
                and "repeat" not in r["case"]
            ]
            actual = [
                1000 * float(r["observed_interruption_s"])
                for r in group
                if r.get("observed_interruption_s")
            ]
            span = f"{min(actual):.0f}–{max(actual):.0f}" if actual else "—"
            yes = lambda key: sum(r.get(key) == "True" for r in group)
            lines.append(
                f"| {which} | {ms} | {yes('stimulus_recorded')}/{len(group)} | {span} | {yes('reason4_observed')} | {yes('final_landing_verified')} | {yes('final_disarm_verified')} |"
            )
    validated = read("fault-input-validation.csv")
    if validated:
        air = [
            r
            for r in validated
            if r["armed_at_start"] == "True" and r["landed_at_start"] == "False"
        ]
        settled = [r for r in validated if "-settled-hover-" in r["case"]]
        valid_hold = [
            r
            for r in settled
            if r in air
            and r["previous_solve_age_ms"]
            and float(r["previous_solve_age_ms"]) < 100
        ]
        lines += [
            "",
            f"PX4 was armed and its land detector reported airborne when {len(air)}/{len(validated)} interruptions started. The route's first hover phase includes launch. Four further trials applied the same stimuli after reaching an already established hover. {len(valid_hold)}/{len(settled)} of these started airborne with a solve in the preceding 100 ms. [Stimulus, solve gap and flight state](sil_extended_experiments/fault-input-validation.csv)",
        ]
    measured = read("native-wrench-replay.csv")
    if measured:
        lines += [
            "",
            "### Physics replay over a complete leg",
            "",
            "Both replays start from the same Gazebo state and use every native physics interval. The first reevaluates the force model, orientation and rates open loop from the nine applied commands. The second integrates the recorded force using the recorded attitude, gravity and mass, with a semi-implicit translational update. The latter isolates the translational force balance. Ground-contact reactions are outside the logged aerodynamic and propulsion wrench.",
            "",
            "| Flight | Leg | Duration (s) | Independent model endpoint error (m) | Recorded force and attitude endpoint error (mm) |",
            "|---|---|---:|---:|---:|",
        ]
        for r in measured:
            if r["phase"] not in ("forward", "reverse"):
                continue
            lines.append(
                f"| {r['case']} | {r['phase']} | {float(r['phase_s']):.2f} | {float(r['matched_tick_model_endpoint_m']):.3f} | {1000 * float(r['recorded_wrench_attitude_endpoint_m']):.3f} |"
            )
        lines += [
            "",
            "[Native-tick and recorded-force replay](sil_extended_experiments/native-wrench-replay.csv) · [Rollouts at three integration step ceilings](sil_extended_experiments/plant-rollouts.csv)",
        ]
    stopped = Counter(r["stop_class"] for r in flights if r["passed"] != "True")
    lines += [
        "",
        "### Incomplete routes and measurement limits",
        "",
        "Recorded stop categories were "
        + ", ".join(f"{n} {kind}" for kind, n in stopped.most_common())
        + ". Fault detection, route completion and final disarm are recorded separately. A run stopped by the host pacing gate does not determine a vehicle tracking limit.",
    ]
    original = by_case.get("takeoff-0.3-s103")
    corrected = by_case.get("takeoff-0.3-hold20-corrected-s103")
    if original and corrected:
        outcome = (
            "landed and disarmed"
            if corrected["passed"] == "True"
            else "stopped at " + corrected["last_phase"]
        )
        lines += [
            "",
            f"The first extended hover requested 20 seconds inside the arrival radius with only a 20-second acquisition window. The repeat allowed time to enter the radius as well as time to hold. With the original 5.5 cm criterion, the repeat {outcome}.",
        ]
    lines += [
        "",
        "The signed error, motor output and phase tables support desktop tuning comparisons. Bench calibration of thrust, CG, reverse-flow aerodynamic forces and electrical power would establish how far those results transfer to the aircraft.",
        "",
    ]
    return "\n".join(lines)
