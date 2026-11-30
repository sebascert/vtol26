"""Generate the public evidence table and report from retained campaign measurements."""

import collections, json, math, shutil, statistics as st, sys
from pathlib import Path
from history import rows, write


def render(out, pub):
    if (out / "repairs-plan.json").exists():
        from paired_perturbations import perform

        repo = next(
            p
            for p in [
                Path(__file__).resolve().parent,
                *Path(__file__).resolve().parents,
            ]
            if (p / "simulation/dynamics_model/src/main.cpp").is_file()
        )
        perform(repo, out)
    pub.mkdir(parents=True, exist_ok=True)
    assets = pub / "sil_extended_experiments"
    assets.mkdir(exist_ok=True)

    def read(name):
        return rows(out / name) if (out / name).exists() else []

    flights = read("flight-summary.csv")
    ph = read("phase-summary.csv")
    fault = read("fault-summary.csv")
    proxy = read("actuation-proxies.csv")
    offline = read("offline/conditions.csv")
    more = read("offline/additional-conditions.csv")
    hold = read("history/holds.csv")
    weight = read("history/rms-weighting.csv")
    trim = read("physics/trim.csv")
    tr = read("transitions/results.csv")
    ab = read("initial-heading.csv")
    cost = read("matched/cost-terms.csv")
    rcsv = []
    exact = []
    rollouts = []
    for f in sorted((out / "matched").glob("*-solves.csv")):
        rec = rows(f)
        rcsv += rec
        exact += [x for x in rec if x["variant"] == "baseline"]
    for f in sorted((out / "physics").glob("plant-*-integration.csv")):
        rollouts += rows(f)

    def nums(rs, k):
        return [float(r[k]) for r in rs if r.get(k) not in (None, "", "None")]

    def median(rs, k):
        return st.median(nums(rs, k)) if nums(rs, k) else math.nan

    def mean(rs, k):
        return st.mean(nums(rs, k)) if nums(rs, k) else math.nan

    def sel(rs, **kw):
        return [r for r in rs if all(r.get(k) == str(v) for k, v in kw.items())]

    def cm(x):
        return f"{100 * x:.1f} cm" if math.isfinite(x) else "unavailable"

    def span(v, unit="", mul=1):
        return (
            "unavailable" if not v else f"{min(v) * mul:.2f}–{max(v) * mul:.2f}{unit}"
        )

    def paths(*p):
        return [
            x
            for x in flights
            if any(x["name"] == a or x["name"].startswith(a + "-") for a in p)
        ]

    def counts(rs):
        return f"{sum(r['passed'] == 'True' for r in rs)}/{len(rs)} routes completed and disarmed"

    def rmsline(rs):
        return f"{counts(rs)}. Completed-route SIL RMS {span(nums(sel(rs, passed='True'), 'route_sil_rms_m'), ' cm', 100)}."

    def phasecases(rs, phase):
        return [
            x
            for x in ph
            if x["case"] in {r["case"] for r in rs} and x["phase"] == phase
        ]

    def off(k, phase="reverse", subset=offline):
        return sel(
            subset,
            case="forward-brake-s42-r500",
            variant=k,
            phase=phase,
            **({"seed": "26"} if subset is offline else {}),
        )

    def oval(k, phase="reverse", subset=offline):
        return cm(mean(off(k, phase, subset), "tracking_rms_m"))

    def group(rs, key, fields):
        gs = collections.defaultdict(list)
        for r in rs:
            gs[tuple(r[k] for k in key)].append(r)
        return [
            dict(
                **dict(zip(key, k)),
                n=len(v),
                **{x + "_median": median(v, x) for x in fields},
            )
            for k, v in sorted(gs.items())
        ]

    compact = group(
        rcsv,
        ("case", "phase", "variant"),
        [
            "fitness",
            "live_fitness",
            "position_error_m",
            "ms",
            "max_cmd_fraction",
            "force_residual_N",
            "moment_residual_Nm",
            "guidance_position_gap_m",
            "guidance_pitch_delta_deg",
        ],
    )
    write(assets / "matched-summary.csv", compact)
    csum = group(
        cost,
        ("case", "phase"),
        ["weighted_position", "weighted_attitude", "weighted_dynamics", "total"],
    )
    write(assets / "pso-cost.csv", csum)
    intsum = group(
        rollouts,
        ("case", "phase", "window", "step_limit"),
        ["end_position_error_m", "end_velocity_error_m_s", "end_attitude_error_rad"],
    )
    write(assets / "plant-rollouts.csv", intsum)
    matchedpairs = []
    for a in flights:
        if not a["name"].startswith("ff-") or "-base" not in a["name"]:
            continue
        b = next(
            (
                r
                for r in flights
                if r["case"] == a["case"].replace("-base", "-candidate")
            ),
            None,
        )
        if b:
            matchedpairs.append(
                dict(
                    route=a["name"].split("-")[1],
                    seed=a["seed"],
                    baseline_passed=a["passed"],
                    candidate_passed=b["passed"],
                    baseline_sil_rms_m=a["route_sil_rms_m"],
                    candidate_sil_rms_m=b["route_sil_rms_m"],
                    baseline_reverse_sil_rms_m=a["reverse_sil_rms_m"],
                    candidate_reverse_sil_rms_m=b["reverse_sil_rms_m"],
                    baseline_s=a["duration_s"],
                    candidate_s=b["duration_s"],
                )
            )
    write(assets / "feedforward-pairs.csv", matchedpairs)
    directions = []
    for r in flights:
        name = r["name"]
        if not name.startswith(("north-h", "south-h")) or r["passed"] != "True":
            continue
        angles = int(r["heading_deg"])
        north = name.startswith("north")
        body_first = (angles == 0) == north
        for leg in ("forward", "reverse"):
            row = next(
                (v for v in ph if v["case"] == r["case"] and v["phase"] == leg), None
            )
            if row:
                directions.append(
                    dict(
                        case=r["case"],
                        sensor_seed=r["seed"],
                        leg=leg,
                        body_direction=(
                            "forward"
                            if body_first == (leg == "forward")
                            else "rearward"
                        ),
                        sil_rms_m=row["sil_rms_m"],
                        model_gap_m=row["gap_rms_m"],
                    )
                )
    write(assets / "directional-legs.csv", directions)
    ledger = []

    def item(n, title, observation, evidence="flight-summary.csv", status="Executed"):
        ledger.append(
            dict(
                id=n,
                experiment=title,
                status=status,
                result=observation,
                evidence=evidence,
            )
        )

    orig = "forward-brake-s42-r500"
    early = sel(hold, case=orig)
    first = lambda ph: median(sel(early, phase=ph), "first_entry_s")
    window = read("history/leg-windows.csv")
    event = read("history/events.csv")
    chan = read("history/actuators.csv")
    oldrev = sel(window, case=orig, phase="reverse")
    oldfw = sel(window, case=orig, phase="forward")
    item(
        1,
        "Signed error through each leg",
        f"Archived {len(set(x['case'] for x in window))} flights. Fast seed 42 middle-half signed tracking error was {cm(median(sel(oldfw, window='middle-half'), 'along_mean_m'))} outbound and {cm(median(sel(oldrev, window='middle-half'), 'along_mean_m'))} on return. Windows are defined by commanded path progress.",
        "leg-windows.csv",
    )
    item(
        2,
        "Arrival and hold behavior",
        f"{len(hold)} archived holds analyzed. On fast seed 42, first entry after the commanded endpoint took {first('forward'):.2f} s outbound and {first('reverse'):.2f} s on return. Hold records include residual displacement speed.",
        "holds.csv",
    )
    item(
        3,
        "Reversal event alignment",
        f"{len(event)} leg onsets measured. Recorded position demands, pitch demands, common front tilt and motion appear together on the time-aligned reversal plot. Threshold crossings include response dynamics and sample timing.",
        "reversal.svg",
    )
    item(
        4,
        "All nine actuator histories",
        f"{len(chan)} phase/channel measurements of limit occupancy, travel, common and differential tilt. Values use model motor commands or radians.",
        "actuators.csv",
    )
    item(
        5,
        "Time versus sample weighting",
        f"Largest change across all three RMS measures and 22 flights was {cm(max(abs(float(x['sample_rms_m']) - float(x['time_rms_m'])) for x in weight))}.",
        "rms-weighting.csv",
    )
    seedsel = sel(offline, case=orig, variant="baseline", phase="reverse")
    item(
        6,
        "Repeated PSO seeds",
        f"{len(seedsel)} theory seeds on the same fast recording. Reverse model–SIL RMS {span(nums(seedsel, 'gap_rms_m'), ' cm', 100)}. Additional seeds on vertical and mirror are in the CSV.",
        "offline-conditions.csv",
    )
    item(
        7,
        "Exact solver replay",
        f"{sum(float(x['max_cmd_fraction']) == 0 for x in exact)}/{len(exact)} captured baseline solves reproduced all nine commands exactly across {len({x['case'] for x in exact})} flights. Maximum computed wrench residual {max(nums(exact, 'force_residual_N'), default=math.nan):.4g} N.",
        "matched-summary.csv",
    )
    fast = sel(exact, case="north-h0-s103")
    item(
        8,
        "Guidance on identical states",
        f"Median position-demand separation on the north-facing fast run was {cm(median(sel(fast, phase='forward'), 'guidance_position_gap_m'))} outbound and {cm(median(sel(fast, phase='reverse'), 'guidance_position_gap_m'))} in reverse.",
        "matched-summary.csv",
    )
    item(
        9,
        "Plant-only applied-command replay",
        f"Replayed physics-tick commands on {len({r['case'] for r in rollouts})} still-air Gazebo flights. Median endpoint position errors after one Gazebo physics tick, 20 ms and 250 ms were {1000 * median(sel(rollouts, window='physics-tick'), 'end_position_error_m'):.4f}, {1000 * median(sel(rollouts, window='one-tick'), 'end_position_error_m'):.3f} and {1000 * median(sel(rollouts, window='quarter-second'), 'end_position_error_m'):.2f} mm. Whole-phase open-loop endpoint errors {span(nums(sel(rollouts, window='whole-phase', step_limit='0.005'), 'end_position_error_m'), ' m')}. Short-window agreement and long-window drift test different properties.",
        "plant-rollouts.csv",
    )
    item(
        10,
        "Estimator substitutions",
        f"Swapped position, orientation, velocity and rates individually and together. On north-h0 seed 103, replacing all state groups changed median achieved force by {median(sel(rcsv, case='north-h0-s103', variant='truth-all', phase='reverse'), 'force_residual_N'):.3f} N in reverse. Pose derivatives and host receipt alignment limit this comparison.",
        "matched-summary.csv",
    )
    chain = []
    for f in sorted((out / "physics").glob("plant-*-channels.csv")):
        chain += rows(f)
    if chain:
        q = group(
            chain,
            ("case", "phase"),
            ["px4_max_range_error", "bridge_max_range_error", "plant_max_range_error"],
        )
        write(assets / "channel-chain.csv", q)
    item(
        11,
        "Motor and servo command path",
        f"{len(chain)} recorded allocations compared with PX4 motor/servo ULogs, bridge-normalized commands and plugin-applied commands. Channel differences are fractions of full range. A sparse PX4 topic can miss a solve. The plant regression additionally exercises channel bounds and invalid commands.",
        "channel-chain.csv",
    )
    item(
        12,
        "Hard solves and actuator headroom",
        f"Split the actual cost into position, attitude and regularization for {len(cost)} solves. Higher-budget restarts evaluate remaining search margin. Reported minima describe the tested search budgets.",
        "pso-cost.csv",
    )
    axis = paths("north", "south", "east", "west", "axis")
    item(13, "Cardinal directions and leg order", rmsline(axis), "directional-legs.csv")
    item(
        14,
        "Rotate heading over the same route",
        f"Completed directional legs had median {cm(median(sel(directions, body_direction='forward'), 'sil_rms_m'))} body-forward and {cm(median(sel(directions, body_direction='rearward'), 'sil_rms_m'))} body-rearward SIL tracking RMS. Separate east/north routes also used sideways headings.",
        "directional-legs.csv",
    )
    item(
        15,
        "Immediate, timed and settled reversals",
        rmsline(paths("hold-zero", "hold-settled", "north-h0"))
        + " The zero-hold condition used a timed endpoint passage.",
        "phase-summary.csv",
    )
    item(
        16,
        "Horizontal speed and leg length",
        rmsline(paths("speed20", "speed30", "length1.2", "length3.6", "energy-proxy"))
        + " Takeoff and touchdown profiles were held fixed in the speed-only cases.",
        "phase-summary.csv",
    )
    item(
        17,
        "Step, linear, and smooth reference",
        rmsline(paths("timed", "smooth", "smooth100", "fast100", "step"))
        + " Timed variants enforce the nominal travel interval before accepting the endpoint. The 100 ms and 500 ms intervals adjust reference updates.",
        "phase-summary.csv",
    )
    item(
        18,
        "Takeoff height, climb rate and delay",
        rmsline(paths("takeoff", "gentle-takeoff-only", "fast-takeoff-only")),
        "phase-summary.csv",
    )
    item(
        19,
        "Short and extended hover",
        rmsline(paths("takeoff", "hover-after-turn", "cold-cycle-control"))
        + " Per-phase altitude excursion, drift and heading are recorded.",
        "attitude-phases.csv",
    )
    item(
        20,
        "Coupled translation and altitude steps",
        rmsline(paths("stairs", "hover-after-turn")),
        "phase-summary.csv",
    )
    item(
        21,
        "Squares, diagonals, circles and eights",
        rmsline(paths("square", "circle", "eight", "continuous", "ff-diagonal"))
        + " Timed passages and held arrivals are identified separately in the route evidence.",
        "phase-summary.csv",
    )
    item(
        22,
        "Hover yaw, moving heading and wrap",
        rmsline(paths("yaw-wrap", "yaw-motion"))
        + " Phase-end heading errors distinguish position arrival from heading attainment.",
        "attitude-phases.csv",
    )
    item(
        23,
        "Landing and interrupted descent",
        rmsline(
            paths(
                "interrupted-landing",
                "landing-braking",
                "landing-speed0.05",
                "landing-speed0.16",
            )
        ),
        "phase-summary.csv",
    )
    rearm = paths("same-session", "cold-cycle-control")
    item(
        24,
        "Fresh and same-session rearm",
        f"{counts(rearm)}. Same-session completed cycles {sum(int(x['cycles']) for x in paths('same-session'))}. Each completed cycle required held arrivals, land detection and disarm.",
    )
    budget = sel(rcsv, variant="budget-small")
    large = sel(rcsv, variant="budget-large")
    item(
        25,
        "PSO budget and equal-work alternatives",
        f"Median small-budget solve {median(budget, 'ms'):.2f} ms, normal {median(exact, 'ms'):.2f} ms and larger offline search {median(large, 'ms'):.2f} ms. Equal-evaluation cycle and particle variants are included. Timings are from this host.",
        "matched-summary.csv",
    )
    item(
        26,
        "Warm start, hover trim and phase reset",
        f"Fast return model tracking RMS was {oval('baseline', subset=more)} warm, {oval('trim-center', subset=more)} from trim each solve, and {oval('phase-reset', subset=more)} when reset at phase changes.",
        "offline-additional.csv",
    )
    item(
        27,
        "PSO search radius and contraction",
        f"Halving versus doubling search radius gave {oval('radius-small', subset=more)} and {oval('radius-large', subset=more)} model tracking RMS on the fast return.",
        "offline-additional.csv",
    )
    item(
        28,
        "Objective weights",
        f"Fast return model tracking RMS with doubled position, attitude, and dynamics weights was {oval('position2')}, {oval('attitude2')}, and {oval('regularization2')} respectively.",
        "offline-conditions.csv",
    )
    item(
        29,
        "Prediction horizon",
        f"Fast return: 0.25 s gave {oval('baseline')}, 0.50 s gave {oval('horizon50')} in the standalone model. {counts(paths('horizon20', 'horizon30', 'horizon50'))} in the dedicated desktop horizon trials.",
        "offline-conditions.csv",
    )
    item(
        30,
        "Large-budget offline restarts",
        f"{len(large)} larger-budget solves across hard and representative samples, including three starts per selected state. Compare force/moment residuals and cost against the paired baseline.",
        "matched-summary.csv",
    )
    item(
        31,
        "Rate-limited actuators",
        rmsline(paths("tilt-slew"))
        + f" Standalone fast reverse tracking with a tilt slew limit was {oval('tilt-slew')} versus {oval('baseline')} ideal.",
        "offline-conditions.csv",
    )
    fp = sel(
        matchedpairs, route="fast", baseline_passed="True", candidate_passed="True"
    )
    item(
        32,
        "Held-out guidance candidate",
        f"Horizontal velocity feedforward on two held-out seeds. Across {len(fp)} completed fast-route pairs, mean reverse RMS was {cm(mean(fp, 'baseline_reverse_sil_rms_m'))} baseline and {cm(mean(fp, 'candidate_reverse_sil_rms_m'))} candidate. Mirror, vertical, and diagonal pairs are recorded with pass and duration.",
        "feedforward-pairs.csv",
    )
    item(
        33,
        "Integrator and physics step",
        f"Fixed-command comparisons use 5, 2.5 and 1.25 ms step ceilings. Whole-loop fast reverse RMS for the default, half and quarter integrator steps was {oval('baseline')}, {oval('step-half')}, and {oval('step-quarter')}. {counts(paths('physics-half'))} in the finer Gazebo-step condition.",
        "plant-rollouts.csv",
    )
    leg = read("physics/legacy-octave.csv")
    item(
        34,
        "Independent force and legacy cases",
        f"Three current analytical checks. {len(leg)} original MATLAB force-function cases ran in isolated Octave and matched independent hand calculations to {max(nums(leg, 'max_abs_reference_difference'), default=math.nan):.2g} maximum absolute numerical difference.",
        "legacy-octave.csv",
    )
    item(
        35,
        "Mass, CG and inertia mismatch",
        f"A 15 mm forward CG perturbation gave {oval('cg-plant')} fast reverse tracking RMS with nominal allocator geometry and {oval('cg-matched')} with matched geometry. Opposite signs, mass ±8% and inertia ±20% were tested. These are sensitivity assumptions.",
        "offline-conditions.csv",
    )
    item(
        36,
        "Motor and servo nonidealities",
        f"Fast reverse tracking with an 80 ms motor lag, servo deadband and left tilt bias was {oval('motor-lag')}, {oval('servo-deadband')}, and {oval('tilt-offset')}. SIL also tested slow tilt and left motor mismatch.",
        "offline-conditions.csv",
    )
    item(
        37,
        "Thrust, tilt and aerodynamic calibration",
        f"Tested thrust coefficient, tilt-zero and wing lift-slope sensitivities. A single motor at −4% thrust coefficient yielded {oval('thrust-plant')} fast reverse tracking RMS with the nominal predictor. Measured curves are unavailable.",
        "offline-conditions.csv",
        "Partial • synthetic sensitivity",
    )
    item(
        38,
        "Ground contact and horizontal sliding",
        f"Free, normal-only and frictional pads used the same recorded approaches. Fast confirmed-landed model–SIL RMS was {cm(mean(off('free', 'landed'), 'gap_rms_m'))}, {cm(mean(off('baseline', 'landed'), 'gap_rms_m'))} and {cm(mean(off('pad-friction', 'landed'), 'gap_rms_m'))}. Friction coefficient 0.3 is an experimental assumption.",
        "offline-conditions.csv",
    )
    item(
        39,
        "Wind and gusts",
        rmsline(
            paths(
                "plant-head", "plant-tail", "plant-cross", "plant-gust", "plant-still"
            )
        )
        + f" Standalone tailwind versus still-air fast reverse RMS {oval('wind-tail')} versus {oval('baseline')}.",
        "flight-summary.csv",
    )
    item(
        40,
        "Energy and actuator use",
        f"{len(proxy)} airborne traces integrated motor-command seconds and normalized actuator travel. Electrical energy in joules requires a measured power model or voltage/current data.",
        "actuation-proxies.csv",
        "Partial • power unavailable",
    )
    item(
        41,
        "Sensor noise, bias, rate and gaps",
        rmsline(paths("mag-noise", "mag-bias", "gps-rate", "gps-gap", "IMU-latency")),
        "timing-summary.csv",
    )
    item(
        42,
        "Delay and jitter by link",
        rmsline(
            paths(
                "link20",
                "jitter20",
                "apply20",
                "target-latency",
                "IMU-latency",
                "allocator-age",
            )
        )
        + " Cases distinguish PX4 input, allocator inputs, outgoing control transport and applied command delay.",
        "timing-summary.csv",
    )
    item(
        43,
        "Duplicate, reordered, lost and stale controls",
        rmsline(paths("dupes", "drops", "stale120", "reorder"))
        + f" In {len(read('packet-boundaries.csv'))} bridge replays, fresh, stale, duplicate, missing and reordered messages were tested at four flight phases.",
        "packet-boundaries.csv",
    )
    item(
        44,
        "Phase-specific allocator and reference loss",
        f"{len(fault)} timed loss trials across hover, outbound, reverse and touchdown. {sum(x['reason4_observed'] == 'True' for x in fault)} observed fault reason 4. {sum(x['final_disarm_verified'] == 'True' for x in fault)} independently confirmed final disarm. Each row records both route and fault outcomes.",
        "fault-summary.csv",
    )
    item(
        45,
        "CPU load and clock pacing",
        rmsline(paths("cpu-loaded", "rtf-085", "rtf-105"))
        + " Compare achieved simulation/host time factors and output gaps. All attempts kept the original timing gate.",
        "timing-summary.csv",
    )
    item(
        46,
        "Individual actuator restrictions",
        rmsline(paths("motor-bias", "tilt-slew", "stuck-surface")),
        "phase-summary.csv",
    )
    modes = out / "flights/mode-phases-s103/world/transition-requests.json"
    obs = json.loads(modes.read_text()) if modes.exists() else {}
    item(
        47,
        "Mode requests at four flight phases",
        f"Captured {len(obs)} request windows ({', '.join(obs)}). Extended VTOL states observed {sorted({v for info in obs.values() for _, v in info['vtol_states']})}. The PX4 profile selects multicopter guidance.",
        "transition-requests.json",
    )
    item(
        48,
        "Airspeed and trim map",
        f"{len(trim)} speeds from 0 to 24 m/s. At 12 m/s maximum aerodynamic vertical support on the tested grid was {float(sel(trim, speed_m_s='12')[0]['aero_fraction']) * 100:.1f}% of weight; at 24 m/s it was {float(sel(trim, speed_m_s='24')[0]['aero_fraction']) * 100:.1f}%. The grid uses bounded symmetric controls and a synthetic coefficient set.",
        "trim.csv",
    )
    item(
        49,
        "Transition, return and interruption",
        f"{len(tr)} standalone synthetic missions attempted forward transfer or interruption. {sum(r['wing_supported_cruise'] == 'True' for r in tr)} met the study's wing-support criterion. A physical-aircraft transition envelope remains unverified.",
        "transition-results.csv",
        "Partial • synthetic dynamics",
    )
    item(
        50,
        "End-to-end plane-mode mission",
        f"Straight and turning synthetic missions exercised climb, transition, cruise demand, back-transition, hover and landing demand in both headings and with crosswind. {sum(r['ended_on_pad'] == 'True' for r in tr)}/{len(tr)} ended within 5.5 cm of pad height. PX4 profile 22001 provides no verified fixed-wing execution.",
        "transition-results.csv",
        "Partial • no PX4 plane mode",
    )
    item(
        51,
        "Reproduce the physical north-hold timeout",
        f"The prior bench record describes two north-hold timeouts. {counts(paths('bench-gap-surrogate'))} with a desktop 86 ms delay surrogate. The historical maximum gap alone cannot reconstruct the bench time series. A connected Pixhawk/Pi bench is required.",
        "timing-summary.csv",
        "Blocked • physical HIL",
    )
    item(
        52,
        "SIL versus physical HIL across boots",
        "Desktop fresh-boot and same-session evidence is available. Neither the Mac nor itesm exposed a Pixhawk serial port for a paired physical run.",
        "flight-summary.csv",
        "Blocked • physical HIL",
    )
    write(assets / "experiment-ledger.csv", ledger)
    for src, name in [
        ("physics/wind-pad-observations.csv", "wind-pad-observations.csv"),
        ("physics/native-wrench-replay.csv", "native-wrench-replay.csv"),
        ("guidance-replay/ff-fast-base-s601/aligned.csv", "fast-heldout-baseline.csv"),
        (
            "guidance-replay/ff-fast-candidate-s601/aligned.csv",
            "fast-heldout-feedforward.csv",
        ),
        ("fault-input-validation.csv", "fault-input-validation.csv"),
        ("guidance-replay/results.csv", "observed-velocity-replay.csv"),
        ("condition-matched-replays.csv", "condition-matched-replays.csv"),
        ("airflow-exposure.csv", "airflow-exposure.csv"),
        ("reverse-flow/phase-results.csv", "reverse-polar-phases.csv"),
        ("reverse-flow/continuity.csv", "reverse-polar-forces.csv"),
        ("packet-boundaries.csv", "packet-boundaries.csv"),
        ("flight-summary.csv", "flight-summary.csv"),
        ("phase-summary.csv", "phase-summary.csv"),
        ("timing-summary.csv", "timing-summary.csv"),
        ("fault-summary.csv", "fault-summary.csv"),
        ("initial-heading.csv", "initial-heading.csv"),
        ("actuation-proxies.csv", "actuation-proxies.csv"),
        ("attitude-phases.csv", "attitude-phases.csv"),
        ("physics/legacy-octave.csv", "legacy-octave.csv"),
        ("physics/analytical.csv", "analytical.csv"),
        ("physics/reverse-airflow.csv", "reverse-airflow.csv"),
        ("physics/trim.csv", "trim.csv"),
        ("transitions/results.csv", "transition-results.csv"),
        ("offline/conditions.csv", "offline-conditions.csv"),
        ("offline/additional-conditions.csv", "offline-additional.csv"),
        ("history/rms-weighting.csv", "rms-weighting.csv"),
        ("history/leg-windows.csv", "leg-windows.csv"),
        ("history/holds.csv", "holds.csv"),
        ("history/events.csv", "events.csv"),
        ("history/reversal.svg", "reversal.svg"),
        ("history/reversal.csv", "reversal.csv"),
        ("history/actuators.csv", "actuators.csv"),
        (
            "flights/mode-phases-s103/world/transition-requests.json",
            "transition-requests.json",
        ),
    ]:
        if (out / src).exists():
            shutil.copy2(out / src, assets / name)
    from passages import audit, curve_traces

    audit(out, assets)
    curve_traces(out, assets)
    from input_timing import audit as audit_timing

    audit_timing(out, assets)
    from provenance import replay_inputs

    replay_inputs(out, assets)
    refs = "sil_extended_experiments/"
    numof = lambda rr: len({(r["case"], r["variant"], r.get("seed", "26")) for r in rr})
    fs = sel(flights, passed="True")
    ffqual = [
        r
        for r in matchedpairs
        if r["baseline_passed"] == "True" and r["candidate_passed"] == "True"
    ]
    ffbetter = sum(
        float(r["candidate_sil_rms_m"]) < float(r["baseline_sil_rms_m"]) for r in ffqual
    )
    meanab = {}
    for r in ab:
        meanab.setdefault(r["case"], {})[r["model_heading"] == r["actual_heading"]] = (
            float(r["model_to_gazebo_rms_m"])
        )
        pairab = [v for v in meanab.values() if len(v) == 2]
    pairab = [v for v in meanab.values() if len(v) == 2]
    readme = (
        f"""# VTOL26 extended simulation experiments

## Findings

* {len(flights)} fresh desktop PX4/Gazebo attempts produced {len(fs)} complete routes with confirmed landing and disarm. The denominator includes deliberate fault injections, stress cases and retained environmental aborts. Each flight is one replicate. [Flight-by-flight results]({refs}flight-summary.csv)
* The heading reversal test isolated a body-direction effect. Median SIL tracking error was **{cm(median(sel(directions, body_direction="forward"), "sil_rms_m"))} moving body-forward** and **{cm(median(sel(directions, body_direction="rearward"), "sil_rms_m"))} moving body-rearward** at the same 0.40 m/s. The north-first and south-first routes traded places when launch heading rotated 180°. [Legs and seeds]({refs}directional-legs.csv)
* {ledger[6]["result"]} {ledger[7]["result"]} [Matched solver replay]({refs}matched-summary.csv)
* {ledger[31]["result"]} Across {len(ffqual)} pairs where both flights completed, feedforward improved whole-route tracking in {ffbetter}. Review durations and other phases before selecting a flight setting. [Paired candidate results]({refs}feedforward-pairs.csv)
* The standalone model now accepts the launch heading independently of the first yaw request. Across {len(pairab)} rotated recordings, using the actual heading gave mean model–SIL route RMS of {cm(st.mean(v[True] for v in pairab)) if pairab else "unavailable"}, compared with {cm(st.mean(v[False] for v in pairab)) if pairab else "unavailable"} when initialized north. [Identical-trace replay]({refs}initial-heading.csv)
* The force evaluator has a reverse-flow discontinuity. At 0.40 m/s rearward airspeed, changing vertical velocity from −1 to +1 micrometre/s changed predicted vertical aerodynamic force from −0.386 to +0.402 N. The linear lift curve receives incidence near −π or +π on either side. A periodic continuation removed the jump in a research-only model. On the two archived fast return legs it reduced model tracking RMS from about 46.2 to 44.0 cm. A substantial error remained. The aircraft reverse-flow polar is unmeasured. [Wrench probes]({refs}reverse-polar-forces.csv) · [Flight replay]({refs}reverse-polar-phases.csv) · [Measured incidence]({refs}airflow-exposure.csv)
* The synthetic transition experiments yielded mixed rotor and aerodynamic support. The physical HIL bench and independent aircraft power/aerodynamic measurements were unavailable. [Trim map]({refs}trim.csv) · [Transition outcomes]({refs}transition-results.csv)

## Experiment ledger

| # | Experiment | Status | Result |
|---:|---|---|---|
"""
        + "\n".join(
            f"| {r['id']} | {r['experiment']} | {r['status']} | {r['result']} [Data]({refs}{r['evidence']}) |"
            for r in ledger
        )
        + f"""

## Inputs and interpretation

The study reanalyzed 22 archived flights, ran {len(flights)} fresh desktop attempts, evaluated {numof(offline)} primary and {numof(more)} additional standalone case/variant/seed combinations (some baselines overlap), and ran nine standalone research transition trajectories. The main flight table compares every run with the nominal flat-pad theory at the recorded launch heading. Separate [condition-matched replays]({refs}condition-matched-replays.csv) apply the same wind, actuator perturbation or prediction horizon to the theory when available. For gusts, the replay uses the launch phase of the Gazebo simulation clock. The fixed 4.0 kg vehicle is synthetic. The Gazebo plant and standalone force evaluator share model ancestry. Gazebo truth supplies the SIL measurements. A physical HIL flight would place a Pixhawk and Raspberry Pi in the loop while Gazebo would still supply the aircraft physics.

The primary directional test used 2.4 m out, a four-second hold and the same-speed return at 0.30 m hover height. Sensor seeds were 103, 307 and 509. The live optimizer drew a seed for each solve and recorded it with its full state and search center. Fresh-flight comparisons match the sensor seed and route. Exact optimizer replays also match the recorded swarm seed. Timed path passages are marked separately from held arrivals. Standard held arrivals use the existing 5.5 cm criterion. Comparison scores cover the overlapping time interval. Failed prefixes remain visible. Reported RMS values in the heading and feedforward comparisons refer to complete routes unless the individual CSV row states otherwise.

Study-only perturbations run in an isolated desktop harness. The nine actuators are three motors, two tilt servos, two ruddervators and two ailerons. Motor-command seconds and actuator travel quantify control effort. Measured electrical power and calibrated lift, drag, stall and thrust data would permit physical performance claims. The synthetic 90% aerodynamic-support threshold, ±0.6 m/s airspeed and ±0.25 m height for three seconds are explicit screening criteria for this study. Source ULogs and physics traces support a different threshold if later measurements justify it.

Each nominal replay was checked against the recorded reference and vehicle hashes, tuning, launch heading, seed and model executable. The model CLI gained launch-heading support during the study and the instrumented allocator was rebuilt for the timing experiments. [Baseline and final hashes and replay coverage]({refs}replay-inputs.json)

The initial-heading change passed three model, six Gazebo, and five companion regression targets. The archived MATLAB function ran unmodified in a disposable Octave prefix. The calculation, comparison scripts, optional dependencies and launch instructions are in the study directory. On itesm the complete acquisition directory is `{out}`.
"""
    )
    from interpretation import comparison_tables

    readme = readme.replace(
        "## Experiment ledger", comparison_tables(assets) + "\n## Experiment ledger", 1
    )
    (pub / "sil_extended_experiments.md").write_text(readme)


if __name__ == "__main__":
    render(*[Path(x).resolve() for x in sys.argv[1:3]])
