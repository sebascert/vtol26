"""Export the study plots from the published measurement tables."""

import statistics as st, sys
from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from history import rows

p = Path(sys.argv[1])
blue = "#0072b2"
red = "#d55e00"
grey = "#52575b"
green = "#009e73"
plt.rcParams.update(
    {
        "font.size": 10,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.alpha": 0.23,
        "axes.axisbelow": True,
        "pdf.fonttype": 42,
    }
)
with PdfPages(p / "flight-experiments.pdf") as pdf:
    r = rows(p / "directional-legs.csv")
    fig, ax = plt.subplots(figsize=(8.2, 4.7), layout="constrained")
    for i, (body, leg) in enumerate(
        [(b, l) for b in ("forward", "rearward") for l in ("forward", "reverse")]
    ):
        v = [
            100 * float(x["sil_rms_m"])
            for x in r
            if x["body_direction"] == body and x["leg"] == leg
        ]
        t = i + 1
        if v:
            ax.scatter(
                [t + 0.045 * (j - (len(v) - 1) / 2) for j in range(len(v))],
                v,
                color=blue if body == "forward" else red,
                s=22,
            )
            ax.plot([t - 0.18, t + 0.18], [st.median(v)] * 2, color=grey, lw=2)
    ax.set_xticks(
        range(1, 5),
        [
            "Body-forward\noutbound",
            "Body-forward\nreturn",
            "Body-rearward\noutbound",
            "Body-rearward\nreturn",
        ],
    )
    ax.set(
        ylabel="SIL position tracking RMS (cm)",
        title="At 0.40 m/s the larger error follows body direction",
    )
    fig.text(0.01, 0.005, "One point per completed flight leg. Bars show medians.")
    pdf.savefig(fig)
    plt.close(fig)
    r = rows(p / "reversal.csv")
    fig, axs = plt.subplots(3, 1, figsize=(8.2, 8), sharex=True, layout="constrained")
    t = [float(x["elapsed_s"]) for x in r]
    for ax, keys, labels, ylabel in zip(
        axs,
        [
            ["target_n", "truth_n", "model_n"],
            ["px4_pitch_deg", "tilt_deg"],
            ["motor_rear"],
        ],
        [
            ["Reference", "Gazebo truth", "Standalone model"],
            ["PX4 pitch demand", "Common front tilt"],
            ["Rear motor"],
        ],
        ["North (m)", "Angle (degrees)", "Motor command"],
    ):
        for k, l, color in zip(keys, labels, [grey, blue, red]):
            ax.plot(t, [float(x[k]) for x in r], label=l, color=color)
            ax.set_ylabel(ylabel)
        ax.legend(loc="best", frameon=False)
        lims = [i for i, x in enumerate(r) if x["phase"] == "hold"]
        ax.axvspan(t[lims[0]], t[lims[-1]], color=grey, alpha=0.09)
    axs[0].set_title("Recorded forward, hold and reverse • seed 42")
    axs[-1].set_xlabel("Elapsed flight time (s)")
    pdf.savefig(fig)
    plt.close(fig)
    f = p / "feedforward-pairs.csv"
    if f.exists():
        fig, ax = plt.subplots(figsize=(8.2, 4.7), layout="constrained")
        rr = rows(f)
        labs = []
        for j, r in enumerate(rr):
            labs.append(r["route"] + "\n" + r["seed"])
            if r["baseline_passed"] == r["candidate_passed"] == "True":
                ax.plot(
                    [j - 0.14, j + 0.14],
                    [
                        100 * float(r["baseline_sil_rms_m"]),
                        100 * float(r["candidate_sil_rms_m"]),
                    ],
                    color=grey,
                    alpha=0.6,
                )
                ax.scatter(
                    j - 0.14,
                    100 * float(r["baseline_sil_rms_m"]),
                    color=blue,
                    marker="o",
                )
                ax.scatter(
                    j + 0.14,
                    100 * float(r["candidate_sil_rms_m"]),
                    color=red,
                    marker="D",
                )
            else:
                ax.text(
                    j,
                    0,
                    "incomplete",
                    rotation=90,
                    va="bottom",
                    ha="center",
                    fontsize=8,
                )
        ax.scatter([], [], color=blue, label="Baseline")
        ax.scatter([], [], color=red, marker="D", label="Velocity feedforward")
        ax.legend(frameon=False)
        ax.set_xticks(range(len(rr)), labs)
        ax.set(
            ylabel="Whole-route SIL tracking RMS (cm)",
            title="Held-out paired flights at the same commanded speed",
        )
        pdf.savefig(fig)
        plt.close(fig)
    r = [
        x
        for x in rows(p / "offline-conditions.csv")
        if x["case"] == "forward-brake-s42-r500"
        and x["phase"] == "reverse"
        and x["seed"] == "26"
    ]
    fig, ax = plt.subplots(figsize=(8.2, 5), layout="constrained")
    pairs = [
        ("mass", "Mass +8%"),
        ("cg", "CG forward 15 mm"),
        ("inertia", "Inertias +20%"),
        ("thrust", "Left motor thrust −4%"),
        ("aero", "Wing lift slope −20%"),
    ]
    ref = 100 * float(
        next(x for x in r if x["variant"] == "baseline")["tracking_rms_m"]
    )
    ax.axvline(ref, color=grey, ls="--", label="Nominal")
    for suffix, color, delta in [("plant", red, -0.13), ("matched", green, 0.13)]:
        ys = list(range(len(pairs)))
        vals = [
            100
            * float(
                next(x for x in r if x["variant"] == a + "-" + suffix)["tracking_rms_m"]
            )
            for a, _ in pairs
        ]
        ax.scatter(
            vals,
            [v + delta for v in ys],
            s=48,
            color=color,
            label="Perturb plant only"
            if suffix == "plant"
            else "Perturb plant and predictor",
        )
    ax.set_yticks(range(len(pairs)), [b for _, b in pairs])
    ax.set(
        xlabel="Standalone reverse tracking RMS (cm)",
        title="Sensitivity of the synthetic vehicle to parameter mismatch",
    )
    ax.legend(frameon=False)
    pdf.savefig(fig)
    plt.close(fig)
    r = rows(p / "trim.csv")
    fig, ax = plt.subplots(figsize=(8.2, 4.7), layout="constrained")
    ax.plot(
        [float(x["speed_m_s"]) for x in r],
        [100 * float(x["aero_fraction"]) for x in r],
        marker="o",
        color=blue,
        label="Largest support among sampled equilibria",
    )
    ax.axhline(90, ls="--", color=red, label="Study cruise-screening criterion")
    ax.set(
        xlabel="Airspeed (m/s)",
        ylabel="Aerodynamic vertical support (% of weight)",
        ylim=(0, 101),
        title="Trim envelope of the synthetic 4.0 kg vehicle",
    )
    ax.legend(frameon=False)
    pdf.savefig(fig)
    plt.close(fig)

    curves = [
        (p / "fast-heldout-baseline.csv", "Position only"),
        (p / "fast-heldout-feedforward.csv", "Position and velocity"),
    ]
    if all(path.is_file() for path, _ in curves):
        fig, axes = plt.subplots(
            2, 1, figsize=(8.2, 6.6), layout="constrained", sharex=True, sharey=True
        )
        for ax, (path, title) in zip(axes, curves):
            data = rows(path)
            time = [float(r["elapsed_s"]) for r in data]
            for field, label, color in [
                ("target_n_m", "Position reference", grey),
                ("gazebo_n_m", "PX4/Gazebo SIL", blue),
                ("model_n_m", "Standalone theory", red),
            ]:
                ax.plot(time, [float(r[field]) for r in data], label=label, color=color)
            reverse = [t for t, r in zip(time, data) if r["phase"] == "reverse"]
            if reverse:
                ax.axvspan(
                    min(reverse),
                    max(reverse),
                    color=grey,
                    alpha=0.09,
                    label="Reverse leg",
                )
            ax.set(title=title, ylabel="North position (m)")
        axes[0].legend(ncol=2, frameon=False)
        axes[-1].set_xlabel("Elapsed flight time (s)")
        fig.suptitle(
            "Held-out 0.40 m/s shuttle with matched horizontal velocity inputs · seed 601"
        )
        pdf.savefig(fig)
        plt.close(fig)

    curve_file = p / "curve-traces.csv"
    if curve_file.is_file():
        samples = rows(curve_file)
        for sign in (-1, 1):
            fig, axes = plt.subplots(
                2,
                2,
                figsize=(8.3, 8.3),
                layout="constrained",
                sharex="row",
                sharey="row",
            )
            for i, (curve, label) in enumerate(
                (("circle", "Circle"), ("eight", "Figure eight"))
            ):
                for j, passage in enumerate(("Held", "Timed")):
                    ax = axes[i, j]
                    data = [
                        r
                        for r in samples
                        if r["curve"] == curve
                        and r["passage"] == passage
                        and int(r["orientation"]) == sign
                    ]
                    for prefix, legend, color, style in (
                        ("target", "Command", grey, "--"),
                        ("gazebo", "SIL", blue, "-"),
                        ("model", "Theory", red, "-"),
                    ):
                        ax.plot(
                            [float(r[f"{prefix}_e_m"]) for r in data],
                            [float(r[f"{prefix}_n_m"]) for r in data],
                            style,
                            color=color,
                            label=legend,
                            lw=1.4,
                        )
                    status = (
                        "" if data and data[0]["passed"] == "True" else " (incomplete)"
                    )
                    ax.set(
                        title=f"{label} · {passage.lower()} passages{status}",
                        aspect="equal",
                    )
                    if j == 0:
                        ax.set_ylabel("North (m)")
                    if i == 1:
                        ax.set_xlabel("East (m)")
            axes[0, 0].legend(frameon=False, fontsize=8)
            fig.suptitle(
                f"Curve tracking in launch coordinates · orientation {sign:+d} · seed 103"
            )
            pdf.savefig(fig)
            plt.close(fig)
