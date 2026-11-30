"""Replay recorded nine-channel values through the actual bridge at named phase boundaries."""

import json, sys
from pathlib import Path
from history import rows, write

repo, out = [Path(x).resolve() for x in sys.argv[1:3]]
sys.path.insert(0, str(repo / "simulation/flight_integration/tests"))
from hil_test import FakeLink, FakePublisher, Bridge, mav

folder = out / "flights/north-h0-s103/world"
a = rows(folder / "applied.csv")
vehicle = json.loads((folder / "vehicle.json").read_text())
report = []
for phase in ("hover", "reverse", "touchdown", "disarmed"):
    block = [r for r in a if r["phase"] == phase]
    for name in ("fresh", "duplicate", "reordered", "stale", "dropped-120ms"):
        pub = FakePublisher()
        b = Bridge(FakeLink(), vehicle, pub)
        b.system = 1
        b.parameters = {"SYS_AUTOSTART": 22001, "SYS_HITL": 1}
        b.heartbeat = 10
        b.offset = 0
        b.sync_received = 10
        b.sim_time = 1
        b.clock_advanced = 10

        def packet(t, r):
            v = [0.0] * 16
            for i, c in zip(b.mapping, [float(r["u" + str(k)]) for k in range(9)]):
                v[i] = c
            msg = mav.MAVLink_hil_actuator_controls_message(
                round(t * 1e6), v, 32 | (128 if r["armed"] == "1" else 0), 0
            )
            msg._header.srcSystem = 1
            msg._header.srcComponent = 1
            return msg

        first = block[0]
        second = block[min(1, len(block) - 1)]
        b.receive(packet(10, first), 10.001)
        now = 10.131 if name == "dropped-120ms" else 10.031
        if name != "dropped-120ms":
            b.receive(
                packet(
                    {
                        "fresh": 10.03,
                        "duplicate": 10,
                        "reordered": 9.999,
                        "stale": 9.90,
                    }[name],
                    second,
                ),
                now,
            )
        b.clock_advanced = now
        b.tick(now, {})
        u = list(pub.last.normalized)
        safe = all(abs(x - y) < 1e-6 for x, y in zip(u, b.safe))
        expected = (
            [float(second["u" + str(j)]) for j in range(9)]
            if name == "fresh" and second["armed"] == "1"
            else b.safe
        )
        expected_safe = all(abs(x - y) < 1e-6 for x, y in zip(expected, b.safe))
        matches = all(abs(x - y) < 1e-6 for x, y in zip(u, expected))
        report.append(
            dict(
                phase=phase,
                injection=name,
                accepted=b.counts["controls"],
                rejected=b.counts["rejected"],
                safe_outputs=safe,
                expected_safe=expected_safe,
                passed=(
                    matches
                    and b.counts["rejected"]
                    == int(name in ("duplicate", "reordered", "stale"))
                ),
            )
        )
write(out / "packet-boundaries.csv", report)
assert all(r["passed"] for r in report), [r for r in report if not r["passed"]]
