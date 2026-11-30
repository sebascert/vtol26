import csv, json, math, time
from collections import deque
import study_route as ctx
from waypoint_route import PAD
from pymavlink.dialects.v20 import common as mav

requests = {}
pending = None
last_clock = -1
clocks = None
path_queue = deque()
interrupted = False
restored = False


def velocity_feedforward():
    r = ctx.active
    if not ctx.case.get("feedforward"):
        return None
    if not r or r.phase not in dict(r.legs) or r.begin is None:
        return (0, 0)
    i = len(r.arrivals)
    previous = r.legs[i - 1][1] if i else PAD
    dest = r.legs[i][1]
    length = math.dist(previous, dest)
    speed = r.leg_speed(0.1 if r.phase == "touchdown" else r.speed, i)
    if length == 0 or time.monotonic() - r.begin >= length / speed:
        return (0, 0)
    return tuple((dest[k] - previous[k]) * speed / length for k in (0, 1))


def alter_reference(now, target):
    if not ctx.case.get("target_delay"):
        return target
    path_queue.append((now, target))
    while len(path_queue) > 1 and path_queue[1][0] <= now - ctx.case["target_delay"]:
        path_queue.popleft()
    return path_queue[0][1]


def fault_reference(now):
    global interrupted, restored
    f = ctx.case.get("fault", {})
    r = ctx.active
    if f.get("which") != "target" or not r or r.phase != f["phase"] or r.begin is None:
        return False
    elapsed = now - r.begin
    if 0.5 <= elapsed < 0.5 + f["duration"]:
        if not interrupted:
            print(f"STUDY target interruption {now} {r.phase}", flush=True)
            interrupted = True
        return True
    if interrupted and not restored:
        print(f"STUDY target resumed {now} {r.phase}", flush=True)
        restored = True
    return False


def exercise_modes(b, m, now, output):
    global pending
    if not ctx.case.get("mode_probe") or not ctx.active or not b.ready_to_forward(now):
        return
    r = ctx.active
    phase = r.phase
    if phase in ("on pad", "hold", "climb", "landing") and phase not in requests:
        pending = phase
        requests[phase] = {"host_s": now, "ack": [], "vtol_states": []}
        b.link.mav.command_long_send(
            b.system,
            1,
            mav.MAV_CMD_DO_VTOL_TRANSITION,
            0,
            mav.MAV_VTOL_STATE_FW,
            0,
            0,
            0,
            0,
            0,
            0,
        )
    elif (
        pending
        and now - requests[pending]["host_s"] < 3
        and m.get_srcSystem() == b.system
    ):
        if (
            m.get_type() == "COMMAND_ACK"
            and m.command == mav.MAV_CMD_DO_VTOL_TRANSITION
        ):
            requests[pending]["ack"].append([now, m.result])
        elif m.get_type() == "EXTENDED_SYS_STATE":
            requests[pending]["vtol_states"].append([now, m.vtol_state])
        else:
            return
    else:
        return
    (output / "transition-requests.json").write_text(json.dumps(requests, indent=2))


def clock_log(b, now, output):
    global last_clock, clocks
    if now - last_clock < 0.25:
        return
    if clocks is None:
        f = (output / "clocks.csv").open("w", buffering=1)
        clocks = csv.writer(f)
        clocks.writerow(["host", "sim", "offset", "last_px4_us", "phase"])
    clocks.writerow(
        [
            now,
            b.sim_time,
            b.offset,
            b.last_control_stamp,
            ctx.active.phase if ctx.active else None,
        ]
    )
    last_clock = now
