"""Scenario hooks used only by the instrumented desktop bridge."""

import csv, json, math, os, time
from collections import deque
from waypoint_route import PATHS, WaypointRoute as Base
from hil_bridge import Bridge
from gazebo_sensor_model import GazeboSensors

case = json.loads(os.environ.get("VTOL_STUDY_CASE", "{}"))
active = None
if "legs" in case:
    PATHS["study"] = (case["speed"], tuple((k, tuple(p)) for k, p in case["legs"]))


def route_yaw():
    value = case.get("heading", 0)
    if active and active.started and active.phase in case.get("phase_yaw", {}):
        value = case["phase_yaw"][active.phase]
    return math.radians(value)


def configure_world(element, pose):
    pose[5] = str(math.pi / 2 - math.radians(case.get("heading", 0)))
    for tag, key in [("max_step_size", "physics_step"), ("real_time_factor", "rtf")]:
        if key in case:
            element.find("physics/" + tag).text = str(case[key])


class WaypointRoute(Base):
    def __init__(self, *args):
        global active
        super().__init__(*args)
        active = self
        self.last_measure = None
        self.measured_speed = None

    def update(self, now, ready, observation):
        if (
            self.phase == "disarmed"
            and case.get("cycles", 1) > getattr(self, "cycle", 1)
            and self.ended
            and now - self.ended > 2
        ):
            seq = getattr(self, "cycle", 1) + 1
            self.__init__(self.path, self.reference_step)
            self.cycle = seq
        return super().update(now, ready, observation)

    def leg_speed(self, speed, index):
        return case.get("leg_speeds", {}).get(self.phase, speed)

    def shape(self, fraction, elapsed, duration):
        if self.phase in case.get("shaped_legs", []):
            if case.get("shape") == "smooth":
                return fraction * fraction * (3 - 2 * fraction)
            if case.get("shape") == "step":
                return 1.0
        return fraction

    def curve_point(self, idx, fraction):
        ang = 2 * math.pi * (idx - 1 + fraction) / 8
        n = math.sin(ang)
        e = 1 - math.cos(ang) if case["curve"] == "circle" else 0.65 * math.sin(2 * ang)
        return (n, case["sign"] * e, -0.3)

    def update_leg(self, now, observation):
        if observation and (
            not self.last_measure or observation[1] > self.last_measure[0]
        ):
            p = self.measured(observation)
            if self.last_measure:
                self.measured_speed = math.dist(p, self.last_measure[1]) / (
                    observation[1] - self.last_measure[0]
                )
            self.last_measure = (observation[1], p)
        n = len(self.arrivals)
        super().update_leg(now, observation)
        if len(self.arrivals) != n or self.error:
            return
        if case.get("curve") and self.phase.startswith("arc"):
            dest = self.legs[n][1]
            start = self.legs[n - 1][1]
            dur = math.dist(start, dest) / self.speed
            f = min(
                1.0,
                math.floor((now - self.begin) / self.reference_step)
                * self.reference_step
                / dur,
            )
            if f < 1:
                self.offset = self.curve_point(n, f)
        # Interpolating a decimal endpoint can differ by one floating-point unit.
        if (
            self.phase in case.get("flythrough", [])
            and math.dist(self.offset, self.legs[n][1]) <= 1e-12
        ):
            self.arrivals.append(
                dict(
                    phase=self.phase,
                    passage="timed",
                    target_ned_m=self.offset,
                    measured=self.measured(observation) if observation else None,
                    arrival_s=now - self.started,
                )
            )
            self.phase = self.legs[n + 1][0]
            self.begin = now
            self.held_since = None

    def hold_time(self):
        if case.get("timed_shape") and self.phase in ("forward", "reverse"):
            n = len(self.arrivals)
            dur = math.dist(self.legs[n - 1][1], self.legs[n][1]) / self.speed
            if time.monotonic() - self.begin < dur:
                self.held_since = self.last_pose
                return 1.0
        if (
            self.phase == "hold"
            and case.get("settled")
            and (self.measured_speed is None or self.measured_speed > 0.03)
        ):
            self.held_since = None if self.held_since is None else self.last_pose
            return 4
        return case.get("holds", {}).get(self.phase, 4 if self.phase == "hold" else 1)


class StudySensors(GazeboSensors):
    def snapshot(self):
        data = super().snapshot()
        if not active or active.started is None:
            return data
        elapsed = time.monotonic() - active.started
        if case.get("gps_gap") and 3 < elapsed < 3 + case["gps_gap"]:
            data.pop("gps", None)
        if "imu" in data and ("mag_scale" in case or "mag_bias" in case):
            (imu, field), received = data["imu"]
            # Noise relative to the nominal field uses the sampled orientation at this snapshot.
            from gazebo_sensor_model import inverse_rotate

            with self.lock:
                pose = self.pose
            if pose:
                rot = pose[0].orientation
                basis = inverse_rotate([rot.w, rot.x, rot.y, rot.z], self.field)
                field = tuple(
                    b
                    + (v - b) * case.get("mag_scale", 1)
                    + (case.get("mag_bias", 0) if i == 0 else 0)
                    for i, (v, b) in enumerate(zip(field, basis))
                )
                data["imu"] = ((imu, field), received)
        if "gps" in data and case.get("gps_divisor"):
            gps, received = data["gps"]
            stamp = gps.header.stamp
            stamp = (stamp.sec, stamp.nsec)
            if stamp != getattr(self, "gps_stamp", None):
                self.gps_stamp = stamp
                self.gps_count = getattr(self, "gps_count", 0) + 1
            if self.gps_count % case["gps_divisor"]:
                data.pop("gps", None)
        if "imu" in data and case.get("state_delay"):
            if not hasattr(self, "sensor_history"):
                self.sensor_history = deque()
            now = time.monotonic()
            self.sensor_history.append((now, data["imu"]))
            while (
                len(self.sensor_history) > 1
                and self.sensor_history[1][0] <= now - case["state_delay"]
            ):
                self.sensor_history.popleft()
            data["imu"] = self.sensor_history[0][1]
        return data


class StudyBridge(Bridge):
    def __init__(self, link, config, publisher, output):
        self.sink = publisher
        self.output = output
        self.queue = deque()
        self.output_queue = deque()
        self.last_applied = None
        self.seq = 0
        self.logfile = (output / "applied.csv").open("w", buffering=1)
        self.writer = csv.writer(self.logfile)
        self.writer.writerow(
            [
                "host_s",
                "sim_s",
                "px4_us",
                "sync_offset",
                "age_s",
                "accepted",
                "armed",
                "phase",
                *["u" + str(i) for i in range(9)],
            ]
        )
        self.accepted = False
        self.armed = False
        self.age = None
        super().__init__(link, config, self)

    def receive(self, m, now):
        if m.get_type() != "HIL_ACTUATOR_CONTROLS":
            return super().receive(m, now)
        self.seq += 1
        air = active and active.started and active.phase not in ("disarmed", "landed")
        delay = case.get("link_delay", 0) if air else 0
        if air and case.get("link_jitter"):
            delay = 2 * case["link_jitter"] if self.seq % 2 else 0
        if air and case.get("drop_every") and self.seq % case["drop_every"] == 0:
            return
        self.queue.append((now + delay, m))
        if (
            air
            and case.get("duplicate_every")
            and self.seq % case["duplicate_every"] == 0
        ):
            self.queue.append((now + delay, m))
        if (
            air
            and case.get("reorder_every")
            and self.seq % case["reorder_every"] == 0
            and len(self.queue) > 1
        ):
            self.queue[-1], self.queue[-2] = self.queue[-2], self.queue[-1]

    def tick(self, now, latest):
        while self.queue and self.queue[0][0] <= now:
            _, m = self.queue.popleft()
            count = self.counts["controls"]
            super().receive(m, now)
            self.accepted = self.counts["controls"] > count
            self.armed = bool(m.mode & 128)
            self.age = (
                now - m.time_usec / 1e6 - self.offset
                if self.offset is not None
                else None
            )
        super().tick(now, latest)

    def publish(self, packet):
        now = time.monotonic()
        u = list(packet.normalized)
        phase = active.phase if active else "waiting"
        if active and active.started and self.armed:
            if "actuator_delay" in case:
                self.output_queue.append((now, u))
                edge = now - case["actuator_delay"]
                while len(self.output_queue) > 1 and self.output_queue[1][0] <= edge:
                    self.output_queue.popleft()
                u = self.output_queue[0][1]
            if "motor_bias" in case:
                u[0] = max(0.0, min(1.0, u[0] + case["motor_bias"]))
            if "surface_stuck" in case:
                u[7] = 0.0
            if "tilt_rate" in case and self.last_applied:
                dt = now - self.last_applied[0]
                old = self.last_applied[1]
                r = dt * case["tilt_rate"]
                for i in (3, 4):
                    u[i] = max(old[i] - r, min(old[i] + r, u[i]))
            del packet.normalized[:]
            packet.normalized.extend(u)
        self.last_applied = (now, u)
        self.writer.writerow(
            [
                now,
                self.sim_time,
                self.last_control_stamp,
                self.offset,
                self.age,
                int(self.accepted),
                int(self.armed),
                phase,
                *u,
            ]
        )
        self.sink.publish(packet)
