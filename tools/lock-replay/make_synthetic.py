"""Writes fixtures/synthetic.csv: made-up Lighthouse watcher data for LockReplay --check.

The scenarios copy what real recordings showed: base stations get refined one at a time without moving any tracked
device; at a re-level every base turns by a shared transform while the devices jump by a different rigid transform;
a universe re-anchor can reach one base station minutes before the others. Run with any Python 3; output is
deterministic.
"""
import math
import random
from pathlib import Path

RATE = 30.0
SLOW_RATE = 2.0
EVENTS = (9.0, 29.0, 49.0, 69.0, 89.0, 109.0, 129.0, 149.0)
OUT = Path(__file__).resolve().parent / "fixtures" / "synthetic.csv"


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def qaxis(axis, deg):
    n = math.sqrt(sum(c * c for c in axis))
    s = math.sin(math.radians(deg) / 2)
    return (math.cos(math.radians(deg) / 2), axis[0] / n * s, axis[1] / n * s, axis[2] / n * s)


def qrot(q, v):
    w, x, y, z = qmul(qmul(q, (0.0, *v)), (q[0], -q[1], -q[2], -q[3]))
    return (x, y, z)


class Pose:
    def __init__(self, q=(1.0, 0.0, 0.0, 0.0), t=(0.0, 0.0, 0.0)):
        self.q, self.t = q, t

    def __mul__(self, other):
        r = qrot(self.q, other.t)
        return Pose(qmul(self.q, other.q), (r[0] + self.t[0], r[1] + self.t[1], r[2] + self.t[2]))


def about(pivot, q, extra=(0.0, 0.0, 0.0)):
    """Rotation q about a pivot point, then a translation."""
    r = qrot(q, pivot)
    return Pose(q, (pivot[0] - r[0] + extra[0], pivot[1] - r[1] + extra[1], pivot[2] - r[2] + extra[2]))


rng = random.Random(20261206)
rows = []


def emit(t, kind, index, serial, cls, valid, pose=None, text=""):
    values = ["", "", "", "", "", "", ""] if pose is None else [f"{v:.6f}" for v in (*pose.t, *pose.q)]
    rows.append((t, f"{t:.3f},{kind},{index},{serial},{cls},{1 if valid else 0},{','.join(values)},{text}"))


def expect(t, text):
    rows.append((t, f"{t:.3f},expect,,,,,,,,,,,,{text}"))


bases = {
    "base-A": [1, Pose(qaxis((1, 0, 0.1), -25), (0.0, 0.0, 0.0))],
    "base-B": [2, Pose(qmul(qaxis((0, 1, 0), 140), qaxis((1, 0, 0), -24)), (3.1, 0.05, 2.6))],
    "base-C": [3, Pose(qmul(qaxis((0, 1, 0), -130), qaxis((1, 0, 0), -26)), (-1.7, -0.02, 3.4))],
    "base-D": [4, Pose(qmul(qaxis((0, 1, 0), 60), qaxis((1, 0, 0), -27)), (1.2, 0.04, 4.9))],
}
devices = {
    "controller-L": [11, "Controller", Pose(qaxis((0.3, 1, 0.2), 40), (1.8, -1.18, 1.1))],
    "controller-R": [12, "Controller", Pose(qaxis((0.1, 1, -0.4), 75), (2.2, -1.20, 1.4))],
    "tracker-1": [13, "GenericTracker", Pose(qaxis((0, 1, 0), 10), (0.9, -1.25, 2.0))],
    "tracker-2": [14, "GenericTracker", Pose(qaxis((1, 0, 0), 90), (1.3, -2.15, 2.4))],
    "tracker-3": [15, "GenericTracker", Pose(qaxis((0, 0, 1), 20), (0.4, -2.10, 2.1))],
}
device_universe = Pose()
untracked = set()


def jitter(pose):
    noise = Pose(qaxis((rng.gauss(0, 1), rng.gauss(0, 1), rng.gauss(0, 1)), rng.gauss(0, 0.02)),
                 (rng.gauss(0, 0.00015), rng.gauss(0, 0.00015), rng.gauss(0, 0.00015)))
    return pose * noise


def sample_devices(t):
    for serial, (index, cls, pose) in devices.items():
        valid = serial not in untracked
        emit(t, "device", index, serial, cls, valid, jitter(device_universe * pose) if valid else Pose())


def emit_bases(t, only=None):
    for serial, (index, pose) in bases.items():
        if only is None or serial in only:
            emit(t, "base", index, serial, "TrackingReference", 1, pose)


def run(start, end):
    """Device samples at RATE within 2.5 s of an event, SLOW_RATE elsewhere."""
    t = start
    while t < end - 1e-9:
        sample_devices(round(t, 3))
        near = any(abs(t - e) < 2.5 for e in EVENTS)
        t += 1.0 / (RATE if near else SLOW_RATE)


emit_bases(0.0)
run(0.0, 9.0)

# Refinement: one base moves 6 cm / 1.1 deg, no device moves.
bases["base-B"][1] = about(bases["base-B"][1].t, qaxis((0.2, 1, 0.1), 1.1), (0.04, 0.02, -0.04)) * bases["base-B"][1]
emit_bases(9.0, ["base-B"])
expect(9.0, "event unchanged 0.6")
run(9.0, 29.0)

# Re-level: every base turns 0.41 deg about base A; base C is refined at the same time. The devices jump by a
# different rigid transform: 0.41 deg about a nearly vertical axis plus 3 cm.
relevel = about((0.0, 0.0, 0.0), qaxis((-0.93, 0.196, -0.31), 0.41))
for serial in bases:
    bases[serial][1] = relevel * bases[serial][1]
bases["base-C"][1] = about(bases["base-C"][1].t, qaxis((0.6, -0.5, -0.6), 0.5), (0.01, 0.02, 0.0)) * bases["base-C"][1]
device_universe = about((-1.8, -0.67, 1.66), qaxis((0.201, -0.965, -0.169), 0.41), (0.0, 0.0, -0.02)) * device_universe
emit_bases(29.0)
expect(29.0, "event corrected 1.0")
run(29.0, 49.0)

# Two bases refined differently at once; devices stay put.
bases["base-C"][1] = about(bases["base-C"][1].t, qaxis((0, 1, 0), 0.66), (0.0, 0.01, 0.0)) * bases["base-C"][1]
bases["base-D"][1] = about(bases["base-D"][1].t, qaxis((1, 0, 0), 1.4), (0.08, 0.0, 0.09)) * bases["base-D"][1]
emit_bases(49.0, ["base-C", "base-D"])
expect(49.0, "event unchanged 0.6")
run(49.0, 66.0)

# Re-level while no device is tracking: the bases' shared transform is all there is.
untracked = set(devices)
run(66.0, 69.0)
relevel = about((0.0, 0.0, 0.0), qaxis((0.9, 0.1, 0.4), 1.3))
for serial in bases:
    bases[serial][1] = relevel * bases[serial][1]
device_universe = relevel * device_universe
emit_bases(69.0)
expect(69.0, "event corrected")
run(69.0, 72.0)
untracked = set()
run(72.0, 89.0)

# A single base refinement while one controller is bumped 4 mm: the other devices stayed put.
bumped = devices["controller-R"][2]
devices["controller-R"][2] = Pose(bumped.q, (bumped.t[0] + 0.004, bumped.t[1], bumped.t[2]))
bases["base-A"][1] = about(bases["base-A"][1].t, qaxis((0, 1, 0.3), 0.8), (0.0, 0.0, 0.03)) * bases["base-A"][1]
emit_bases(89.0, ["base-A"])
expect(89.0, "event unchanged")
run(89.0, 109.0)

# Universe re-anchor, one base at a time: base D gets the new frame alone (devices don't move), the others follow
# 20 s later together with the devices.
reanchor = about((0.13, 0.0, 0.15), qaxis((0, 1, 0), 87.0))
bases["base-D"][1] = about((0.0, 0.0, 0.0), qaxis((0, 1, 0), 88.5), (0.0, 0.0, 0.03)) * bases["base-D"][1]
emit_bases(109.0, ["base-D"])
expect(109.0, "event unchanged")
run(109.0, 129.0)
for serial in ("base-A", "base-B", "base-C"):
    bases[serial][1] = reanchor * bases[serial][1]
device_universe = reanchor * device_universe
emit_bases(129.0, ["base-A", "base-B", "base-C"])
expect(129.0, "event corrected 1.0")
run(129.0, 149.0)

# Re-level where the devices' jump is spread over three samples instead of one.
relevel = about((0.0, 0.0, 0.0), qaxis((0.3, 0.2, -0.9), 0.6))
for serial in bases:
    bases[serial][1] = relevel * bases[serial][1]
emit_bases(149.0)
expect(149.0, "event corrected 1.0")
part = about((0.5, -1.0, 2.0), qaxis((0.1, 1, 0.1), 0.2), (0.01, 0.0, 0.0))
for i in range(3):
    device_universe = part * device_universe
    sample_devices(round(149.0 + i / RATE, 3))
run(149.0 + 3 / RATE, 165.0)

expect(165.0, "startup 5 25 unchanged")
expect(165.0, "startup 100 140 corrected")
expect(165.0, "startup 30 45 unchanged")

OUT.parent.mkdir(exist_ok=True)
with open(OUT, "w", newline="\n") as f:
    f.write("t,kind,index,serial,class,valid,x,y,z,qw,qx,qy,qz,text\n")
    for _, line in sorted(rows, key=lambda r: r[0]):
        f.write(line + "\n")
print(f"wrote {OUT} ({len(rows)} rows)")
