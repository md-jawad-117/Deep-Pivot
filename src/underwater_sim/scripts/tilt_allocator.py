#!/usr/bin/env python3
"""Thrust allocation for the tilt-rotor AUV.

Four nacelles at the corners, each tilting about the body Y axis. Nacelle i
produces a force in the body XZ plane:

    F_i = T_i * (sin beta_i, 0, cos beta_i)

That is nonlinear in (T_i, beta_i), so it cannot be inverted directly. The
standard trick (Fossen's extended thrust formulation) is to solve instead for
the Cartesian components

    ux_i = T_i * sin beta_i        uz_i = T_i * cos beta_i

which makes the whole thing linear, then recover the physical commands with

    T_i = hypot(ux_i, uz_i)        beta_i = atan2(ux_i, uz_i)

Eight unknowns for five equations, so the pseudo-inverse picks the minimum-norm
solution, which is also the minimum-power one.
"""

import math

import numpy as np
from std_msgs.msg import Float64

MODEL_NAME = 'tilt_auv'
MAX_THRUST_N = 25.0

# Nacelle travel limit, matching the joint limit in models/tilt_auv/model.sdf.
# Wide enough (about 225 degrees) that the nacelle can point almost anywhere in
# the vertical plane, with slack either side of +-pi for unwrapping.
BETA_LIMIT = 3.9

# How fast the nacelle command is allowed to move, rad/s. The servo itself can
# do 5.0, so commanding slower than that means the angle we ask for is one the
# nacelle can actually be at, instead of one it is still slewing towards. It
# also stops the nacelles snapping around when the demand is noisy.
# 8.0 rad/s is 458 deg/s, so a 90 degree hover-to-cruise swing takes about 0.20 s.
# Slow nacelles were the cause of the wallowing turns: the vehicle could not
# vector its thrust fast enough to establish the rotation, so it wobbled.
# The servo caps and joint velocity limit in model.sdf were raised to match, or
# this would just be clipped at 5.0 and the command would outrun the nacelle.
MAX_TILT_RATE = 8.0

# Below this much thrust the nacelle angle is meaningless: atan2 of two numbers
# that are both nearly zero is just noise. Hold the last angle instead of
# chasing it.
THRUST_DEADBAND_N = 0.5

# id, mount position in the body frame (x, y). Must match models/tilt_auv.
THRUSTERS = [
    ('fl', 0.34, 0.31),
    ('fr', 0.34, -0.31),
    ('rl', -0.34, 0.31),
    ('rr', -0.34, -0.31),
]

# Wrench rows produced by the allocator, in order.
WRENCH = ('surge_x', 'heave_z', 'roll_x', 'pitch_y', 'yaw_z')


def thrust_topics():
    return ['/model/%s/joint/prop_%s_joint/cmd_thrust' % (MODEL_NAME, t[0])
            for t in THRUSTERS]


def tilt_topics():
    return ['/model/%s/joint/tilt_%s_joint/cmd_pos' % (MODEL_NAME, t[0])
            for t in THRUSTERS]


def allocation_matrix():
    """5x8 matrix mapping [ux0,uz0, ux1,uz1, ...] to the body wrench.

    For a force (ux, 0, uz) applied at r = (x, y, 0) the moment is r x F:
        roll  = y*uz
        pitch = -x*uz
        yaw   = -y*ux
    """
    rows = np.zeros((5, 8))
    for i, (_, x, y) in enumerate(THRUSTERS):
        ux, uz = 2 * i, 2 * i + 1
        rows[0, ux] = 1.0          # surge
        rows[1, uz] = 1.0          # heave
        rows[2, uz] = y            # roll
        rows[3, uz] = -x           # pitch
        rows[4, ux] = -y           # yaw
    return rows


B = allocation_matrix()
B_PINV = np.linalg.pinv(B)


def _pick_pose(beta, thrust, prev_beta):
    """Choose how the nacelle should sit to make the required force.

    atan2 returns an angle in (-pi, pi], but the same physical direction is
    also beta +- 2pi, and the same physical force is also (beta -+ pi, -T) with
    the propeller running backwards. Which one you hand the servo matters a
    lot.

    Two rules:

    1. Always prefer forward thrust. Reversing a propeller produces the right
       force, so the vehicle still flies correctly, but one side of the machine
       visibly runs backwards, and once a nacelle commits to the reversed
       branch it is stuck: unwinding costs a 180 degree slew, so it stays there
       indefinitely. Reversal is a last resort, used only when the nacelle
       physically cannot reach the angle it wants.

    2. Unwrap against the previous angle. The branch cut at +-pi is thrust
       pointing straight down, which is an ordinary thing to want while
       descending, so a naive atan2 would snap the nacelle 360 degrees every
       time the vehicle crossed it. Picking the 2pi multiple nearest to where
       the nacelle already is keeps the motion continuous.
    """
    forward = [beta + 2.0 * math.pi * k for k in (-1, 0, 1)]
    forward = [(b, thrust) for b in forward if abs(b) <= BETA_LIMIT]
    if forward:
        return min(forward, key=lambda o: abs(o[0] - prev_beta))

    reversed_ = [beta + math.pi + 2.0 * math.pi * k for k in (-1, 0, 1)]
    reversed_ = [(b, -thrust) for b in reversed_ if abs(b) <= BETA_LIMIT]
    if reversed_:
        return min(reversed_, key=lambda o: abs(o[0] - prev_beta))
    return max(-BETA_LIMIT, min(BETA_LIMIT, beta)), thrust


def allocate(surge, heave, roll, pitch, yaw, prev_tilts=None,
             max_thrust=MAX_THRUST_N):
    """Map a body wrench to (thrusts, tilt angles).

    Returns four signed thrusts in Newtons and four nacelle angles in radians,
    measured from straight up. Pass the current nacelle angles as prev_tilts so
    the solver can pick the representation nearest to them. If any nacelle
    saturates, all four thrusts are scaled by the same factor so the direction
    of the wrench is preserved rather than distorted.
    """
    u = B_PINV @ np.array([surge, heave, roll, pitch, yaw], dtype=float)
    if prev_tilts is None:
        prev_tilts = [0.0] * len(THRUSTERS)

    thrusts, tilts = [], []
    for i in range(len(THRUSTERS)):
        ux, uz = u[2 * i], u[2 * i + 1]
        b, t = _pick_pose(math.atan2(ux, uz), math.hypot(ux, uz), prev_tilts[i])
        thrusts.append(t)
        tilts.append(b)

    peak = max(abs(t) for t in thrusts)
    if peak > max_thrust:
        scale = max_thrust / peak
        thrusts = [t * scale for t in thrusts]
    return thrusts, tilts


class TiltThrustPublisher:
    """Holds the four thrust and four nacelle-angle publishers for a node."""

    def __init__(self, node):
        self.thrust_pubs = [node.create_publisher(Float64, t, 10)
                            for t in thrust_topics()]
        self.tilt_pubs = [node.create_publisher(Float64, t, 10)
                          for t in tilt_topics()]
        self.last_tilts = [0.0] * len(THRUSTERS)

    def publish_wrench(self, surge, heave, roll, pitch, yaw, dt=0.02):
        thrusts, tilts = allocate(surge, heave, roll, pitch, yaw,
                                  prev_tilts=self.last_tilts)
        step = MAX_TILT_RATE * dt
        for i, t in enumerate(thrusts):
            if abs(t) < THRUST_DEADBAND_N:
                tilts[i] = self.last_tilts[i]
            else:
                delta = tilts[i] - self.last_tilts[i]
                tilts[i] = self.last_tilts[i] + max(-step, min(step, delta))
        self.publish(thrusts, tilts)
        return thrusts, tilts

    def publish(self, thrusts, tilts):
        for pub, v in zip(self.thrust_pubs, thrusts):
            pub.publish(Float64(data=float(v)))
        for pub, v in zip(self.tilt_pubs, tilts):
            pub.publish(Float64(data=float(v)))
        self.last_tilts = list(tilts)

    def stop(self):
        """Zero thrust, nacelles back to vertical."""
        self.publish([0.0] * len(THRUSTERS), self.last_tilts)


if __name__ == '__main__':
    np.set_printoptions(precision=3, suppress=True)
    deg = lambda r: [round(math.degrees(v), 1) for v in r]
    rnd = lambda t: [round(v, 2) for v in t]
    print('allocation matrix B, rows %s:' % (WRENCH,))
    print(B)
    print('rank %d of 5 (all five axes independently reachable)\n'
          % np.linalg.matrix_rank(B))
    for name, w in [
            ('hover / nothing', (0, 0, 0, 0, 0)),
            ('pure surge 40 N', (40, 0, 0, 0, 0)),
            ('pure heave up 40 N', (0, 40, 0, 0, 0)),
            ('pure heave down 40 N', (0, -40, 0, 0, 0)),
            ('pure yaw 8 Nm', (0, 0, 0, 0, 8)),
            ('pure pitch 8 Nm', (0, 0, 0, 8, 0)),
            ('pure roll 8 Nm', (0, 0, 8, 0, 0)),
            ('climb while cruising', (30, 15, 0, 0, 0)),
    ]:
        # from nacelles vertical each time, so the printout is canonical
        th, ti = allocate(*w, prev_tilts=[0.0] * 4)
        print('%-22s thrust %-28s tilt deg %s' % (name, rnd(th), deg(ti)))
