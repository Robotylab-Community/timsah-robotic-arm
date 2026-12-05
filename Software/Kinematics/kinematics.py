"""
Forward & inverse kinematics for the 5-DOF Fabri Creator style robot arm.

Joints (from the hand sketch):
  J1 base yaw    (about vertical)      q1
  J2 shoulder    pitch                 q2
  J3 elbow       pitch                 q3
  J4 wrist roll  (about forearm axis)  q4
  J5 wrist pitch                       q5
  + gripper open/close (not part of the kinematic chain)

Home pose q = [0,0,0,0,0] -> arm straight up, gripper pointing up (as drawn).
Positive q2, q3, q5 tilt the arm forward (towards +x when q1 = 0).
Positive q1 turns the arm counter-clockwise seen from above.
All angles in degrees at the API level; lengths in mm.

Standard DH table (theta = q + offset):
  i | theta_i   | d_i  | a_i | alpha_i
  1 | q1        | L0   | 0   | -90
  2 | q2 - 90   | 0    | L2  |   0
  3 | q3 + 90   | 0    | 0   | +90
  4 | q4        | L3   | 0   | -90
  5 | q5 - 90   | 0    | L4  |   0
where L0 = ground->shoulder height, L2 = upper arm, L3 = elbow->wrist pitch
(elbow->roll + roll->pitch), L4 = wrist pitch -> gripper tip.
"""
import math
import numpy as np

# ---- Link lengths (mm) - edit after measuring axis-to-axis on the real arm ----
H_BASE   = 50.0   # ground -> J1
L_J1_J2  = 56.0   # J1 -> J2 (shoulder)
L_UPPER  = 121.0  # J2 -> J3 (elbow)
L_J3_J4  = 82.0   # J3 -> J4 (wrist roll)
L_J4_J5  = 110.0  # J4 -> J5 (wrist pitch), measured axis-to-axis
L_TOOL   = 32.0   # J5 -> gripper tip

L0 = H_BASE + L_J1_J2
L2 = L_UPPER
L3 = L_J3_J4 + L_J4_J5
L4 = L_TOOL

# Joint limits in degrees (servo 0..180 centred at 90 -> -90..+90)
LIMITS = [(-90, 90)] * 5

DH = [  # (theta offset deg, d, a, alpha deg)
    (0.0,   L0, 0.0, -90.0),
    (-90.0, 0.0, L2,   0.0),
    (90.0,  0.0, 0.0, 90.0),
    (0.0,   L3, 0.0, -90.0),
    (-90.0, 0.0, L4,   0.0),
]


def dh_matrix(theta, d, a, alpha):
    """Standard DH homogeneous transform (radians)."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca,  st * sa, a * ct],
                     [st,  ct * ca, -ct * sa, a * st],
                     [0.0,     sa,       ca,      d],
                     [0.0,    0.0,      0.0,    1.0]])


def fk(q_deg, upto=5):
    """Forward kinematics. Returns list of 4x4 transforms T0_1 ... T0_upto.
    The gripper points along the x axis of the last frame."""
    T = np.eye(4)
    frames = []
    for i in range(upto):
        off, d, a, al = DH[i]
        T = T @ dh_matrix(math.radians(q_deg[i] + off), d, a, math.radians(al))
        frames.append(T.copy())
    return frames


def tip_pose(q_deg):
    """Tip position (x,y,z) and approach unit vector of the gripper."""
    T = fk(q_deg)[-1]
    return T[:3, 3].copy(), T[:3, 0].copy()


def _within(q):
    return all(lo - 1e-6 <= v <= hi + 1e-6 for v, (lo, hi) in zip(q, LIMITS))


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def ik(p, approach, q_ref=None, respect_limits=True):
    """Inverse kinematics.
    p        : desired tip position (x,y,z) mm
    approach : desired gripper pointing direction (any length, normalised here)
    q_ref    : current joints; the closest valid solution is returned
    Returns q (deg, list of 5) or None if unreachable."""
    p = np.asarray(p, float)
    a = np.asarray(approach, float)
    a = a / np.linalg.norm(a)
    q_ref = [0.0] * 5 if q_ref is None else list(q_ref)

    w = p - L4 * a                      # wrist centre = J5 position
    rho = math.hypot(w[0], w[1])
    base = math.degrees(math.atan2(w[1], w[0])) if rho > 1e-9 else q_ref[0]

    sols = []
    for q1, r in ((base, rho), (_wrap(base + 180.0), -rho)):
        s = w[2] - L0
        c3 = (r * r + s * s - L2 * L2 - L3 * L3) / (2 * L2 * L3)
        if abs(c3) > 1 + 1e-9:
            continue
        c3 = max(-1.0, min(1.0, c3))
        for sgn in (1, -1):
            q3r = sgn * math.acos(c3)
            # r = L2 sin q2 + L3 sin(q2+q3),  s = L2 cos q2 + L3 cos(q2+q3)
            q2r = math.atan2(r, s) - math.atan2(L3 * math.sin(q3r), L2 + L3 * math.cos(q3r))
            q2, q3 = _wrap(math.degrees(q2r)), _wrap(math.degrees(q3r))

            # wrist: approach expressed in frame 3 = (cos t5 c4, cos t5 s4, -sin t5)
            R03 = fk([q1, q2, q3, 0, 0], upto=3)[-1][:3, :3]
            a3 = R03.T @ a
            h = math.hypot(a3[0], a3[1])
            for k in (1, -1):
                if h < 1e-9:                 # approach along forearm: roll free
                    q4 = q_ref[3]
                    t5 = -math.pi / 2 if a3[2] > 0 else math.pi / 2
                else:
                    q4 = math.degrees(math.atan2(k * a3[1], k * a3[0]))
                    t5 = math.atan2(-a3[2], k * h)
                q5 = _wrap(math.degrees(t5) + 90.0)
                sols.append([q1, q2, q3, _wrap(q4), q5])

    if respect_limits:
        sols = [s for s in sols if _within(s)]
    if not sols:
        return None
    return min(sols, key=lambda s: sum((x - y) ** 2 for x, y in zip(s, q_ref)))


def ik_pitch(x, y, z, pitch_deg, q_ref=None):
    """Convenience IK: gripper stays in the vertical plane through the target.
    pitch_deg = 0 horizontal (pointing away from base), -90 pointing straight down,
    +90 pointing straight up."""
    psi = math.atan2(y, x) if math.hypot(x, y) > 1e-9 else 0.0
    ph = math.radians(pitch_deg)
    a = (math.cos(ph) * math.cos(psi), math.cos(ph) * math.sin(psi), math.sin(ph))
    return ik((x, y, z), a, q_ref)


# ---- Servo mapping (calibrate per servo: direction +1/-1, angle at q = 0) ----
SERVO_DIR = [1, 1, 1, 1, 1]
SERVO_CENTER = [90, 90, 90, 90, 90]


def to_servo(q_deg):
    return [int(round(c + d * q)) for q, d, c in zip(q_deg, SERVO_DIR, SERVO_CENTER)]


if __name__ == "__main__":
    np.set_printoptions(precision=2, suppress=True)
    print("Home tip pose:", *tip_pose([0, 0, 0, 0, 0]))

    # Round-trip test: random q -> FK -> IK -> FK
    rng = np.random.default_rng(1)
    worst, fails = 0.0, 0
    for _ in range(5000):
        q = list(rng.uniform(-90, 90, 5))
        p, a = tip_pose(q)
        qs = ik(p, a, q_ref=q)
        if qs is None:
            fails += 1
            continue
        p2, a2 = tip_pose(qs)
        worst = max(worst, np.linalg.norm(p - p2), np.linalg.norm(a - a2) * 100)
    print(f"Round-trip 5000 poses: worst error {worst:.2e} mm, IK failures {fails}")

    q = ik_pitch(250, 0, 100, -90)
    print("IK pick (250,0,100) pointing down ->", np.round(q, 1), "servo", to_servo(q))
    print("check FK ->", *tip_pose(q))
