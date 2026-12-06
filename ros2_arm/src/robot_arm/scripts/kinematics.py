"""Forward and inverse kinematics of the 4-DOF arm (no ROS imports).

Joint 1 turns the arm about the vertical axis. Joints 2, 3 and 4 pitch it in the
vertical plane. At q = 0 the whole arm points straight up. Units: metres, radians.
"""
import math

BASE_H = 0.071   # base height
L1 = 0.10        # joint 1 axis to joint 2 axis
L2 = 0.128
L3 = 0.07
L_EE = 0.11      # wrist to gripper tip

SHOULDER_H = BASE_H + L1   # height of joint 2 above the working plane

# (low, high) for joint1..joint4 - keep identical to the limits in arm.urdf
LIMITS = [(-math.pi / 2, math.pi / 2), (-math.pi / 2, math.pi / 2), (-2.0, 2.0), (-2.0, 2.0)]

# Craig DH parameters (a_{i-1}, alpha_{i-1}, d_i, theta_offset_i); theta_i = q_i + offset
DH = [
    (0.0, 0.0, SHOULDER_H, 0.0),        # frame 1: joint 1 (yaw)
    (0.0, -math.pi / 2, 0.0, -math.pi / 2),  # frame 2: joint 2 (pitch)
    (L2, 0.0, 0.0, 0.0),                # frame 3: joint 3 (pitch)
    (L3, 0.0, 0.0, 0.0),                # frame 4: joint 4 (pitch)
]
DH_TOOL = (L_EE, 0.0, 0.0, 0.0)         # fixed frame E at the gripper tip


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _dh(a, alpha, d, theta):
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return [[ct, -st, 0.0, a],
            [st * ca, ct * ca, -sa, -sa * d],
            [st * sa, ct * sa, ca, ca * d],
            [0.0, 0.0, 0.0, 1.0]]


def forward(q):
    """q = [q1, q2, q3, q4] -> (x, y, z) of the gripper tip."""
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for (a, alpha, d, offset), qi in zip(DH, q):
        T = _mul(T, _dh(a, alpha, d, qi + offset))
    T = _mul(T, _dh(*DH_TOOL))
    return T[0][3], T[1][3], T[2][3]


def _planar(rho, z, phi):
    """Solutions [q2, q3, q4] reaching tip (rho, z) with gripper angle phi from vertical."""
    wr = rho - L_EE * math.sin(phi)
    wz = z - L_EE * math.cos(phi) - SHOULDER_H
    c3 = (wr * wr + wz * wz - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    if abs(c3) > 1.0:
        return []
    out = []
    for s in (1.0, -1.0):                      # two elbow configurations
        q3 = s * math.acos(c3)
        q2 = math.atan2(wr, wz) - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
        out.append((q2, q3, phi - q2 - q3, wr, wz))
    return out


def inverse(x, y, z):
    """Return [q1..q4] that put the gripper tip at (x, y, z), or None if unreachable.

    The 4th joint makes the problem redundant, so the gripper angle is searched from
    pointing straight down to pointing straight up and the first valid one is used.
    """
    r = math.hypot(x, y)
    yaw = math.atan2(y, x) if r > 1e-6 else 0.0     # on the axis the yaw is arbitrary
    options = [(yaw, r)]
    options.append((yaw - math.copysign(math.pi, yaw if yaw else 1.0), -r))  # arm leaning backwards
    for step in range(13):                           # 180, 165, ... 0 degrees
        phi = math.pi - step * math.pi / 12
        for q1, rho in options:
            for q2, q3, q4, wr, wz in _planar(rho, z, phi):
                q = [q1, q2, q3, q4]
                if not all(lo - 1e-9 <= v <= hi + 1e-9 for v, (lo, hi) in zip(q, LIMITS)):
                    continue
                elbow_z = SHOULDER_H + L2 * math.cos(q2)
                wrist_z = SHOULDER_H + L2 * math.cos(q2) + L3 * math.cos(q2 + q3)
                if z < 0.0 or elbow_z < 0.0 or wrist_z < 0.0:   # stay above the working plane
                    continue
                return q
    return None
