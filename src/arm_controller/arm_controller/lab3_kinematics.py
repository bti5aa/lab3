import math


# Robot geometry (metres)
BASE_HEIGHT = 0.08
L1 = 0.12
L2 = 0.15
L3 = 0.09
EE = 0.06

SHOULDER_HEIGHT = BASE_HEIGHT + L1
EFFECTIVE_L3 = L3 + EE

# Joint limits (radians)
JOINT_LIMITS = [
    (-math.pi, math.pi),  # joint1
    (-2.2, 2.2),          # joint2
    (-2.4, 2.4),          # joint3
    (-2.0, 2.0),          # joint4
]


def forward_kinematics(joints):
    """
    Calculate end-effector XYZ position from four joint angles.
    All joint angles are in radians.
    Returns (x, y, z) in metres.
    """
    if len(joints) != 4:
        raise ValueError("Expected exactly 4 joint angles.")

    q1, q2, q3, q4 = joints

    a2 = q2
    a3 = q2 + q3
    a4 = q2 + q3 + q4

    radial = (
        L2 * math.cos(a2)
        + L3 * math.cos(a3)
        + EE * math.cos(a4)
    )

    z = (
        SHOULDER_HEIGHT
        - L2 * math.sin(a2)
        - L3 * math.sin(a3)
        - EE * math.sin(a4)
    )

    x = radial * math.cos(q1)
    y = radial * math.sin(q1)

    return (x, y, z)


def inverse_kinematics(x, y, z):
    """
    Calculate joint angles for a target XYZ position.

    This position-only IK assumes:
      - The wrist is kept straight (q4 = 0).
      - The end-effector points along the forearm.
      - One of the valid elbow configurations is selected.

    Returns (q1, q2, q3, q4) in radians.
    Raises ValueError if the target is unreachable or violates joint limits.
    """

    q1 = math.atan2(y, x)
    radial = math.hypot(x, y)

    # Vertical distance measured downward from the shoulder
    h = SHOULDER_HEIGHT - z

    # Treat L3 and the fixed end-effector length as one link
    distance_sq = radial**2 + h**2
    distance = math.sqrt(distance_sq)

    min_reach = abs(L2 - EFFECTIVE_L3)
    max_reach = L2 + EFFECTIVE_L3

    if distance < min_reach - 1e-9 or distance > max_reach + 1e-9:
        raise ValueError(
            f"Target is outside workspace: distance={distance:.4f} m, "
            f"allowed={min_reach:.4f} to {max_reach:.4f} m."
        )

    cos_q3 = (
        distance_sq - L2**2 - EFFECTIVE_L3**2
    ) / (2.0 * L2 * EFFECTIVE_L3)

    cos_q3 = max(-1.0, min(1.0, cos_q3))

    candidates = []

    # Check both elbow configurations
    for q3 in (math.acos(cos_q3), -math.acos(cos_q3)):

        q2 = (
            math.atan2(h, radial)
            - math.atan2(
                EFFECTIVE_L3 * math.sin(q3),
                L2 + EFFECTIVE_L3 * math.cos(q3)
            )
        )

        q4 = 0.0

        solution = (q1, q2, q3, q4)

        valid = all(
            lower - 1e-9 <= angle <= upper + 1e-9
            for angle, (lower, upper) in zip(solution, JOINT_LIMITS)
        )

        if valid:
            candidates.append(solution)

    if not candidates:
        raise ValueError(
            "Target is geometrically reachable, but no IK solution "
            "satisfies all joint limits."
        )

    # Prefer the solution with the smaller total joint movement
    return min(candidates, key=lambda solution: sum(abs(q) for q in solution))


def position_error(position_a, position_b):
    """Euclidean distance between two XYZ positions, in metres."""
    return math.sqrt(sum(
        (a - b) ** 2 for a, b in zip(position_a, position_b)
    ))
