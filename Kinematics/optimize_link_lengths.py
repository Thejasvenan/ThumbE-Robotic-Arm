"""
===============================================================
THUMB-E — COMPACT PROTOTYPE GEOMETRY OPTIMIZER
===============================================================

Purpose
-------
Optimize:
    d1 = base elevation
    a2 = upper-arm length
    a3 = forearm length

while keeping:
    a4 = fixed TCP / gripper offset

NEW PRIMARY REQUIREMENT
-----------------------
The TCP must be capable of reaching at least:

    300 mm horizontal distance
    at ground level (z = 0)

This is treated as a HARD CONSTRAINT.

The optimizer also considers:
    - Desktop task workspace
    - Tool orientations: 0°, -45°, -90°
    - Both elbow-up and elbow-down IK branches
    - J1/J2/J3/J4 limits
    - Minimum elbow clearance
    - Minimum wrist clearance
    - Total reach
    - Link-length ratio
    - Shoulder torque
    - Moving mass

The result is intended as an INITIAL CAD DESIGN,
not the final motor/FEA design.

===============================================================
"""

import numpy as np
import matplotlib.pyplot as plt

from scipy.optimize import differential_evolution


# =============================================================
# 1. FIXED PARAMETERS
# =============================================================

# Fixed tool / gripper distance from wrist joint
A4_FIXED = 0.090       # m = 90 mm

# Payload assumptions
M_PAYLOAD = 0.250      # kg
M_GRIPPER_TCP = 0.210  # kg

# Total distal load
M_TCP_TOTAL = M_PAYLOAD + M_GRIPPER_TCP

# Approximate elbow motor mass
M_ELBOW_MOTOR = 0.240  # kg

# Approximate linear density of links
RHO_LINK = 0.820       # kg/m

# Preliminary actuator torque ceiling
TAU_RATED = 5.0        # Nm

# Approximate moving-mass budget
M_BUDGET = 1.30        # kg


# =============================================================
# 2. OBJECTIVE WEIGHTS
# =============================================================

W_DEX = 0.55
W_TORQUE = 0.30
W_MASS = 0.15


# =============================================================
# 3. DESKTOP TASK WORKSPACE
# =============================================================

# Main task workspace
#
# This represents the useful sorting area rather than
# the theoretical robot workspace.

X_MIN = 0.050
X_MAX = 0.250

Y_MIN = -0.100
Y_MAX = 0.100

Z_MIN = 0.000
Z_MAX = 0.150


# Tool orientations
#
# 0 deg    -> horizontal
# -45 deg  -> inclined
# -90 deg  -> downward
#
# These are deliberately all retained because the user wants
# 0-degree grabbing capability.

PITCHES_DEG = [0.0, -45.0, -90.0]
PITCHES = np.deg2rad(PITCHES_DEG)


# =============================================================
# 4. NEW PRIMARY GROUND-REACH REQUIREMENT
# =============================================================

GROUND_REACH_MIN = 0.300       # 300 mm
GROUND_Z = 0.000               # ground plane

# Number of points used to test the ground reach
GROUND_REACH_SAMPLES = 15

# We test several orientations too.
GROUND_PITCHES_DEG = [0.0, -45.0, -90.0]
GROUND_PITCHES = np.deg2rad(GROUND_PITCHES_DEG)


# =============================================================
# 5. CLEARANCE REQUIREMENTS
# =============================================================

# Minimum elbow height above ground
MIN_ELBOW_CLEARANCE = 0.030   # 30 mm

# Minimum wrist height above ground
MIN_WRIST_CLEARANCE = 0.020   # 20 mm


# =============================================================
# 6. JOINT LIMITS
# =============================================================

# J1: base yaw
J1_MIN = np.deg2rad(-65.0)
J1_MAX = np.deg2rad(65.0)

# J2: shoulder
#
# Negative values allow the arm to move downward.
J2_MIN = np.deg2rad(-65.0)
J2_MAX = np.deg2rad(95.0)

# J3: elbow
#
# Both positive and negative configurations are allowed.
J3_MIN = np.deg2rad(-155.0)
J3_MAX = np.deg2rad(155.0)

# J4: wrist pitch
J4_MIN = np.deg2rad(-110.0)
J4_MAX = np.deg2rad(90.0)


# =============================================================
# 7. DESIGN BOUNDS
# =============================================================

# d1 = base elevation
D1_MIN = 0.110
D1_MAX = 0.200

# a2 = upper arm
A2_MIN = 0.100
A2_MAX = 0.170

# a3 = forearm
A3_MIN = 0.100
A3_MAX = 0.170


# Desired approximate total structural reach
#
# This is no longer the primary requirement.
# The ground-reach constraint is more important.
TOTAL_REACH_MIN = 0.300
TOTAL_REACH_MAX = 0.380


# Desired link-length ratio
RATIO_MIN = 0.80
RATIO_MAX = 1.20


# =============================================================
# 8. PENALTY CONSTANTS
# =============================================================

PENALTY = 1e4

PENALTY_GROUND_REACH = 2e5
PENALTY_WORKSPACE = 5e4
PENALTY_JOINT = 5e4
PENALTY_CLEARANCE = 5e4
PENALTY_REACH = 5e4
PENALTY_RATIO = 2e4


# =============================================================
# 9. FK
# =============================================================

def forward_kinematics(
    d1,
    a2,
    a3,
    a4,
    theta1,
    theta2,
    theta3,
    theta4
):
    """
    Geometric FK for the 4-DOF RRRR robot.

    Returns:
        x, y, z
    """

    phi = theta2 + theta3 + theta4

    radial = (
        a2 * np.cos(theta2)
        + a3 * np.cos(theta2 + theta3)
        + a4 * np.cos(phi)
    )

    x = np.cos(theta1) * radial
    y = np.sin(theta1) * radial

    z = (
        d1
        + a2 * np.sin(theta2)
        + a3 * np.sin(theta2 + theta3)
        + a4 * np.sin(phi)
    )

    return np.array([x, y, z])


# =============================================================
# 10. WRIST-CENTER IK
# =============================================================

def solve_ik(
    x,
    y,
    z,
    pitch,
    d1,
    a2,
    a3,
    a4
):
    """
    Closed-form IK.

    Returns:
        list of valid solutions.

    Each solution:
        [theta1, theta2, theta3, theta4]

    Both elbow branches are returned.
    """

    theta1 = np.arctan2(y, x)

    r = np.sqrt(x*x + y*y)

    # Wrist center
    rw = r - a4 * np.cos(pitch)
    zw = z - a4 * np.sin(pitch)

    # Relative wrist-center position
    dz = zw - d1

    D = (
        rw*rw
        + dz*dz
        - a2*a2
        - a3*a3
    ) / (2.0 * a2 * a3)

    # Numerical tolerance
    if D < -1.0 or D > 1.0:
        return []

    D = np.clip(D, -1.0, 1.0)

    solutions = []

    # =========================================================
    # ELBOW BRANCH 1
    # =========================================================

    theta3 = np.arccos(D)

    beta = np.arctan2(dz, rw)

    psi = np.arctan2(
        a3 * np.sin(theta3),
        a2 + a3 * np.cos(theta3)
    )

    theta2 = beta - psi

    theta4 = pitch - theta2 - theta3

    solutions.append(
        np.array([
            theta1,
            theta2,
            theta3,
            theta4
        ])
    )

    # =========================================================
    # ELBOW BRANCH 2
    # =========================================================

    theta3 = -np.arccos(D)

    beta = np.arctan2(dz, rw)

    psi = np.arctan2(
        a3 * np.sin(theta3),
        a2 + a3 * np.cos(theta3)
    )

    theta2 = beta - psi

    theta4 = pitch - theta2 - theta3

    solutions.append(
        np.array([
            theta1,
            theta2,
            theta3,
            theta4
        ])
    )

    return solutions


# =============================================================
# 11. JOINT-LIMIT CHECK
# =============================================================

def within_joint_limits(q):
    """
    Check all joint limits.
    """

    theta1, theta2, theta3, theta4 = q

    return (
        J1_MIN <= theta1 <= J1_MAX
        and
        J2_MIN <= theta2 <= J2_MAX
        and
        J3_MIN <= theta3 <= J3_MAX
        and
        J4_MIN <= theta4 <= J4_MAX
    )


# =============================================================
# 12. ELBOW HEIGHT
# =============================================================

def elbow_height(d1, a2, theta2):
    """
    Height of J3/elbow joint.
    """

    return d1 + a2 * np.sin(theta2)


# =============================================================
# 13. WRIST CENTER HEIGHT
# =============================================================

def wrist_center_height(
    d1,
    a2,
    a3,
    theta2,
    theta3
):
    """
    Height of wrist center J4.
    """

    return (
        d1
        + a2 * np.sin(theta2)
        + a3 * np.sin(theta2 + theta3)
    )


# =============================================================
# 14. ELBOW CLEARANCE CHECK
# =============================================================

def valid_clearance(
    q,
    d1,
    a2,
    a3
):
    """
    Check elbow and wrist-center clearance.
    """

    theta1, theta2, theta3, theta4 = q

    ze = elbow_height(
        d1,
        a2,
        theta2
    )

    zw = wrist_center_height(
        d1,
        a2,
        a3,
        theta2,
        theta3
    )

    if ze < MIN_ELBOW_CLEARANCE:
        return False

    if zw < MIN_WRIST_CLEARANCE:
        return False

    return True


# =============================================================
# 15. SHOULDER TORQUE ESTIMATE
# =============================================================

def estimate_shoulder_torque(
    d1,
    a2,
    a3
):
    """
    Simplified static shoulder torque estimate.

    This is NOT the final dynamic torque.

    The calculation assumes the distal masses act at
    approximate lever-arm positions.
    """

    # Approximate link masses
    m_link2 = RHO_LINK * a2
    m_link3 = RHO_LINK * a3

    # Approximate COM locations
    r_link2 = a2 / 2.0
    r_link3 = a2 + a3 / 2.0

    # Payload/TCP radial location
    r_tcp = a2 + a3 + 0.09

    # Elbow motor approximately located at end of link 2
    r_elbow_motor = a2

    g = 9.81

    torque = (
        m_link2 * g * r_link2
        +
        m_link3 * g * r_link3
        +
        M_ELBOW_MOTOR * g * r_elbow_motor
        +
        M_TCP_TOTAL * g * r_tcp
    )

    return torque


# =============================================================
# 16. MOVING MASS
# =============================================================

def estimate_moving_mass(
    a2,
    a3
):
    """
    Approximate moving mass.
    """

    m_link2 = RHO_LINK * a2
    m_link3 = RHO_LINK * a3

    return (
        m_link2
        + m_link3
        + M_ELBOW_MOTOR
        + M_TCP_TOTAL
    )


# =============================================================
# 17. THEORETICAL MAX GROUND REACH
# =============================================================

def theoretical_ground_reach(
    d1,
    a2,
    a3,
    a4
):
    """
    Ideal geometric ground reach.

    This ignores joint limits and collision geometry.

    For a TCP at z=0:

        horizontal^2 + d1^2 <= L^2

    where:

        L = a2 + a3 + a4
    """

    L = a2 + a3 + a4

    if L <= d1:
        return 0.0

    return np.sqrt(
        L*L - d1*d1
    )


# =============================================================
# 18. ACTUAL GROUND-REACH TEST
# =============================================================

def actual_ground_reach(
    d1,
    a2,
    a3,
    a4
):
    """
    Numerically determine the maximum horizontal TCP radius
    reachable at ground level while satisfying:

        - IK
        - joint limits
        - elbow clearance
        - wrist clearance

    We test several orientations.
    """

    best_r = 0.0

    # Search radial distance
    radii = np.linspace(
        0.0,
        0.40,
        161
    )

    for r in radii:

        reachable_here = False

        for pitch in GROUND_PITCHES:

            x = r
            y = 0.0
            z = GROUND_Z

            solutions = solve_ik(
                x,
                y,
                z,
                pitch,
                d1,
                a2,
                a3,
                a4
            )

            for q in solutions:

                if not within_joint_limits(q):
                    continue

                if not valid_clearance(
                    q,
                    d1,
                    a2,
                    a3
                ):
                    continue

                # Verify FK
                p = forward_kinematics(
                    d1,
                    a2,
                    a3,
                    a4,
                    *q
                )

                error = np.linalg.norm(
                    p - np.array([x, y, z])
                )

                if error < 1e-6:

                    reachable_here = True
                    break

            if reachable_here:
                break

        if reachable_here:
            best_r = r

    return best_r


# =============================================================
# 19. GROUND TARGET VALIDATION
# =============================================================

def ground_target_coverage(
    d1,
    a2,
    a3,
    a4
):
    """
    Determine what percentage of ground targets up to
    300 mm are reachable.

    This is separate from actual_ground_reach().
    """

    radii = np.linspace(
        0.10,
        GROUND_REACH_MIN,
        GROUND_REACH_SAMPLES
    )

    reachable = 0
    total = 0

    for r in radii:

        for pitch in GROUND_PITCHES:

            x = r
            y = 0.0
            z = GROUND_Z

            total += 1

            solutions = solve_ik(
                x,
                y,
                z,
                pitch,
                d1,
                a2,
                a3,
                a4
            )

            valid = False

            for q in solutions:

                if not within_joint_limits(q):
                    continue

                if not valid_clearance(
                    q,
                    d1,
                    a2,
                    a3
                ):
                    continue

                valid = True
                break

            if valid:
                reachable += 1

    if total == 0:
        return 0.0

    return 100.0 * reachable / total


# =============================================================
# 20. TASK WORKSPACE GENERATION
# =============================================================

def generate_workspace_targets():
    """
    Generate Cartesian task targets.
    """

    xs = np.linspace(
        X_MIN,
        X_MAX,
        7
    )

    ys = np.linspace(
        Y_MIN,
        Y_MAX,
        7
    )

    zs = np.linspace(
        Z_MIN,
        Z_MAX,
        5
    )

    targets = []

    for x in xs:
        for y in ys:
            for z in zs:
                for pitch in PITCHES:

                    targets.append(
                        (
                            x,
                            y,
                            z,
                            pitch
                        )
                    )

    return targets


TASK_TARGETS = generate_workspace_targets()


# =============================================================
# 21. TASK WORKSPACE COVERAGE
# =============================================================

def workspace_coverage(
    d1,
    a2,
    a3,
    a4
):
    """
    Percentage of task targets that are reachable.
    """

    reachable = 0

    for x, y, z, pitch in TASK_TARGETS:

        solutions = solve_ik(
            x,
            y,
            z,
            pitch,
            d1,
            a2,
            a3,
            a4
        )

        valid = False

        for q in solutions:

            if not within_joint_limits(q):
                continue

            if not valid_clearance(
                q,
                d1,
                a2,
                a3
            ):
                continue

            valid = True
            break

        if valid:
            reachable += 1

    return (
        100.0
        * reachable
        / len(TASK_TARGETS)
    )


# =============================================================
# 22. OBJECTIVE FUNCTION
# =============================================================

evaluation_cache = {}


def objective(x):
    """
    Differential Evolution objective.

    x:
        [d1, a2, a3]
    """

    d1, a2, a3 = x

    key = tuple(
        np.round(
            np.array(x),
            7
        )
    )

    if key in evaluation_cache:
        return evaluation_cache[key]

    # ---------------------------------------------------------
    # TOTAL REACH
    # ---------------------------------------------------------

    total_reach = (
        a2
        + a3
        + A4_FIXED
    )

    # ---------------------------------------------------------
    # LINK RATIO
    # ---------------------------------------------------------

    ratio = a2 / a3

    # ---------------------------------------------------------
    # MASS
    # ---------------------------------------------------------

    moving_mass = estimate_moving_mass(
        a2,
        a3
    )

    # ---------------------------------------------------------
    # SHOULDER TORQUE
    # ---------------------------------------------------------

    tau = estimate_shoulder_torque(
        d1,
        a2,
        a3
    )

    # ---------------------------------------------------------
    # THEORETICAL GROUND REACH
    # ---------------------------------------------------------

    R_ground_theoretical = theoretical_ground_reach(
        d1,
        a2,
        a3,
        A4_FIXED
    )

    # ---------------------------------------------------------
    # HARD CONSTRAINT:
    # 300 MM GROUND REACH
    # ---------------------------------------------------------

    if R_ground_theoretical < GROUND_REACH_MIN:

        deficit = (
            GROUND_REACH_MIN
            - R_ground_theoretical
        )

        penalty = (
            PENALTY_GROUND_REACH
            * (
                1.0
                + deficit / GROUND_REACH_MIN
            )
        )

        evaluation_cache[key] = penalty

        return penalty

    # ---------------------------------------------------------
    # TOTAL REACH CONSTRAINT
    # ---------------------------------------------------------

    if total_reach < TOTAL_REACH_MIN:

        penalty = PENALTY_REACH * (
            TOTAL_REACH_MIN
            - total_reach
        )

        evaluation_cache[key] = penalty

        return penalty

    if total_reach > TOTAL_REACH_MAX:

        penalty = PENALTY_REACH * (
            total_reach
            - TOTAL_REACH_MAX
        )

        evaluation_cache[key] = penalty

        return penalty

    # ---------------------------------------------------------
    # LINK RATIO CONSTRAINT
    # ---------------------------------------------------------

    if ratio < RATIO_MIN:

        penalty = PENALTY_RATIO * (
            RATIO_MIN - ratio
        )

        evaluation_cache[key] = penalty

        return penalty

    if ratio > RATIO_MAX:

        penalty = PENALTY_RATIO * (
            ratio - RATIO_MAX
        )

        evaluation_cache[key] = penalty

        return penalty

    # ---------------------------------------------------------
    # MASS CONSTRAINT
    # ---------------------------------------------------------

    if moving_mass > M_BUDGET:

        penalty = PENALTY * (
            moving_mass
            - M_BUDGET
        )

        evaluation_cache[key] = penalty

        return penalty

    # ---------------------------------------------------------
    # TASK WORKSPACE
    # ---------------------------------------------------------

    coverage = workspace_coverage(
        d1,
        a2,
        a3,
        A4_FIXED
    )

    # ---------------------------------------------------------
    # NORMALIZED OBJECTIVES
    # ---------------------------------------------------------

    dexterity_cost = (
        1.0
        - coverage / 100.0
    )

    torque_cost = (
        tau / TAU_RATED
    )

    mass_cost = (
        moving_mass / M_BUDGET
    )

    # ---------------------------------------------------------
    # FINAL OBJECTIVE
    # ---------------------------------------------------------

    cost = (
        W_DEX * dexterity_cost
        +
        W_TORQUE * torque_cost
        +
        W_MASS * mass_cost
    )

    evaluation_cache[key] = cost

    return cost


# =============================================================
# 23. DIFFERENTIAL EVOLUTION
# =============================================================

print()
print("=" * 65)
print("       THUMB-E COMPACT PROTOTYPE OPTIMIZATION")
print("=" * 65)
print()

print("Primary requirement:")
print("  Ground-level horizontal TCP reach >= 300 mm")
print()

print("Task workspace:")
print(
    f"  X = {X_MIN*1000:.0f} to "
    f"{X_MAX*1000:.0f} mm"
)

print(
    f"  Y = {Y_MIN*1000:.0f} to "
    f"{Y_MAX*1000:.0f} mm"
)

print(
    f"  Z = {Z_MIN*1000:.0f} to "
    f"{Z_MAX*1000:.0f} mm"
)

print(
    f"  Pitch = {PITCHES_DEG}"
)

print()
print("Starting optimization...")
print()


history = []


def callback(xk, convergence):

    value = objective(xk)

    history.append(value)

    print(
        f"Iteration {len(history):3d} | "
        f"Cost = {value:.6f} | "
        f"d1 = {xk[0]*1000:6.1f} mm | "
        f"a2 = {xk[1]*1000:6.1f} mm | "
        f"a3 = {xk[2]*1000:6.1f} mm"
    )


result = differential_evolution(
    objective,
    bounds=[
        (D1_MIN, D1_MAX),
        (A2_MIN, A2_MAX),
        (A3_MIN, A3_MAX)
    ],
    strategy="best1bin",
    maxiter=150,
    popsize=15,
    tol=1e-7,
    mutation=(0.5, 1.0),
    recombination=0.7,
    polish=True,
    callback=callback,
    seed=42,
    workers=1
)


# =============================================================
# 24. OPTIMAL PARAMETERS
# =============================================================

d1_opt = result.x[0]
a2_opt = result.x[1]
a3_opt = result.x[2]

a4_opt = A4_FIXED

total_reach = (
    a2_opt
    + a3_opt
    + a4_opt
)

ratio = (
    a2_opt
    / a3_opt
)

moving_mass = estimate_moving_mass(
    a2_opt,
    a3_opt
)

tau = estimate_shoulder_torque(
    d1_opt,
    a2_opt,
    a3_opt
)

torque_fos = (
    TAU_RATED
    / tau
)

theoretical_ground = theoretical_ground_reach(
    d1_opt,
    a2_opt,
    a3_opt,
    a4_opt
)

actual_ground = actual_ground_reach(
    d1_opt,
    a2_opt,
    a3_opt,
    a4_opt
)

ground_coverage = ground_target_coverage(
    d1_opt,
    a2_opt,
    a3_opt,
    a4_opt
)

task_coverage = workspace_coverage(
    d1_opt,
    a2_opt,
    a3_opt,
    a4_opt
)


# =============================================================
# 25. MINIMUM ELBOW HEIGHT ESTIMATE
# =============================================================

# Theoretical worst case based on J2 minimum
z_elbow_limit = (
    d1_opt
    +
    a2_opt * np.sin(J2_MIN)
)


# =============================================================
# 26. RESULTS
# =============================================================

print()
print("=" * 65)
print("             OPTIMIZED COMPACT PROTOTYPE")
print("=" * 65)

print(
    f"Base Elevation (d1)          : "
    f"{d1_opt*1000:.1f} mm"
)

print(
    f"Upper Arm Length (a2)        : "
    f"{a2_opt*1000:.1f} mm"
)

print(
    f"Forearm Length (a3)          : "
    f"{a3_opt*1000:.1f} mm"
)

print(
    f"Fixed Tool / Gripper (a4)    : "
    f"{a4_opt*1000:.1f} mm"
)

print(
    f"Total Structural Reach      : "
    f"{total_reach*1000:.1f} mm"
)

print(
    f"Link Ratio (a2/a3)           : "
    f"{ratio:.3f}"
)

print("-" * 65)

print(
    f"Theoretical Ground Reach     : "
    f"{theoretical_ground*1000:.1f} mm"
)

print(
    f"Actual IK Ground Reach       : "
    f"{actual_ground*1000:.1f} mm"
)

print(
    f"Ground Reach Coverage        : "
    f"{ground_coverage:.2f}%"
)

print("-" * 65)

print(
    f"Peak Shoulder Torque         : "
    f"{tau:.2f} N.m"
)

print(
    f"Shoulder Torque FOS          : "
    f"{torque_fos:.2f}"
)

print(
    f"Total Moving Mass            : "
    f"{moving_mass:.3f} kg"
)

print(
    f"Reachable Task Coverage      : "
    f"{task_coverage:.2f}%"
)

print(
    f"J2-limit Elbow Height        : "
    f"{z_elbow_limit*1000:.1f} mm"
)

print("=" * 65)
print()


# =============================================================
# 27. OPTIMIZATION STATUS
# =============================================================

if result.success:
    print("Optimization converged successfully.")
else:
    print("WARNING: Optimizer did not fully converge.")

print()
print("Ground reach requirement:")
print(
    f"  Required : {GROUND_REACH_MIN*1000:.0f} mm"
)

print(
    f"  Actual   : {actual_ground*1000:.1f} mm"
)

if actual_ground >= GROUND_REACH_MIN:
    print("  STATUS   : PASS")
else:
    print("  STATUS   : FAIL")

print()


# =============================================================
# 28. CONVERGENCE PLOT
# =============================================================

if len(history) > 0:

    plt.figure(
        figsize=(8, 5)
    )

    plt.plot(
        history,
        linewidth=2
    )

    plt.xlabel(
        "Optimization Iteration"
    )

    plt.ylabel(
        "Objective Cost"
    )

    plt.title(
        "Thumb-E Optimization Convergence"
    )

    plt.grid(True)

    plt.tight_layout()

    plt.show()


# =============================================================
# 29. SIMPLE 3D REACH VISUALIZATION
# =============================================================

fig = plt.figure(
    figsize=(9, 7)
)

ax = fig.add_subplot(
    111,
    projection="3d"
)


# -------------------------------------------------------------
# Generate FK points from random valid joint configurations
# -------------------------------------------------------------

rng = np.random.default_rng(42)

points = []

for _ in range(10000):

    q = np.array([
        rng.uniform(J1_MIN, J1_MAX),
        rng.uniform(J2_MIN, J2_MAX),
        rng.uniform(J3_MIN, J3_MAX),
        rng.uniform(J4_MIN, J4_MAX)
    ])

    if not valid_clearance(
        q,
        d1_opt,
        a2_opt,
        a3_opt
    ):
        continue

    p = forward_kinematics(
        d1_opt,
        a2_opt,
        a3_opt,
        a4_opt,
        *q
    )

    # Keep useful plotting range
    if (
        p[2] >= 0
        and
        p[2] <= 0.40
        and
        abs(p[0]) <= 0.40
        and
        abs(p[1]) <= 0.40
    ):
        points.append(p)


points = np.array(points)


if len(points) > 0:

    ax.scatter(
        points[:, 0] * 1000,
        points[:, 1] * 1000,
        points[:, 2] * 1000,
        s=2,
        alpha=0.15
    )


# -------------------------------------------------------------
# Ground-level 300 mm target circle
# -------------------------------------------------------------

theta = np.linspace(
    0,
    2*np.pi,
    200
)

x_circle = (
    GROUND_REACH_MIN
    * np.cos(theta)
)

y_circle = (
    GROUND_REACH_MIN
    * np.sin(theta)
)

z_circle = np.zeros_like(theta)


ax.plot(
    x_circle * 1000,
    y_circle * 1000,
    z_circle * 1000,
    linewidth=2,
    label="300 mm ground reach"
)


# -------------------------------------------------------------
# Base plane reference
# -------------------------------------------------------------

ax.scatter(
    [0],
    [0],
    [d1_opt * 1000],
    s=80,
    label="J2 / Shoulder"
)


ax.set_xlabel(
    "X (mm)"
)

ax.set_ylabel(
    "Y (mm)"
)

ax.set_zlabel(
    "Z (mm)"
)

ax.set_title(
    "Thumb-E Compact Prototype Reachability"
)

ax.legend()

plt.tight_layout()

plt.show()


# =============================================================
# 30. FINAL ENGINEERING SUMMARY
# =============================================================

print()
print("=" * 65)
print("ENGINEERING INTERPRETATION")
print("=" * 65)

print()
print(
    "The optimizer was NOT allowed to satisfy the design merely "
    "by having ~300 mm of total link length."
)

print()
print(
    "A minimum 300 mm horizontal ground reach was imposed "
    "as the primary geometric requirement."
)

print()
print(
    "Therefore the resulting d1, a2 and a3 are selected as a "
    "combination rather than independently."
)

print()
print(
    "IMPORTANT:"
)

print(
    "Theoretical ground reach is an ideal geometric limit."
)

print(
    "Actual IK ground reach includes joint limits and clearance."
)

print(
    "Final CAD reach must still be checked for:"
)

print(
    "  - physical link collision"
)

print(
    "  - motor housing collision"
)

print(
    "  - base collision"
)

print(
    "  - gripper geometry"
)

print(
    "  - tabletop collision"
)

print(
    "  - actual cube grasping pose"
)

print()
print(
    "Use this geometry as the next SolidWorks starting point."
)

print("=" * 65)