import numpy as np
import matplotlib.pyplot as plt
from scipy.optimize import differential_evolution

# Fixed Gripper Length (Physical Hardware Baseline)
A4_FIXED = 0.15  # 150 mm tool/gripper offset

# ==============================================================================
# 1. GENERATE REPRESENTATIVE TARGET WORKSPACE GRID
# ==============================================================================
def generate_workspace_grid():
    """
    Creates a realistic task grid:
    - Table level (Z = 0.0 to 0.1m): Vertical top-down picks (-90°) and steep angles (-60°, -45°)
    - Mid/High level (Z = 0.2 to 0.4m): Vertical (-90°), inclined (-45°), and horizontal picks (0°)
    """
    x_samples = np.linspace(0.20, 0.70, 7)   # Depth (7 steps)
    y_samples = np.linspace(-0.70, 0.70, 15) # Width (15 steps)
    z_samples = np.linspace(0.00, 0.40, 5)   # Height (5 steps)
    
    targets = []
    for x in x_samples:
        for y in y_samples:
            for z in z_samples:
                if z <= 0.10:
                    pitches = [-90.0, -60.0, -45.0]  # Table-level pick approach
                else:
                    pitches = [-90.0, -45.0, 0.0]    # Elevated shelf approach
                for phi in pitches:
                    targets.append((x, y, z, phi))
                    
    return np.array(targets)

TARGET_GRID = generate_workspace_grid()
print(f"Generated {len(TARGET_GRID)} workspace test conditions.")

# ==============================================================================
# 2. PARAMETERIZED INVERSE KINEMATICS EVALUATOR
# ==============================================================================
def evaluate_ik_batch(d1, a2, a3, a4, targets):
    x = targets[:, 0]
    y = targets[:, 1]
    z = targets[:, 2]
    phi = np.radians(targets[:, 3])
    
    # 1. Base yaw
    theta1 = np.arctan2(y, x)
    r_d = np.sqrt(x**2 + y**2)
    
    # 2. Decoupled Wrist Center
    r_w = r_d - a4 * np.cos(phi)
    z_w = z - a4 * np.sin(phi)
    
    delta_r = r_w
    delta_z = z_w - d1
    D_sq = delta_r**2 + delta_z**2
    
    # 3. Reachability check
    cos_t3 = (D_sq - a2**2 - a3**2) / (2.0 * a2 * a3)
    valid_reach = np.abs(cos_t3) <= 1.0
    
    reachable = np.zeros(len(targets), dtype=bool)
    
    if np.any(valid_reach):
        cos_t3_v = cos_t3[valid_reach]
        delta_r_v = delta_r[valid_reach]
        delta_z_v = delta_z[valid_reach]
        phi_v = phi[valid_reach]
        
        # Standard Elbow-Up
        sin_t3_v = -np.sqrt(1.0 - cos_t3_v**2)
        theta3_v = np.arctan2(sin_t3_v, cos_t3_v)
        
        beta_v = np.arctan2(delta_z_v, delta_r_v)
        psi_v = np.arctan2(a3 * sin_t3_v, a2 + a3 * cos_t3_v)
        theta2_v = beta_v - psi_v
        
        theta4_v = phi_v - (theta2_v + theta3_v)
        
        # Wrist height clearance check (prevent wrist hitting table)
        z_wrist_valid = z_w[valid_reach] >= 0.02
        
        # Joint Mechanical Limits Check
        lim_j1 = np.abs(theta1[valid_reach]) <= np.radians(95.0)
        lim_j2 = (theta2_v >= np.radians(-25.0)) & (theta2_v <= np.radians(110.0))
        lim_j3 = (theta3_v >= np.radians(-145.0)) & (theta3_v <= np.radians(10.0))
        lim_j4 = (theta4_v >= np.radians(-110.0)) & (theta4_v <= np.radians(110.0))
        
        passed_limits = lim_j1 & lim_j2 & lim_j3 & lim_j4 & z_wrist_valid
        reachable[valid_reach] = passed_limits
        
    return reachable

# ==============================================================================
# 3. GENETIC ALGORITHM FITNESS FUNCTION & CALLBACK
# ==============================================================================
generation_best_costs = []

def fitness_function(params):
    d1, a2, a3 = params
    a4 = A4_FIXED
    
    total_reach = a2 + a3 + a4
    if total_reach > 1.02:  # Strict 1.0m limit envelope
        return 5000.0 + (total_reach - 1.0) * 10000.0
    
    reachable = evaluate_ik_batch(d1, a2, a3, a4, TARGET_GRID)
    coverage_ratio = np.sum(reachable) / len(TARGET_GRID)
    
    # Objective weights
    coverage_penalty = (1.0 - coverage_ratio) * 1000.0
    length_cost = (a2 + a3 + d1) * 3.0
    ratio_penalty = abs(a2 - a3) * 2.0
    
    return coverage_penalty + length_cost + ratio_penalty

def iteration_callback(xk, convergence):
    cost = fitness_function(xk)
    generation_best_costs.append(cost)

# ==============================================================================
# 4. EXECUTE GENETIC OPTIMIZATION
# ==============================================================================
if __name__ == "__main__":
    print("=========================================================")
    print("   PROJECT THUMB-E: LINK LENGTH GENETIC OPTIMIZATION     ")
    print("=========================================================\n")
    
    # Tightened bounds around target reach: [d1, a2, a3] (meters)
    bounds = [
        (0.20, 0.35),  # d1: Base elevation
        (0.38, 0.48),  # a2: Upper arm length
        (0.35, 0.45)   # a3: Forearm length
    ]
    
    print("Running Differential Evolution...")
    result = differential_evolution(
        fitness_function,
        bounds,
        strategy='best1bin',
        maxiter=35,
        popsize=15,
        tol=1e-3,
        mutation=(0.5, 1.0),
        recombination=0.7,
        seed=42,
        callback=iteration_callback,
        disp=True
    )
    
    opt_d1, opt_a2, opt_a3 = result.x
    opt_reach = opt_a2 + opt_a3 + A4_FIXED
    
    final_reachable = evaluate_ik_batch(opt_d1, opt_a2, opt_a3, A4_FIXED, TARGET_GRID)
    final_coverage = (np.sum(final_reachable) / len(TARGET_GRID)) * 100.0
    
    print("\n=========================================================")
    print("                 OPTIMIZED DIMENSIONS                    ")
    print("=========================================================")
    print(f"Optimal Base Elevation (d1)  : {opt_d1*1000.0:.1f} mm  ({opt_d1:.3f} m)")
    print(f"Optimal Upper Arm Link (a2)  : {opt_a2*1000.0:.1f} mm  ({opt_a2:.3f} m)")
    print(f"Optimal Forearm Link (a3)    : {opt_a3*1000.0:.1f} mm  ({opt_a3:.3f} m)")
    print(f"Fixed Tool/Gripper (a4)      : {A4_FIXED*1000.0:.1f} mm  ({A4_FIXED:.3f} m)")
    print(f"Total Horizontal Reach       : {opt_reach*1000.0:.1f} mm  ({opt_reach:.3f} m)")
    print(f"Application Envelope Coverage: {final_coverage:.2f}%")
    print("=========================================================\n")

    # ==============================================================================
    # 5. VISUALIZE REACHABILITY & WORKSPACE COVERAGE
    # ==============================================================================
    fig = plt.figure(figsize=(12, 5))
    
    # Subplot 1: True Generation Convergence Curve
    ax1 = fig.add_subplot(121)
    if len(generation_best_costs) > 0:
        ax1.plot(range(1, len(generation_best_costs) + 1), generation_best_costs, 'b-o', markersize=4, linewidth=1.5)
        ax1.set_title('GA Best Fitness Progression per Generation', fontsize=11)
        ax1.set_xlabel('Generation / Iteration')
        ax1.set_ylabel('Objective Function Cost')
        ax1.grid(True, linestyle='--', alpha=0.6)

    # Subplot 2: 3D Point Cloud Set
    ax2 = fig.add_subplot(122, projection='3d')
    reachable_pts = TARGET_GRID[final_reachable]
    unreachable_pts = TARGET_GRID[~final_reachable]
    
    if len(reachable_pts) > 0:
        ax2.scatter(reachable_pts[:, 0], reachable_pts[:, 1], reachable_pts[:, 2],
                    color='forestgreen', s=15, alpha=0.6, label=f'Reachable ({final_coverage:.1f}%)')
    if len(unreachable_pts) > 0:
        ax2.scatter(unreachable_pts[:, 0], unreachable_pts[:, 1], unreachable_pts[:, 2],
                    color='crimson', s=20, marker='x', label='Unreachable')

    # Draw Desktop Boundary
    ax2.set_xlim([-0.1, 0.8])
    ax2.set_ylim([-0.8, 0.8])
    ax2.set_zlim([0.0, 0.8])
    ax2.set_xlabel('X (Depth) [m]')
    ax2.set_ylabel('Y (Width) [m]')
    ax2.set_zlabel('Z (Height) [m]')
    ax2.set_title(f'Reachable Set Coverage (Reach = {opt_reach:.2f} m)', fontsize=11)
    ax2.legend(loc='upper right')
    ax2.view_init(elev=25, azim=-60)
    
    plt.tight_layout()
    plt.show()