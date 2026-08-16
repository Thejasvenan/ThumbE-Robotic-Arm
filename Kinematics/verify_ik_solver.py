import numpy as np
from robot_model import compute_fk_geometric, solve_ik

if __name__ == "__main__":
    print("=========================================================")
    print("   PROJECT THUMB-E: INVERSE KINEMATICS VALIDATION PROOF  ")
    print("=========================================================\n")
    
    # -----------------------------------------------------------------
    # TEST 1: Single Known Target Point (Vertical Top-Down Pick: -90°)
    # -----------------------------------------------------------------
    target_x = 0.40
    target_y = 0.20
    target_z = 0.05
    target_phi = -90.0  # Top-down gripper approach
    
    print(f"Target Cartesian TCP: X={target_x:.3f} m, Y={target_y:.3f} m, Z={target_z:.3f} m (Pitch={target_phi}°)")
    
    ik_sol = solve_ik(target_x, target_y, target_z, phi_deg=target_phi, elbow_config='up')
    
    if ik_sol is not None:
        t1, t2, t3, t4 = ik_sol
        print(f"Solved Joint Angles (Elbow-Up):")
        print(f"  J1 (Base)    : {np.degrees(t1):.2f}°")
        print(f"  J2 (Shoulder): {np.degrees(t2):.2f}°")
        print(f"  J3 (Elbow)   : {np.degrees(t3):.2f}°")
        print(f"  J4 (Wrist)   : {np.degrees(t4):.2f}°")
        
        # Round-trip verification through Forward Kinematics
        fk_points = compute_fk_geometric(t1, t2, t3, t4)
        tcp_achieved = fk_points[-1]
        
        pos_error = np.linalg.norm(np.array([target_x, target_y, target_z]) - tcp_achieved)
        pitch_achieved = np.degrees(t2 + t3 + t4)
        pitch_error = abs(target_phi - pitch_achieved)
        
        print(f"\nFK Re-calculation from Solved Angles:")
        print(f"  Achieved TCP : X={tcp_achieved[0]:.6f}, Y={tcp_achieved[1]:.6f}, Z={tcp_achieved[2]:.6f}")
        print(f"  Position Error : {pos_error:.2e} meters")
        print(f"  Pitch Angle Error : {pitch_error:.2e} degrees\n")
    else:
        print("Target reported unreachable.\n")

    # -----------------------------------------------------------------
    # TEST 2: Monte Carlo Round-Trip Check (1,000 Random Joint Poses)
    # -----------------------------------------------------------------
    print("Running Monte Carlo Round-Trip Verification (1,000 Configurations)...")
    np.random.seed(42)
    max_pos_error = 0.0
    max_pitch_error = 0.0
    failed_solutions = 0

    for _ in range(1000):
        # Generate random joint configuration within reasonable mechanical reach
        rand_t1 = np.random.uniform(-np.radians(80), np.radians(80))
        rand_t2 = np.random.uniform(np.radians(10), np.radians(80))
        rand_t3 = np.random.uniform(-np.radians(100), -np.radians(10)) # Natural elbow-up range
        rand_t4 = np.random.uniform(-np.radians(60), np.radians(60))
        
        # 1. Forward pass
        pts = compute_fk_geometric(rand_t1, rand_t2, rand_t3, rand_t4)
        target_pos = pts[-1]
        phi_target = np.degrees(rand_t2 + rand_t3 + rand_t4)
        
        # 2. Inverse solve
        sol = solve_ik(target_pos[0], target_pos[1], target_pos[2], phi_deg=phi_target, elbow_config='up')
        
        if sol is None:
            failed_solutions += 1
            continue
            
        # 3. Check position recovered by solved angles
        pts_recovered = compute_fk_geometric(*sol)
        err = np.linalg.norm(target_pos - pts_recovered[-1])
        pitch_err = abs(phi_target - np.degrees(sol[1] + sol[2] + sol[3]))
        
        if err > max_pos_error:
            max_pos_error = err
        if pitch_err > max_pitch_error:
            max_pitch_error = pitch_err

    print(f"Failed / Out of Reach: {failed_solutions}")
    print(f"Max Position Tracking Error: {max_pos_error:.2e} meters")
    print(f"Max Orientation Pitch Error: {max_pitch_error:.2e} degrees")

    if max_pos_error < 1e-12 and failed_solutions == 0:
        print("\n--> PROOF COMPLETE: Inverse Kinematics Solver is 100% Deterministic & Exact.")