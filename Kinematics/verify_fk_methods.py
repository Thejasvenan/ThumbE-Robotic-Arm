import numpy as np
from robot_model import compute_fk_geometric, compute_fk_dh

if __name__ == "__main__":
    print("=========================================================")
    print("  PROJECT THUMB-E: FORWARD KINEMATICS VALIDATION PROOF   ")
    print("=========================================================\n")

    t_deg = [30.0, 45.0, -35.0, 20.0]
    t1, t2, t3, t4 = np.radians(t_deg)

    pts_geom = compute_fk_geometric(t1, t2, t3, t4)
    pts_dh, _ = compute_fk_dh(t1, t2, t3, t4)

    print(f"Test Configuration: J1={t_deg[0]}°, J2={t_deg[1]}°, J3={t_deg[2]}°, J4={t_deg[3]}°\n")
    print(f"Method 1 (Geometric) TCP: X={pts_geom[-1,0]:.6f}, Y={pts_geom[-1,1]:.6f}, Z={pts_geom[-1,2]:.6f}")
    print(f"Method 2 (Craig DH)  TCP: X={pts_dh[-1,0]:.6f}, Y={pts_dh[-1,1]:.6f}, Z={pts_dh[-1,2]:.6f}")

    # Monte Carlo check across 1000 configurations
    np.random.seed(42)
    max_error = 0.0
    for _ in range(1000):
        r_t = np.random.uniform(-np.pi, np.pi, size=4)
        pg = compute_fk_geometric(*r_t)
        pd, _ = compute_fk_dh(*r_t)
        err = np.linalg.norm(pg - pd)
        if err > max_error:
            max_error = err

    print(f"\nTested 1000 Random Joint Configurations.")
    print(f"Maximum Error Across Entire Chains: {max_error:.2e} meters")
    if max_error < 1e-12:
        print("\n--> PROOF COMPLETE: Both Kinematic Formulations Are Identical.")