import numpy as np

# Candidate Link Parameters (meters)
d1 = 0.20  # Base to shoulder
a2 = 0.45  # Upper arm
a3 = 0.40  # Forearm
a4 = 0.15  # Tool / TCP offset

def compute_fk_geometric(theta1, theta2, theta3, theta4):
    """Method 1: Geometric FK."""
    theta_12 = theta2
    theta_123 = theta2 + theta3
    theta_all = theta2 + theta3 + theta4

    p0 = np.array([0.0, 0.0, 0.0])
    p1 = np.array([0.0, 0.0, d1])

    r2 = a2 * np.cos(theta_12)
    z2 = p1[2] + a2 * np.sin(theta_12)
    p2 = np.array([r2 * np.cos(theta1), r2 * np.sin(theta1), z2])

    r3 = r2 + a3 * np.cos(theta_123)
    z3 = z2 + a3 * np.sin(theta_123)
    p3 = np.array([r3 * np.cos(theta1), r3 * np.sin(theta1), z3])

    r4 = r3 + a4 * np.cos(theta_all)
    z4 = z3 + a4 * np.sin(theta_all)
    p4 = np.array([r4 * np.cos(theta1), r4 * np.sin(theta1), z4])

    return np.array([p0, p1, p2, p3, p4])

def dh_transform_craig(alpha_prev, a_prev, theta, d):
    """Craig Modified DH Transformation Matrix."""
    ct = np.cos(theta)
    st = np.sin(theta)
    ca = np.cos(alpha_prev)
    sa = np.sin(alpha_prev)
    return np.array([
        [ct,       -st,       0.0,      a_prev],
        [st * ca,   ct * ca, -sa,     -sa * d],
        [st * sa,   ct * sa,  ca,      ca * d],
        [0.0,       0.0,      0.0,      1.0]
    ])

def compute_fk_dh(theta1, theta2, theta3, theta4):
    """Method 2: Craig DH Matrix FK."""
    T01 = dh_transform_craig(0.0, 0.0, theta1, d1)
    T12 = dh_transform_craig(np.pi / 2, 0.0, theta2, 0.0)
    T23 = dh_transform_craig(0.0, a2, theta3, 0.0)
    T34 = dh_transform_craig(0.0, a3, theta4, 0.0)
    T4T = np.array([
        [1.0, 0.0, 0.0, a4],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0]
    ])

    T02 = T01 @ T12
    T03 = T02 @ T23
    T04 = T03 @ T34
    T0T = T04 @ T4T

    p0 = np.array([0.0, 0.0, 0.0])
    p1 = T01[0:3, 3]
    p2 = T03[0:3, 3]
    p3 = T04[0:3, 3]
    p4 = T0T[0:3, 3]

    return np.array([p0, p1, p2, p3, p4]), T0T

def solve_ik(x_d, y_d, z_d, phi_deg=-90.0, elbow_config='up'):
    """
    Closed-form analytical Inverse Kinematics solver for Project Thumb-E.
    
    Parameters:
        x_d, y_d, z_d : Target TCP Cartesian coordinates (m)
        phi_deg       : Desired gripper approach pitch angle in degrees (default -90° for vertical descent)
        elbow_config  : 'up' (standard) or 'down'

    Returns:
        theta1, theta2, theta3, theta4 (radians) or None if unreachable
    """
    phi_d = np.radians(phi_deg)
    
    # 1. Base rotation
    theta1 = np.arctan2(y_d, x_d)
    r_d = np.sqrt(x_d**2 + y_d**2)
    
    # 2. Wrist Center Position (Decoupled)
    r_w = r_d - a4 * np.cos(phi_d)
    z_w = z_d - a4 * np.sin(phi_d)
    
    delta_r = r_w
    delta_z = z_w - d1
    D_sq = delta_r**2 + delta_z**2
    
    # 3. Reachability check (Triangle inequality)
    cos_t3 = (D_sq - a2**2 - a3**2) / (2.0 * a2 * a3)
    if np.abs(cos_t3) > 1.0:
        return None  # Target out of reach
    
    # 4. Elbow Pitch (theta3)
    if elbow_config == 'up':
        sin_t3 = -np.sqrt(np.maximum(0.0, 1.0 - cos_t3**2))
    else:
        sin_t3 = +np.sqrt(np.maximum(0.0, 1.0 - cos_t3**2))
        
    theta3 = np.arctan2(sin_t3, cos_t3)
    
    # 5. Shoulder Pitch (theta2)
    beta = np.arctan2(delta_z, delta_r)
    psi = np.arctan2(a3 * sin_t3, a2 + a3 * cos_t3)
    theta2 = beta - psi
    
    # 6. Wrist Pitch (theta4)
    theta4 = phi_d - (theta2 + theta3)
    
    return np.array([theta1, theta2, theta3, theta4])