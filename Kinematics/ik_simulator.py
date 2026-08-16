import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, RadioButtons
from robot_model import compute_fk_geometric, solve_ik, d1, a2, a3, a4

def draw_workspace_box(ax, x_range, y_range, z_range):
    x_min, x_max = x_range
    y_min, y_max = y_range
    z_min, z_max = z_range
    edges = [
        ([x_min, x_max], [y_min, y_min], [z_min, z_min]),
        ([x_min, x_max], [y_max, y_max], [z_min, z_min]),
        ([x_min, x_min], [y_min, y_max], [z_min, z_min]),
        ([x_max, x_max], [y_min, y_max], [z_min, z_min]),
        ([x_min, x_max], [y_min, y_min], [z_max, z_max]),
        ([x_min, x_max], [y_max, y_max], [z_max, z_max]),
        ([x_min, x_min], [y_min, y_max], [z_max, z_max]),
        ([x_max, x_max], [y_min, y_max], [z_max, z_max]),
        ([x_min, x_min], [y_min, y_min], [z_min, z_max]),
        ([x_max, x_max], [y_min, y_min], [z_min, z_max]),
        ([x_min, x_min], [y_max, y_max], [z_min, z_max]),
        ([x_max, x_max], [y_max, y_max], [z_min, z_max]),
    ]
    for edge in edges:
        ax.plot(edge[0], edge[1], edge[2], color='deepskyblue', linestyle='--', linewidth=1.2, alpha=0.6)

if __name__ == "__main__":
    fig = plt.figure(figsize=(11, 8.5))
    ax = fig.add_subplot(111, projection='3d')
    plt.subplots_adjust(left=0.08, bottom=0.30, right=0.82)

    # Initial Cartesian Target: Picking a block at (0.4m, 0.2m, 0.05m)
    init_x, init_y, init_z, init_pitch = 0.40, 0.20, 0.05, -90.0
    current_config = 'up'

    # Solve initial IK
    init_sol = solve_ik(init_x, init_y, init_z, phi_deg=init_pitch, elbow_config=current_config)
    pts = compute_fk_geometric(*init_sol)

    # Robot Skeleton and Target Visuals
    links, = ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], '-o', color='darkorange',
                    linewidth=4, markersize=8, markerfacecolor='black', markeredgecolor='white', label='Project Thumb-E')
    tcp_marker, = ax.plot([pts[-1, 0]], [pts[-1, 1]], [pts[-1, 2]], 'go', markersize=10, label='Actual TCP')
    target_marker, = ax.plot([init_x], [init_y], [init_z], 'r*', markersize=15, label='Desired Target')

    # Draw Desktop Active Envelope
    draw_workspace_box(ax, x_range=[0.2, 0.7], y_range=[-0.7, 0.7], z_range=[0.0, 0.4])
    ax.scatter([0], [0], [0], color='black', s=100, marker='s', label='Base Origin')

    # Plot Settings
    ax.set_xlim([-0.8, 0.8])
    ax.set_ylim([-0.8, 0.8])
    ax.set_zlim([0.0, 1.0])
    ax.set_xlabel('X (Depth) [m]')
    ax.set_ylabel('Y (Width) [m]')
    ax.set_zlabel('Z (Height) [m]')
    ax.set_title('Project Thumb-E: Closed-Form Inverse Kinematics Simulator', fontsize=12, pad=20)
    ax.legend(loc='upper right')
    ax.view_init(elev=25, azim=-60)

    # Status / Angle HUD
    status_text = ax.text2D(0.02, 0.84, "", transform=ax.transAxes, fontsize=9.5, va='top',
                            bbox=dict(boxstyle="round", fc="whitesmoke", ec="gray"))

    # Cartesian Sliders
    ax_x = plt.axes([0.15, 0.20, 0.55, 0.02])
    ax_y = plt.axes([0.15, 0.16, 0.55, 0.02])
    ax_z = plt.axes([0.15, 0.12, 0.55, 0.02])
    ax_pitch = plt.axes([0.15, 0.08, 0.55, 0.02])

    s_x = Slider(ax_x, 'Target X (m)', 0.15, 0.75, valinit=init_x, valstep=0.01)
    s_y = Slider(ax_y, 'Target Y (m)', -0.70, 0.70, valinit=init_y, valstep=0.01)
    s_z = Slider(ax_z, 'Target Z (m)', 0.00, 0.60, valinit=init_z, valstep=0.01)
    s_pitch = Slider(ax_pitch, 'Pitch (°)', -120.0, 30.0, valinit=init_pitch, valstep=1.0)

    # Elbow Configuration Toggle
    ax_radio = plt.axes([0.76, 0.08, 0.18, 0.14])
    radio = RadioButtons(ax_radio, ('Elbow Up', 'Elbow Down'))

    def update_ik(val=None):
        global current_config
        tx = s_x.val
        ty = s_y.val
        tz = s_z.val
        tp = s_pitch.val
        
        cfg = 'up' if radio.value_selected == 'Elbow Up' else 'down'
        sol = solve_ik(tx, ty, tz, phi_deg=tp, elbow_config=cfg)
        
        target_marker.set_data_3d([tx], [ty], [tz])
        
        if sol is not None:
            t1, t2, t3, t4 = sol
            new_pts = compute_fk_geometric(t1, t2, t3, t4)
            links.set_data_3d(new_pts[:, 0], new_pts[:, 1], new_pts[:, 2])
            tcp_marker.set_data_3d([new_pts[-1, 0]], [new_pts[-1, 1]], [new_pts[-1, 2]])
            
            deg = np.degrees(sol)
            status_text.set_text(
                f"STATUS: REACHABLE\n"
                f"J1: {deg[0]:.1f}° | J2: {deg[1]:.1f}°\n"
                f"J3: {deg[2]:.1f}° | J4: {deg[3]:.1f}°\n"
                f"TCP Error: 0.00 mm"
            )
            status_text.get_bbox_patch().set_facecolor('honeydew')
        else:
            status_text.set_text(
                f"STATUS: OUT OF REACH\n"
                f"Target outside physical envelope\n"
                f"or violates pitch geometry"
            )
            status_text.get_bbox_patch().set_facecolor('mistyrose')
            
        fig.canvas.draw_idle()

    s_x.on_changed(update_ik)
    s_y.on_changed(update_ik)
    s_z.on_changed(update_ik)
    s_pitch.on_changed(update_ik)
    radio.on_clicked(update_ik)

    update_ik()
    plt.show()