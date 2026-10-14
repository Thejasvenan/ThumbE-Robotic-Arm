import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
from robot_model import compute_fk_geometric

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
        ax.plot(edge[0], edge[1], edge[2], color='deepskyblue', linestyle='--', linewidth=1.2, alpha=0.7)

if __name__ == "__main__":
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection='3d')
    plt.subplots_adjust(left=0.1, bottom=0.28)

    init_t = [0.0, 30.0, 45.0, -30.0]
    points = compute_fk_geometric(*np.radians(init_t))

    links, = ax.plot(points[:, 0], points[:, 1], points[:, 2], '-o', color='darkorange',
                    linewidth=4, markersize=8, markerfacecolor='black', markeredgecolor='white', label='Project Thumb-E')
    tcp_dot, = ax.plot([points[-1, 0]], [points[-1, 1]], [points[-1, 2]], 'r*', markersize=14, label='TCP')

    draw_workspace_box(ax, x_range=[0.25, 0.6], y_range=[-0.7, 0.7], z_range=[0.0, 0.25])
    ax.scatter([0], [0], [0], color='black', s=100, marker='s', label='Base Origin')

    ax.set_xlim([-0.8, 0.8])
    ax.set_ylim([-0.8, 0.8])
    ax.set_zlim([0.0, 1.0])
    ax.set_xlabel('X (Depth / Forward) [m]')
    ax.set_ylabel('Y (Width / Lateral) [m]')
    ax.set_zlabel('Z (Elevation) [m]')
    ax.set_title('Project Thumb-E: 4-DOF Forward Kinematics Simulator', fontsize=12, pad=15)
    ax.legend(loc='upper right')
    ax.view_init(elev=25, azim=-60)

    readout = ax.text2D(0.05, 0.95, f"TCP: X={points[-1,0]:.3f}, Y={points[-1,1]:.3f}, Z={points[-1,2]:.3f}",
                        transform=ax.transAxes, fontsize=10, bbox=dict(boxstyle="round", fc="whitesmoke", ec="gray"))

    ax_t1 = plt.axes([0.15, 0.18, 0.7, 0.02])
    ax_t2 = plt.axes([0.15, 0.14, 0.7, 0.02])
    ax_t3 = plt.axes([0.15, 0.10, 0.7, 0.02])
    ax_t4 = plt.axes([0.15, 0.06, 0.7, 0.02])

    s_t1 = Slider(ax_t1, 'J1 Base (°)', -90.0, 90.0, valinit=init_t[0], valstep=1.0)
    s_t2 = Slider(ax_t2, 'J2 Shoulder (°)', -45.0, 120.0, valinit=init_t[1], valstep=1.0)
    s_t3 = Slider(ax_t3, 'J3 Elbow (°)', -120.0, 120.0, valinit=init_t[2], valstep=1.0)
    s_t4 = Slider(ax_t4, 'J4 Wrist (°)', -90.0, 90.0, valinit=init_t[3], valstep=1.0)

    def update(val):
        t1, t2, t3, t4 = np.radians([s_t1.val, s_t2.val, s_t3.val, s_t4.val])
        pts = compute_fk_geometric(t1, t2, t3, t4)
        links.set_data_3d(pts[:, 0], pts[:, 1], pts[:, 2])
        tcp_dot.set_data_3d([pts[-1, 0]], [pts[-1, 1]], [pts[-1, 2]])
        readout.set_text(f"TCP: X={pts[-1,0]:.3f}, Y={pts[-1,1]:.3f}, Z={pts[-1,2]:.3f}")
        fig.canvas.draw_idle()

    s_t1.on_changed(update)
    s_t2.on_changed(update)
    s_t3.on_changed(update)
    s_t4.on_changed(update)

    plt.show()