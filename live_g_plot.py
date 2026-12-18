import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
import matplotlib.pyplot as plt
import numpy as np

rclpy.init()
node = rclpy.create_node('live_g_plot')
buffer = Buffer()
listener = TransformListener(buffer, node)

xyz = []

plt.ion()
fig, ax = plt.subplots(figsize=(7, 7))
line, = ax.plot([], [], 'b-', linewidth=2)
point, = ax.plot([], [], 'ro')

ax.set_title('UR3e Live End-Effector Trajectory')
ax.set_xlabel('X (m)')
ax.set_ylabel('Y (m)')
ax.set_aspect('equal')
ax.grid(True)

def on_key(event):
    if event.key == 'r':
        xyz.clear()
        print('Plot cleared')
    elif event.key == 's':
        fig.savefig('g_path_live.png', dpi=300)
        np.savetxt('g_path_live_xyz.csv', xyz,
                   delimiter=',', header='x,y,z', comments='')
        print('Plot and XYZ data saved')

fig.canvas.mpl_connect('key_press_event', on_key)

try:
    while rclpy.ok() and plt.fignum_exists(fig.number):
        rclpy.spin_once(node, timeout_sec=0.02)

        try:
            tf = buffer.lookup_transform(
                'base_link', 'tool0', Time()
            )
            p = tf.transform.translation
            xyz.append([p.x, p.y, p.z])

            data = np.array(xyz)
            line.set_data(data[:, 0], data[:, 1])
            point.set_data([p.x], [p.y])

            ax.relim()
            ax.autoscale_view()
            fig.canvas.draw_idle()

        except Exception:
            pass

        plt.pause(0.03)

except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.shutdown()
