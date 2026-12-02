#3D matrix trans test plt
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np
from matplotlib.widgets import Button, Slider, TextBox

l1, l2, l3 = 1, 1, 1

t1, t2, a1, phi, r1, r2 = np.radians(0), np.radians(0), np.radians(0), np.radians(0), np.radians(0), np.radians(0)

x0, y0, z0 = 0, 0, 0

fig = plt.figure()
ax = fig.add_subplot(111, projection = "3d")

axt = fig.add_axes([0.5, 0.1, 0.35, 0.03]) 
angle_slider1 = Slider( 
    ax = axt, 
    label = "angle 1", 
    valmin = np.radians(-180), 
    valmax = np.radians(180), 
    valinit = t1, 
) 

axt2 = fig.add_axes([0.5, 0.15, 0.35, 0.03]) 
angle_slider2 = Slider( 
    ax = axt2, 
    label = "angle 2", 
    valmin = np.radians(-180), 
    valmax = np.radians(180), 
    valinit = t2, 
) 

axt3 = fig.add_axes([0.5, 0.2, 0.35, 0.03])
angle_slider3 = Slider(
    ax = axt3,
    label = "angle 3",
    valmin = np.radians(-180),
    valmax = np.radians(180),
    valinit = phi,
)

axt4 = fig.add_axes([0.1, 0.1, 0.35, 0.03])
angle_slider4 = Slider(
    ax = axt4,
    label = "yaw",
    valmin = np.radians(-180),
    valmax = np.radians(180),
    valinit = a1,
)

axt5 = fig.add_axes([0.1, 0.15, 0.35, 0.03])
angle_slider5 = Slider(
    ax = axt5,
    label = "elbow roll",
    valmin = np.radians(-180),
    valmax = np.radians(180),
    valinit = r1,
)

axt6 = fig.add_axes([0.1, 0.2, 0.35, 0.03])
angle_slider6 = Slider(
    ax = axt6,
    label = "wrist roll",
    valmin = np.radians(-180),
    valmax = np.radians(180),
    valinit = r2,
)

def rot_y(theta):
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [c, 0, s],
        [0, 1, 0],
        [-s, 0, c]
    ])

def rot_z(theta):
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [c, -s, 0],
        [s, c, 0],
        [0, 0, 1]
    ])

def rot_x(theta):
    c, s = np.cos(theta), np.sin(theta)

    return np.array([
        [1, 0, 0],
        [0, c, -s],
        [0, s, c]
    ])

def for_kin(t1, t2, t3, a1, r1, r2):
    #pitch
    R1 = rot_y(t1)
    R2 = rot_y(t2)
    R3 = rot_y(t3)

    R1_y = rot_z(a1)

    R1_x = R1_y @ R1

    link1 = np.array([0, 0, l1])
    link2 = np.array([0, 0, l2])
    link3 = np.array([0, 0, l3])

    shoulder = np.array([0, 0, 0])
    elbow_pos = shoulder + R1_x @ link1

    R_elbow = R1_x @ rot_z(r1)

    wrist_pos = elbow_pos + R_elbow @ R2 @ link2
    R_wrist = R_elbow @ R2 @ rot_z(r2)
    end_pos = wrist_pos + R_wrist @ R3 @ link3

    return shoulder, elbow_pos, wrist_pos, end_pos

shoulder, elbow_pos, wrist_pos, end_pos = for_kin(t1, t2, phi, a1, r1, r2)

x1, y1, z1 = elbow_pos
x2, y2, z2 = wrist_pos
x3, y3, z3 = end_pos

reach = l1 + l2 + l3
ax.set_xlim(-reach, reach)
ax.set_ylim(-reach, reach)
ax.set_zlim(-reach, reach)
ax.set_box_aspect([1, 1, 1])

shoulder, = ax.plot([0], [0], [0], "ko", markersize = 4, label = "Shoulder (0, 0, 0)")
elbow, = ax.plot([x1], [y1], [z1], "go", markersize = 4, label = f"Elbow ({x1:.5f}, {y1:.5f}), ({z1:.5f})")
wrist, = ax.plot([x2], [y2], [z2], "ro", markersize = 4, label = f"Wrist ({x2:.5f}, {y2:.5f}), ({z2:.5f})") 
end_effector, = ax.plot([x3], [y3], [z3], "bo", markersize = 4, label = f"end effector ({x3:.5f}, {y3:.5f}), ({z3:.5f})")

line1, = ax.plot([0, x1], [0, y1], [0, z1])
line2, = ax.plot([x1, x2], [y1, y2], [z1, z2])
line3, = ax.plot([x2, x3], [y2, y3], [z2, z3])

current_t1, current_t2, current_a1, current_phi = t1, t2, a1, phi

axx = fig.add_axes([0.15, 0.02, 0.06, 0.04])
axy = fig.add_axes([0.23, 0.02, 0.06, 0.04])
axz = fig.add_axes([0.31, 0.02, 0.06, 0.04])

def update(val):
    new_t1 = angle_slider1.val
    new_t2 = angle_slider2.val
    new_t3 = angle_slider3.val
    
    new_a1 = angle_slider4.val
    new_r1 = angle_slider5.val
    new_r2 = angle_slider6.val

    shoulder, elbow_pos, wrist_pos, end_pos = for_kin(
        new_t1, new_t2, new_t3, new_a1, new_r1, new_r2
    )

    elbow.set_data([elbow_pos[0]], [elbow_pos[1]])
    elbow.set_3d_properties([elbow_pos[2]])

    wrist.set_data([wrist_pos[0]], [wrist_pos[1]])
    wrist.set_3d_properties([wrist_pos[2]])

    end_effector.set_data([end_pos[0]], [end_pos[1]])
    end_effector.set_3d_properties([end_pos[2]])

    line1.set_data(
        [shoulder[0], elbow_pos[0]],
        [shoulder[1], elbow_pos[1]]
    )
    line1.set_3d_properties(
        [shoulder[2], elbow_pos[2]]
    )

    line2.set_data(
        [elbow_pos[0], wrist_pos[0]],
        [elbow_pos[1], wrist_pos[1]]
    )
    line2.set_3d_properties(
        [elbow_pos[2], wrist_pos[2]]
    )

    line3.set_data(
        [wrist_pos[0], end_pos[0]],
        [wrist_pos[1], end_pos[1]]
    )
    line3.set_3d_properties(
        [wrist_pos[2], end_pos[2]]
    )

    fig.canvas.draw_idle()

angle_slider1.on_changed(update)
angle_slider2.on_changed(update)
angle_slider3.on_changed(update)
angle_slider4.on_changed(update)
angle_slider5.on_changed(update)
angle_slider6.on_changed(update)

ax.legend(loc = "upper right")
plt.show()