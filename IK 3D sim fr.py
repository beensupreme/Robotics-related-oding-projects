#inverse kinematics 3D
import matplotlib.pyplot as plt 
from mpl_toolkits.mplot3d import Axes3D 
import numpy as np 
from matplotlib.widgets import Button, Slider, TextBox
 
L1 = float(input("L1 length: "))
L2 = float(input("L2 length: "))
L3 = float(input("L3 length: "))
theta1 = float(input("azimuth val: "))
theta2 = float(input("shoulder val: "))  
alpha1 = float(input("elbow val: "))  
phi = float(input("phi val: "))

L1m = float(input("L1 mass: ")) 
L2m = float(input("L2 mass: ")) 
  
M1m = float(input("M1 mass: ")) 
M2m = float(input("M2 mass: "))  

t1 = np.radians(theta1)
t2 = np.radians(theta2)
a1 = np.radians(alpha1)
p = np.radians(phi)

x0, y0, z0 = 0, 0, 0

fig = plt.figure() 
ax = fig.add_subplot(111, projection = "3d") 

def forward_kinematics(theta1_, alpha1_, theta2_rel_, phi_):
    x1 = L1 * np.cos(a1_ := alpha1_) * np.cos(theta1_)
    y1 = L1 * np.cos(alpha1_) * np.sin(theta1_) 
    z1 = L1 * np.sin(alpha1_)

    alpha2 = alpha1_ + theta2_rel_
    x2 = x1 + L2 * np.cos(alpha2) * np.cos(theta1_)
    y2 = y1 + L2 * np.cos(alpha2) * np.sin(theta1_) 
    z2 = z1 + L2 * np.sin(alpha2)

    x3 = x2 + L3 * np.cos(phi_) * np.cos(theta1_)
    y3 = y2 + L3 * np.cos(phi_) * np.sin(theta1_)
    z3 = z2 + L3 * np.sin(phi_)

    return (x1, y1, z1), (x2, y2, z2), (x3, y3, z3)

(x1, y1, z1), (x2, y2, z2), (x3, y3, z3) = forward_kinematics(t1, a1, t2, p)

reach = L1 + L2 + L3 
ax.set_xlim(-reach, reach)
ax.set_ylim(-reach, reach)
ax.set_zlim(-reach, reach)
ax.set_box_aspect([1, 1, 1])

shoulder, = ax.plot([x0], [y0], [z0], "ko", markersize = 4, label = "Shoulder (0, 0)")
elbow, = ax.plot([x1], [y1], [z1], "go", markersize = 4, label = f"Elbow ({x1:.5f}, {y1:.5f})")
wrist, = ax.plot([x2], [y2], [z2], "ro", markersize = 4, label = f"Wrist ({x2:.5f}, {y2:.5f})") 
end_effector, = ax.plot([x3], [y3], [z3], "bo", markersize = 4, label = f"end effector ({x3:.5f}, {y3:.5f})")

line1, = ax.plot([x0, x1], [y0, y1], [z0, z1])
line2, = ax.plot([x1, x2], [y1, y2], [z1, z2]) 
line3, = ax.plot([x2, x3], [y2, y3], [z2, z3])

status_text = fig.text(0.02, 0.95, "", verticalalignment = "top", fontsize = 8)
torque_text = fig.text(0.02, 0.82, "", verticalalignment = "top", fontsize = 8)

current_t1, current_t2, current_a1, current_phi = t1, t2, a1, p
last_target = (x3, y3, z3)
elbow_sign = -1 if t2 < 0 else 1

axt = fig.add_axes([0.5, 0.1, 0.35, 0.03]) 
phi_slider = Slider(
    ax = axt, 
    label = "phi", 
    valmin = 0, 
    valmax = 2 * np.pi, 
    valinit = p, 
) 

axx = fig.add_axes([0.15, 0.02, 0.06, 0.04])
axy = fig.add_axes([0.23, 0.02, 0.06, 0.04])
axz = fig.add_axes([0.31, 0.02, 0.06, 0.04])
box_x = TextBox(axx, "X:", initial = f"{x3:.5f}")
box_y = TextBox(axy, "y:", initial = f"{y3:.5f}")
box_z = TextBox(axz, "Z:", initial = f"{z3:.5f}")

axgo = fig.add_axes([0.39, 0.02, 0.08, 0.04])
button_go = Button(axgo, "Go", hovercolor = "0.0975")

axelbow = fig.add_axes([0.15, 0.92, 0.12, 0.04])
button_elbow = Button(axelbow, "elbow up/down", hovercolor = "0.975")

def compute_torques(new_a1, new_t2):
    t_rel1 = new_a1
    t_rel2 = new_t2 - new_a1

    L1CoM, L2CoM = L1/2, L2/2 
  
    L1CoMtot = L1CoM
    L2CoMtot = L1 + L2CoM
  
    g = 9.81 

    r_CoM1 = (L1 / 2) * np.cos(new_a1)
    r_joint2 = L1 * np.cos(new_a1)
    alpha2 = new_a1 + new_t2
    r_CoM2 = r_joint2 + (L2 / 2) * np.cos(alpha2)
    r_joint3 = r_joint2 + L2 * np.cos(alpha2)
  
    #Forces 
    Fl1 = L1m * g; Fm1 = M1m * g
    Fl2 = L2m * g; Fm2 = M2m * g

    Tgravity = round(Fl1 * r_CoM1 + Fm1 * r_joint2 + Fl2 * r_CoM2 + Fm2 * r_joint3, 5)
    TgravityE = round(Fl2 * r_CoM2 + Fm2 * r_joint3, 5)  

    r_CoM1_wc = L1 / 2
    r_joint2_wc = L1
    r_CoM2_wc = L1 + L2 / 2
    r_joint3_wc = L1 + L2
  
    #Torque worst case (fully horizontal) 
    TtotS = round((Fl1 * r_CoM1) + (Fm1 * L1) + (Fl2 * r_joint2) + (Fm2 * r_joint3), 5)
    TtotE = round((Fl2 * r_CoM2) + (Fm2 * r_joint3), 5)
  
    #Moment of inertia (worst case - fully extended horizontal) 
    I_L1 = (1/3) * L1m * L1**2 
    I_M1 = M1m * L1**2 
    I_L2 = (1/3) * L2m * (L1 + L2)**2 
    I_M2 = M2m * (L1 + L2)**2
  
    I_totalS = I_L1 + I_M1 + I_L2 + I_M2 
    I_totalE = I_L2 + I_M2 
  
    #Motor torque (worst case) 
    acceleration = 3 
 
    TmoS = TtotS + (I_totalS * acceleration)
    TmoE = TtotE + (I_totalE * acceleration)

    return TmoS, TmoE, TgravityE

def solve_and_draw(x_target, y_target, z_target, sign, phi_val):
    global current_t1, current_t2, current_a1, current_phi

    theta1_new = np.arctan2(y_target, x_target)

    r_target = np.sqrt(x_target**2 + y_target**2)

    rw = r_target - L3 * np.cos(phi_val)
    zw = z_target - L3 * np.sin(phi_val)

    dist = np.sqrt(rw**2 + zw**2)
    if dist > L1 + L2 or dist < abs(L1 - L2):
        status_text.set_text(
            f"unreachable (dist={dist:.5f}, range=[{abs(L1-L2):.5f}, {L1+L2:.5f}])"
        )
        fig.canvas.draw_idle()
        return False
    
    cos_t2 = (rw**2  + zw**2 - L1**2 - L2**2) / (2 * L1 * L2)
    cos_t2 = np.clip(cos_t2, -1, 1)
    new_t2 = sign * np.arccos(cos_t2)
    new_a1 = np.arctan2(zw, rw) - np.arctan2(
        L2 * np.sin(new_t2), L1 + L2 * np.cos(new_t2)
    )

    (nx1, ny1, nz1), (nx2, ny2, nz2), (nx3, ny3, nz3) = forward_kinematics(
        theta1_new, new_a1, new_t2, phi_val
    )

    shoulder.set_data_3d([x0], [y0], [z0])
    elbow.set_data_3d([nx1], [ny1], [nz1])
    wrist.set_data_3d([nx2], [ny2], [nz2])
    end_effector.set_data_3d([nx3], [ny3], [nz3])
    line1.set_data_3d([x0, nx1], [y0, ny1], [z0, nz1])
    line2.set_data_3d([nx1, nx2], [ny1, ny2], [nz1, nz2])
    line3.set_data_3d([nx2, nx3], [ny2, ny3], [nz2, nz3])

    TmoS, TmoE, Tgrav, TgravE = compute_torques(new_a1, new_t2)

    status_text.set_text(
        f"θ1: {np.degrees(theta1_new):.5f}° "
        f"a1: {np.degrees(new_a1):.5f}° "
        f"θ2: {np.degrees(new_t2):.5f}° "
        f"φ: {np.degrees(phi_val):.2f}° "
    )
    fig.canvas.draw_idle()

    status_text.set_text(
        f"θ1(azimuth): {np.degrees(theta1_new):.2f}°  "
        f"a1(elevation): {np.degrees(new_a1):.2f}°  "
        f"θ2(elbow): {np.degrees(new_t2):.2f}°  "
        f"φ: {np.degrees(phi_val):.2f}°"
    )
    fig.canvas.draw_idle()

    torque_text.set_text(
        f"Shoulder motor torque (worst case): {TmoS:.5f} Nm\n"
        f"Elbow motor torque (worst case): {TmoE:.5f} Nm\n"
        f"Shoulder gravity torque (current position): {Tgrav:.5f} Nm\n"
        f"Elbow gravity torque (current position): {TgravE:.5f} Nm\n"
    )
    fig.canvas.draw_idle()

    current_t1, current_t2, current_a1, current_phi = theta1_new, new_t2, new_a1, phi_val
    return True

def on_go(event):
    global last_target
    try:
        x_in = float(box_x.text)
        y_in = float(box_y.text)
        z_in = float(box_z.text)
    except ValueError:
        status_text.set_text("invalide coords")
        fig.canvas.draw_idle()
        return
    last_target = (x_in, y_in, z_in)
    solve_and_draw(x_in, y_in, z_in, elbow_sign, phi_slider.val)


def on_phi_change(val):
    x_input, y_input, z_input = last_target
    solve_and_draw(x_input, y_input, z_input, elbow_sign, val)

def elbow_up_down(event):
    global elbow_sign
    elbow_sign *= -1
    x_t, y_t, z_t = last_target
    solve_and_draw(x_t, y_t, z_t, elbow_sign, phi_slider.val)

button_go.on_clicked(on_go)
phi_slider.on_changed(on_phi_change)
button_elbow.on_clicked(elbow_up_down)

ax.legend(loc = "upper right")
plt.show()