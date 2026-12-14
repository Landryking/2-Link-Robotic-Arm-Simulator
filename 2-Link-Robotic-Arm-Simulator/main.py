import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation 
from matplotlib.widgets import Slider
from matplotlib.widgets import TextBox, Button

#Robot arm dimensions 
L1 = 8
L2 = 7

fig, ax = plt.subplots ()
fig.subplots_adjust(right=0.70)

plt.subplots_adjust(bottom=0.40)

ax_Theta1 = plt.axes ([0.20, 0.15, 0.65, 0.03])
ax_Theta2 = plt.axes ([0.20, 0.08, 0.65, 0.03])
slider1 = Slider(
    ax_Theta1, "Theta1", 0, 180, valinit =45
)
slider2 = Slider(
    ax_Theta2, "Theta2", 0, 180, valinit =30
)

ax.set_xlim(-15,15)
ax.set_ylim(-15,15)
ax.set_aspect("equal")
ax.set_xticks(np.arange (-15, 16, 5))
ax.set_yticks(np.arange(-15, 16, 5))
ax.grid()
ax.set_title("Robotic Arm Animation")

arm, = ax.plot([],[],"o-", linewidth = 4)
target_marker, = ax.plot(
    [],[],
    "ro",
    markersize=8,
    label="Target"
)

fig.patch.set_facecolor("#F0F2F5")
ax.set_facecolor("#FFFFFF")

ax.set_title(
    "2-Link Robotic Arm Simulator",
    fontsize=15,
    fontweight="bold",
    pad=15
)
ax.set_xlabel("X Position")
ax.set_ylabel("Y Position")

ax.grid(
    True,
    linestyle="--",
    alpha=0.35
)
arm.set_color("#1565C0")
arm.set_linewidth(4)
arm.set_markersize(8)
target_marker.set_markersize(10)

def calculate_position(angle1, angle2):
    Theta1 = np.radians(angle1)
    Theta2 = np.radians(angle2)

    x1 = L1 * np.cos(Theta1)
    y1 = L1 * np.sin(Theta1)

    x2 =  x1 + L2 * np.cos(Theta1 + Theta2)
    y2 =  y1 + L2 * np.sin(Theta1 + Theta2)

    return x1, y1, x2, y2 

def inverse_kinematics(x,y):

    distance = np.sqrt(x**2 + y**2)

    if distance > L1 + L2 or distance < abs(L1 - L2):
        print(" Target position is unreachable!")
        return None
    
    cos_Theta2 = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    cos_Theta2 = np.clip(cos_Theta2, -1, 1)
    Theta2 = np.arccos(cos_Theta2)

    Theta1 = (
        np.arctan2(y,x) - np.arctan2(L2 * np.sin(Theta2), L1 + L2 * np.cos(Theta2))
    )

    return np.degrees(Theta1), np.degrees(Theta2)

def update(val):

    x1, y1, x2, y2 = calculate_position(
        slider1.val,
        slider2.val
    )

    arm.set_data([0, x1, x2],[0, y1, y2])

    position_text.set_text(
    f"X: {x2:2f}| Y:{y2:.2f}\n"
    f"Theta1: {slider1.val:.1f}° | Theta2: {slider2.val:.1f}°")

    fig.canvas.draw_idle()

position_text = ax.text(1.05, 0.95,
                        "",
                        transform=ax.transAxes,
                        verticalalignment="top",
                        horizontalalignment="left",
                        fontsize=10,
                        fontweight="medium",
                        color="#263238",
                        clip_on=False,
                        bbox=dict(facecolor="#EAF2F8", edgecolor="#90A4AE", alpha=0.95, boxstyle="round,pad=0.7"))

slider1.on_changed(update)
slider2.on_changed(update)

update(None)

ax_x = plt.axes ([0.15, 0.27, 0.20, 0.05])
ax_y = plt.axes ([0.42, 0.27, 0.20, 0.05])

text_x = TextBox(ax_x, "X: ", initial = "3")
text_y = TextBox(ax_y, "y: ", initial = "3")


def move_to_target(event):
    try:
        target_x = float(text_x.text)
        target_y = float(text_y.text)

        result = inverse_kinematics(target_x, target_y)

        if result is None:
            return
        angle1, angle2 = result
        slider1.set_val(angle1)
        slider2.set_val(angle2)

        target_marker.set_data([target_x], [target_y])
        fig.canvas.draw_idle()
        
    except ValueError:
        print(" Please enter valid numbers!")

animation = None

def run_to_target(event):
    global animation
    try:
        target_x = float(text_x.text)
        target_y = float(text_y.text)

        result = inverse_kinematics(target_x, target_y)
        if result is None :
            print("Target position is not reachable")
            return
        target1, target2 = result

        target_marker.set_data([target_x], [target_y])
        fig.canvas.draw_idle()
        
        start1 = slider1.val
        start2 = slider2.val 

        if animation is not None and animation.event_source is not None:
            animation.event_source.stop()

        animation = None

        def animate(frame):
            t = frame / 50

            angle1 = start1 + (target1 - start1) * t
            angle2 = start2 + (target2 - start2) * t

            slider1.set_val(angle1)
            slider2.set_val(angle2)

        animation = FuncAnimation(
            fig,
            animate,
            frames=51,
            interval=30,
            repeat=False
        )        
        fig.canvas.draw_idle()

    except ValueError:
        print("Please enter valid numbers!")
            
def restart(event):
    global animation
    if animation is not None and animation.event_source is not None:
        animation.event_source.stop()
    animation = None

    slider1.set_val(45)
    slider2.set_val(30)

    fig.canvas.draw_idle()

def restart_and_run(event):
    restart(None)
    run_to_target(None)


ax_restart = plt.axes([0.38, 0.20, 0.18, 0.05])
restart_button = Button(ax_restart, "RESTART")
restart_button.on_clicked(restart)

ax_restart_run = plt.axes([0.61, 0.20, 0.25, 0.05])
restart_run_button = Button(ax_restart_run, "RESTART & RUN")
restart_run_button.on_clicked(restart_and_run)

ax_button = plt.axes([0.70, 0.27, 0.20, 0.05])
move_button = Button(ax_button, "Move to Target")
move_button.on_clicked(move_to_target) 

ax_run = plt.axes([0.15, 0.20, 0.18, 0.05])
run_button = Button(ax_run, "RUN")
run_button.on_clicked(run_to_target)





plt.show()

