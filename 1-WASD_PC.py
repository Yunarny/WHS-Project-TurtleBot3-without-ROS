import socket
import threading
import numpy as np
import matplotlib.pyplot as plt
import math
import time
import keyboard

# ----------------------------
# Konfiguration
# ----------------------------
PI_IP = "192.168.XXX.XXX"

LIDAR_PORT = 8888
MOTOR_PORT = 9999
ODOM_PORT = 10000

SIZE = 800
CENTER = SIZE // 2

# meters shown from center to edge
MAP_RANGE_M = 4.0

# pixels per meter
PIXELS_PER_METER = CENTER / MAP_RANGE_M

SPEED = 200

WARNING_DISTANCE = 200  # mm = 20 cm

# ----------------------------
# Sockel
# ----------------------------
lidar_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
lidar_sock.bind(("0.0.0.0", LIDAR_PORT))
lidar_sock.settimeout(0.1)

motor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

odom_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
odom_sock.bind(("0.0.0.0", ODOM_PORT))
odom_sock.settimeout(0.1)

print("🟢 PC MASTER STARTED")

# ----------------------------
# LDS-Daten
# ----------------------------
scans = []
lock = threading.Lock()

map_img = np.zeros((SIZE, SIZE), dtype=np.float32)

# ----------------------------
# LIDAR Thread
# ----------------------------
def lidar_receiver():
    global scans

    while True:
        try:
            data, _ = lidar_sock.recvfrom(65535)
        except:
            continue

        try:
            text = data.decode()
        except:
            continue

        scan = []

        for p in text.split(";"):
            try:
                a, d = p.split(",")
                scan.append((float(a), float(d)))
            except:
                pass

        if scan:
            with lock:
                scans.append(scan)
                scans[:] = scans[-50:]


# ----------------------------
# Steuerung Thread
# ----------------------------
def control_loop():

    last = (0, 0)

    def send(l, r):
        msg = f"L{l}R{r}"
        motor_sock.sendto(msg.encode(), (PI_IP, MOTOR_PORT))
        print("➡", msg)

    while True:

        # ----------------------------
        # keyboard control
        # ----------------------------
        if keyboard.is_pressed("w"):
            cmd = (SPEED, SPEED)

        elif keyboard.is_pressed("s"):
            cmd = (-SPEED, -SPEED)

        elif keyboard.is_pressed("a"):
            cmd = (-SPEED, SPEED)

        elif keyboard.is_pressed("d"):
            cmd = (SPEED, -SPEED)

        else:
            cmd = (0, 0)

        if cmd != last:
            send(*cmd)
            last = cmd

        # ----------------------------
        # odometry
        # ----------------------------
        try:
            data, _ = odom_sock.recvfrom(1024)
            print("📍 ODOM:", data.decode())

        except:
            pass

        time.sleep(0.05)


# ----------------------------
# Start Threads
# ----------------------------
threading.Thread(target=lidar_receiver, daemon=True).start()
threading.Thread(target=control_loop, daemon=True).start()

# ----------------------------
# Matplotlib Setup
# ----------------------------
plt.ion()

fig, ax = plt.subplots()

im = ax.imshow(
    map_img,
    cmap="gray",
    vmin=0,
    vmax=1,
    extent=[
        -MAP_RANGE_M,
        MAP_RANGE_M,
        -MAP_RANGE_M,
        MAP_RANGE_M
    ],
    origin="lower"
)

# ----------------------------
# Center warning text
# ----------------------------
warning_text = ax.text(
    CENTER,
    CENTER,
    "",
    color="red",
    fontsize=24,
    fontweight="black",
    ha="center",
    va="center"
)

ax.set_title("LIDAR MAP")

ax.set_xlabel("X (meters)")
ax.set_ylabel("Y (meters)")

# ax.grid(True, color="white", alpha=0.2)

last_update = 0

# ----------------------------
# Main Visualization Loop
# ----------------------------
while True:

    time.sleep(0.02)

    if time.time() - last_update < 0.08:
        continue

    last_update = time.time()

    # ----------------------------
    # fade old points
    # ----------------------------
    map_img *= 0.7

    # ----------------------------
    # safely copy scans
    # ----------------------------
    with lock:
        current_scans = scans[-10:]

    # ----------------------------
    # closest obstacle tracking
    # ----------------------------
    closest_distance = 999999
    closest_angle = 0

    # ----------------------------
    # draw scans
    # ----------------------------
    for scan in current_scans:

        for a, d in scan:

            if d <= 0:
                continue

            # ----------------------------
            # collision detection
            # ----------------------------
            if d < closest_distance:
                closest_distance = d
                closest_angle = a

            # ----------------------------
            # convert to map coords
            # ----------------------------

            # distance in meters
            d_m = d / 1000.0

            # lidar angle
            ROTATION_OFFSET = -5  # degrees
            angle = math.radians(a - 90 + ROTATION_OFFSET)

            # real-world coordinates (meters)
            x_m = math.cos(angle) * d_m
            y_m = math.sin(angle) * d_m

            # convert meters -> pixels
            x = int(CENTER + x_m * PIXELS_PER_METER)
            y = int(CENTER + y_m * PIXELS_PER_METER)

            if 0 <= x < SIZE and 0 <= y < SIZE:
                map_img[y, x] = 1.0

    # ----------------------------
    # warning system
    # ----------------------------
    if closest_distance < WARNING_DISTANCE:

        # LEFT and RIGHT swapped
        if 45 <= closest_angle < 135:
            direction = "RIGHT"

        elif 135 <= closest_angle < 225:
            direction = "BACK"

        elif 225 <= closest_angle < 315:
            direction = "LEFT"

        else:
            direction = "FRONT"

        warning_msg = (
            "⚠ WARNING ⚠\n"
            f"{closest_distance/10:.1f} cm {direction}"
        )

        print(warning_msg.replace("\n", " | "))

        warning_text.set_text(warning_msg)

    else:
        warning_text.set_text("")

    # ----------------------------
    # update display
    # ----------------------------
    im.set_data(map_img)

    fig.canvas.draw_idle()

    plt.pause(0.1)
