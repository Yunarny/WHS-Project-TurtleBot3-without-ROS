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
SPEED = 200
MAP_SCALE = 100  # pixels per meter

# ----------------------------
# Globale Roboterkoordinaten
# ----------------------------
robot_x = 0.0
robot_y = 0.0
robot_theta = 0.0

pose_lock = threading.Lock()

# ----------------------------
# Sockel
# ----------------------------
lidar_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
lidar_sock.bind(("0.0.0.0", LIDAR_PORT))
lidar_sock.settimeout(0.1)

odom_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
odom_sock.bind(("0.0.0.0", ODOM_PORT))
odom_sock.settimeout(0.1)

motor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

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

def odom_receiver():
    global robot_x, robot_y, robot_theta

    while True:
        try:
            data, _ = odom_sock.recvfrom(1024)
            msg = data.decode().strip()

            print("RAW ODOM:", msg)

            x, y, t = msg.split(",")

            robot_x = float(x)
            robot_y = float(y)
            robot_theta = float(t)

        except Exception as e:
            print("ODOM ERROR:", e)

threading.Thread(target=lidar_receiver, daemon=True).start()
threading.Thread(target=odom_receiver, daemon=True).start()

# ----------------------------
# ODOM Thread
# ----------------------------
def odom_receiver():
    global robot_x, robot_y, robot_theta

    while True:
        try:
            data, _ = odom_sock.recvfrom(1024)
            msg = data.decode().strip()
            x, y, t = msg.split(",")

            with pose_lock:
                robot_x = float(x)
                robot_y = float(y)
                robot_theta = float(t)

        except:
            pass

threading.Thread(target=odom_receiver, daemon=True).start()

# ----------------------------
# CONTROL LOOP
# ----------------------------
def control_loop():
    last = (0, 0)

    def send(l, r):
        msg = f"L{l}R{r}"
        motor_sock.sendto(msg.encode(), (PI_IP, MOTOR_PORT))

    while True:

        cmd = (0, 0)

        if keyboard.is_pressed("w"):
            cmd = (SPEED, SPEED)
        elif keyboard.is_pressed("s"):
            cmd = (-SPEED, -SPEED)
        elif keyboard.is_pressed("a"):
            cmd = (-SPEED, SPEED)
        elif keyboard.is_pressed("d"):
            cmd = (SPEED, -SPEED)

        if cmd != last:
            send(*cmd)
            last = cmd

        time.sleep(0.05)

threading.Thread(target=control_loop, daemon=True).start()

# ----------------------------
# Visualisierung
# ----------------------------
plt.ion()
fig, ax = plt.subplots()

ax.set_xlim(0, SIZE)
ax.set_ylim(0, SIZE)
ax.set_aspect("equal")

im = ax.imshow(map_img, cmap="gray_r", origin="lower", vmin=0, vmax=1)

last_update = 0

while True:
    time.sleep(0.02)

    if time.time() - last_update < 0.08:
        continue
    last_update = time.time()

    map_img *= 0.7  # decay

    with pose_lock:
        rx, ry, rt = robot_x, robot_y, robot_theta

    robot_px = int(CENTER + rx * MAP_SCALE)
    robot_py = int(CENTER + ry * MAP_SCALE)

    # ----------------------------
    # Weltkoordinatensystem zeichnen
    # ----------------------------
    with lock:
        current_scans = scans[-10:]

    for scan in current_scans:
        for a, d in scan:

            if d <= 0:
                continue

            # meters
            d_m = d / 1000.0

            # LiDAR angle -> robot frame
            angle = math.radians(a)

            # point in ROBOT frame
            lx = d_m * math.cos(angle)
            ly = d_m * math.sin(angle)

            # get robot pose (snapshot)
            rx = robot_x
            ry = robot_y
            rt = robot_theta

            # rotate into WORLD frame
            wx = rx + (lx * math.cos(rt) - ly * math.sin(rt))
            wy = ry + (lx * math.sin(rt) + ly * math.cos(rt))

            # convert to pixels
            x = int(CENTER + wx * MAP_SCALE)
            y = int(CENTER + wy * MAP_SCALE)

            if 0 <= x < SIZE and 0 <= y < SIZE:
                map_img[y, x] = 1.0

    # robot draw
    if 0 <= robot_px < SIZE and 0 <= robot_py < SIZE:
        map_img[robot_py, robot_px] = 1.0

    im.set_data(map_img)

    ax.set_title("WORLD MAP (ODOM + LIDAR)")
    fig.canvas.draw_idle()
    plt.pause(0.1)