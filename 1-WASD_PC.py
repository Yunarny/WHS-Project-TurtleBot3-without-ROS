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
                scans[:] = scans[-50:]   # prevent memory explosion


# ----------------------------
#  Steuerung Thread
# ----------------------------
def control_loop():
    last = (0, 0)

    def send(l, r):
        msg = f"L{l}R{r}"
        motor_sock.sendto(msg.encode(), (PI_IP, MOTOR_PORT))
        print("➡", msg)

    while True:

        # -------- keyboard --------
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

        # -------- odometry --------
        try:
            data, _ = odom_sock.recvfrom(1024)
            print("📍 ODOM:", data.decode())
        except:
            pass

        time.sleep(0.05)


# ----------------------------
# Startblock für die Threads
# ----------------------------
threading.Thread(target=lidar_receiver, daemon=True).start()
threading.Thread(target=control_loop, daemon=True).start()

# ----------------------------
# Visualisierung
# ----------------------------
plt.ion()
fig, ax = plt.subplots()
im = ax.imshow(map_img, cmap="gray", vmin=0, vmax=1)

last_update = 0

while True:
    time.sleep(0.02)

    if time.time() - last_update < 0.08:
        continue
    last_update = time.time()

    # decay (fade old points)
    map_img *= 0.7

    # copy scans safely
    with lock:
        current_scans = scans[-10:]

    for scan in current_scans:
        for a, d in scan:

            if d <= 0:
                continue

            d_m = d / 1000.0
            angle = math.radians(a - 90)

            x = int(CENTER + math.cos(angle) * d_m * 100)
            y = int(CENTER + math.sin(angle) * d_m * 100)

            if 0 <= x < SIZE and 0 <= y < SIZE:
                map_img[y, x] = 1.0

    im.set_data(map_img)
    fig.canvas.draw_idle()
    plt.pause(0.1)