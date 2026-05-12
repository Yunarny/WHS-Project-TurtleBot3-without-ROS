import socket
import time
import keyboard
import tkinter as tk
import threading

# ----------------------------
# Konfiguration
# ----------------------------
PI_IP = "192.168.XXX.XXX"

LIDAR_PORT = 8888
MOTOR_PORT = 9999

FRAME_TIME = 0.12

STOP_DIST = 100
TURN_DIST = 200

SPEED = 180
TURN_SPEED = 160

print("🟢 TEST MODE WITH UI STARTED")

# ----------------------------
# Sockel
# ----------------------------
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", LIDAR_PORT))
sock.settimeout(0.01)

motor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# ----------------------------
# Puffer für die Datenübertragung
# ----------------------------
buffer = []

last_frame_time = time.time()

current_action = "STOP"

last_cmd = ""

# ----------------------------
# SEND MOTOR
# ----------------------------
last_cmd = ""
last_send_time = 0

def send(left, right):

    global last_cmd
    global last_send_time

    msg = f"L{left}R{right}"
    now = time.time()

    # SEND IF:
    # - command changed
    # - OR 0.5s heartbeat
    if msg != last_cmd or now - last_send_time > 0.5:

        motor_sock.sendto(
            msg.encode(),
            (PI_IP, MOTOR_PORT)
        )

        print("➡", msg)

        last_cmd = msg
        last_send_time = now

# ----------------------------
# Lidar-Daten empfangen
# ----------------------------
def receive():

    global buffer

    try:

        data, _ = sock.recvfrom(65535)

        text = data.decode()

        scan = []

        for p in text.split(";"):

            try:
                a, d = p.split(",")

                scan.append(
                    (float(a), float(d))
                )

            except:
                pass

        if scan:

            buffer.append(
                (time.time(), scan)
            )

    except:
        pass

# ----------------------------
# Rahmen bauen
# ----------------------------
def build_frame():

    global buffer

    now = time.time()

    # KEEP LAST 0.3s
    buffer = [
        (t, s)
        for t, s in buffer
        if now - t < 0.3
    ]

    merged = []

    for _, scan in buffer:
        merged.extend(scan)

    # CLEAR AFTER MERGING
    buffer = []

    return merged

# ----------------------------
# Entscheidungslogik
# ----------------------------
def decide(scan):

    left = []
    center = []
    right = []

    for a, d in scan:

        if d <= 0:
            continue

        # CONVERT TO -180 TO 180
        if a > 180:
            a -= 360

        # LEFT
        if -60 <= a < -10:
            left.append(d)

        # CENTER
        elif -10 <= a <= 10:
            center.append(d)

        # RIGHT
        elif 10 < a <= 60:
            right.append(d)

    if not left and not center and not right:
        return "FORWARD", 0

    left_min = min(left) if left else 9999
    center_min = min(center) if center else 9999
    right_min = min(right) if right else 9999

    min_front = min(
        left_min,
        center_min,
        right_min
    )

    # VERY CLOSE
    if min_front < STOP_DIST:

        action = "STOP"

    # GETTING CLOSE
    elif min_front < TURN_DIST:

        if left_min > right_min:
            action = "TURN_LEFT"
        else:
            action = "TURN_RIGHT"

    # CLEAR
    else:

        action = "FORWARD"

    return action, min_front

# ----------------------------
# CONTROL LOOP
# ----------------------------
def loop():

    global last_frame_time
    global current_action

    while True:

        if keyboard.is_pressed("q"):
            send(0, 0)
            print("EXIT")
            break

        receive()

        now = time.time()

        if now - last_frame_time < FRAME_TIME:
            continue

        last_frame_time = now

        scan = build_frame()

        action, dist = decide(scan)

        # UPDATE STATE ONLY
        if action != current_action:

            current_action = action

            print(f"📡 {action} | {dist:.0f}mm")

        # -------------------------
        # Bewegungsbefehl
        # -------------------------
        if action == "FORWARD":
            send(SPEED, SPEED)

        elif action == "TURN_LEFT":
            send(-TURN_SPEED, TURN_SPEED)

        elif action == "TURN_RIGHT":
            send(TURN_SPEED, -TURN_SPEED)

        elif action == "STOP":
            send(0, 0)

        time.sleep(0.02)

# ----------------------------
# Visualisierung
# ----------------------------
def ui():

    global current_action

    root = tk.Tk()

    root.title("Robot Debug UI")

    canvas = tk.Canvas(
        root,
        width=300,
        height=300,
        bg="black"
    )

    canvas.pack()

    def draw():

        canvas.delete("all")

        # LEFT
        left_col = (
            "green"
            if current_action == "TURN_LEFT"
            else "gray"
        )

        canvas.create_text(
            70,
            150,
            text="←",
            fill=left_col,
            font=("Arial", 60)
        )

        # FORWARD
        f_col = (
            "green"
            if current_action == "FORWARD"
            else "gray"
        )

        canvas.create_text(
            150,
            80,
            text="↑",
            fill=f_col,
            font=("Arial", 60)
        )

        # RIGHT
        r_col = (
            "green"
            if current_action == "TURN_RIGHT"
            else "gray"
        )

        canvas.create_text(
            230,
            150,
            text="→",
            fill=r_col,
            font=("Arial", 60)
        )

        # STOP
        s_col = (
            "red"
            if current_action == "STOP"
            else "darkred"
        )

        canvas.create_text(
            150,
            220,
            text="■",
            fill=s_col,
            font=("Arial", 40)
        )

        root.after(100, draw)

    draw()

    root.mainloop()

# ----------------------------
# Startblock für die Threads
# ----------------------------
threading.Thread(
    target=loop,
    daemon=True
).start()

ui()