import socket
import serial
import threading
import time
import math

# -------------------
# Konfiguration
# -------------------
SERIAL_PORT_MOTOR = "/dev/ttyACM0"
SERIAL_PORT_LIDAR = "/dev/ttyUSB0"
BAUD = 115200

PC_IP = "192.168.XXX.XXX"

LIDAR_PORT = 8888
MOTOR_PORT = 9999
ODOM_PORT = 10000

# -------------------
# SERIAL
# -------------------
motor_ser = serial.Serial(SERIAL_PORT_MOTOR, BAUD, timeout=1)
lidar_ser = serial.Serial(SERIAL_PORT_LIDAR, BAUD, timeout=1)
time.sleep(2)

# -------------------
# Sockel
# -------------------
lidar_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
motor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
motor_sock.bind(("0.0.0.0", MOTOR_PORT))

odom_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

print("🟢 PI MASTER STARTED")

# -------------------
# Roboterposition
# -------------------
x = 0.0
y = 0.0
theta = 0.0

left_speed = 0.0
right_speed = 0.0

# -------------------
# Konstanten
# -------------------
MOTOR_TO_RPM = 0.229
WHEEL_RADIUS = 0.033   # 66mm diameter
WHEEL_BASE = 0.18
DT = 0.05

# -------------------
# LIDAR
# -------------------
def parse_packet(packet):
    start_angle = (packet[4] + (packet[5] << 8)) / 100.0
    end_angle = (packet[42] + (packet[43] << 8)) / 100.0

    data_bytes = packet[6:42]

    distances = []
    for i in range(12):
        idx = i * 3
        dist = data_bytes[idx] + (data_bytes[idx+1] << 8)
        distances.append(dist)

    delta = end_angle - start_angle
    if delta < 0:
        delta += 360

    angles = []
    for i in range(12):
        angles.append((start_angle + i * delta / 11) % 360)

    return angles, distances


def lidar_loop():
    buffer = bytearray()

    while True:
        data = lidar_ser.read(1)
        if not data:
            continue

        buffer += data

        while len(buffer) >= 47:
            if buffer[0] != 0x54 or buffer[1] != 0x2C:
                buffer.pop(0)
                continue

            packet = buffer[:47]
            buffer = buffer[47:]

            angles, distances = parse_packet(packet)

            msg = ";".join([f"{a},{d}" for a, d in zip(angles, distances)])
            lidar_sock.sendto(msg.encode(), (PC_IP, LIDAR_PORT))

# -------------------
# MOTOR LOOP
# -------------------
def motor_loop():
    global left_speed, right_speed

    def send_motor(cmd):
        motor_ser.write((cmd + "\n").encode())
        motor_ser.flush()
        print("➡ MOTOR:", cmd)

    while True:
        data, _ = motor_sock.recvfrom(1024)
        msg = data.decode().strip()

        if "L" in msg and "R" in msg:
            send_motor(msg)

            try:
                l = float(msg.split("L")[1].split("R")[0])
                r = float(msg.split("R")[1])

                left_speed = l
                right_speed = r

            except:
                pass

# -------------------
# ODOM LOOP
# -------------------
def odom_loop():
    global x, y, theta

    while True:

        # 1. convert motor units → RPM
        left_rpm = left_speed * MOTOR_TO_RPM
        right_rpm = right_speed * MOTOR_TO_RPM

        # 2. RPM → rad/s
        left_rad_s = left_rpm * 2 * math.pi / 60
        right_rad_s = right_rpm * 2 * math.pi / 60

        # 3. wheel linear velocity (m/s)
        v_l = left_rad_s * WHEEL_RADIUS
        v_r = right_rad_s * WHEEL_RADIUS

        # 4. robot velocity
        v = (v_l + v_r) / 2.0
        omega = (v_r - v_l) / WHEEL_BASE

        # 5. integrate pose
        x += v * math.cos(theta) * DT
        y += v * math.sin(theta) * DT
        theta += omega * DT

        # normalize angle
        theta = (theta + math.pi) % (2 * math.pi) - math.pi

        # send to PC
        msg = f"{x},{y},{theta}"
        odom_sock.sendto(msg.encode(), (PC_IP, ODOM_PORT))

        time.sleep(DT)


# -------------------
# Startblock für die Threads
# -------------------
threading.Thread(target=lidar_loop, daemon=True).start()
threading.Thread(target=motor_loop, daemon=True).start()
threading.Thread(target=odom_loop, daemon=True).start()

while True:
    time.sleep(1)
