import socket
import serial
import threading
import time

# -------------------
# Konfiguration
# -------------------
SERIAL_PORT_MOTOR = "/dev/ttyACM0"
SERIAL_PORT_LIDAR = "/dev/ttyUSB0"
BAUD = 115200

PC_IP = "192.168.XXX.XXX"

LIDAR_PORT = 8888
MOTOR_PORT = 9999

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

print("🟢 PI MASTER STARTED")

# -------------------
# LIDAR Format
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

# -------------------
# LIDAR Thread
# -------------------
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
# MOTOR Thread
# -------------------
def motor_loop():

    def send_motor(cmd):
        full = cmd + "\n"
        motor_ser.write(full.encode())
        motor_ser.flush()
        print("➡ MOTOR:", cmd)

    while True:
        data, addr = motor_sock.recvfrom(1024)
        msg = data.decode().strip()

        print("📩", msg, "FROM", addr)

        # safety check
        if "L" in msg and "R" in msg:
            send_motor(msg)


# -------------------
# Startblock für die Threads
# -------------------
threading.Thread(target=lidar_loop, daemon=True).start()
threading.Thread(target=motor_loop, daemon=True).start()

# -------------------
# MAIN
# -------------------
while True:
    time.sleep(1)