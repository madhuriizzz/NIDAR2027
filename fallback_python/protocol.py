"""
NIDAR M1 RescueSwarm - Shared Protocol Definitions
====================================================
Message format used between GCS and drone agents over UDP (JSON-encoded).

This is a stand-in "local radio link" for now (UDP over WiFi/loopback).
When you move to real hardware, you replace ONLY the transport layer
(the send_json/recv_json functions) with your actual radio serial/MAVLink
link - the message schema and all decision logic stays identical.
This separation is intentional: don't couple your coordination logic to
your radio hardware.
"""

import json
import os
import socket
import math

GCS_PORT = 6000          # GCS listens here
DRONE_PORT_BASE = 6100   # drone i listens on DRONE_PORT_BASE + i

AREA_WIDTH_M = 400
AREA_HEIGHT_M = 250
NUM_DRONES = int(os.environ.get("NIDAR_NUM_DRONES", 3))   # set NIDAR_NUM_DRONES=2 for two drones
SWATH_WIDTH_M = 20
DEDUP_THRESHOLD_M = 3
BATTERY_RESERVE_THRESHOLD = 0.20
PAYLOAD_CAPACITY_PER_DRONE = 4
DETECTION_RADIUS_M = 15
DRONE_SPEED_MPS = 5.0


def send_json(sock, obj, addr):
    sock.sendto(json.dumps(obj).encode('utf-8'), addr)


def make_udp_socket(bind_port, timeout=0.5):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('0.0.0.0', bind_port))
    s.settimeout(timeout)
    return s


def distance(p1, p2):
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def divide_area(width, height, n_drones):
    strip_width = width / n_drones
    sectors = []
    for i in range(n_drones):
        x_min = i * strip_width
        x_max = (i + 1) * strip_width
        sectors.append((x_min, x_max, 0, height))
    return sectors


def generate_boustrophedon_path(sector_bounds, swath_width):
    x_min, x_max, y_min, y_max = sector_bounds
    path = []
    y = y_min + swath_width / 2
    direction = 1
    while y < y_max:
        if direction == 1:
            path.append([x_min, y])
            path.append([x_max, y])
        else:
            path.append([x_max, y])
            path.append([x_min, y])
        y += swath_width
        direction *= -1
    return path


# Message type constants - keep this list as your single source of truth
# for the protocol. Add new types here first, then implement on both ends.
MSG_REGISTER = "REGISTER"                # drone -> GCS, on startup
MSG_SECTOR_ASSIGN = "SECTOR_ASSIGN"      # GCS -> drone, response to REGISTER
MSG_HEARTBEAT = "HEARTBEAT"              # drone -> GCS, periodic
MSG_DETECTION_REPORT = "DETECTION_REPORT"  # drone -> GCS
MSG_TASK_ASSIGN = "TASK_ASSIGN"          # GCS -> drone
MSG_DELIVERY_CONFIRM = "DELIVERY_CONFIRM"  # drone -> GCS
