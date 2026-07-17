#!/usr/bin/env python3
"""
can_node_comm_test.py

Simple Pi-side CAN communication test for the plant/blinds automation system.

Purpose:
- Open CAN interface on the Raspberry Pi
- Periodically ping 5 known nodes
- Receive pong/status replies
- Show which nodes are online and when they were last seen

Assumptions:
- CAN interface name is can0
- Bitrate is configured separately in Linux
- Standard 11-bit CAN identifiers are used
- ESP32 nodes reply to a ping command with a pong reply

Planned nodes:
- 3 plant monitoring nodes
- 2 blind control nodes
"""

import time
import threading
import signal
import sys
from dataclasses import dataclass, field
from typing import Dict, Optional

import can


# =========================
# CAN ID PLAN
# =========================
#
# Keep this simple and explicit.
#
# Pi -> Node ping request:
#   0x100 + node_id
#
# Node -> Pi pong reply:
#   0x180 + node_id
#
# Optional node -> Pi heartbeat:
#   0x200 + node_id
#
# Optional node -> Pi status:
#   0x280 + node_id
#
# Node IDs:
#   1, 2, 3 = plant nodes
#   4, 5    = blind nodes
#

PING_BASE_ID = 0x100
PONG_BASE_ID = 0x180
HEARTBEAT_BASE_ID = 0x200
STATUS_BASE_ID = 0x280

PING_CMD = 0x01
PONG_CMD = 0x81
HEARTBEAT_CMD = 0x02
STATUS_CMD = 0x03

PING_INTERVAL_SEC = 2.0
OFFLINE_TIMEOUT_SEC = 6.0


@dataclass
class NodeInfo:
    node_id: int
    name: str
    node_type: str
    online: bool = False
    last_seen: Optional[float] = None
    last_rssi_placeholder: Optional[int] = None
    last_message: str = "No messages yet"
    rx_count: int = 0


NODES: Dict[int, NodeInfo] = {
    1: NodeInfo(node_id=1, name="Plant Node 1", node_type="blind"),
    2: NodeInfo(node_id=2, name="Plant Node 2", node_type="plant"),
    3: NodeInfo(node_id=3, name="Plant Node 3", node_type="plant"),
    4: NodeInfo(node_id=4, name="Blind Node 1", node_type="plant"),
    5: NodeInfo(node_id=5, name="Blind Node 2", node_type="blind"),
}


class CanNodeTester:
    def __init__(self, channel: str = "can0", bustype: str = "socketcan"):
        self.channel = channel
        self.bustype = bustype
        self.bus = None
        self.running = False
        self.rx_thread = None
        self.print_thread = None
        self.lock = threading.Lock()

    def open_bus(self):
        self.bus = can.interface.Bus(channel=self.channel, interface=self.bustype)
        print(f"[INFO] Opened CAN bus on {self.channel} using {self.bustype}")

    def send_ping(self, node_id: int):
        arbitration_id = PING_BASE_ID + node_id

        # Byte 0 = command
        # Byte 1 = source ID (0 means Pi/master)
        # Byte 2..5 = unix time low bytes, handy for debugging if desired later
        ts = int(time.time())
        data = [
            PING_CMD,
            0x00,
            (ts >> 24) & 0xFF,
            (ts >> 16) & 0xFF,
            (ts >> 8) & 0xFF,
            ts & 0xFF,
            0x00,
            0x00,
        ]

        msg = can.Message(
            arbitration_id=arbitration_id,
            data=data,
            is_extended_id=False
        )

        try:
            self.bus.send(msg)
            print(f"[TX] Ping -> node {node_id} (CAN ID 0x{arbitration_id:03X})")
        except can.CanError as e:
            print(f"[ERROR] Failed to send ping to node {node_id}: {e}")

    def send_ping_all(self):
        for node_id in NODES:
            self.send_ping(node_id)

    def process_message(self, msg: can.Message):
        arb_id = msg.arbitration_id
        data = list(msg.data)

        with self.lock:
            # Pong reply
            if PONG_BASE_ID <= arb_id < PONG_BASE_ID + 0x40:
                node_id = arb_id - PONG_BASE_ID
                if node_id in NODES:
                    node = NODES[node_id]
                    node.online = True
                    node.last_seen = time.time()
                    node.rx_count += 1
                    node.last_message = f"PONG data={data}"
                    print(f"[RX] Pong <- {node.name} (CAN ID 0x{arb_id:03X}) data={data}")

            # Heartbeat
            elif HEARTBEAT_BASE_ID <= arb_id < HEARTBEAT_BASE_ID + 0x40:
                node_id = arb_id - HEARTBEAT_BASE_ID
                if node_id in NODES:
                    node = NODES[node_id]
                    node.online = True
                    node.last_seen = time.time()
                    node.rx_count += 1
                    node.last_message = f"HEARTBEAT data={data}"
                    print(f"[RX] Heartbeat <- {node.name} (CAN ID 0x{arb_id:03X}) data={data}")

            # Status
            elif STATUS_BASE_ID <= arb_id < STATUS_BASE_ID + 0x40:
                node_id = arb_id - STATUS_BASE_ID
                if node_id in NODES:
                    node = NODES[node_id]
                    node.online = True
                    node.last_seen = time.time()
                    node.rx_count += 1
                    node.last_message = f"STATUS data={data}"
                    print(f"[RX] Status <- {node.name} (CAN ID 0x{arb_id:03X}) data={data}")

            else:
                print(f"[RX] Unknown frame: ID=0x{arb_id:03X}, data={data}")

    def receiver_loop(self):
        while self.running:
            try:
                msg = self.bus.recv(timeout=0.5)
                if msg is not None:
                    self.process_message(msg)
            except Exception as e:
                print(f"[ERROR] Receiver loop error: {e}")

    def status_loop(self):
        while self.running:
            time.sleep(1.0)
            self.print_status_table()

    def print_status_table(self):
        now = time.time()

        with self.lock:
            for node in NODES.values():
                if node.last_seen is None:
                    node.online = False
                elif (now - node.last_seen) > OFFLINE_TIMEOUT_SEC:
                    node.online = False

            print("\n" + "=" * 72)
            print(f"{'Node':<14} {'Type':<8} {'Online':<8} {'Last Seen (s ago)':<18} {'RX Count':<8}")
            print("-" * 72)

            for node in NODES.values():
                if node.last_seen is None:
                    age_str = "never"
                else:
                    age_str = f"{now - node.last_seen:0.1f}"

                online_str = "YES" if node.online else "NO"

                print(f"{node.name:<14} {node.node_type:<8} {online_str:<8} {age_str:<18} {node.rx_count:<8}")

            print("=" * 72)

    def start(self):
        self.open_bus()
        self.running = True

        self.rx_thread = threading.Thread(target=self.receiver_loop, daemon=True)
        self.print_thread = threading.Thread(target=self.status_loop, daemon=True)

        self.rx_thread.start()
        self.print_thread.start()

        print("[INFO] CAN node tester started.")

        try:
            while self.running:
                self.send_ping_all()
                time.sleep(PING_INTERVAL_SEC)
        except KeyboardInterrupt:
            print("\n[INFO] Keyboard interrupt received.")
            self.stop()

    def stop(self):
        self.running = False
        time.sleep(0.5)
        if self.bus is not None:
            self.bus.shutdown()
        print("[INFO] CAN node tester stopped.")


def handle_signal(sig, frame):
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    tester = CanNodeTester(channel="can0", bustype="socketcan")
    tester.start()


if __name__ == "__main__":
    main()