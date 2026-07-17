#!/usr/bin/env python3

import time
import can

CAN_INTERFACE = "can0"
NODE_IDS = [1, 2, 3, 4, 5]

PING_BASE_ID = 0x100
PONG_BASE_ID = 0x180

POLL_INTERVAL_SEC = 5.0
RESPONSE_WINDOW_SEC = 1.0


def make_ping(node_id: int) -> can.Message:
    return can.Message(
        arbitration_id=PING_BASE_ID + node_id,
        data=[node_id, 0x55],
        is_extended_id=False
    )


def main():
    try:
        bus = can.interface.Bus(channel=CAN_INTERFACE, interface="socketcan")
    except Exception as e:
        print(f"Failed to open {CAN_INTERFACE}: {e}")
        return

    print(f"Opened {CAN_INTERFACE}")
    print(f"Polling nodes: {NODE_IDS}")

    while True:
        cycle_start = time.time()
        responded = {node_id: False for node_id in NODE_IDS}
        payloads = {}

        print()
        print("===================================")
        print("Polling cycle:", time.strftime("%Y-%m-%d %H:%M:%S"))

        for node_id in NODE_IDS:
            msg = make_ping(node_id)
            try:
                bus.send(msg)
                print(f"Sent ping to node {node_id} on ID 0x{msg.arbitration_id:03X}")
            except Exception as e:
                print(f"Send error for node {node_id}: {e}")

        deadline = time.time() + RESPONSE_WINDOW_SEC

        while time.time() < deadline:
            remaining = deadline - time.time()
            if remaining < 0:
                remaining = 0

            msg = bus.recv(timeout=remaining)
            if msg is None:
                continue

            for node_id in NODE_IDS:
                if msg.arbitration_id == (PONG_BASE_ID + node_id):
                    responded[node_id] = True
                    payloads[node_id] = list(msg.data)

        print("Results:")
        for node_id in NODE_IDS:
            if responded[node_id]:
                print(f"  Node {node_id}: ONLINE   data={payloads[node_id]}")
            else:
                print(f"  Node {node_id}: OFFLINE / NO RESPONSE")

        elapsed = time.time() - cycle_start
        delay = POLL_INTERVAL_SEC - elapsed
        if delay > 0:
            time.sleep(delay)


if __name__ == "__main__":
    main()