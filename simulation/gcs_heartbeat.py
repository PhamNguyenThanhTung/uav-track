#!/usr/bin/env python3
"""Send periodic MAVLink GCS heartbeats for stock PX4 SITL datalink checks."""
import signal
import sys
import threading

from pymavlink import mavutil


def main():
    stop_event = threading.Event()

    def stop(_signum, _frame):
        stop_event.set()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    gcs = mavutil.mavlink_connection(
        "udpout:127.0.0.1:18570", source_system=255, source_component=190
    )
    print("Sending MAVLink GCS heartbeat to udpout:127.0.0.1:18570", flush=True)
    try:
        while not stop_event.is_set():
            gcs.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )
            stop_event.wait(0.8)
    finally:
        gcs.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
