import math
import time
from pymavlink import mavutil

# Use "udpin:0.0.0.0:14550" when Mission Planner forwards UDP 14550.
# If Mission Planner is DISCONNECTED, you can try "tcp:127.0.0.1:5760".
CONNECTION_STRING = "udpin:0.0.0.0:14551"
TARGET_ALT_M = 10.0

master = mavutil.mavlink_connection(CONNECTION_STRING)
print("Waiting for heartbeat...")
master.wait_heartbeat()
print(f"Connected to system {master.target_system}, component {master.target_component}")


def read_telemetry(duration_sec=3):
    end_time = time.time() + duration_sec
    data = {}
    while time.time() < end_time:
        msg = master.recv_match(blocking=True, timeout=1.0)
        if not msg:
            continue
        msg_type = msg.get_type()

        if msg_type == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
            data["mode"] = mavutil.mode_string_v10(msg)
            data["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif msg_type == "ATTITUDE":
            data["roll_deg"] = round(math.degrees(msg.roll), 2)
            data["pitch_deg"] = round(math.degrees(msg.pitch), 2)
            data["yaw_deg"] = round(math.degrees(msg.yaw), 2)
        elif msg_type == "GLOBAL_POSITION_INT":
            data["lat"] = msg.lat / 1e7
            data["lon"] = msg.lon / 1e7
            data["alt_rel_m"] = round(msg.relative_alt / 1000.0, 2)
        elif msg_type == "SYS_STATUS":
            data["battery_v"] = round(msg.voltage_battery / 1000.0, 2)
            data["battery_pct"] = msg.battery_remaining

    print("Telemetry:", data)
    return data


# 1. Read initial telemetry
read_telemetry(duration_sec=3)

# 2. Switch to GUIDED mode
mode_id = master.mode_mapping().get("GUIDED")
if mode_id is None:
    raise RuntimeError("GUIDED mode not available")
master.set_mode(mode_id)
print("Switching to GUIDED...")
time.sleep(1)

# 3. Arm and wait
master.arducopter_arm()
print("Arming...")
master.motors_armed_wait()
print("Armed!")

# 4. Takeoff to 10 m
master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
    0,
    0, 0, 0, 0,
    0, 0,
    TARGET_ALT_M,
)
print(f"Takeoff commanded to {TARGET_ALT_M} m")

# 5. Monitor climb
for _ in range(25):
    telemetry = read_telemetry(duration_sec=1)
    if telemetry.get("alt_rel_m", 0.0) >= TARGET_ALT_M * 0.95:
        print("Reached ~10 m target altitude.")
        break