from pymavlink import mavutil
import time

# 1. Connect to the SITL / Mission Planner UDP stream
# 14550 is the standard QGC/Mission Planner port. 
# Sometimes SITL reserves 14550 for the GCS and 14551 for Python APIs. Try both if needed.
connection_string = 'udpin:127.0.0.1:14552'

print(f"Connecting to Mission Planner / SITL on {connection_string}...")
master = mavutil.mavlink_connection(connection_string)

# 2. Wait for the drone's Heartbeat (Proves we are connected)
print("Waiting for drone heartbeat...")
master.wait_heartbeat()
print(f"✅ Connection Successful! Target System: {master.target_system}, Component: {master.target_component}")

# 3. Command the drone to switch to GUIDED mode
print("Sending command to switch to GUIDED mode...")

# '4' is the standard MAVLink mode number for GUIDED in ArduPilot
mode_id = master.mode_mapping()['GUIDED']

master.mav.set_mode_send(
    master.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    mode_id
)

print("Command sent. Check Mission Planner to see if the mode changed to GUIDED!")