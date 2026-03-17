from pymavlink import mavutil

class FlightController:
    def __init__(self, connection_string='udpin:127.0.0.1:14552'):
        print(f"Connecting to MAVLink on {connection_string}...")
        self.master = mavutil.mavlink_connection(connection_string)
        self.master.wait_heartbeat()
        print(f"✅ MAVLink Connected! Target System: {self.master.target_system}")
        
        # Telemetry State
        self.lat = 0.0
        self.lon = 0.0
        self.alt = 0.0
        self.hdg = 0.0

    def update_telemetry(self):
        """Silently pulls the latest GPS data without blocking."""
        msg = self.master.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
        if msg:
            self.lat = msg.lat / 1e7
            self.lon = msg.lon / 1e7
            self.alt = msg.relative_alt / 1000.0
            self.hdg = msg.hdg / 100.0

    def send_dynamic_waypoint(self, target_lat, target_lon):
        """Commands the drone to fly to a specific coordinate."""
        mode_id = self.master.mode_mapping()['GUIDED']
        self.master.mav.set_mode_send(self.master.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
        self.master.mav.set_position_target_global_int_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000111111111000, 
            int(target_lat * 1e7), int(target_lon * 1e7),
            0, 0, 0, 0, 0, 0, 0, 0, 0 
        )