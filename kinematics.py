import math

class KinematicsSolver:
    def __init__(self, fov_h=60.0, fov_v=45.0, camera_pitch=-30.0):
        self.fov_h = fov_h
        self.fov_v = fov_v
        self.camera_pitch = camera_pitch
        self.earth_radius = 6378137.0

    def project_pixel_to_gps(self, target_x, target_y, image_w, image_h, drone_lat, drone_lon, drone_alt, drone_hdg):
        """Translates 2D camera pixels to 3D Earth coordinates."""
        offset_x = target_x - (image_w / 2)
        offset_y = target_y - (image_h / 2)
        
        angle_x = (offset_x / image_w) * self.fov_h
        angle_y = (offset_y / image_h) * self.fov_v
        
        total_pitch = math.radians(abs(self.camera_pitch) + angle_y)
        
        # Failsafe for looking at the horizon
        distance = 100.0 if total_pitch <= 0.05 else drone_alt / math.tan(total_pitch)
        bearing = math.radians(drone_hdg + angle_x)
        
        lat_rad, lon_rad = math.radians(drone_lat), math.radians(drone_lon)
        
        tgt_lat_rad = math.asin(math.sin(lat_rad) * math.cos(distance / self.earth_radius) + 
                                math.cos(lat_rad) * math.sin(distance / self.earth_radius) * math.cos(bearing))
                                
        tgt_lon_rad = lon_rad + math.atan2(math.sin(bearing) * math.sin(distance / self.earth_radius) * math.cos(lat_rad),
                                           math.cos(distance / self.earth_radius) - math.sin(lat_rad) * math.sin(tgt_lat_rad))
                                           
        return math.degrees(tgt_lat_rad), math.degrees(tgt_lon_rad)