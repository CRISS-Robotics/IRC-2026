import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import math
from panorama import add_metadata

class GPSState:
    def __init__(self):
        self.lat = None
        self.lon = None
        self.alt = None
        self.acc = None

class PanoramaNode(Node):
    def __init__(self):
        super().__init__("panorama_node")

        self.gps_state = GPSState()
        self.panorama=None
        self.create_subscription(NavSatFix, "/fix", self.gps_callback, 10)

    def gps_callback(self, msg):
        self.gps_state.lat = msg.latitude
        self.gps_state.lon = msg.longitude
        self.gps_state.alt = msg.altitude

        if msg.position_covariance_type != msg.COVARIANCE_TYPE_UNKNOWN:
            self.gps_state.acc = math.sqrt(msg.position_covariance[0])
        else:
            self.gps_state.acc = None

        gps = self.gps_state

        gps_str = "N/A"
        elev_str = "N/A"
        acc_str = "N/A"

        if gps.lat is not None:
            gps_str = f"{abs(gps.lat):.6f}° {'N' if gps.lat >= 0 else 'S'}, " \
                f"{abs(gps.lon):.6f}° {'E' if gps.lon >= 0 else 'W'}"
            elev_str = f"{gps.alt:.1f} m"
            acc_str = f"±{gps.acc:.1f} m" if gps.acc else "N/A"

        if self.panorama is not None:
            self.panorama = add_metadata(self.panorama, gps_str=gps_str, elevation_str=elev_str, accuracy_str=acc_str)

def main():
    rclpy.init()
    node = PanoramaNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()