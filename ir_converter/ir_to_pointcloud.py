import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Header
from raspimouse_msgs.msg import LightSensors
import sensor_msgs_py.point_cloud2 as pc2
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.time import Time
from rclpy.duration import Duration
import math
import os
import yaml
from ament_index_python.packages import get_package_share_directory

class IrToPointCloud(Node):
    def __init__(self):
        super().__init__('ir_to_laserscan')

        # Best Effort QoS for sensor data
        qos_policy = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publishers
        self.pub_scan = self.create_publisher(LaserScan, '/ir_scan', qos_policy)
        self.pub_pc = self.create_publisher(PointCloud2, '/ir/pointcloud', qos_policy)
        
        # Initialization
        self.readings_m = [float('inf')] * 4
        self.ema_alpha = 0.4
        self._smoothed_raw = [None] * 4
        self.max_range = 0.20
        self.log_counter = 0
        
        # Time Sync Variables
        self.time_offset = Duration(seconds=0)
        self.time_synced = False
        
        # Sensor positions (x, y) relative to base_link
        self.sensor_positions = [
            (0.04, -0.05), (0.04, 0.05),  # Forward R, Forward L
            (0.06, -0.01), (0.06, 0.01)   # Left, Right
        ]
        self.sensor_yaws = [0.0, 0.0, math.pi/2, -math.pi/2]
        
        self.declare_parameter('ir_calibration', '') 
        self._calibration = {}
        self.load_calibration()
        
        # Subscribe to sensors
        self.create_subscription(LightSensors, '/light_sensors', self.light_sensors_callback, 10)
        
        # Subscribe to LiDAR to learn RPi time (Auto-Sync)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_policy)
        
        self.create_timer(0.1, self.timer_callback)

    def scan_callback(self, msg):
        """ Calculate time offset between PC (this node) and RPi (incoming scan) """
        if not self.time_synced:
            pc_time = self.get_clock().now()
            rpi_time = Time.from_msg(msg.header.stamp)
            self.time_offset = rpi_time - pc_time
            self.get_logger().info(f"Time Sync Locked! Applying Offset: {self.time_offset.nanoseconds / 1e9}s")
            self.time_synced = True

    def load_calibration(self):
        cal_param = self.get_parameter('ir_calibration').value
        loaded = False
        if isinstance(cal_param, dict) and cal_param:
            self._calibration = cal_param
            loaded = True
        else:
            try:
                pkg_dir = get_package_share_directory('ir_converter')
                param_file = os.path.join(pkg_dir, 'resource', 'ir_calibration.yaml')
                if os.path.exists(param_file):
                    with open(param_file, 'r') as fh:
                        data = yaml.safe_load(fh)
                        self._calibration = data.get('ir_calibration', data)
                        loaded = True
            except Exception as e:
                self.get_logger().error(f"Failed to load calibration: {e}")
        
        if not loaded or not self._calibration:
            self.get_logger().warn("Using HARDCODED defaults!")
            default_table = [[50, 0.20], [3000, 0.02]]
            self._calibration = {k: default_table for k in ['forward_r', 'forward_l', 'left', 'right']}

    def light_sensors_callback(self, msg: LightSensors):
        raws = [float(msg.forward_r), float(msg.forward_l), float(msg.left), float(msg.right)]
        for i, r in enumerate(raws):
            if self._smoothed_raw[i] is None:
                self._smoothed_raw[i] = r
            else:
                self._smoothed_raw[i] = self.ema_alpha * r + (1.0 - self.ema_alpha) * self._smoothed_raw[i]

            sensor_key = ['forward_r', 'forward_l', 'left', 'right'][i]
            table = self._calibration.get(sensor_key, None)
            
            if table is not None:
                self.readings_m[i] = self._raw_to_distance(self._smoothed_raw[i], table)

    def publish_data(self):
        # Create header using PC time + Offset = Robot Time
        current_time = self.get_clock().now()
        synced_time = current_time + self.time_offset
        
        header = Header()
        header.stamp = synced_time.to_msg()
        header.frame_id = 'base_link'

        # --- LaserScan ---
        scan = LaserScan()
        scan.header = header
        scan.angle_min = -1.570796 # -90 deg
        scan.angle_max = 1.570796  # +90 deg
        scan.angle_increment = 0.01745 # 1 deg resolution
        
        num_readings = int((scan.angle_max - scan.angle_min) / scan.angle_increment) + 1
        scan.time_increment = 0.0
        scan.scan_time = 0.0 
        scan.range_min = 0.02
        scan.range_max = self.max_range + 0.20 
        
        # Initialize ranges to infinity (no obstacle)
        ranges = [float('inf')] * num_readings
        
        beam_width_idx = 15 # +/- 15 degrees beam width

        # --- PointCloud ---
        pc_points = []

        for i, d in enumerate(self.readings_m):
            if math.isinf(d) or d > self.max_range: continue
            
            offset = math.sqrt(self.sensor_positions[i][0]**2 + self.sensor_positions[i][1]**2)
            adjusted_distance = float(d) + offset
            yaw = self.sensor_yaws[i]

            # Fill Scan Arc
            try:
                center_idx = int((yaw - scan.angle_min) / scan.angle_increment)
                start_idx = max(0, center_idx - beam_width_idx)
                end_idx = min(num_readings - 1, center_idx + beam_width_idx)
                for k in range(start_idx, end_idx + 1):
                    # Only overwrite if this sensor sees something closer
                    # Since we initialize with inf, any valid distance < inf
                    if adjusted_distance < ranges[k]:
                        ranges[k] = adjusted_distance
            except: pass

            # Fill PointCloud
            px = adjusted_distance * math.cos(yaw)
            py = adjusted_distance * math.sin(yaw)
            pc_points.append([px, py, 0.05])

        scan.ranges = ranges
        self.pub_scan.publish(scan)

        if pc_points:
            pc_msg = pc2.create_cloud_xyz32(header, pc_points)
            self.pub_pc.publish(pc_msg)

    def timer_callback(self):
        self.publish_data()

    def _raw_to_distance(self, raw, table):
        if raw is None: return float('inf')
        try:
            pts = sorted(table, key=lambda t: float(t[0]))
        except: return float('inf')
        r = float(raw)
        
        # Check slope direction
        ascending = pts[0][0] < pts[-1][0]

        if ascending: # Low raw = far
             if r < pts[0][0]: return float('inf')
             if r > pts[-1][0]: return 0.02
        else: # High raw = close
             if r > pts[0][0]: return 0.02
             if r < pts[-1][0]: return float('inf')

        for i in range(len(pts) - 1):
            r0, d0 = float(pts[i][0]), float(pts[i][1])
            r1, d1 = float(pts[i+1][0]), float(pts[i+1][1])
            if (r0 <= r <= r1) or (r1 <= r <= r0):
                t = (r - r0) / (r1 - r0)
                return d0 + t * (d1 - d0)
        return float('inf')

def main(args=None):
    rclpy.init(args=args)
    node = IrToPointCloud() 
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
