#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
from nav_msgs.msg import OccupancyGrid
import sensor_msgs_py.point_cloud2 as pc2
from tf2_ros import Buffer, TransformListener
import numpy as np
import math


class CostmapNode(Node):
    def __init__(self):
        super().__init__('costmap_node')

        self.map_size = 200
        self.resolution = 0.05
        self.center = self.map_size // 2

        # ========================
        # TF2 — THIS IS THE KEY FIX
        # ========================
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Maps
        self.lidar_map = np.zeros((self.map_size, self.map_size), dtype=np.int8)
        self.camera_map = np.zeros((self.map_size, self.map_size), dtype=np.int8)

        # Subscribers
        self.lidar_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )
        self.camera_sub = self.create_subscription(
            PointCloud2, '/rosbot/camera_depth/point_cloud',
            self.pointcloud_callback, 10
        )

        # Publishers
        self.lidar_pub = self.create_publisher(OccupancyGrid, '/lidar_map', 10)
        self.camera_pub = self.create_publisher(OccupancyGrid, '/camera_map', 10)
        self.merged_pub = self.create_publisher(OccupancyGrid, '/merged_map', 10)

        self.latest_lidar = None
        self.latest_camera = None

        self.get_logger().info('CostmapNode started with TF2 support!')

    def get_sensor_transform(self, sensor_frame):
        """Get transform from sensor_frame to base_link"""
        try:
            transform = self.tf_buffer.lookup_transform(
                'base_link',        # target frame
                sensor_frame,       # source frame
                rclpy.time.Time(),  # latest available
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
            tx = transform.transform.translation.x
            ty = transform.transform.translation.y
            # Get yaw from quaternion
            q = transform.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )
            return tx, ty, yaw
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}')
            return None, None, None

    def scan_callback(self, msg: LaserScan):
        self.lidar_map.fill(0)

        # Get LiDAR position relative to base_link
        sensor_frame = msg.header.frame_id
        tx, ty, tyaw = self.get_sensor_transform(sensor_frame)
        if tx is None:
            return

        # Sensor position in grid cells
        sensor_gx = int(self.center + tx / self.resolution)
        sensor_gy = int(self.center + ty / self.resolution)

        for i, r in enumerate(msg.ranges):
            if math.isinf(r) or math.isnan(r):
                continue

            angle = msg.angle_min + i * msg.angle_increment + tyaw

            # Obstacle position relative to BASE_LINK (not sensor!)
            obs_x = tx + r * math.cos(angle)
            obs_y = ty + r * math.sin(angle)

            x_end = int(self.center + obs_x / self.resolution)
            y_end = int(self.center + obs_y / self.resolution)

            self.trace_ray(self.lidar_map, sensor_gx, sensor_gy, x_end, y_end)

        self.publish_grid(self.lidar_map, self.lidar_pub)
        self.latest_lidar = self.lidar_map.copy()
        self.try_merge()

    def pointcloud_callback(self, msg: PointCloud2):
        self.camera_map.fill(0)

        # Get camera position relative to base_link
        sensor_frame = msg.header.frame_id
        tx, ty, tyaw = self.get_sensor_transform(sensor_frame)
        if tx is None:
            return

        for point in pc2.read_points(msg, field_names=('x', 'y', 'z')):
            x, y, z = point

            if math.isnan(x) or math.isnan(y) or math.isnan(z):
                continue
            if math.isinf(x) or math.isinf(y) or math.isinf(z):
                continue
            if z < -0.1 or z > 0.3:
                continue

            # Transform point from camera frame to base_link frame
            base_x = tx + x * math.cos(tyaw) - y * math.sin(tyaw)
            base_y = ty + x * math.sin(tyaw) + y * math.cos(tyaw)

            gx = int(self.center + base_x / self.resolution)
            gy = int(self.center + base_y / self.resolution)

            if 0 <= gx < self.map_size and 0 <= gy < self.map_size:
                self.camera_map[gy][gx] = 100

        self.publish_grid(self.camera_map, self.camera_pub)
        self.latest_camera = self.camera_map.copy()
        self.try_merge()

    def trace_ray(self, grid, x0, y0, x1, y1):
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        while True:
            if x0 == x1 and y0 == y1:
                if 0 <= x0 < self.map_size and 0 <= y0 < self.map_size:
                    grid[y0, x0] = 100
                break
            if 0 <= x0 < self.map_size and 0 <= y0 < self.map_size:
                grid[y0, x0] = 0
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy

    def try_merge(self):
        if self.latest_lidar is None or self.latest_camera is None:
            return
        merged = np.maximum(self.latest_lidar, self.latest_camera)
        self.publish_grid(merged, self.merged_pub)

    def publish_grid(self, grid, publisher):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.info.resolution = self.resolution
        msg.info.width = self.map_size
        msg.info.height = self.map_size
        msg.info.origin.position.x = -(self.center * self.resolution)
        msg.info.origin.position.y = -(self.center * self.resolution)
        msg.info.origin.position.z = 0.0
        msg.data = grid.flatten().tolist()
        publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CostmapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()