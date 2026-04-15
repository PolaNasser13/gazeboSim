
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan, PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
import math

try:
    from scipy.ndimage import distance_transform_edt
    _HAVE_SCIPY = True
except ImportError:
    _HAVE_SCIPY = False


class MiniMapper(Node):

    def __init__(self):
        super().__init__('mini_mapper')

        # ── Parameters ─────────────────────────────────────────────────────────
        self.declare_parameter('map_size',         200)
        self.declare_parameter('resolution',       0.05)
        self.declare_parameter('inflation_radius', 0.30)
        self.declare_parameter('camera_topic',
                               '/camera/depth/points')   # FIX: was hardcoded rosbot topic

        self.map_size         = self.get_parameter('map_size').value
        self.resolution       = self.get_parameter('resolution').value
        self.inflation_radius = self.get_parameter('inflation_radius').value
        camera_topic          = self.get_parameter('camera_topic').value
        self.center           = self.map_size // 2

        # ── Internal grids (raw obstacle = 100, free = 0) ─────────────────────
        self._lidar_raw   = np.zeros((self.map_size, self.map_size), dtype=np.uint8)
        self._camera_raw  = np.zeros((self.map_size, self.map_size), dtype=np.uint8)

        # ── Subscriptions ─────────────────────────────────────────────────────
        self.create_subscription(LaserScan,   '/scan',      self._lidar_cb,  10)
        self.create_subscription(PointCloud2, camera_topic, self._camera_cb, 10)

        # ── Publishers ────────────────────────────────────────────────────────
        self._lidar_pub  = self.create_publisher(OccupancyGrid, '/lidar_map',  10)
        self._camera_pub = self.create_publisher(OccupancyGrid, '/camera_map', 10)
        self._merged_pub = self.create_publisher(OccupancyGrid, '/merged_map', 10)

        if not _HAVE_SCIPY:
            self.get_logger().warning(
                'scipy not found – falling back to slow Python inflation. '
                'Install with: pip3 install scipy --break-system-packages')

        self.get_logger().info(
            f'MiniMapper ready  map={self.map_size}×{self.map_size}  '
            f'res={self.resolution}m  inflation={self.inflation_radius}m')

    # ═══ LiDAR callback ════════════════════════════════════════════════════════

    def _lidar_cb(self, msg: LaserScan):
        grid = self._lidar_raw
        grid.fill(0)

        for i, r in enumerate(msg.ranges):
            if math.isinf(r) or math.isnan(r):
                continue
            if r < msg.range_min or r > msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            x_end = int(self.center + r * math.cos(angle) / self.resolution)
            y_end = int(self.center + r * math.sin(angle) / self.resolution)
            self._trace_ray(grid, self.center, self.center, x_end, y_end)

        inflated = self._inflate(grid)
        self._publish(inflated, self._lidar_pub, msg.header.stamp)
        self._publish_merged(msg.header.stamp)

    # ═══ Camera / PointCloud2 callback ════════════════════════════════════════

    def _camera_cb(self, msg: PointCloud2):
        grid = self._camera_raw
        grid.fill(0)

        for point in pc2.read_points(msg, field_names=('x', 'y', 'z'),
                                     skip_nans=True):
            x, y, z = point
            if math.isinf(x) or math.isinf(y) or math.isinf(z):
                continue
            # Filter by height: ignore floor and tall objects
            if z < -0.05 or z > 0.40:
                continue
            gx = int(self.center + x / self.resolution)
            gy = int(self.center + y / self.resolution)
            if 0 <= gx < self.map_size and 0 <= gy < self.map_size:
                grid[gy, gx] = 100

        inflated = self._inflate(grid)
        self._publish(inflated, self._camera_pub, msg.header.stamp)
        self._publish_merged(msg.header.stamp)

    # ═══ Bresenham ray-trace ═══════════════════════════════════════════════════

    def _trace_ray(self, grid, x0, y0, x1, y1):
        """Mark free cells along ray; mark endpoint as obstacle (100)."""
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            in_bounds = 0 <= x0 < self.map_size and 0 <= y0 < self.map_size
            if x0 == x1 and y0 == y1:
                if in_bounds:
                    grid[y0, x0] = 100
                break
            if in_bounds:
                grid[y0, x0] = 0      # free cell
            e2 = 2 * err
            if e2 > -dy:
                err -= dy;  x0 += sx
            if e2 <  dx:
                err += dx;  y0 += sy

    # ═══ Inflation ════════════════════════════════════════════════════════════

    def _inflate(self, raw: np.ndarray) -> np.ndarray:
        """
        Return a cost array [0-100] where cells near obstacles have
        proportionally higher cost.  Uses scipy EDT when available;
        falls back to a vectorised numpy approach otherwise.
        """
        inflation_cells = self.inflation_radius / self.resolution

        if _HAVE_SCIPY:
            # Distance (in cells) of every cell from the nearest obstacle
            obstacle_mask = (raw == 100)
            # distance_transform_edt returns distance FROM background TO nearest obstacle
            dist = distance_transform_edt(~obstacle_mask)
            # Cells within inflation radius get a cost
            inflated = np.where(
                dist == 0, 100,
                np.where(dist <= inflation_cells,
                         (100 * (1.0 - dist / inflation_cells)).astype(int),
                         0)
            ).astype(np.int8)
        else:
            # Pure numpy fallback: brute-force on downsampled copy
            inflated = raw.copy().astype(np.int8)
            r = int(inflation_cells)
            ys, xs = np.where(raw == 100)
            for cy, cx in zip(ys, xs):
                y0, y1 = max(0, cy - r), min(self.map_size, cy + r + 1)
                x0, x1 = max(0, cx - r), min(self.map_size, cx + r + 1)
                dy = np.arange(y0, y1) - cy
                dx = np.arange(x0, x1) - cx
                DY, DX = np.meshgrid(dy, dx, indexing='ij')
                dist_sq = DY**2 + DX**2
                cost = (100 * (1.0 - np.sqrt(dist_sq) / inflation_cells)).astype(int)
                cost = np.clip(cost, 0, 100)
                region = inflated[y0:y1, x0:x1]
                inflated[y0:y1, x0:x1] = np.maximum(region,
                                                     cost.astype(np.int8))

        return inflated

    # ═══ Merge lidar + camera grids ═══════════════════════════════════════════

    def _publish_merged(self, stamp):
        """Take element-wise maximum of the two inflated grids and publish."""
        inflated_lidar  = self._inflate(self._lidar_raw)
        inflated_camera = self._inflate(self._camera_raw)
        merged = np.maximum(inflated_lidar, inflated_camera)
        self._publish(merged, self._merged_pub, stamp)

    # ═══ OccupancyGrid publisher ═══════════════════════════════════════════════

    def _publish(self, grid: np.ndarray, publisher, stamp):
        msg = OccupancyGrid()
        msg.header.stamp    = stamp
        msg.header.frame_id = 'base_link'    # local costmap anchored to robot
        msg.info.resolution = self.resolution
        msg.info.width      = self.map_size
        msg.info.height     = self.map_size
        msg.info.origin.position.x = -(self.center * self.resolution)
        msg.info.origin.position.y = -(self.center * self.resolution)
        msg.info.origin.position.z = 0.0
        msg.data = grid.flatten().tolist()
        publisher.publish(msg)


# ══════════════════════════════════════════════════════════════════════════════

def main(args=None):
    rclpy.init(args=args)
    node = MiniMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()