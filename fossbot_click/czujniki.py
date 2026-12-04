import time
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

WINDOW = 'fossbot czujniki'
FONT = cv2.FONT_HERSHEY_SIMPLEX
WIDTH, HEIGHT = 800, 640


class Series:
    def __init__(self, name, color, horizon):
        self.name, self.color, self.horizon = name, color, horizon
        self.data = deque()

    def add(self, value):
        self.data.append((time.monotonic(), float(value)))

    def points(self, now):
        while len(self.data) > 1 and now - self.data[1][0] > self.horizon:
            self.data.popleft()
        pts = list(self.data)
        if pts:
            pts.append((now, pts[-1][1]))
        return pts


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('window_seconds', 15.0)

        self.horizon = float(self.get_parameter('window_seconds').value)
        self.odom_lin = Series('odom predkosc [m/s]', (0, 255, 0), self.horizon)
        self.lidar_min = Series('lidar min dystans [m]', (255, 200, 0), self.horizon)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 lambda m: self.odom_lin.add(m.twist.twist.linear.x),
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.draw)    # 20 Hz

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float32)
        valid = r[np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)]
        self.lidar_min.add(valid.min() if valid.size else msg.range_max)

    def panel(self, canvas, rect, title, series, now, min_span):
        x0, y0, x1, y1 = rect
        cv2.rectangle(canvas, (x0, y0), (x1, y1), (90, 90, 90), 1)
        cv2.putText(canvas, title, (x0 + 8, y0 + 20), FONT, 0.55, (255, 255, 255), 1)

        pts_all = [s.points(now) for s in series]
        values = [v for pts in pts_all for _, v in pts]
        lo, hi = (min(values), max(values)) if values else (0.0, 1.0)
        mid = (lo + hi) / 2.0
        span = max(hi - lo, min_span) * 1.2
        lo, hi = mid - span / 2.0, mid + span / 2.0

        def px(t):
            return int(max(x0, x1 - (now - t) / self.horizon * (x1 - x0)))

        def py(v):
            return int(y1 - (v - lo) / (hi - lo) * (y1 - y0))

        if lo < 0.0 < hi:
            cv2.line(canvas, (x0, py(0.0)), (x1, py(0.0)), (70, 70, 70), 1)
        cv2.putText(canvas, f'{hi:.2f}', (4, y0 + 12), FONT, 0.4, (180, 180, 180), 1)
        cv2.putText(canvas, f'{lo:.2f}', (4, y1), FONT, 0.4, (180, 180, 180), 1)

        for i, (s, pts) in enumerate(zip(series, pts_all)):
            if len(pts) >= 2:
                arr = np.array([[px(t), py(v)] for t, v in pts], np.int32).reshape(-1, 1, 2)
                cv2.polylines(canvas, [arr], False, s.color, 2)
            last = pts[-1][1] if pts else float('nan')
            cv2.putText(canvas, f'{s.name}: {last:.2f}', (x0 + 8, y0 + 42 + 18 * i),
                        FONT, 0.5, s.color, 1)

    def draw(self):
        canvas = np.full((HEIGHT, WIDTH, 3), 30, np.uint8)
        now = time.monotonic()
        self.panel(canvas, (60, 20, WIDTH - 20, 300), 'Predkosc [m/s]',
                   [self.odom_lin], now, 0.5)
        self.panel(canvas, (60, 340, WIDTH - 20, 620), 'Najblizsza przeszkoda (LIDAR) [m]',
                   [self.lidar_min], now, 1.0)
        cv2.imshow(WINDOW, canvas)
        if (cv2.waitKey(1) & 0xFF) in (ord('q'), 27):
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
