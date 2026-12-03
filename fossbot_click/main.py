import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .utils import image_to_bgr

WINDOW = 'fossbot'
FONT = cv2.FONT_HERSHEY_SIMPLEX


class ClickControlNode(Node):
    def __init__(self):
        super().__init__('click_control_node')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('linear_speed', 0.2)    # m/s
        self.declare_parameter('move_duration', 1.0)   # s

        self.image_topic = self.get_parameter('image_topic').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.speed = float(self.get_parameter('linear_speed').value)
        self.duration = float(self.get_parameter('move_duration').value)
        self.create_subscription(Image, self.image_topic, self.on_image,qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        self.frame = None
        self.last_click = None
        self.moving = False
        self.move_until = 0.0
        self.cmd = Twist()

        cv2.namedWindow(WINDOW)
        cv2.setMouseCallback(WINDOW, self.on_mouse)
        self.create_timer(1.0 / 30.0, self.on_timer)

    def on_image(self, msg):
        frame = image_to_bgr(msg)
        self.frame = frame

    # ---------- sterowanie ----------
    def on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_RBUTTONDOWN:
            self.stop()
            return
        if event != cv2.EVENT_LBUTTONDOWN or self.frame is None:
            return
        self.last_click = (x, y)
        center_y = self.frame.shape[0] / 2.0

        if y < center_y:
            self.start_move(+self.speed)
        elif y > center_y:
            self.start_move(-self.speed)
        else:
            self.stop()

    def start_move(self, linear_x):
        self.cmd = Twist()
        self.cmd.linear.x = linear_x
        self.move_until = time.monotonic() + self.duration
        self.moving = True
        self.pub.publish(self.cmd)

    def stop(self):
        self.moving = False
        self.pub.publish(Twist())   # jawne zero - robot sam sie nie zatrzyma

    def on_timer(self):
        if self.moving:
            if time.monotonic() >= self.move_until:
                self.stop()
            else:
                self.pub.publish(self.cmd)   # cykliczna publikacja podczas ruchu
        self.draw()
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('s'), ord(' ')):
            self.stop()
        elif key in (ord('q'), 27):
            self.stop()
            rclpy.shutdown()

    # ---------- GUI ----------
    def draw(self):
        if self.frame is None:
            canvas = np.zeros((480, 640, 3), np.uint8)
            cv2.putText(canvas, f'...',(20, 240), FONT, 0.6, (255, 255, 255), 1)
        else:
            canvas = self.frame.copy()
        h, w = canvas.shape[:2]
        cy = h // 2
        cv2.line(canvas, (0, cy), (w, cy), (0, 255, 255), 2)
        cv2.putText(canvas, 'DO PRZODU', (10, 25), FONT, 0.7, (0, 255, 0), 2)
        cv2.putText(canvas, 'DO TYLU', (10, h - 12), FONT, 0.7, (0, 165, 255), 2)
        color = (0, 255, 0) if self.moving else (0, 0, 255)
        cv2.imshow(WINDOW, canvas)


def main(args=None):
    rclpy.init(args=args)
    node = ClickControlNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
