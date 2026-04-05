#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage

class GreenArrowScanner(Node):
    def __init__(self):
        super().__init__('green_arrow_scanner')

        # 是否处于扫描激活状态
        self.active = False
        # 箭头方向结果，'left' 或 'right' 或 None
        self.arrow_direction = None

        # 声明并获取相机话题
        camera_topic = self.declare_parameter(
            'camera_topic',
            '/image_rgb/compressed'  # 你可以改成实际使用的图像话题
        ).value

        # 订阅图像消息
        self.subscription = self.create_subscription(
            CompressedImage,
            camera_topic,
            self.image_callback,
            qos_profile_sensor_data
        )
        self.subscription  # 防止被垃圾回收

        # 声明并获取是否显示图像的参数（适用于可视化或调试）
        self.show_image = self.declare_parameter('show_image', F).value

        # CVBridge 用于转换 ROS 图像消息
        self.bridge = CvBridge()

        self.get_logger().info('Green Arrow Scanner node initialized on topic: %s' % camera_topic)

    def image_callback(self, msg):
        """
        订阅回调函数：从相机获取图像后，如果处于激活状态，执行箭头检测。
        """
        if not self.active:
            return

        try:
            # 转换 ROS 图像消息为 OpenCV 图像

            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f'CV Bridge error: {e}')
            return

        # 执行箭头检测
        self.detect_arrow(cv_image)

        # 如果需要显示图像窗口，可在这里添加显示逻辑
        if self.show_image:
            try:
                cv2.imshow("Green Arrow Detection", cv_image)
                cv2.waitKey(1)
            except Exception as e:
                self.get_logger().error(f'Error displaying image: {e}')

    def detect_arrow(self, frame):
        """
        直接基于灰度二值化，识别最大黑色箭头块，并判定左右方向
        """
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        gray = clahe.apply(gray)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)

        # OTSU二值化
        _, binary = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        white_ratio = np.sum(binary == 255) / binary.size
        # 自动反色
        if white_ratio > 0.8 or white_ratio < 0.2:
            binary = 255 - binary

        # 形态学降噪
        kernel = np.ones((5, 5), np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel, iterations=2)
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel, iterations=1)

        # 查找最大黑色块（箭头）
        inv_binary = 255 - binary
        contours, _ = cv2.findContours(inv_binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            self.get_logger().info("未检测到箭头块")
            self.arrow_direction = None
            return

        arrow_contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(arrow_contour)
        h, w = frame.shape[:2]
        if area < 0.01 * h * w:
            self.get_logger().info("检测到的箭头区域太小")
            self.arrow_direction = None
            return

        # 方向判定
        def get_arrow_direction(contour):
            leftmost = tuple(contour[contour[:, :, 0].argmin()][0])
            rightmost = tuple(contour[contour[:, :, 0].argmax()][0])
            def get_y_span(cnt, x_coord, tolerance=5):
                mask = np.abs(cnt[:, :, 0] - x_coord) < tolerance
                points = cnt[mask].squeeze()
                if len(points.shape) == 1:
                    return 0
                return np.max(points[:, 1]) - np.min(points[:, 1])
            span_left = get_y_span(contour, leftmost[0])
            span_right = get_y_span(contour, rightmost[0])
            if span_left < span_right:
                return 'left'
            elif span_right < span_left:
                return 'right'
            else:
                return 'unknown'

        direction = get_arrow_direction(arrow_contour)
        self.arrow_direction = direction

        if direction != 'unknown':
            self.get_logger().info(f"检测到箭头，方向：{direction}")
        else:
            self.get_logger().info("检测到箭头，但无法判断方向。")

        # 可选可视化
        if self.show_image:
            result = frame.copy()
            cv2.drawContours(result, [arrow_contour], -1, (0, 0, 255), 3)
            cv2.putText(result, f'Arrow: {direction}', (30, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 255, 0), 3)
            cv2.imshow("Green Arrow Detection", result)
            cv2.waitKey(1)

    def start_scanning(self):
        """
        开始扫描绿色箭头。
        """
        self.active = True
        self.get_logger().info("绿色箭头扫描已启动。")

    def stop_scanning(self):
        """
        停止扫描绿色箭头。
        """
        self.active = False
        self.get_logger().info("绿色箭头扫描已停止。")

    def get_arrow_direction(self):
        """
        获取检测到的箭头方向：'left' / 'right' / None
        """
        return self.arrow_direction


def main(args=None):
    rclpy.init(args=args)
    green_arrow_scanner = GreenArrowScanner()
    try:
        rclpy.spin(green_arrow_scanner)
    except KeyboardInterrupt:
        green_arrow_scanner.get_logger().info('KeyboardInterrupt received, shutting down Green Arrow Scanner.')
    except Exception as e:
        green_arrow_scanner.get_logger().error(f'Unexpected error: {e}')
    finally:
        green_arrow_scanner.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
