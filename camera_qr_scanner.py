#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge, CvBridgeError
import cv2
from pyzbar.pyzbar import decode
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

class QRCodeScanner(Node):
    def __init__(self):
        super().__init__('qr_code_scanner')
        self.qr_data = None
        self.active = False

        # 参数化相机话题
        camera_topic = self.declare_parameter('camera_topic', '/image_rgb/compressed').value
        self.subscription = self.create_subscription(
            CompressedImage,
            camera_topic,
            self.image_callback,
            qos_profile=qos_profile_sensor_data
        )
        self.bridge = CvBridge()
        self.get_logger().info(f'QR Code scanner node initialized on topic: {camera_topic}')
        self.qr_publisher = self.create_publisher(Image, 'qr', 10)
        # 是否显示图像
        self.show_image = self.declare_parameter('show_image', True).value

    def image_callback(self, msg):
        if not self.active:
            return
        try:
            # 读取压缩图像
            cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f'CV Bridge error: {e}')
            return

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
        enhanced = clahe.apply(gray)

        # 多种预处理尝试
        decoded_objects = decode(enhanced)
        if not decoded_objects:
            self.get_logger().info("No QR code found with CLAHE, trying raw gray image.")
            decoded_objects = decode(gray)
        if not decoded_objects:
            self.get_logger().info("No QR code found in gray image, trying adaptive thresholding.")
            binary = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, 
                                           cv2.THRESH_BINARY, 11, 2)
            decoded_objects = decode(binary)
        if not decoded_objects:
            self.get_logger().info("No QR code found with adaptive thresholding, trying Gaussian blur.")
            blurred = cv2.GaussianBlur(gray, (3, 3), 0)
            decoded_objects = decode(blurred)

        self.get_logger().info(f"Total decoded objects: {len(decoded_objects)}")
        # try:
        #     gray = self.bridge.cv2_to_imgmsg(gray, encoding='mono8')
        #     # vis_msg.header = msg.header # Or use current time
        #     gray.header.stamp = self.get_clock().now().to_msg()
        #     self.qr_publisher.publish(gray)
        # except CvBridgeError as e:
        #     self.get_logger().error(f'发布可视化图像时 CV Bridge 错误: {e}')
        if decoded_objects:
            for obj in decoded_objects:
                try:
                    qr_data = obj.data.decode('utf-8')
                    self.qr_data = qr_data
                    self.get_logger().info(f'QR Code detected: {qr_data}')
                except Exception as e:
                    self.get_logger().error(f'Error decoding QR data: {e}')

    def GetQRData(self):
        return self.qr_data

    def stop_scanning(self):
        self.active = False
        self.get_logger().info("QR码扫描已停止")  

    def start_scanning(self):
        self.active = True
        self.get_logger().info("QR码扫描已启动")  

def main(args=None):
    rclpy.init(args=args)
    qr_scanner = QRCodeScanner()
    try:
        rclpy.spin(qr_scanner)
    except KeyboardInterrupt:
        qr_scanner.get_logger().info('KeyboardInterrupt received, shutting down QR Code scanner.')
    except Exception as e:
        qr_scanner.get_logger().error(f'Unexpected error: {e}')
    finally:
        qr_scanner.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
