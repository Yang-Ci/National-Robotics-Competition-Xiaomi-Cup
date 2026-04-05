#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
import cv2
import numpy as np
import pytesseract

class OCRNode(Node):
    def __init__(self):
        super().__init__('ocr_node')
        self.subscription = self.create_subscription(
            CompressedImage,
            '/image_rgb/compressed',
            self.listener_callback,
            10)
        self.get_logger().info("OCR Node started, listening to /camera/compressed")
        self.ocr_data = None


    def listener_callback(self, msg):
        # 解码ROS CompressedImage为OpenCV图像
        np_arr = np.frombuffer(msg.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        if frame is None:
            self.get_logger().warn("Empty frame received")
            return

        # 转灰度
        
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.equalizeHist(gray)
        # 二值化，确保黑白分明
        _, thresh = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,cv2.THRESH_BINARY,11,2)
        kernel = np.ones((3,3),np.uint8)
        thresh = cv2.morphologyEx(thresh,cv2.MORPH_OPEN,kernel)
        # OCR 识别配置
        config = "--psm 7 -c tessedit_char_whitelist=B12-"
        text = pytesseract.image_to_string(thresh, config=config).strip()
        self.ocr_data = text
        # 只输出需要的内容
        if text in ["B-1", "B-2"]:
            
            self.get_logger().info(f"识别结果: {text}")
        else:
            self.get_logger().info(f"未识别或错误: '{text}'")
    def get_data(self):
        return self.ocr_data
    
def main(args=None):
    rclpy.init(args=args)
    node = OCRNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()