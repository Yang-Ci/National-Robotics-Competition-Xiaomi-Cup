#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import numpy as np
import cv2
from cv_bridge import CvBridge
from sklearn.cluster import DBSCAN

from sensor_msgs.msg import Image, CameraInfo, PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from std_msgs.msg import Header, Float32

class DepthToPointCloud(Node):
    def __init__(self):
        super().__init__('depth_to_pointcloud_node')
        self.bridge = CvBridge()
        self.camera_info_received = False

        # 聚类参数
        self.clustering_eps = 4  # DBSCAN聚类距离阈值 (meters)
        self.clustering_min_samples = 20  # 最小样本数
        self.min_cluster_size = 20  # 最小聚类点数

        self.create_subscription(Image, '/camera/depth/image_rect_raw', self.depth_callback, 10)
        self.create_subscription(CameraInfo, '/camera/depth/camera_info', self.camera_info_callback, 10)
        
        # 发布器
        self.pc_pub = self.create_publisher(PointCloud2, '/camera/depth/points', 10)
        self.closest_distance_pub = self.create_publisher(Float32, '/closest_object_distance', 10)
        self._min_distance = 100.0

    def camera_info_callback(self, msg):
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]
        self.frame_id = msg.header.frame_id
        self.camera_info_received = True

    def perform_clustering(self, points):
        """
        对点云进行DBSCAN聚类
        """
        if len(points) < self.clustering_min_samples:
            return [], []
        
        # 使用DBSCAN进行聚类
        clustering = DBSCAN(eps=self.clustering_eps, min_samples=self.clustering_min_samples)
        cluster_labels = clustering.fit_predict(points)
        
        # 获取有效聚类（排除噪声点，标签为-1）
        unique_labels = set(cluster_labels)
        valid_clusters = []
        cluster_centers = []
        
        for label in unique_labels:
            if label == -1:  # 跳过噪声点
                continue
            
            cluster_mask = cluster_labels == label
            cluster_points = points[cluster_mask]
            
            # 只保留足够大的聚类
            if len(cluster_points) >= self.min_cluster_size:
                valid_clusters.append(cluster_points)
                # 计算聚类中心
                cluster_center = np.mean(cluster_points, axis=0)
                cluster_centers.append(cluster_center)
        
        return valid_clusters, cluster_centers

    def calculate_closest_distance(self, cluster_centers):
        """
        计算到最近聚类中心的距离
        """
        if len(cluster_centers) == 0:
            return float('inf')
        
        # 相机位置为原点(0,0,0)，计算到各个聚类中心的欧几里得距离
        distances = []
        for center in cluster_centers:
            distance = np.sqrt(center[0]**2 + center[1]**2 + center[2]**2)
            distances.append(distance)
        
        return min(distances)
    def get_min_distance(self):
        return self._min_distance
    def depth_callback(self, msg):
        if not self.camera_info_received:
            return

        try:
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f"CVBridge error: {e}")
            return

        if depth_image.dtype != np.float32:
            depth_image = depth_image.astype(np.float32)
            depth_image /= 1000.0  # from mm to meters if needed

        height, width = depth_image.shape
        u, v = np.meshgrid(np.arange(width), np.arange(height))
        z = depth_image
        x = (u - self.cx) * z / self.fx
        y = -(v - self.cy) * z / self.fy

        # 有效点过滤
        valid = np.isfinite(z) & (z > 0.5) & (z < 3)
        valid = valid & (y > 0.2)

        x, y, z = x[valid], y[valid], z[valid]
        points = np.stack([-x, -z, y], axis=-1)

        # 点云采样
        N = 100
        if len(points) > 0:
            points = points[::N]

        # 执行聚类
        clusters, cluster_centers = self.perform_clustering(points)
        
        # 计算最近物体距离
        closest_distance = self.calculate_closest_distance(cluster_centers)
        
        # 发布最近物体距离
        distance_msg = Float32()
        distance_msg.data = closest_distance if closest_distance != float('inf') else -1.0
        self.closest_distance_pub.publish(distance_msg)
        self._min_distance = closest_distance
        # 记录聚类信息
        if len(clusters) > 0:
            self.get_logger().info(f"检测到 {len(clusters)} 个聚类物体，最近距离: {closest_distance:.2f}m")
        else:
            self.get_logger().info("未检测到聚类物体")

        # 发布点云
        if len(points) > 0:
            header = Header()
            header.stamp = msg.header.stamp
            header.frame_id = self.frame_id
            pc_msg = pc2.create_cloud_xyz32(header, points)
            self.pc_pub.publish(pc_msg)

def main(args=None):
    rclpy.init(args=args)
    node = DepthToPointCloud()
    
    # 打印参数信息
    print("=== 聚类参数 ===")
    print(f"DBSCAN eps (聚类距离阈值): {node.clustering_eps}m")
    print(f"DBSCAN min_samples (最小样本数): {node.clustering_min_samples}")
    print(f"最小聚类大小: {node.min_cluster_size} 个点")
    print("================")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()