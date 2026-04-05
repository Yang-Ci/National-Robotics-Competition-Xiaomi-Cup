#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
import threading
import math
import collections  # For deque
from sensor_msgs.msg import CompressedImage

# --- Constants ---
WHITE_PIXEL = 255
BLACK_PIXEL = 0
# Neighbor search patterns (like C code) - ((dx, dy), ...)
# seeds_l: Clockwise starting North - For tracing left boundary (staying on outer black pixel)
SEEDS_L = ((0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1))
# seeds_r: Counter-Clockwise starting North - For tracing right boundary (staying on outer black pixel)
SEEDS_R = ((0, -1), (-1, -1), (-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1))

class DualBoundaryFollower(Node):
    def __init__(self):
        super().__init__('dual_boundary_follower')  # New node name
        self.active = False  # Default active, can be changed by service etc.
        self.steering_value = 0.0
        self.lateral_value = 0.0

        self.steering = False
        self.hough = False

        self.last_valid_center_line = None
        self.last_valid_track_width = 80  # 设置一个默认的赛道宽度
        self.last_valid_lateral_value = 0.0
        self.last_valid_steering_value = 0.0
        self.closest_horizontal_line_distance = -1

        self.left_none = 0.0

        self.steering_lock = threading.Lock()
        self.lateral_lock = threading.Lock()
        self.K = np.array([[400.0,   0.0, 400.0],  # fx, 0, cx
                   [  0.0, 300.0, 300.0],  # 0, fy, cy  
                   [  0.0,   0.0,   1.0]])  # 0, 0, 1
        self.cam_pitch  = 0.5   # 弧度
        self.cam_height = 0.125   # 米
        # Topics and parameters
        camera_topic = self.declare_parameter('camera_topic', '/image_rgb').value
        self.subscription = self.create_subscription(
            CompressedImage,
            '/image_rgb/compressed',
            self.image_callback,
            qos_profile_sensor_data)
        self.bridge = CvBridge()
        self.get_logger().info(f'节点已初始化，监听: {camera_topic}')

        # ROI parameters
        self.roi_height_ratio = self.declare_parameter('roi_height_ratio', 0.6).value  # Maybe increase slightly
        self.roi_width_ratio = self.declare_parameter('roi_width_ratio', 0.9).value   # Keep same
        self.roi_offset_ratio = self.declare_parameter('roi_offset_ratio', 0.05).value # Keep same
        # Control gains
        self.turning_gain = self.declare_parameter('turning_gain', 1.0).value
        self.lateral_gain = self.declare_parameter('lateral_gain', 0.8).value
        self.control_lookahead_rows = self.declare_parameter('control_lookahead_rows', 15).value  # Reduce from 22
        # Boundary Tracing Parameters
        self.max_trace_steps = self.declare_parameter('max_trace_steps', 300).value  # Max steps for boundary tracing
        self.stuck_threshold = self.declare_parameter('stuck_threshold', 3).value  # Iterations before declaring stuck
        self.collision_distance = self.declare_parameter('collision_distance', 10).value  # Min distance between L/R points

        # Publisher for visualization
        self.visualization_publisher = self.create_publisher(Image, 'boundary_follower_visualization', 10)
    def image_callback(self, msg: Image):
        if not (self.active or self.hough):
            return
        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f'CV Bridge错误: {e}')
            return
        h, w = frame.shape[:2]
        
        # --- 1. Define and Extract ROI ---
        rh = h
        ry = 0
        rw = w
        rx = 0
        roi = frame[ry:ry+rh, rx:rx+rw]

        start_l, start_r, points_l, points_r, l_border, r_border, center_line = None,None,[],[],[],[],[]

        if roi.size == 0:
            self.get_logger().warn('ROI 区域为空！')
            return

        # --- 2. Image Preprocessing within ROI ---
        hsv_img = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        # Simple Otsu thresholding, assuming white track on black background

        lower_yellow = (10, 40, 120)
        upper_yellow = (40, 255, 255)

        yellow_mask = cv2.inRange(hsv_img, lower_yellow, upper_yellow)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        yellow_mask = cv2.morphologyEx(yellow_mask, cv2.MORPH_OPEN, kernel)
        binary_roi = cv2.morphologyEx(yellow_mask, cv2.MORPH_CLOSE, kernel)
        
        horizontal_lines = []
        if(self.hough):
        # --- 3. Apply Hough Transform to detect horizontal lines ---
            edges = cv2.Canny(binary_roi, 50, 150, apertureSize=3)
            lines = cv2.HoughLinesP(
                edges, 
                rho=1, 
                theta=np.pi/180, 
                threshold=20,  # Minimum number of votes
                minLineLength=40,  # Minimum line length
                maxLineGap=8  # Maximum allowed gap between line segments
            )
            
            # Filter for horizontal lines (small angle with horizontal axis)
            
            if lines is not None:
                max_y = float('-inf')
                closest_line = None
                for line in lines:
                    x1, y1, x2, y2 = line[0]
                    if x2 != x1:  # 避免除以 0
                        angle = abs(np.arctan((y2 - y1) / (x2 - x1)) * 180 / np.pi)
                        if angle < 20:  # 判断是否为水平线
                            avg_y = (y1 + y2) / 2.0
                            if avg_y > max_y:
                                max_y = avg_y
                                closest_line = line[0]

                if closest_line is not None:
                    horizontal_lines.append(closest_line)
                    y1, y2 = closest_line[1], closest_line[3]
                    v_mean = (y1 + y2) / 2.0

                    fx = self.K[0, 0]
                    fy = self.K[1, 1]
                    cx = self.K[0, 2]
                    cy = self.K[1, 2]

                    θ = self.cam_pitch
                    h = self.cam_height

                    # 距离计算公式（考虑俯仰角修正）
                    Z = (h * math.cos(θ)) / (math.sin(θ) + ((v_mean - cy) / fy) * math.cos(θ))
                    if(Z > 0):
                        self.closest_horizontal_line_distance = Z
                    # self.get_logger().info(
                    #     f"最近水平线像素行 {v_mean:.1f}, 相机高度 {h:.3f} m, 俯仰角 {θ:.2f} rad → 估计距离 {Z:.2f} m"
                    # )

        if(self.active or self.hough):
        # --- 3. Find Start Points ---
            start_l, start_r = self.find_start_points(binary_roi)

            points_l = []
            points_r = []
            l_border = np.full(rh, -1, dtype=int)  # Initialize borders with invalid value
            r_border = np.full(rh, -1, dtype=int)
            center_line = np.full(rh, -1, dtype=int)
            processing_ok = False


            est_track_width = int(rw * 0.3)  # 默认赛道宽度估计为ROI宽度的40%

            if start_l or start_r:  # 只要有一条边界就继续处理
                # --- 4. Trace Boundaries ---
                # 如果某个起始点不存在，传入None或默认位置
                actual_start_l = start_l if start_l else None
                actual_start_r = start_r if start_r else None
                
                self.left_none = start_l if start_l else None

                points_l, points_r, trace_status = self.trace_boundaries(binary_roi, actual_start_l, actual_start_r)
                
                if points_l or points_r:  # 只要有一条边界的点就处理
                    l_border, r_border = self.extract_borders(points_l, points_r, rh)
                    
                    # --- 6. Calculate Center Line ---
                    # 首先，处理两条边界都可用的情况
                    valid_indices = (l_border != -1) & (r_border != -1)
                    if np.any(valid_indices):
                        center_line[valid_indices] = (l_border[valid_indices] + r_border[valid_indices]) // 2
                        # 计算平均赛道宽度，用于只有一条边界时
                        track_widths = r_border[valid_indices] - l_border[valid_indices]
                        if len(track_widths) > 0:
                            est_track_width = int(np.mean(track_widths))
                        processing_ok = True
                    
                    # 处理只有一条边界可用的情况
                    left_only = (l_border != -1) & (r_border == -1)
                    right_only = (l_border == -1) & (r_border != -1)
                    
                    # 从左边界计算中心线
                    if np.any(left_only):
                        center_line[left_only] = l_border[left_only] + est_track_width // 2
                        processing_ok = True
                        self.get_logger().debug("仅从左边界计算中心线")
                    
                    # 从右边界计算中心线
                    if np.any(right_only):
                        center_line[right_only] = r_border[right_only] - est_track_width // 2
                        processing_ok = True
                        self.get_logger().debug("仅从右边界计算中心线")
                    
                    if not processing_ok:
                        self.get_logger().warn("无法从可用边界计算中心线")
                else:
                    self.get_logger().warn(f"边界追踪失败或点数不足：L={len(points_l)}, R={len(points_r)}")
            else:
                self.get_logger().warn("未能找到任何有效的起始点")

            # --- 7. Calculate Control Values ---
            steering = 0.0
            lateral = 0.0
            if processing_ok:
                # 查找中心线上的有效索引
                valid_center_indices = np.where(center_line != -1)[0]
                
                if len(valid_center_indices) > 0:
                    # 使用最低的有效中心点进行横向控制
                    lowest_valid_y = max(valid_center_indices)
                    lookahead_y = lowest_valid_y - min(self.control_lookahead_rows, lowest_valid_y)
                    
                    if center_line[lowest_valid_y] != -1:
                        roi_center_x = rw / 2.0
                        lateral_error = (center_line[lowest_valid_y] - roi_center_x) / roi_center_x
                        lateral = lateral_error * self.lateral_gain

                        # 尝试找到更上方的有效点用于转向计算
                        steer_ref_indices = valid_center_indices[valid_center_indices < lookahead_y]
                        if len(steer_ref_indices) > 0:
                            steer_ref_y = max(steer_ref_indices)  # 使用lookahead以下的最高有效点
                            delta_x = center_line[steer_ref_y] - center_line[lowest_valid_y]
                            delta_y = lowest_valid_y - steer_ref_y  # 应该为正
                            if delta_y > 0:
                                angle = math.atan2(delta_x, delta_y)  # 相对于垂直的角度
                                steering = angle * self.turning_gain
                            else:
                                # 如果点在同一行，回退到使用横向误差进行转向
                                steering = lateral_error * self.turning_gain * 0.5
                        else:
                            # 如果没有用于转向的有效点，使用横向误差
                            steering = lateral_error * self.turning_gain * 0.5
                        
                        # 限制控制值范围
                        steering = np.clip(steering, -1.0, 1.0)
                        lateral = np.clip(lateral, -1.0, 1.0)
                        self.last_valid_center_line = center_line
                        self.last_valid_lateral_value = lateral
                        self.last_valid_steering_value = steering
                        
                        with self.steering_lock:
                            self.steering_value = steering
                        with self.lateral_lock:
                            self.lateral_value = lateral
                    else:
                        self.get_logger().warn(f"在查找行 {lowest_valid_y} 处中心线无效")
                else:
                    self.get_logger().warn("中心线上没有有效点，无法计算控制值")
            else:
                with self.steering_lock:
                    self.steering_value = self.last_valid_steering_value
                with self.lateral_lock:
                    self.lateral_value = self.last_valid_lateral_value
                # 安全地更新共享变量


        # --- 8. Publish Visualization ---
        if(self.hough or self.active):
            self.publish_visualization(frame, binary_roi, rx, ry, rw, rh, start_l, start_r, 
                                points_l, points_r, l_border, r_border, center_line, 
                                horizontal_lines)
        


    # def find_start_points(self, binary_roi):
    #     h, w = binary_roi.shape
    #     # 在底部几行上做水平投影
    #     strip_h = 10
    #     bottom = binary_roi[h-strip_h:h, :]
    #     proj = np.sum(bottom == WHITE_PIXEL, axis=0)
    #     mask = (proj > 0).astype(np.uint8)

    #     # 找出所有连续的"白带"区间
    #     segments = []
    #     start = None
    #     for x, v in enumerate(mask):
    #         if v and start is None:
    #             start = x
    #         elif not v and start is not None:
    #             segments.append((start, x-1))
    #             start = None
    #     if start is not None:
    #         segments.append((start, w-1))

    #     if not segments:
    #         return None, None

    #     # 按宽度排序，取前两个最宽的
    #     segments.sort(key=lambda s: s[1] - s[0], reverse=True)
    #     # 如果只有一个白带，就当成单条线左右两边
    #     if len(segments) == 1:
    #         left_seg = right_seg = segments[0]
    #     else:
    #         left_seg, right_seg = segments[0], segments[1]
    #         # 保持左的在左侧
    #         if left_seg[0] > right_seg[0]:
    #             left_seg, right_seg = right_seg, left_seg

    #     # 在同一行 y0 上取边界
    #     # 把 y0 定在你想要的行，比如底部 strip_h 行起点的上边界
    #     y0 = h - strip_h

    #     start_l = (max(0, left_seg[1] + 1), y0)
    #     # —— 调试打印这一行一定是黑（0）
    #     print(f"DEBUG in find_start_points: binary_roi[{y0},{start_l[0]}] =", binary_roi[y0, start_l[0]])
    #     start_r = (min(w-1, right_seg[0] - 1), y0)
    #     print(f"DEBUG in find_start_points: binary_roi[{y0},{start_r[0]}] =", binary_roi[y0, start_r[0]])

    #     # 验证最小间距
    #     min_line_spacing = 10  # 你根据实际摄像头和车宽调整
    #     if start_r[0] - start_l[0] < min_line_spacing:
    #         return None, None

    #     return start_l, start_r
    def find_start_points(self, binary_roi):
        if(self.steering):
            strip_h = 8
        else:
            strip_h = 150
        h, w = binary_roi.shape 
        start_row = h - strip_h 
        # Search on the second last row 
        center_x = w // 2 
        start_l, start_r = None, None 

        for x in range(center_x, 0, -1):
            if binary_roi[start_row, x] == WHITE_PIXEL and binary_roi[start_row, x + 1] == BLACK_PIXEL:
                start_l = (x, start_row)
                # print(f"Left point at {start_l}: color value = {binary_roi[start_row, x]}")
                break
        
        # Search Right: From center to right, find first BLACK pixel after WHITE
        for x in range(center_x, w - 1):
            if binary_roi[start_row, x] == BLACK_PIXEL and binary_roi[start_row, x + 1] == WHITE_PIXEL:
                start_r = (x + 1, start_row)
                # print(f"Right point at {start_r}: color value = {binary_roi[start_row, x+1]}")
                break
        
        if start_l and start_r and (start_r[0] - start_l[0]) < 3:
            print("Points too close together, returning None")
            return None, None

        return start_l, start_r
    def trace_boundaries(self, binary_roi, start_l, start_r):
        """Traces left and right boundaries upwards using 8-neighbor logic, with improved robustness.
        支持单边界追踪: start_l 或 start_r 可以是 None"""
        h, w = binary_roi.shape
        points_l = collections.deque(maxlen=self.max_trace_steps * 2)
        points_r = collections.deque(maxlen=self.max_trace_steps * 2)
        all_points_l = []
        all_points_r = []

        # 确定哪些边界需要追踪
        trace_left = start_l is not None
        trace_right = start_r is not None
        
        current_l = list(start_l) if trace_left else None
        current_r = list(start_r) if trace_right else None
        stuck_l_count = 0
        stuck_r_count = 0
        prev_l = None
        prev_r = None

        for step in range(self.max_trace_steps):
            # 添加当前点到轨迹中
            if trace_left:
                points_l.append(tuple(current_l))
                all_points_l.append(tuple(current_l))
            
            if trace_right:
                points_r.append(tuple(current_r))
                all_points_r.append(tuple(current_r))

            # --- 检查是否到达图像顶部 ---
            top_reached = (trace_left and current_l[1] <= 5) or (trace_right and current_r[1] <= 5)
            if top_reached:  # 接近顶部5像素内就停止
                return all_points_l, all_points_r, "Top Reached"

            # --- 检查左右边界是否太近（可能是赛道尽头）---
            if trace_left and trace_right and abs(current_l[0] - current_r[0]) < self.collision_distance:
                return all_points_l, all_points_r, "Boundaries Too Close"

            # --- Find Next Point for Left Boundary ---
            if trace_left:
                next_l = None
                candidates_l = []
                # 计算起始搜索方向
                if step == 0:
                    start_idx_l = SEEDS_L.index((-1, 0))
                elif len(all_points_l) > 1:
                    dx0 = all_points_l[-1][0] - all_points_l[-2][0]
                    dy0 = all_points_l[-1][1] - all_points_l[-2][1]
                    # 尝试在SEEDS_L中找到匹配的方向，如果找不到就用默认值
                    try:
                        start_idx_l = SEEDS_L.index((dx0, dy0))
                    except ValueError:
                        # 找最接近的方向
                        start_idx_l = 0
                        min_dist = float('inf')
                        for i, (sx, sy) in enumerate(SEEDS_L):
                            dist = (sx-dx0)**2 + (sy-dy0)**2
                            if dist < min_dist:
                                min_dist = dist
                                start_idx_l = i
                else:
                    start_idx_l = 0

                # 遍历 8 邻域
                for i in range(8):
                    idx = (start_idx_l + i) % 8
                    dx, dy = SEEDS_L[idx]
                    nx, ny = current_l[0] + dx, current_l[1] + dy

                    next_idx = (idx + 1) % 8
                    dx_next, dy_next = SEEDS_L[next_idx]
                    nx_next, ny_next = current_l[0] + dx_next, current_l[1] + dy_next

                    # 越界检查
                    if not (0 <= nx < w and 0 <= ny < h and 0 <= nx_next < w and 0 <= ny_next < h):
                        continue

                    # 取出像素值
                    pix_cur = binary_roi[ny, nx]
                    pix_next = binary_roi[ny_next, nx_next]

                    # 边界条件：黑→白
                    if pix_cur == WHITE_PIXEL and pix_next == BLACK_PIXEL:
                        candidates_l.append((nx, ny))

                # 选最靠上的那个
                if candidates_l:
                    candidates_l.sort(key=lambda p: p[1])
                    next_l = list(candidates_l[0])
                    stuck_l_count = 0  # 重置卡住计数
                else:
                    # 增加卡住计数
                    stuck_l_count += 1
                    # 尝试恢复策略1：扩大搜索范围
                    if stuck_l_count <= self.stuck_threshold:
                        # 在更大范围内搜索
                        for dy in range(-3, 0):  # 向上搜索
                            for dx in range(-3, 4):  # 左右各3像素
                                nx, ny = current_l[0] + dx, current_l[1] + dy
                                if not (0 <= nx < w and 0 <= ny < h):
                                    continue
                                # 检查是否是边界点
                                is_boundary = False
                                for i in range(8):
                                    check_x = nx + SEEDS_L[i][0]
                                    check_y = ny + SEEDS_L[i][1]
                                    if 0 <= check_x < w and 0 <= check_y < h:
                                        if binary_roi[check_y, check_x] == WHITE_PIXEL:
                                            is_boundary = True
                                            break
                                if is_boundary and binary_roi[ny, nx] == BLACK_PIXEL:
                                    candidates_l.append((nx, ny))
                        if candidates_l:
                            candidates_l.sort(key=lambda p: p[1])  # 优先选择更靠上的点
                            next_l = list(candidates_l[0])
                            # self.get_logger().info(f"[RECOVERY] Left boundary recovered at step {step}")
                        else:
                            # 尝试恢复策略2：使用外推
                            if len(all_points_l) >= 3:
                                # 使用最后三个点进行简单线性外推
                                p1 = all_points_l[-3]
                                p2 = all_points_l[-2]
                                p3 = all_points_l[-1]
                                # 计算平均移动向量
                                dx1 = p2[0] - p1[0]
                                dy1 = p2[1] - p1[1]
                                dx2 = p3[0] - p2[0]
                                dy2 = p3[1] - p2[1]
                                avg_dx = (dx1 + dx2) / 2
                                avg_dy = (dy1 + dy2) / 2
                                # 预测下一个点
                                pred_x = int(p3[0] + avg_dx)
                                pred_y = int(p3[1] + avg_dy)
                                # 确保在图像内
                                pred_x = max(0, min(w-1, pred_x))
                                pred_y = max(0, min(h-1, pred_y))
                                next_l = [pred_x, pred_y]
                                # self.get_logger().info(f"[RECOVERY] Left boundary extrapolated at step {step}")
                    # 如果恢复失败且超过阈值，则停止跟踪
                    if next_l is None:
                        if stuck_l_count > self.stuck_threshold:
                            self.get_logger().warn(f"[DEBUG] Left Lost at step={step}")
                            trace_left = False  # 停止左边界追踪
                            if not trace_right:  # 如果右边界也丢失了，则结束
                                return all_points_l, all_points_r, "Both Lost"
                        else:
                            # 如果还在阈值内但没有恢复成功，就保持当前位置
                            next_l = current_l
                            self.get_logger().warn(f"[DEBUG] Left Stuck at step={step}, keeping current position")

            # --- 右边界跟踪代码（类似左边界，加入相同的恢复逻辑）---
            if trace_right:
                next_r = None
                candidates_r = []
                if step == 0:
                    start_idx_r = SEEDS_R.index((1, 0))
                elif len(all_points_r) > 1:
                    dx0 = all_points_r[-1][0] - all_points_r[-2][0]
                    dy0 = all_points_r[-1][1] - all_points_r[-2][1]
                    try:
                        start_idx_r = SEEDS_R.index((dx0, dy0))
                    except ValueError:
                        # 找最接近的方向
                        start_idx_r = 0
                        min_dist = float('inf')
                        for i, (sx, sy) in enumerate(SEEDS_R):
                            dist = (sx-dx0)**2 + (sy-dy0)**2
                            if dist < min_dist:
                                min_dist = dist
                                start_idx_r = i
                else:
                    start_idx_r = 0

                for i in range(8):
                    idx = (start_idx_r + i) % 8
                    dx, dy = SEEDS_R[idx]
                    nx, ny = current_r[0] + dx, current_r[1] + dy

                    next_idx = (idx + 1) % 8
                    dx_next, dy_next = SEEDS_R[next_idx]
                    nx_next, ny_next = current_r[0] + dx_next, current_r[1] + dy_next

                    if not (0 <= nx < w and 0 <= ny < h and 0 <= nx_next < w and 0 <= ny_next < h):
                        continue

                    pix_cur = binary_roi[ny, nx]
                    pix_next = binary_roi[ny_next, nx_next]

                    # 边界条件：白→黑（取黑点）
                    if pix_cur == WHITE_PIXEL and pix_next == BLACK_PIXEL:
                        candidates_r.append((nx_next, ny_next))

                if candidates_r:
                    candidates_r.sort(key=lambda p: p[1])
                    next_r = list(candidates_r[0])
                    stuck_r_count = 0  # 重置卡住计数
                else:
                    # 增加卡住计数
                    stuck_r_count += 1
                    # 尝试恢复策略1：扩大搜索范围
                    if stuck_r_count <= self.stuck_threshold:
                        # 在更大范围内搜索
                        for dy in range(-3, 0):  # 向上搜索
                            for dx in range(-3, 4):  # 左右各3像素
                                nx, ny = current_r[0] + dx, current_r[1] + dy
                                if not (0 <= nx < w and 0 <= ny < h):
                                    continue
                                # 检查是否是边界点
                                is_boundary = False
                                for i in range(8):
                                    check_x = nx + SEEDS_R[i][0]
                                    check_y = ny + SEEDS_R[i][1]
                                    if 0 <= check_x < w and 0 <= check_y < h:
                                        if binary_roi[check_y, check_x] == BLACK_PIXEL:
                                            is_boundary = True
                                            break
                                if is_boundary and binary_roi[ny, nx] == WHITE_PIXEL:
                                    candidates_r.append((nx, ny))
                        if candidates_r:
                            candidates_r.sort(key=lambda p: p[1])  # 优先选择更靠上的点
                            next_r = list(candidates_r[0])
                            # self.get_logger().info(f"[RECOVERY] Right boundary recovered at step {step}")
                        else:
                            # 尝试恢复策略2：使用外推
                            if len(all_points_r) >= 3:
                                # 使用最后三个点进行简单线性外推
                                p1 = all_points_r[-3]
                                p2 = all_points_r[-2]
                                p3 = all_points_r[-1]
                                # 计算平均移动向量
                                dx1 = p2[0] - p1[0]
                                dy1 = p2[1] - p1[1]
                                dx2 = p3[0] - p2[0]
                                dy2 = p3[1] - p2[1]
                                avg_dx = (dx1 + dx2) / 2
                                avg_dy = (dy1 + dy2) / 2
                                # 预测下一个点
                                pred_x = int(p3[0] + avg_dx)
                                pred_y = int(p3[1] + avg_dy)
                                # 确保在图像内
                                pred_x = max(0, min(w-1, pred_x))
                                pred_y = max(0, min(h-1, pred_y))
                                next_r = [pred_x, pred_y]
                                # self.get_logger().info(f"[RECOVERY] Right boundary extrapolated at step {step}")
                    # 如果恢复失败且超过阈值，则停止跟踪
                    if next_r is None:
                        if stuck_r_count > self.stuck_threshold:
                            self.get_logger().warn(f"[DEBUG] Right Lost at step={step}")
                            trace_right = False  # 停止右边界追踪
                            if not trace_left:  # 如果左边界也丢失了，则结束
                                return all_points_l, all_points_r, "Both Lost"
                        else:
                            # 如果还在阈值内但没有恢复成功，就保持当前位置
                            next_r = current_r
                            self.get_logger().warn(f"[DEBUG] Right Stuck at step={step}, keeping current position")

            # --- Update current points if still tracing ---
            if trace_left:
                prev_l = current_l
                current_l = next_l
            
            if trace_right:
                prev_r = current_r
                current_r = next_r

        return all_points_l, all_points_r, "Max Steps Reached"

 
    def extract_borders(self, points_l, points_r, roi_height):
        """Extracts left and right border arrays from traced points."""
        l_border = np.full(roi_height, -1, dtype=int)
        r_border = np.full(roi_height, -1, dtype=int)

        # Process left points: for each row, find the point with max x (closest to track)
        # The traced points are the *black* pixels just outside. Add 1 to get the first white pixel.
        rows_l = {}
        for x, y in points_l:
            if y not in rows_l or x > rows_l[y]:
                rows_l[y] = x
        for y, x in rows_l.items():
            if 0 <= y < roi_height:
                l_border[y] = x + 1  # Add 1 to get inner edge

        # Process right points: for each row, find the point with min x (closest to track)
        # The traced points are the *black* pixels just outside. Subtract 1 to get the first white pixel.
        rows_r = {}
        for x, y in points_r:
            if y not in rows_r or x < rows_r[y]:
                rows_r[y] = x
        for y, x in rows_r.items():
            if 0 <= y < roi_height:
                r_border[y] = x - 1  # Subtract 1 to get inner edge

        # Optional: Fill gaps (simple forward fill)
        last_l = -1
        for y in range(roi_height - 1, -1, -1):
            if l_border[y] != -1: last_l = l_border[y]
            elif last_l != -1: l_border[y] = last_l
        last_r = -1
        for y in range(roi_height - 1, -1, -1):
            if r_border[y] != -1: last_r = r_border[y]
            elif last_r != -1: r_border[y] = last_r

        return l_border, r_border

    def publish_visualization(self, frame, binary_roi, rx, ry, rw, rh, start_l , start_r, 
                            points_l, points_r, l_border, r_border, center_line, horizontal_lines):
        vis_frame = frame.copy()
        binary_vis = cv2.cvtColor(binary_roi, cv2.COLOR_GRAY2BGR)
        
        # Draw traced points (raw boundary points)
        for x, y in points_l: cv2.circle(binary_vis, (x, y), 1, (255, 0, 0), -1)  # Blue for left raw
        for x, y in points_r: cv2.circle(binary_vis, (x, y), 1, (0, 0, 255), -1)  # Red for right raw
        
        # Draw final borders and center line
        for y in range(rh):
            if l_border[y] != -1:
                cv2.circle(binary_vis, (l_border[y], y), 1, (255, 255, 0), -1)  # Cyan left border
            if r_border[y] != -1:
                cv2.circle(binary_vis, (r_border[y], y), 1, (0, 255, 255), -1)  # Yellow right border
            if center_line[y] != -1:
                cv2.circle(binary_vis, (center_line[y], y), 1, (0, 255, 0), -1)  # Green center
        
        # Draw start points if found
        if start_l: cv2.circle(binary_vis, start_l, 5, (255, 100, 0), 2)
        if start_r: cv2.circle(binary_vis, start_r, 5, (0, 100, 255), 2)
        
        # Draw detected horizontal lines from Hough Transform
        for line in horizontal_lines:
            x1, y1, x2, y2 = line
            # Draw on both visualization frames
            cv2.line(binary_vis, (x1, y1), (x2, y2), (0, 165, 255), 2)  # Orange in binary
            cv2.line(vis_frame, (x1 + rx, y1 + ry), (x2 + rx, y2 + ry), (0, 165, 255), 2)  # Orange in main frame
        
        # Put ROI processing back into full frame
        vis_frame[ry:ry+rh, rx:rx+rw] = binary_vis
        
        # Draw ROI rectangle on full frame
        cv2.rectangle(vis_frame, (rx, ry), (rx + rw, ry + rh), (0, 255, 0), 1)
        
        # Add text info
        cv2.putText(vis_frame, f"Steer: {self.get_steering_value():.2f}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(vis_frame, f"Lat: {self.get_lateral_value():.2f}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(vis_frame, f"Horizontal Lines: {len(horizontal_lines)}", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        
        # Publish
        try:
            vis_msg = self.bridge.cv2_to_imgmsg(vis_frame, encoding='bgr8')
            # vis_msg.header = msg.header # Or use current time
            vis_msg.header.stamp = self.get_clock().now().to_msg()
            self.visualization_publisher.publish(vis_msg)
        except CvBridgeError as e:
            self.get_logger().error(f'发布可视化图像时 CV Bridge 错误: {e}')


    # --- Getters for control values ---
    def get_steering_value(self):
        with self.steering_lock:
            return self.steering_value
    def get_left_statue(self):
        return self.left_none

    def get_lateral_value(self):
        with self.lateral_lock:
            return self.lateral_value
    def get_clost_value(self):
        return self.closest_horizontal_line_distance
    # --- Activation methods (if needed via service) ---
    def start_following(self):
        self.active = True
        self.get_logger().info('循迹已启动')
    def start_steering(self):
        self.steering = True
        self.get_logger().info('循迹已启动')
    def stop_steering(self):
        self.steering = False

    def stop_following(self):
        self.active = False
        with self.steering_lock: self.steering_value = 0.0
        with self.lateral_lock: self.lateral_value = 0.0
        self.get_logger().info('循迹已停止，控制值已清零')

    def start_hough(self):
        self.hough= True
        self.get_logger().info('霍夫变换已启动')

    def stop_hough(self):
        self.hough= False
        self.get_logger().info('霍夫变换已停止')

def main(args=None):
    rclpy.init(args=args)
    follower = DualBoundaryFollower()
    try:
        rclpy.spin(follower)
    except KeyboardInterrupt:
        follower.get_logger().info('键盘中断')
    finally:
        follower.stop_following()
        follower.destroy_node()
        rclpy.shutdown()
if __name__ == '__main__':
    main()
    self.roi_offset_ratio = self.declare_parameter('roi_offset_ratio', 0.1).value
