'''
This demo shows the communication interface of MR813 motion control board based on LCM.

Dependency:

- robot_control_cmd_lcmt.py

- robot_control_response_lcmt.py

'''

import lcm
import sys
import os
import time
import logging
from threading import Thread, Lock, Timer
import toml
import math
import select


import rclpy
from Lcm_Struct.robot_control_cmd_lcmt import robot_control_cmd_lcmt
from Lcm_Struct.robot_control_response_lcmt import robot_control_response_lcmt
from .camera_qr_scanner import QRCodeScanner
from .yellow_line_follower import DualBoundaryFollower
from .camera_greenarrow_scanner import GreenArrowScanner
from .RealCam import DepthCameraSubscriber
from .robot_localization_lcm_listener import LCMListener
from .lcm_status import LcmStatus
from .file_send_lcmt import file_send_lcmt

# 配置日志
logging.basicConfig(
    level=logging.DEBUG,
    format="%(asctime)s [%(levelname)s] %(threadName)s %(filename)s:%(lineno)d: %(message)s"
)

logger = logging.getLogger(__name__)

# 全局变量
Timer_Flag = False
stop = False

# 加载配置文件
def load_config():
    """加载配置文件"""
    config_path = os.path.join(os.path.dirname(__file__), 'config.toml')
    try:
        with open(config_path, 'r', encoding='utf-8') as f:
            return toml.load(f)
    except Exception as e:
        logger.error(f"加载配置文件失败: {e}")
        # 返回默认配置
        return {
            'robot': {
                'max_steering_value': 2.5,
                'max_lateral_value': 0.55
            },
            'navigation': {
                'timeout': 20,
                'target_position_threshold_fast': 0.5,
                'target_position_threshold_slow': 0.03,
                'target_angle_threshold_fast': 10,
                'target_angle_threshold_slow': 0.5,
                'required_consecutive_fast': 4,
                'required_consecutive_slow': 10
            },
            'gait': {
                'forward_gait': 1,
                'backward_gait': 2,
                'left_turn_gait': 11,
                'right_turn_gait': 12
            }
        }

# 加载配置
config = load_config()

def initialize_ros_nodes():
    """初始化ROS节点"""
    if not rclpy.ok():
        rclpy.init()
    
    # 创建节点
    qr_scanner = QRCodeScanner()
    line_follower = DualBoundaryFollower()
    green_arrow_scanner = GreenArrowScanner()
    depth_cam = DepthCameraSubscriber()
    
    # 创建执行器并添加节点
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(qr_scanner)
    executor.add_node(line_follower)
    executor.add_node(green_arrow_scanner)
    executor.add_node(depth_cam)
    
    # 在单独线程中运行执行器
    ros_thread = Thread(target=executor.spin, daemon=True, name="ROS_Executor")
    ros_thread.start()
    
    return qr_scanner, line_follower, green_arrow_scanner, depth_cam

def Timer_task():
    """Timer任务"""
    global Timer_Flag
    Timer_Flag = True

def act(Ctrl, lcm_status, num):
    """执行指定步态"""
    while lcm_status.rec_msg.order_process_bar == 100:
        Ctrl.update_and_publish(num)
    while lcm_status.rec_msg.order_process_bar < 100:
        Ctrl.update_and_publish(num)

def exe(Ctrl, num, duration):
    """在指定时间内执行指定步态"""
    global Timer_Flag
    timer = Timer(duration, Timer_task)
    timer.start()
    while not Timer_Flag:
        Ctrl.update_and_publish(num)
    Timer_Flag = False

def exe_steering(Ctrl, line_follower, duration):
    """执行转向控制"""
    global Timer_Flag
    timer = Timer(duration, Timer_task)
    timer.start()
    
    while not Timer_Flag:
        time.sleep(0.05)
        steering_value = line_follower.get_steering_value()
        steering_value = max(min(steering_value, config['robot']['max_steering_value']), 
                           -config['robot']['max_steering_value'])
        Ctrl.pid_steering_publish(-steering_value)
    
    Timer_Flag = False

def exe_lateral(Ctrl, line_follower, duration):
    """执行横向控制"""
    global Timer_Flag
    timer = Timer(duration, Timer_task)
    timer.start()
    
    while not Timer_Flag:
        time.sleep(0.01)
        lateral_value = line_follower.get_lateral_value()
        lateral_value = max(min(lateral_value, config['robot']['max_lateral_value']), 
                          -config['robot']['max_lateral_value'])
        Ctrl.pid_lateral_publish(-lateral_value)
    
    Timer_Flag = False

def move_to_target_angle(Ctrl, Lcm_Listener, target_angle):
    """移动到目标角度"""
    # 快速转动
    while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360, target_angle, 
                                           config['navigation']['target_angle_threshold_fast'], 
                                           config['navigation']['required_consecutive_fast']):
        continue
    logger.info(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    
    # 慢速转动以精确定位
    while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360, target_angle, 
                                           config['navigation']['target_angle_threshold_slow'], 
                                           config['navigation']['required_consecutive_slow']):
        continue
    logger.info(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")

def move_to_target_position(Ctrl, Lcm_Listener, target_distance, fix_cos=1):
    """移动到目标位置"""
    xyz = Lcm_Listener.xyz
    
    # 快速移动
    while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/fix_cos - xyz[0]/fix_cos), 
                                             target_distance, 
                                             config['navigation']['target_position_threshold_fast'], 
                                             config['navigation']['required_consecutive_fast']):
        continue
    
    # 慢速移动以精确定位
    while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/fix_cos - xyz[0]/fix_cos), 
                                             target_distance, 
                                             config['navigation']['target_position_threshold_slow'], 
                                             config['navigation']['required_consecutive_slow']):
        continue
    logger.info(f"移动完成：{Lcm_Listener.xyz[0] - xyz[0]}")

def scan_qr_code(qr_scanner, timeout=20):
    """扫描二维码"""
    qr_scanner.start_scanning()
    start_time = time.time()
    logger.debug("开始扫描二维码")
    
    QR = 0
    while not QR:
        QR = qr_scanner.GetQRData()
        logger.debug(f"QR码数据：{QR}")
        
        if time.time() - start_time > timeout:
            logger.warning("等待QR码超时")
            break
    
    qr_scanner.stop_scanning()
    logger.info(f"二维码扫描结果：{QR}")
    return QR

def main():
    global Timer_Flag
    # 初始化ROS节点
    qr_scanner, line_follower, green_arrow_scanner, depth_cam = initialize_ros_nodes()
    
    # 初始化LCM相关组件
    Lcm_Listener = LCMListener()
    lcm_status = LcmStatus()
    lcm_status.run()
    logger.debug("ROS nodes started in separate thread.")
    
    # 创建机器人控制对象
    Ctrl = Robot_Ctrl()
    init_angle = 0.0
    fix = init_angle - Lcm_Listener.y
    fix_cos = math.cos(fix/180*math.pi)
def handle_qr_code_a2(Ctrl, Lcm_Listener, lcm_status):
    """处理二维码A-2的任务"""
    fix = 0        
    fix_cos = math.cos(fix/180*math.pi)
    
    # 移动1.7米
    xyz = Lcm_Listener.xyz
    while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.7,0.50,4):
        continue
    while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.7,0.02,10):
        continue
    
    # 转到180度
    move_to_target_angle(Ctrl, Lcm_Listener, 180)
    
    # 移动1.2米
    fix = 0        
    fix_cos = math.cos(fix/180*math.pi)
    xyz = Lcm_Listener.xyz
    while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.30,5):
        continue
    while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.02,10):
        continue
    
    # 转到90度
    move_to_target_angle(Ctrl, Lcm_Listener, 90)
    
    # 移动0.7米
    fix = 0
    fix_cos = math.cos(fix/180*math.pi)
    xyz = Lcm_Listener.xyz
    while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.5,5):
        continue
    while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.02,30):
        continue
    
    # 执行特殊步态
    exe(Ctrl, 10, 5)
    act(Ctrl, lcm_status, 0)
    
    # 转到270度
    move_to_target_angle(Ctrl, Lcm_Listener, 270)
    
    # 移动0.7米
    fix = 0
    fix_cos = math.cos(fix/180*math.pi)
    xyz = Lcm_Listener.xyz
    while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.5,2):
        continue
    while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.02,30):
        continue
    
    # 转到0度
    move_to_target_angle(Ctrl, Lcm_Listener, 0)
    
    # 移动1.2米
    fix = 0
    fix_cos = math.cos(fix/180*math.pi)
    xyz = Lcm_Listener.xyz
    while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.30,2):
        continue
    while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.02,10):
        continue
    
    # 转到90度
    move_to_target_angle(Ctrl, Lcm_Listener, 90)
    
    # 移动1.92米
    fix = 0        
    fix_cos = math.cos(fix/180*math.pi)
    xyz = Lcm_Listener.xyz
    while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.92,0.70,4):
        continue
    while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.92,0.02,10):
        continue
    
    # 转到0度
    move_to_target_angle(Ctrl, Lcm_Listener, 0)

def follow_yellow_line(Ctrl, line_follower, Lcm_Listener, distance=4.4):
    """沿黄线行驶指定距离"""
    line_follower.start_following()
    line_follower.start_steering()
    
    fix_cos = 1
    xyz = Lcm_Listener.xyz
    while Lcm_Listener.xyz[1]/fix_cos - xyz[1]/fix_cos < distance:
        exe_steering(Ctrl, line_follower, 0.1)
    
    line_follower.stop_steering()
    line_follower.stop_following()

def avoid_obstacle(Ctrl, depth_cam, min_distance=0.27):
    """避障"""
    while True:
        val = depth_cam.get_min_distance()
        time.sleep(0.1)
        if(val > min_distance):
            Ctrl.update_and_publish(config['gait']['forward_gait'])
        else:
            break

def main():
    global Timer_Flag
    # 初始化ROS节点
    qr_scanner, line_follower, green_arrow_scanner, depth_cam = initialize_ros_nodes()
    
    # 初始化LCM相关组件
    Lcm_Listener = LCMListener()
    lcm_status = LcmStatus()
    lcm_status.run()
    logger.debug("ROS nodes started in separate thread.")
    
    # 创建机器人控制对象
    Ctrl = Robot_Ctrl()
    init_angle = 0.0
    fix = init_angle - Lcm_Listener.y
    fix_cos = math.cos(fix/180*math.pi)
    
    try:
        # 初始化动作
        act(Ctrl, lcm_status, 0)
        Ctrl.customgait()
        
        # 转到0度
        move_to_target_angle(Ctrl, Lcm_Listener, 0)
        
        # 前进0.8米
        fix = 0
        fix_cos = math.cos(fix/180*math.pi)
        xyz = Lcm_Listener.xyz
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.8,0.50,2):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.8,0.03,30):
            continue
        logger.info(f"移动完成：{Lcm_Listener.xyz[0] - xyz[0]}")
        
        # 转到270度
        move_to_target_angle(Ctrl, Lcm_Listener, 270)
        
        # 扫描二维码
        QR = scan_qr_code(qr_scanner, config['navigation']['timeout'])
        
        # 处理二维码任务
        if QR == "A-2":
            handle_qr_code_a2(Ctrl, Lcm_Listener, lcm_status)
        
        # 前进0.1米
        fix = 0        
        fix_cos = math.cos(fix/180*math.pi)
        xyz = Lcm_Listener.xyz
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.1,0.70,4):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.1,0.02,10):
            continue
        
        # 沿黄线行驶4.4米
        follow_yellow_line(Ctrl, line_follower, Lcm_Listener, 4.4)
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 避障
        avoid_obstacle(Ctrl, depth_cam)
        
        # 前进0.3米
        xyz = Lcm_Listener.xyz
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.3,0.70,4):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.3,0.02,10):
            continue
        
        # 转到0度
        move_to_target_angle(Ctrl, Lcm_Listener, 0)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.70,4):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.02,10):
            continue
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 前进5.1米
        fix_cos = 1
        xyz = Lcm_Listener.xyz
        while Lcm_Listener.xyz[1]/fix_cos - xyz[1]/fix_cos < 5.1:
             exe(Ctrl, 22, 0.01)
        
        # 避障
        last = -1.0
        while True:
            val = depth_cam.get_min_distance()
            time.sleep(0.1)
            if(val - last > 0.04 and last != -1.0):
                break
            if(val > 0.7):
                Ctrl.update_and_publish(config['gait']['forward_gait'])
                last = val
            else:
                break
            last = val
        
        # 前进0.4米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.4,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.4,0.03,10):
            continue
        
        # 执行特殊步态
        exe(Ctrl, 0, 5)
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 沿黄线横向控制
        line_follower.start_following()
        fix_cos = 1
        xyz = Lcm_Listener.xyz
        while True:
            statue = line_follower.get_left_statue()
            if(statue != None or Lcm_Listener.xyz[1]/fix_cos - xyz[1]/fix_cos < 1):
                exe_lateral(Ctrl, line_follower, 0.1)
            else:
                break
        line_follower.stop_following()
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.03,10):
            continue
        
        # 转到180度
        move_to_target_angle(Ctrl, Lcm_Listener, 180)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.03,10):
            continue
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 执行特殊动作
        act(Ctrl, lcm_status, 23)
        
        # 转到180度
        move_to_target_angle(Ctrl, Lcm_Listener, 180)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.03,10):
            continue
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.03,10):
            continue
        
        # 执行特殊步态
        exe(Ctrl, 10, 5)
        act(Ctrl, lcm_status, 0)
        
        # 转到270度
        move_to_target_angle(Ctrl, Lcm_Listener, 270)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.03,10):
            continue
        
        # 转到0度
        move_to_target_angle(Ctrl, Lcm_Listener, 0)
        
        # 前进2米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),2,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),2,0.03,10):
            continue
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.03,10):
            continue
        
        # 执行特殊步态
        exe(Ctrl, 10, 5)
        act(Ctrl, lcm_status, 0)
        
        # 转到270度
        move_to_target_angle(Ctrl, Lcm_Listener, 270)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.03,10):
            continue
        
        # 转到180度
        move_to_target_angle(Ctrl, Lcm_Listener, 180)
        
        # 前进2米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),2,0.50,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),2,0.03,10):
            continue
        
        # 转到270度
        move_to_target_angle(Ctrl, Lcm_Listener, 270)
        
        # 避障
        while True:
            val = depth_cam.get_min_distance()
            logger.debug(f"障碍物距离：{val}")
            time.sleep(0.1)
            if(val > 0.3):
                Ctrl.update_and_publish(config['gait']['forward_gait'])
            else:
                break
        
        # 执行特殊步态
        Ctrl.customgait()
        exe_lateral(Ctrl, line_follower, 1)
        
        # 前进1.4米
        xyz = Lcm_Listener.xyz
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.4,0.50,2):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.4,0.03,10):
            continue
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 后退5.2米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl._move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),-5.2,0.3,1):
            continue
        while not Ctrl._move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),-5.2,0.02,10):
            continue
        
        # 转到0度
        move_to_target_angle(Ctrl, Lcm_Listener, 0)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.3,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.02,10):
            continue
        
        # 转到270度
        move_to_target_angle(Ctrl, Lcm_Listener, 270)
        
        # 沿黄线行驶5.8米
        xyz = Lcm_Listener.xyz
        fix_cos = -1
        line_follower.start_following()
        line_follower.start_steering()
        while Lcm_Listener.xyz[1]/fix_cos - xyz[1]/fix_cos < 5.8:
            exe_steering(Ctrl, line_follower, 0.1)
        
        # 转到270度
        move_to_target_angle(Ctrl, Lcm_Listener, 270)
        
        # 停止黄线循迹
        line_follower.stop_steering()
        line_follower.stop_following()
        
        # 使用霍夫变换检测直线
        line_follower.start_hough()
        while True:
            val = line_follower.get_clost_value()
            time.sleep(0.1)
            if(val == -1):
                continue
            if(val > 0.1):
                Ctrl.update_and_publish(config['gait']['forward_gait'])
            else:
                break
        line_follower.stop_hough()
        
        # 转到0度
        move_to_target_angle(Ctrl, Lcm_Listener, 0)
        
        # 前进1.1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.1,0.3,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.1,0.02,10):
            continue
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.3,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.02,30):
            continue
        
        # 执行特殊步态
        exe(Ctrl, 10, 5)
        act(Ctrl, lcm_status, 0)
        
        # 转到270度
        move_to_target_angle(Ctrl, Lcm_Listener, 270)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.3,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.02,10):
            continue
        
        # 转到180度
        move_to_target_angle(Ctrl, Lcm_Listener, 180)
        
        # 前进1.1米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.1,0.3,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.1,0.02,30):
            continue
        
        # 转到90度
        move_to_target_angle(Ctrl, Lcm_Listener, 90)
        
        # 前进2米
        xyz = Lcm_Listener.xyz
        fix_cos = 1
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),2,0.3,1):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),2,0.02,10):
            continue
        
        # 转到180度
        move_to_target_angle(Ctrl, Lcm_Listener, 180)
        
        # 前进1米
        xyz = Lcm_Listener.xyz
        while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.50,2):
            continue
        while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1,0.03,30):
            continue
    except Exception as e:
        logger.error(f"执行任务时出现错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # 清理资源
        try:
            # 停止所有节点
            if 'line_follower' in locals():
                line_follower.stop_following()
                line_follower.stop_steering()
                line_follower.stop_hough()
            if 'qr_scanner' in locals():
                qr_scanner.stop_scanning()
            # 停止ROS节点
            if rclpy.ok():
                rclpy.shutdown()
            logger.info("任务执行完成，资源已清理")
        except Exception as e:
            logger.error(f"清理资源时出现错误: {e}")
    # # 开始扫描二维码
    #     qr_scanner.start_scanning()
    #     start_time = time.time()
    #     logger.debug("GetQRData: %s",qr_scanner.GetQRData())
    #     # 循环等待直到收到QR码数据或超时
    #     QR = 0
    #     while not QR:
    #         QR =  qr_scanner.GetQRData()
    #         print(f"QR:{QR}")
    #         exe(9,0.5)
    #         if time.time() - start_time > timeout:
    #             logger.warning("等待QR码超时")
    #             break
    #     qr_scanner.stop_scanning()    
    #     print(f"QR:{QR}")
    #     if QR == "B-2":
    #         fix = 0        
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),4.5,0.20,1):
    #             continue  
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),4.5,0.02,30):
    #             continue
    #         exe(10,5)
    #         act(0)
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,270,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,270,0.5,10):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.20,1):
    #             continue  
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.02,30):
    #             continue
    #         exe(9,2)            
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,180,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,180,0.5,10):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")


            
    #         exe(9,2)        
    #         fix = 0        
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),2,0.20,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),2,0.02,30):
    #             continue
            
    #         exe(9,2)  

    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,90,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,90,0.5,10):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")

    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.20,1):
    #             continue  
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1,0.02,30):
    #             continue
    #         exe(10,5)
    #         act(0)

    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,270,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,270,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),5,0.3,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),5,0.02,30):
    #             continue
            
    #     while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,90,10,4):
    #         continue
    #     print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #     while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,90,0.5,30):
    #         continue
    #     print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #     xyz = Lcm_Listener.xyz
    #     while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),-3.5,0.3,1):
    #         continue
    #     while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),-3.5,0.02,30):
    #         continue
            # continue
            # exe_steering(0)
            # exe_lateral(1)

            # if(line_follower.get_steering_value() > 0):
            #     print(f"右")
            #     Ctrl.update_and_publish(12)
            # else:
            #     print(f"左")
            #     Ctrl.update_and_publish(11)


            # print(f"get_steering_value:{line_follower.get_steering_value()}")
            # print(f"get_lateral_value:{line_follower.get_lateral_value()}")


    #     print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #     fix = 0
    #     fix_cos = math.cos(fix/180*math.pi)
    #     #2.前进0.9m，根据腿式里程计
    #     xyz = Lcm_Listener.xyz
    #     while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.8,0.50,1):
    #         continue
    #     while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.8,0.03,30):
    #         continue
    #     exe(9,1)
    #     #3.右转到270度位置
    #     print(f"移动完成：{Lcm_Listener.xyz[0] - xyz[0]}")
    #     while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,270,10,4):
    #         continue
    #     print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #     while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,270,0.5,30):
    #         continue
    #     print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #     exe(9,1)        
    #   # 开始扫描二维码
    #     qr_scanner.start_scanning()
    #     start_time = time.time()
    #     logger.debug("GetQRData: %s",qr_scanner.GetQRData())
    #     # 循环等待直到收到QR码数据或超时
    #     QR = 0
    #     while not QR:
    #         QR =  qr_scanner.GetQRData()
    #         print(f"QR:{QR}")
    #         exe(9,0.5)
    #         # if time.time() - start_time > timeout:
    #         #     logger.warning("等待QR码超时")
    #         #     break
    #     qr_scanner.stop_scanning()    
    #     print(f"QR:{QR}")
    #     if QR == "A-2":
    #         fix = 0        
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.7,0.50,1):
    #             continue  
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.7,0.01,30):
    #             continue
    #         exe(9,2)            
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,180,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,180,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         fix = 0        
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.20,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.01,30):
    #             continue
    #         exe(9,2)        
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,90,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,90,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         fix = 0
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.3,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.01,30):
    #             continue
    #         exe(10,5)
    #         act(0)
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,270,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,270,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         fix = 0
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.3,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),0.7,0.01,30):
    #             continue
    #         exe(9,2)        
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,0,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,0,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)        
    #         fix = 0
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.30,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),1.2,0.01,30):
    #             continue
    #         exe(9,2)          
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,90,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,90,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)
    #         fix = 0        
    #         fix_cos = math.cos(fix/180*math.pi)
    #         xyz = Lcm_Listener.xyz
    #         while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.9,0.70,1):
    #             continue
    #         while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[1]/ fix_cos  - xyz[1]/fix_cos),1.9,0.01,30):
    #             continue
    #         exe(9,2)
    #         while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,0,10,4):
    #             continue
    #         print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
    #         while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,0,0.5,30):
    #             continue
    #         print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    #         exe(9,2)

        # exe(11,1.8)
        # exe(9,1.8)
        # exe(12,11)
        # exe(9,1.1)
        # exe(13,2)
        # exe(9,1.8)
        # exe(14,11.2)
        # exe(9,2)
        # exe(15,2.5)
        # exe(9,2)
        # exe(16,7.4)
        # exe(9,2)
        # exe(17,0.9)
        # exe(9,2)
        # exe(18,0.6)
        # exe(9,2)
        # exe(19,0.7)
        # exe(9,2)
            # fix = 0        
            # fix_cos = math.cos(fix/180*math.pi)
            # xyz = Lcm_Listener.xyz
            # while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.57,0.70,2):
            #     continue
            # while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.57,0.01,30):
            #     continue
            # while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,27,10,2):
            #     continue
            # print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
            # while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,27,0.5,30):
            #     continue
            # print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
            # fix = Lcm_Listener.y
            # fix_cos = math.cos(fix/180*math.pi)
            # xyz = Lcm_Listener.xyz
            # while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.53,0.70,4):
            #     continue
            # while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.53,0.01,30):
            #     continue
            # while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,60,10,4):
            #     continue
            # print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
            # while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,60,0.5,30):
            #     continue
            # print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
            # fix = Lcm_Listener.y
            # fix_cos = math.cos(fix/180*math.pi)
            # xyz = Lcm_Listener.xyz
            # while not Ctrl.move_to_target_position_fast(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.452,0.70,4):
            #     continue
            # while not Ctrl.move_to_target_position_slow(abs(Lcm_Listener.xyz[0]/ fix_cos  - xyz[0]/fix_cos),0.452,0.01,30):
            #     continue
            # while not Ctrl.move_to_target_angle_fast((Lcm_Listener.y+360)%360,90,10,4):
            #     continue
            # print(f"快转弯完成：{(Lcm_Listener.y+360)%360}")
            # while not Ctrl.move_to_target_angle_slow((Lcm_Listener.y+360)%360,90,0.5,30):
            #     continue
            # print(f"慢转弯完成：{(Lcm_Listener.y+360)%360}")
    except KeyboardInterrupt:
        logger.info("KeyboardInterrupt received, shutting down.")
        Ctrl.update_and_publish(10)
        while lcm_status.rec_msg.order_process_bar<97:
            Ctrl.update_and_publish(10)
    finally:
        # 确保停止黄线循迹
        line_follower.stop_following()
        # 清理资源
        lcm_status.quit()
        rclpy.shutdown()
        ros_thread.join()
        qr_scanner.destroy_node()
        line_follower.destroy_node()  # 销毁黄线循迹节点
        green_arrow_scanner.destroy_node()
        logger.debug("ROS nodes and executor successfully shut down.")
        sys.exit()

class Robot_Ctrl(object):
    def __init__(self):
        self.lc_s = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
        self.msg = robot_control_cmd_lcmt()
        self.usergait_msg = file_send_lcmt()
        self.current_dir = os.path.dirname(os.path.abspath(__file__))
        self.config_path = os.path.join(self.current_dir, "toml", "usergait.toml")
        self.steps = toml.load(self.config_path)
        self.life_count = 0
        self.consecutive = 0  # 连续满足条件的计数器
    def update_and_publish(self,num):
        self.msg.mode = self.steps["step"][num]["mode"]
        self.msg.gait_id = self.steps["step"][num]["gait_id"]
        self.msg.contact = self.steps["step"][num]["contact"]
        self.msg.value = self.steps["step"][num]["value"]
        self.msg.duration = self.steps["step"][num]["duration"]
        self.life_count+=1
        self.msg.life_count = self.life_count % 128
        for i in range(3):
            self.msg.vel_des[i] = self.steps["step"][num]["vel_des"][i]
            self.msg.rpy_des[i] = self.steps["step"][num]["rpy_des"][i]
            self.msg.pos_des[i] = self.steps["step"][num]["pos_des"][i]
            self.msg.acc_des[i] = self.steps["step"][num]["acc_des"][i]
            self.msg.acc_des[i + 3] = self.steps["step"][num]["acc_des"][i + 3]
            self.msg.foot_pose[i] = self.steps["step"][num]["foot_pose"][i]
            self.msg.ctrl_point[i] = self.steps["step"][num]["ctrl_point"][i]
        for i in range(2):
            self.msg.step_height[i] = self.steps["step"][num]['step_height'][i]
        self.lc_s.publish("robot_control_cmd", self.msg.encode())
    def custom_update_and_publish(self):
        config = os.path.join(self.current_dir, "toml", "Usergait_List.toml")
        steps = toml.load(config)
        for step in steps['step']:
            self.msg.mode = step['mode']
            self.msg.value = step['value']
            self.msg.contact = step['contact']
            self.msg.gait_id = step['gait_id']
            self.msg.duration = step['duration']
            self.msg.life_count += 1
            for i in range(3):
                self.msg.vel_des[i] = step['vel_des'][i]
                self.msg.rpy_des[i] = step['rpy_des'][i]
                self.msg.pos_des[i] = step['pos_des'][i]
                self.msg.acc_des[i] = step['acc_des'][i]
                self.msg.acc_des[i+3] = step['acc_des'][i+3]
                self.msg.foot_pose[i] = step['foot_pose'][i]
                self.msg.ctrl_point[i] = step['ctrl_point'][i]
            for i in range(2):
                self.msg.step_height[i] = step['step_height'][i]
            self.lc_s.publish("robot_control_cmd", self.msg.encode())
            time.sleep( 0.1 )

    def pid_steering_publish(self, steering_value,latering_value = 0):
        self.msg.mode = 11
        self.msg.gait_id = 10
        self.life_count += 1 
        self.msg.life_count = self.life_count % 128
        self.msg.duration = 0

        self.msg.rpy_des = [0 , -0.25, 0]
        self.msg.pos_des = [0, 0, 0.2]
        
        speed = abs(2.5 - abs(steering_value)) * 0.2

        steering_value = steering_value * 1.4
        print(f"speed:{speed}")
        self.msg.vel_des = [speed, latering_value, steering_value]
        self.msg.step_height = [0.01, 0.01]
        self.lc_s.publish("robot_control_cmd", self.msg.encode())

    def pid_lateral_publish(self, lateral_value):
        self.msg.mode = 11
        self.msg.gait_id = 10
        self.life_count += 1 
        self.msg.life_count = self.life_count % 128
        self.msg.duration = 0

        self.msg.rpy_des = [0 , -0.25, 0]
        self.msg.pos_des = [0, 0, 0.2]
        
        speed = abs(0.55 - abs(lateral_value)) * 0.4

        lateral_value = lateral_value * 0.5
        # print(f"speed:{speed}")
        self.msg.vel_des = [speed, lateral_value, 0]
        self.msg.step_height = [0.01, 0.01]
        self.lc_s.publish("robot_control_cmd", self.msg.encode())

    def pid_publish(self, steering_value,lateral_value,route_value):
        self.msg.mode = 11
        self.msg.gait_id = 10
        self.life_count += 1 
        self.msg.life_count = self.life_count % 128
        self.msg.duration = 0

        self.msg.rpy_des = [0 , -0.25, 0]
        self.msg.pos_des = [0, 0, 0.2]
        
        # print(f"speed:{speed}")
        self.msg.vel_des = [steering_value, lateral_value, route_value]
        self.msg.step_height = [0.01, 0.01]
        self.lc_s.publish("robot_control_cmd", self.msg.encode())
    def move_to_target_position_fast(self, cur_error, tar_error,threshold,required_consecutive):
            """
            基于线性路程差的快速到位函数。

            :param cur_position: 当前位移（单位同 tar_position）
            :param tar_position: 目标位移
            :return: 当连续 required_consecutive 次测量都在阈值内时，返回 True，否则 False
            """

            # 计算路程差
            diff = tar_error - cur_error

            # 方向判定
            if abs(diff) < 1e-6:
                direction = "No movement needed"
            elif diff > 0:
                direction = "Forward"
            else:
                direction = "Backward"

            # 检查是否在阈值范围内
            if abs(diff) < threshold:
                self.consecutive += 1
                print(f"[OK] consecutive={self.consecutive}, error={diff:.4f}")
                # 稍作延时，避免读数抖动过快
                time.sleep(0.01)
            else:
                self.consecutive = 0

            # 发布运动命令
            if direction == "Forward":
                self.update_and_publish(5)
            elif direction == "Backward":
                self.update_and_publish(6)
            else:
                # 误差极小，不需要移动
                pass

            # 判断是否完成
            if self.consecutive >= required_consecutive:
                print("Target reached!")
                return True
            else:
                return False
    def _move_to_target_position_fast(self, cur_error, tar_error,threshold,required_consecutive):
            """
            基于线性路程差的快速到位函数。

            :param cur_position: 当前位移（单位同 tar_position）
            :param tar_position: 目标位移
            :return: 当连续 required_consecutive 次测量都在阈值内时，返回 True，否则 False
            """

            # 计算路程差
            diff = tar_error + cur_error

            # 方向判定
            if abs(diff) < 1e-6:
                direction = "No movement needed"
            elif diff > 0:
                direction = "Forward"
            else:
                direction = "Backward"

            # 检查是否在阈值范围内
            if abs(diff) < threshold:
                self.consecutive += 1
                print(f"[OK] consecutive={self.consecutive}, error={diff:.4f}")
                # 稍作延时，避免读数抖动过快
                time.sleep(0.01)
            else:
                self.consecutive = 0

            # 发布运动命令
            if direction == "Forward":
                self.update_and_publish(5)
            elif direction == "Backward":
                self.update_and_publish(6)
            else:
                # 误差极小，不需要移动
                pass

            # 判断是否完成
            if self.consecutive >= required_consecutive:
                print("Target reached!")
                return True
            else:
                return False
    def move_to_target_position_slow(self, cur_error, tar_error,threshold,required_consecutive):
            """
            基于线性路程差的快速到位函数。

            :param cur_error: 当前位移（单位同 tar_error）
            :param tar_error: 目标位移
            :return: 当连续 required_consecutive 次测量都在阈值内时，返回 True，否则 False
            """

            # 计算路程差
            diff = tar_error - cur_error

            # 方向判定
            if abs(diff) < 1e-6:
                direction = "No movement needed"
            elif diff > 0:
                direction = "Forward"
            else:
                direction = "Backward"

            # 检查是否在阈值范围内
            if abs(diff) < threshold:
                self.consecutive += 1
                print(f"[OK] consecutive={self.consecutive}, error={diff:.4f}")
                # 稍作延时，避免读数抖动过快
                time.sleep(0.01)
            else:
                self.consecutive = 0

            # 发布运动命令
            if direction == "Forward":
                self.update_and_publish(1)
            elif direction == "Backward":
                self.update_and_publish(2)
            else:
                # 误差极小，不需要移动
                pass

            # 判断是否完成
            if self.consecutive >= required_consecutive:
                print("Target reached!")
                return True
            else:
                return False                        
    def _move_to_target_position_slow(self, cur_error, tar_error,threshold,required_consecutive):
            """
            基于线性路程差的快速到位函数。

            :param cur_error: 当前位移（单位同 tar_error）
            :param tar_error: 目标位移
            :return: 当连续 required_consecutive 次测量都在阈值内时，返回 True，否则 False
            """

            # 计算路程差
            diff = tar_error + cur_error

            # 方向判定
            if abs(diff) < 1e-6:
                direction = "No movement needed"
            elif diff > 0:
                direction = "Forward"
            else:
                direction = "Backward"

            # 检查是否在阈值范围内
            if abs(diff) < threshold:
                self.consecutive += 1
                print(f"[OK] consecutive={self.consecutive}, error={diff:.4f}")
                # 稍作延时，避免读数抖动过快
                time.sleep(0.01)
            else:
                self.consecutive = 0

            # 发布运动命令
            if direction == "Forward":
                self.update_and_publish(1)
            elif direction == "Backward":
                self.update_and_publish(2)
            else:
                # 误差极小，不需要移动
                pass

            # 判断是否完成
            if self.consecutive >= required_consecutive:
                print("Target reached!")
                return True
            else:
                return False  
    def move_to_target_angle_fast(self,cur_angle,tar_angle,threshold,required_consecutive):

        diff = (tar_angle - cur_angle + 360) % 360
        if diff == 0:
            direction = "No rotation needed"
        elif diff > 180:
            direction = "Clockwise"  # 顺时针旋转更短
        else:
            direction = "Counterclockwise"  # 逆时针旋转更短
        ang_diff = abs(tar_angle-cur_angle)
        if ang_diff < threshold:
            self.consecutive += 1
            print(f"{self.consecutive},{ang_diff}")
            time.sleep(0.01)
        else:
            self.consecutive = 0
        if direction == "Counterclockwise":
            self.update_and_publish(7)
        elif direction == "Clockwise":
            self.update_and_publish(8)
        if self.consecutive >= required_consecutive:
            return True
        else:
            return False    
    def move_to_target_angle_slow(self,cur_angle,tar_angle,threshold,required_consecutive):
        diff = (tar_angle - cur_angle + 360) % 360
        if diff == 0:
            direction = "No rotation needed"
        elif diff > 180:
            direction = "Clockwise"  # 顺时针旋转更短
        else:
            direction = "Counterclockwise"  # 逆时针旋转更短
        ang_diff = abs(tar_angle-cur_angle)
        if ang_diff < threshold:
            self.consecutive += 1
            print(f"{self.consecutive},{ang_diff}")
            time.sleep(0.01)
        else:
            self.consecutive = 0
        if direction == "Counterclockwise":
            self.update_and_publish(3)
        elif direction == "Clockwise":
            self.update_and_publish(4)
        if self.consecutive >= required_consecutive:
            return True
        else:
            return False
    def customgait(self):
        obj_gait_params_config_path = os.path.join(self.current_dir, "toml", "Gait_Def_moonwalk.toml")
        file_obj_gait_params = open(obj_gait_params_config_path,'r')
        self.usergait_msg.data = file_obj_gait_params.read()
        self.lc_s.publish("user_gait_file",self.usergait_msg.encode())
        obj_gait_params_config_path = os.path.join(self.current_dir, "toml", "Gait_Params_moonwalk_full.toml")
        file_obj_gait_params = open(obj_gait_params_config_path,'r')
        self.usergait_msg.data = file_obj_gait_params.read()
        self.lc_s.publish("user_gait_file",self.usergait_msg.encode())
        file_obj_gait_params.close()

        obj_gait_config_path = os.path.join(self.current_dir, "toml", "Usergait_List.toml")
        user_gait_list = open(obj_gait_config_path,'r')
        steps = toml.load(user_gait_list)
        for step in steps['step']:
            self.msg.mode = step['mode']
            self.msg.value = step['value']
            self.msg.contact = step['contact']
            self.msg.gait_id = step['gait_id']
            self.msg.duration = step['duration']
            self.msg.life_count += 1
            for i in range(3):
                self.msg.vel_des[i] = step['vel_des'][i]
                self.msg.rpy_des[i] = step['rpy_des'][i]
                self.msg.pos_des[i] = step['pos_des'][i]
                self.msg.acc_des[i] = step['acc_des'][i]
                self.msg.acc_des[i+3] = step['acc_des'][i+3]
                self.msg.foot_pose[i] = step['foot_pose'][i]
                self.msg.ctrl_point[i] = step['ctrl_point'][i]
            for i in range(2):
                self.msg.step_height[i] = step['step_height'][i]
            self.lc_s.publish("robot_control_cmd",self.msg.encode())
            time.sleep( 0.1 )
        for i in range(75): #15s Heat beat It is used to maintain the heartbeat when life count is not updated
            self.lc_s.publish("robot_control_cmd",self.msg.encode())
            time.sleep( 0.2 )
# Main function
if __name__ == '__main__':
    main()
