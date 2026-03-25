# -*- coding: utf-8 -*-
import numpy as np

# ==================== 网络配置 ====================
ESP32_CAM_IP = "192.168.4.10"           # CAM固定IP (视频流+控制指令+超声波)
ESP32_C3_IP  = "192.168.4.1"           # C3固定IP (光敏+土壤湿度)
STREAM_URL   = f"http://{ESP32_CAM_IP}/stream" 
CAM_CMD_PORT = 8888                    
C3_SENSOR_PORT = 8080                  

# ==================== YOLO 模型配置 ====================
YOLO_MODEL_PATH = "D:/code/esp32/camer/best.pt"  # 替换为你的 YOLOv8 权重绝对/相对路径

# ==================== 视觉测距参数 ====================
KNOWN_WIDTH = 5.0         # 果实实际宽度 (cm)
KNOWN_WEED_WIDTH = 3.0    # 杂草实际宽度 (cm)
FOCAL_LENGTH = 200.0      # 焦距标定值

# ==================== 自动化控制参数 ====================
TARGET_GRAB_DIST = 8.0    # 触发采摘的超声波距离 (cm)
TARGET_WEED_DIST = 10.0   # 触发除草的超声波距离 (cm)
RETURN_TIME = 3.0         # 采摘后倒车时间 (秒)
WEED_RETURN_TIME = 2.5    # 除草后倒车时间 (秒)
APPROACH_TIMEOUT_FRAMES = 500        # 采摘靠近超时帧数
WEED_APPROACH_TIMEOUT_FRAMES = 500   # 除草靠近超时帧数

# ==================== CV/YOLO 模式切换参数 ====================
DIST_CV_THRESHOLD = 30.0  # >30cm用CV，≤30cm用YOLO (节省算力)
FRUIT_COLOR_LOW  = np.array([0, 120, 70])
FRUIT_COLOR_HIGH = np.array([15, 255, 255])
FRUIT_MIN_AREA = 500
FRUIT_CIRCULARITY_THRESH = 0.7
WEED_COLOR_LOW   = np.array([40, 70, 60])
WEED_COLOR_HIGH  = np.array([70, 255, 255])
WEED_MIN_AREA = 500

# ==================== A*路径规划与避障参数 ====================
GRID_SIZE = 20            # 网格尺寸(cm)
ROBOT_RADIUS = 15         # 机器人半径(cm)
MAP_WIDTH = 2000          # 地图宽度(cm)
MAP_HEIGHT = 2000         # 地图高度(cm)
OBSTACLE_THRESHOLD = 30   # 超声波避障触发距离(cm)
VISION_OBSTACLE_AREA = 800# 视觉识别障碍物最小面积