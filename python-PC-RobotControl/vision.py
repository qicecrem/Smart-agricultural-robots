# -*- coding: utf-8 -*-
import cv2
import time
import numpy as np
import urllib.request
import threading
import os
from config import *
from ultralytics import YOLO

# 模型全局加载
print(f"[VISION] 正在加载 YOLO 模型: {YOLO_MODEL_PATH}")
if os.path.exists(YOLO_MODEL_PATH):
    yolo_model = YOLO(YOLO_MODEL_PATH)
    print("[VISION] YOLO 模型加载成功！")
else:
    print(f"[ERROR] 找不到模型文件: {YOLO_MODEL_PATH}")
    yolo_model = None

# 全局距离防抖
last_target_dist = 999.0
dist_lock = threading.Lock()

class FastVideoStream:
    def __init__(self, url):
        self.url = url
        self.frame = None
        self.running = True
        self.new_frame_event = threading.Event()
        self.thread = threading.Thread(target=self.update, daemon=True)
        self.thread.start()

    def update(self):
        while self.running:
            try:
                stream = urllib.request.urlopen(self.url, timeout=3)
                bytes_data = b''
                while self.running:
                    bytes_data += stream.read(4096)
                    a = bytes_data.find(b'\xff\xd8')
                    b = bytes_data.find(b'\xff\xd9')
                    if a != -1 and b != -1:
                        jpg = bytes_data[a:b+2]
                        bytes_data = bytes_data[b+2:]
                        frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if frame is not None:
                            self.frame = frame
                            self.new_frame_event.set()
            except Exception:
                self.frame = None
                self.new_frame_event.clear()
                time.sleep(1)

    def get_frame(self):
        if self.new_frame_event.wait(timeout=0.5):
            self.new_frame_event.clear()
            return True, self.frame
        return False, None

    def stop(self):
        self.running = False
        self.thread.join(timeout=2.0)

def detect_by_color_shape(frame, mode):
    target_info = None
    largest_area = 0
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    blur = cv2.GaussianBlur(hsv, (5, 5), 0)
    kernel = np.ones((5, 5), np.uint8)

    # 1. 识别果实
    fruit_mask = cv2.dilate(cv2.erode(cv2.inRange(blur, FRUIT_COLOR_LOW, FRUIT_COLOR_HIGH), kernel), kernel, iterations=2)
    fruit_contours, _ = cv2.findContours(fruit_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in fruit_contours:
        area = cv2.contourArea(cnt)
        if area > FRUIT_MIN_AREA:
            x, y, w, h = cv2.boundingRect(cnt)
            dist = (KNOWN_WIDTH * FOCAL_LENGTH) / w if w > 0 else 0
            if (mode == "FRUIT" or mode is None) and area > largest_area:
                largest_area = area
                target_info = (x+w//2, y+h//2, dist)
            color = (0, 0, 255) if mode == "FRUIT" else (255, 0, 0)
            cv2.rectangle(frame, (x, y), (x+w, y+h), color, 2)
            cv2.putText(frame, f"CV-Fruit {dist:.1f}cm", (x, y-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    # 2. 识别杂草
    weed_mask = cv2.dilate(cv2.erode(cv2.inRange(blur, WEED_COLOR_LOW, WEED_COLOR_HIGH), kernel), kernel, iterations=2)
    weed_contours, _ = cv2.findContours(weed_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in weed_contours:
        area = cv2.contourArea(cnt)
        if area > WEED_MIN_AREA:
            x, y, w, h = cv2.boundingRect(cnt)
            dist = (KNOWN_WEED_WIDTH * FOCAL_LENGTH) / w if w > 0 else 0
            if mode == "WEED" and area > largest_area:
                largest_area = area
                target_info = (x+w//2, y+h//2, dist)
            color = (0, 0, 255) if mode == "WEED" else (0, 255, 128)
            cv2.rectangle(frame, (x, y), (x+w, y+h), color, 2)
            cv2.putText(frame, f"CV-Weed {dist:.1f}cm", (x, y-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    return frame, target_info

def detect_by_yolo(frame, mode):
    target_info = None  
    if yolo_model is None: return frame, None

    results = yolo_model.predict(source=frame, conf=0.35, imgsz=320, verbose=False)
    result = results[0]
    largest_area = 0

    for box in result.boxes:
        cls_id = int(box.cls[0])           
        conf = float(box.conf[0])          
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        w, h = x2 - x1, y2 - y1
        area, cx, cy = w * h, x1 + w // 2, y1 + h // 2

        if cls_id == 0: # 果实
            dist = (KNOWN_WIDTH * FOCAL_LENGTH) / w if w > 0 else 0
            if (mode == "FRUIT" or mode is None) and area > largest_area:
                largest_area = area
                target_info = (cx, cy, dist)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 150), 2)
            cv2.putText(frame, f"YOLO-Fruit {conf:.2f}", (x1, y1-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 150), 1)

        elif cls_id == 1: # 杂草
            dist = (KNOWN_WEED_WIDTH * FOCAL_LENGTH) / w if w > 0 else 0
            if mode == "WEED" and area > largest_area:
                largest_area = area
                target_info = (cx, cy, dist)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, f"YOLO-Weed {conf:.2f}", (x1, y1-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

    return frame, target_info

def detect_agriculture_targets(frame, mode=None):
    """主视觉管线：【修复】彻底杜绝同帧二次解析的性能黑洞"""
    global last_target_dist
    
    if last_target_dist > DIST_CV_THRESHOLD or yolo_model is None:
        processed, target = detect_by_color_shape(frame, mode)
        if target is None and yolo_model is not None:
            return detect_by_yolo(frame, mode)
    else:
        processed, target = detect_by_yolo(frame, mode)
        if target is None:
            last_target_dist = 999.0 # 目标丢失，下帧切回CV
            return processed, None

    # 距离防抖及锁定绘制
    if target:
        raw_dist = target[2]
        with dist_lock:
            if last_target_dist > 500 or abs(raw_dist - last_target_dist) > 10.0:
                last_target_dist = raw_dist
            else:
                last_target_dist = last_target_dist * 0.85 + raw_dist * 0.15
        
        target = (target[0], target[1], last_target_dist)
        cv2.rectangle(processed, (target[0]-20, target[1]-20), (target[0]+20, target[1]+20), (0,0,255), 3)
        cv2.putText(processed, f"TARGET: {last_target_dist:.1f}cm", (target[0]-20, target[1]-25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,0,255), 2)
        
    return processed, target