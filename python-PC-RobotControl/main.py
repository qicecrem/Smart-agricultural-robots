# -*- coding: utf-8 -*-
import cv2
import time
import numpy as np
from config import *  
from network import ESP32Client  
from vision import FastVideoStream, detect_agriculture_targets
from auto_logic import AutoHarvester

def detect_vision_obstacles(clean_frame, draw_frame):
    """使用干净原图检测障碍，绘制在处理图上，仅供观察，不干扰主控逻辑"""
    obstacles = []
    gray = cv2.cvtColor(clean_frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5,5), 0)
    _, thresh = cv2.threshold(blur, 127, 255, cv2.THRESH_BINARY_INV)
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area > VISION_OBSTACLE_AREA:
            x, y, w, h = cv2.boundingRect(cnt)
            roi = clean_frame[y:y+h, x:x+w]
            hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            
            # 过滤掉果实和杂草自身的颜色
            red_mask = cv2.inRange(hsv_roi, FRUIT_COLOR_LOW, FRUIT_COLOR_HIGH)
            green_mask = cv2.inRange(hsv_roi, WEED_COLOR_LOW, WEED_COLOR_HIGH)
            
            if cv2.countNonZero(red_mask) == 0 and cv2.countNonZero(green_mask) == 0:
                obstacles.append((x, y, w, h))
                cv2.rectangle(draw_frame, (x,y), (x+w,y+h), (0,0,255), 2)
                cv2.putText(draw_frame, "OBSTACLE", (x, y-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,0,255), 2)
    return obstacles

def main():
    esp_cam_client = ESP32Client(ESP32_CAM_IP, CAM_CMD_PORT, is_sensor_client=False)
    esp_c3_client = ESP32Client(ESP32_C3_IP, C3_SENSOR_PORT, is_sensor_client=True)
    
    video_stream = FastVideoStream(STREAM_URL)
    robot = AutoHarvester(esp_cam_client)  
    
    fps_start_time = time.time()
    fps_count = 0
    real_fps = 0
    key_last_send = {}  
    auto_select_mode = False  

    print("[INFO] 农业机器视觉系统已启动")
    print("[INFO] 按 'R' 键进入【自动模式选择】 (F=采摘 W=除草)")

    try:
        while True:
            status, frame = video_stream.get_frame()
            if not status or frame is None:
                time.sleep(0.05)
                continue

            clean_frame = frame.copy()
            # 视觉识别
            processed_frame, target_info = detect_agriculture_targets(frame, mode=robot.auto_mode)
            # 视觉避障展示
            vision_obstacles = detect_vision_obstacles(clean_frame, processed_frame)
            
            # 传感器数据获取
            sonar_dist = esp_cam_client.get_sonar_dist()
            sensor_data = esp_c3_client.get_sensor_data()

            # 执行状态机与动态追随
            robot.update(target_info, sonar_dist, processed_frame.shape[1], vision_obstacles, sensor_data)

            # FPS 计算
            fps_count += 1
            if time.time() - fps_start_time >= 1.0:
                real_fps = fps_count; fps_count = 0; fps_start_time = time.time()

            # ========== UI 绘制 ==========
            if auto_select_mode:
                cv2.putText(processed_frame, "MODE: AUTO SELECT (F=FRUIT W=WEED)", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            else:
                color = (0, 0, 255) if robot.state == "MANUAL" else (0, 255, 0)
                cv2.putText(processed_frame, f"MODE: {robot.state} ({robot.auto_mode})", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
            
            cv2.putText(processed_frame, f"Sonar: {sonar_dist:.1f}cm", (processed_frame.shape[1]-220, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
            cv2.putText(processed_frame, f"Light: {sensor_data['light_percent']:.1f}%", (processed_frame.shape[1]-320, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            cv2.putText(processed_frame, f"Soil: {sensor_data['soil_moisture']:.1f}%", (processed_frame.shape[1]-320, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(processed_frame, f"FPS: {real_fps}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

            cv2.imshow("Agricultural Robot AI Panel", processed_frame)

            # ========== 按键监听 ==========
            key = cv2.waitKey(1) & 0xFF
            now = time.time()
            
            if key == ord('q'): break
            elif key == ord('r'):
                if not auto_select_mode: auto_select_mode = True; robot.stop_auto()
                else: auto_select_mode = False
            elif auto_select_mode:
                if key == ord('f'): auto_select_mode = False; robot.start_auto_fruit()
                elif key == ord('w'): auto_select_mode = False; robot.start_auto_weed()
                elif key != 0xFF: auto_select_mode = False; robot.stop_auto()
            elif key != 0xFF:
                robot.stop_auto() 
                if key not in key_last_send or now - key_last_send[key] > 0.1:
                    key_last_send[key] = now; send_cmd = ""
                    if key == ord('w'): send_cmd = "FORWARD"
                    elif key == ord('s'): send_cmd = "BACKWARD"
                    elif key == ord('a'): send_cmd = "LEFT"
                    elif key == ord('d'): send_cmd = "RIGHT"
                    elif key == ord(' '): send_cmd = "STOP"
                    elif key == ord('u'): send_cmd = "ARM_RAISE"
                    elif key == ord('j'): send_cmd = "ARM_DROP"
                    elif key == ord('i'): send_cmd = "ARM_STRETCH"
                    elif key == ord('k'): send_cmd = "ARM_SHRINK"
                    elif key == ord('g'): send_cmd = "ARM_GRIP"
                    elif key == ord('h'): send_cmd = "ARM_RELEASE"
                    
                    if send_cmd: esp_cam_client.send(send_cmd)

    finally:
        video_stream.stop()
        esp_cam_client.close()
        esp_c3_client.close()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()