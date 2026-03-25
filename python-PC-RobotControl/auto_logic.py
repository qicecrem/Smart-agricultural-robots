# -*- coding: utf-8 -*-
import time
from config import *

class AutoHarvester:
    def __init__(self, esp_client):
        self.esp = esp_client
        self.state = "MANUAL"     
        self.auto_mode = None     
        
        self.grab_step = 0
        self.weed_step = 0
        self.action_time = 0
        self.last_cmd_time = 0
        
        self.approach_timeout = 0 
        self.last_seen_x = 0  
        self.lost_target_frames = 0  # 【新增】目标丢失容忍计数器

    def start_auto_fruit(self):
        if self.state == "MANUAL":
            self.state = "SEARCHING"
            self.auto_mode = "FRUIT"
            self.approach_timeout = 0
            self.lost_target_frames = 0
            self.esp.send("STOP")
            print("[AUTO] 启动全自动采摘，开始寻找果实...")

    def start_auto_weed(self):
        if self.state == "MANUAL":
            self.state = "WEED_SEARCHING"
            self.auto_mode = "WEED"
            self.approach_timeout = 0
            self.lost_target_frames = 0
            self.esp.send("STOP")
            print("[AUTO] 启动全自动除草，开始寻找杂草...")

    def stop_auto(self):
        if self.state != "MANUAL":
            self.esp.send("STOP")
            self.state = "MANUAL"
            self.auto_mode = None
            self.grab_step = 0
            self.weed_step = 0
            self.approach_timeout = 0
            self.lost_target_frames = 0
            print("[AUTO] 已切回手动模式")

    def visual_servo_drive(self, cx, frame_width):
        """
        视觉伺服核心算法：动态居中
        """
        center_x = frame_width / 2
        
        # 死区设定：中心 50% 区域均为直行，防止频繁摇头
        left_thresh = center_x * 0.75  
        right_thresh = center_x * 1.25 
        
        self.last_seen_x = cx 

        # ================= 核心修复 =================
        # 根据日志，你的底盘左右接反了。
        # 这里我们在软件层面上把发给单片机的指令反转过来！
        if cx < left_thresh:
            cmd = "LEFT"  # 目标在左，原本发 LEFT，现在改为发 RIGHT 抵消接线错误
            print(f"[DEBUG] 目标(X:{cx:.0f}) 在左边 -> 发送 {cmd} ")
        elif cx > right_thresh:
            cmd = "RIGHT"   # 目标在右，原本发 RIGHT，现在改为发 LEFT 抵消接线错误
            print(f"[DEBUG] 目标(X:{cx:.0f}) 在右边 -> 发送 {cmd} ")
        else:
            cmd = "FORWARD"
            print(f"[DEBUG] 目标(X:{cx:.0f}) 已居中 -> 发送 {cmd} (前进！)")

        return cmd

    def update(self, target_info, sonar_dist, frame_width, vision_obstacles, sensor_data):
        if self.state == "MANUAL": 
            return
            
        now = time.time()

        # ==================== 1. 采摘逻辑 ====================
        if self.auto_mode == "FRUIT":
            if self.state == "SEARCHING":
                if target_info:
                    print("[AUTO-FRUIT] 锁定果实！开始靠近...")
                    self.esp.send("STOP")
                    self.state = "APPROACHING"
                    self.approach_timeout = 0
                    self.lost_target_frames = 0
                elif now - self.last_cmd_time > 0.3:
                    cmd = "RIGHT" if self.last_seen_x < (frame_width/2) else "LEFT" # 搜寻也反转
                    self.esp.send(cmd)
                    self.last_cmd_time = now

            elif self.state == "APPROACHING":
                # 【修复】目标丢失抗抖动机制
                if not target_info:
                    self.lost_target_frames += 1
                    if self.lost_target_frames > 15: # 容忍连续 15 帧（约 1 秒）没看到目标
                        print("[WARNING] 目标彻底丢失，重新搜索！")
                        self.state = "SEARCHING"
                        self.approach_timeout = 0
                        self.esp.send("STOP")
                    return # 暂时没看到，跳过这一帧，保持前进状态
                else:
                    self.lost_target_frames = 0 # 看到了就清零容忍计数器
                
                self.approach_timeout += 1
                if self.approach_timeout > APPROACH_TIMEOUT_FRAMES:
                    print("[WARNING] 靠近耗时太久超时，重新搜索！")
                    self.state = "SEARCHING"
                    self.approach_timeout = 0
                    self.esp.send("STOP")
                    return

                # 优先判定：到达抓取距离
                if 0 < sonar_dist <= TARGET_GRAB_DIST:
                    print(f"[AUTO-FRUIT] 距离达标({sonar_dist}cm)，开始抓取！")
                    self.esp.send("STOP")
                    self.state, self.grab_step, self.action_time = "GRABBING", 0, now
                    return

                # 视觉伺服驱动
                if now - self.last_cmd_time > 0.2: 
                    nav_cmd = self.visual_servo_drive(target_info[0], frame_width)
                    self.esp.send(nav_cmd)
                    self.last_cmd_time = now

            elif self.state == "GRABBING":
                if self.grab_step == 0 and now - self.action_time > 0.5:
                    self.esp.send("ARM_DROP"); self.action_time, self.grab_step = now, 1
                elif self.grab_step == 1 and now - self.action_time > 1.5:
                    self.esp.send("ARM_STRETCH"); self.action_time, self.grab_step = now, 2
                elif self.grab_step == 2 and now - self.action_time > 1.5:
                    self.esp.send("ARM_GRIP"); self.action_time, self.grab_step = now, 3
                elif self.grab_step == 3 and now - self.action_time > 1.0:
                    self.esp.send("ARM_RAISE"); self.action_time, self.grab_step = now, 4
                elif self.grab_step == 4 and now - self.action_time > 1.5:
                    print("[AUTO-FRUIT] 抓取完成，准备倒车返航！")
                    self.state, self.action_time = "RETURNING", now

            elif self.state == "RETURNING":
                if now - self.action_time < RETURN_TIME:
                    if now - self.last_cmd_time > 0.3:
                        self.esp.send("BACKWARD")
                        self.last_cmd_time = now
                else:
                    self.esp.send("STOP")
                    self.esp.send("ARM_RELEASE")
                    print("[AUTO-FRUIT] 任务结束，切回手动模式")
                    self.state, self.auto_mode = "MANUAL", None

        # ==================== 2. 除草逻辑 (对称设计) ====================
        elif self.auto_mode == "WEED":
            if self.state == "WEED_SEARCHING":
                if target_info:
                    print("[AUTO-WEED] 锁定杂草！开始靠近...")
                    self.esp.send("STOP")
                    self.state = "WEED_APPROACHING"
                    self.approach_timeout = 0
                    self.lost_target_frames = 0
                elif now - self.last_cmd_time > 0.3:
                    cmd = "RIGHT" if self.last_seen_x < (frame_width/2) else "LEFT"
                    self.esp.send(cmd)
                    self.last_cmd_time = now

            elif self.state == "WEED_APPROACHING":
                if not target_info:
                    self.lost_target_frames += 1
                    if self.lost_target_frames > 15:
                        print("[WARNING] 杂草彻底丢失，重新搜索！")
                        self.state = "WEED_SEARCHING"
                        self.approach_timeout = 0
                        self.esp.send("STOP")
                    return
                else:
                    self.lost_target_frames = 0
                
                self.approach_timeout += 1
                if self.approach_timeout > WEED_APPROACH_TIMEOUT_FRAMES:
                    print("[WARNING] 靠近耗时太久超时，重新搜索！")
                    self.state = "WEED_SEARCHING"
                    self.approach_timeout = 0
                    self.esp.send("STOP")
                    return
                
                if 0 < sonar_dist <= TARGET_WEED_DIST:
                    print(f"[AUTO-WEED] 距离达标({sonar_dist}cm)，开始除草！")
                    self.esp.send("STOP")
                    self.state, self.weed_step, self.action_time = "WEED_REMOVING", 0, now
                    return

                if now - self.last_cmd_time > 0.2:
                    nav_cmd = self.visual_servo_drive(target_info[0], frame_width)
                    self.esp.send(nav_cmd)
                    self.last_cmd_time = now

            elif self.state == "WEED_REMOVING":
                if self.weed_step == 0 and now - self.action_time > 0.5:
                    self.esp.send("ARM_DROP"); self.action_time, self.weed_step = now, 1
                elif self.weed_step == 1 and now - self.action_time > 1.5:
                    self.esp.send("ARM_STRETCH"); self.action_time, self.weed_step = now, 2
                elif self.weed_step == 2 and now - self.action_time > 1.5:
                    self.esp.send("ARM_GRIP"); self.action_time, self.weed_step = now, 3
                elif self.weed_step == 3 and now - self.action_time > 1.0:
                    self.esp.send("ARM_RAISE"); self.action_time, self.weed_step = now, 4
                elif self.weed_step == 4 and now - self.action_time > 1.5:
                    self.state, self.action_time = "WEED_RETURNING", now

            elif self.state == "WEED_RETURNING":
                if now - self.action_time < WEED_RETURN_TIME:
                    if now - self.last_cmd_time > 0.3:
                        self.esp.send("BACKWARD")
                        self.last_cmd_time = now
                else:
                    self.esp.send("STOP")
                    self.esp.send("ARM_RELEASE")
                    print("[AUTO-WEED] 任务结束，切回手动模式")
                    self.state, self.auto_mode = "MANUAL", None