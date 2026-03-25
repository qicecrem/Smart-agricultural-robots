# -*- coding: utf-8 -*-
import socket
import time
import threading
import queue
import select
import json

class ESP32Client:
    def __init__(self, ip, port, is_sensor_client=False):
        self.ip = ip
        self.port = port
        self.is_sensor_client = is_sensor_client  
        self.sock = None
        self.cmd_queue = queue.Queue(maxsize=10)
        self.running = True
        self.thread = None      
        
        self.sonar_dist = 0.0  
        self.ldr_adc = 0
        self.light_percent = 0.0
        self.soil_adc = 0
        self.soil_moisture = 0.0
        self.data_lock = threading.Lock()
        
        self.connect()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def connect(self):
        try:
            if self.sock: self.sock.close()
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(1.0)
            self.sock.connect((self.ip, self.port))
            print(f"[INFO] 已连接至 ESP32 ({self.ip}:{self.port})")
        except Exception as e:
            self.sock = None

    def send(self, cmd):
        if not self.is_sensor_client:
            try:
                self.cmd_queue.put(cmd, timeout=0.1)
            except queue.Full:
                pass

    def get_sonar_dist(self):
        with self.data_lock: return self.sonar_dist
    
    def get_sensor_data(self):
        with self.data_lock:
            return {
                "ldr_adc": self.ldr_adc,
                "light_percent": self.light_percent,
                "soil_adc": self.soil_adc,
                "soil_moisture": self.soil_moisture
            }

    def _parse_sensor_json(self, data: str):
        try:
            sensor_data = json.loads(data)
            with self.data_lock:
                self.ldr_adc = sensor_data.get("ldr_adc", self.ldr_adc)
                self.light_percent = sensor_data.get("light_percent", self.light_percent)
                self.soil_adc = sensor_data.get("soil_adc", self.soil_adc)
                self.soil_moisture = sensor_data.get("soil_moisture", self.soil_moisture)
        except Exception:
            pass # 忽略解析错误

    def _loop(self):
        while self.running:
            if not self.sock:
                time.sleep(1)
                self.connect()
                continue
            try:
                ready_to_read, _, _ = select.select([self.sock], [], [], 0.02)
                if ready_to_read:
                    data = self.sock.recv(1024).decode('utf-8', errors='ignore').strip()
                    if not data: raise ConnectionResetError("连接关闭")
                    
                    if self.is_sensor_client:
                        # 【修复】防止TCP粘包，按换行符分割处理 JSON
                        lines = data.split('\n')
                        for line in lines:
                            line = line.strip()
                            if line.startswith('{'):
                                self._parse_sensor_json(line)
                    else:
                        if "SONAR:" in data:
                            lines = data.split('\n')
                            for line in reversed(lines):
                                if line.startswith("SONAR:"):
                                    try:
                                        with self.data_lock:
                                            self.sonar_dist = float(line.split(":")[1])
                                    except ValueError: pass
                                    break
                
                if not self.is_sensor_client and not self.cmd_queue.empty():
                    cmd = self.cmd_queue.get_nowait()
                    self.sock.sendall((cmd + "\n").encode('utf-8'))
                    self.cmd_queue.task_done()

            except Exception:
                self.sock = None

    def close(self):
        self.running = False
        if self.sock: self.sock.close()