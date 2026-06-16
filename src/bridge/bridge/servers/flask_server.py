from flask import Flask, request, jsonify
from datetime import datetime, timezone
from werkzeug.serving import make_server
import threading
import time
import json

from .base_server import SysB_Server
from ..utils import logger


class SysB_Server_Flask():
    def __init__(self, port=5001, name="Flask_Socket_Server"):
        self.port = port
        self.app = Flask(name)
        self._register_routes()
        self.server = None
        self.thread = None

        self.robot_state = {
            "robotId": "QW001",
            "robotName": "城服机器人",
            "onlineStatus": None,
            "batteryLevel": None,
            "currentState": None,
            "errorCode": None,
            "errorMessage": None,
            "currentTask": None,
            "position": None,
            "lastUpdatedTime": self._utc_now(),
        }

        

    def _utc_now(self):
        """返回ISO格式UTC时间字符串"""
        return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")

    def _make_response(self, code=0, message="success", data=None):
        return jsonify({
            "code": code, 
            "message": message, 
            "data": data
        })


    def _register_routes(self):
        app = self.app

        @app.route("/task/start", methods=["POST"])
        def start_task():
            # req = request.json or {}
            # task_id = req.get("taskId")
            # task_type = req.get("taskType", "generic")

            # if not task_id:
            #     return self._make_response(1001, "参数错误")
            logger.info("[FLASK] /task/start 接收到请求")
            if self.robot_state["currentState"] == "running":
                return self._make_response(1003, "已有任务在执行，无法启动新任务")

            
            msg = {'command': 'start'} 
            self.parser.parse(msg)

            return self._make_response(0, "任务启动命令发送成功")

        @app.route("/task/stop", methods=["POST"])
        def stop_task():
            # req = request.json or {}
            # task_id = req.get("taskId")

            # if not task_id:
            #     return self._make_response(1001, "参数错误")

            if self.robot_state["currentState"] not in ["running", "paused"]:
                return self._make_response(1003, "当前无任务可停止")
            
            msg = {'command': 'stop'}
            self.parser.parse(msg)

            return self._make_response(0, "任务停止命令发送成功")

        @app.route("/task/pause", methods=["POST"])
        def pause_task():
            # req = request.json or {}
            # task_id = req.get("taskId")

            # if not task_id:
            #     return self._make_response(1001, "参数错误")

            if self.robot_state["currentState"] != "running":
                return self._make_response(1003, "当前无运行中的任务可暂停")
            
            msg = {'command': 'pause'}
            self.parser.parse(msg)

            return self._make_response(0, "任务暂停命令发送成功")
        

        @app.route("/task/resume", methods=["POST"])
        def resume_task():
            # req = request.json or {}
            # task_id = req.get("taskId")

            # if not task_id:
            #     return self._make_response(1001, "参数错误")

            if self.robot_state["currentState"] != "paused":
                return self._make_response(1003, "当前任务未暂停，无法恢复")
                        
            msg = {'command': 'reset'}
            self.parser.parse(msg)

            return self._make_response(0, "任务恢复命令发送成功")
        

        @app.route("/robot/status", methods=["GET"])
        def get_status():
            sys_info, latest_info = self.parser.extract_status()
            self.robot_state = self.update_state(sys_info, latest_info)

            if self.robot_state["onlineStatus"] == "offline":
                return self._make_response(
                    1002,
                    "机器人不在线",
                    {
                        "robotId": self.robot_state["robotId"],
                        "onlineStatus": "offline",
                        "lastSeenTime": self._utc_now(),
                    },
                )
            return self._make_response(0, "success", self.robot_state)
        
    def _map_state(self, arg):
        mode_map = { 1: "running",  2: "paused", 3: "stop" }
        res = mode_map[arg]
        return res
    
    def _map_online(self, arg):
        res = 'online' if arg == 2 else 'offline'
        return res
    
    def update_state(self, sys_info, latest_info):
        self.robot_state = {
            "robotId": "QW001",
            "robotName": "城服机器人",
            "onlineStatus": self._map_online(sys_info.get('sys',{}).get('ctrl_mode')),
            "batteryLevel": latest_info.get('chassis', {}).get('battery'),
            "currentState": self._map_state(sys_info.get('sys',{}).get('running_mode')),
            "errorCode": sys_info.get('sys',{}).get('error_list'),
            "errorMessage": sys_info.get('sys',{}).get('msg'),
            "currentTask": latest_info.get('task',{}).get('current_task'),
            "position": latest_info.get('chassis',{}).get('pose'),
            "lastUpdatedTime": self._utc_now(),
        }


    def run(self):
        if self.server is not None:
            logger.info(f"[FLASK] 已在运行，端口 {self.port}")
            return
        self.server = make_server("0.0.0.0", self.port, self.app)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        logger.info(f'[FLASK] 启动成功，端口 {self.port}')
