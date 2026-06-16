import json
import threading
from .utils import logger, RateLimiter
from typing import Dict, Any, List, Union

class Parser:
    def __init__(self, ros_client):
        self.ros_client = ros_client
        self.current_ctrl_mode = 2  # 默认为 auto 模式（对应 ctrl_mode=2）
        self.lock = threading.RLock()
        self.command_rate_limiter = RateLimiter(max_calls=100, time_window=1.0)
        logger.info("Parser initialized")

    def parse(self, data: str) -> Dict[str, Any]:
        if not self.command_rate_limiter.allow():
            logger.warning("Parser rate limit exceeded")
            return {"status": "error", "message": "Rate limit exceeded"}
        
        with self.lock:
            try:
                msg = json.loads(data)
                command = msg.get('command')
                if command == 'switch':
                    target_mode = msg.get('target')
                    if target_mode not in ['manual', 'auto', 'idle', 'VR']:
                        return {"status": "error", "message": "Invalid target mode"}
                    # new_ctrl_mode = 1 if target_mode == 'manual' else 2
                    self.send_to_system('SRV', target_mode)
                    return {"status": "ok", "message": "Control mode switch command sent"}
                elif command == "reload_task":
                    task_name = msg.get('task_name')
                    self.send_to_system('SRV', task_name)
                    return {"status": "ok", "message": "load task command sent"}
                elif command == 'bag_convert':
                    arg = {
                        "bag_dir": msg.get("bag_dir"),
                        "output_dir": msg.get("output_dir")
                    }
                    self.send_to_system('SRV', command, arg)
                    return {"status": "ok", "message": "bag convert command sent"}
                elif command == 'homing':
                    arg = {
                        "joints_left": msg.get("joints_left"),
                        "joints_right": msg.get("joints_right"),
                        "waist": msg.get("waist")
                    }
                    self.send_to_system('PUB', command, arg)
                    return {"status": "ok", "message": "homing command sent"}               
                elif command in ['start', 'stop', 'pause', 'reset']:
                    self.send_to_system('SRV', command)
                    return {"status": "ok", "message": "Command forwarded to system"}
                elif command in ['enable', 'disable']:
                    self.send_to_system('SRV', command)
                    return {"status": "ok", "message": "Command forwarded to system"}
                elif command == 'gripper':
                    side = msg.get('side')
                    control = msg.get('control')
                    if side not in ['L', 'R'] or control not in ['open', 'close']:
                        return {"status": "error", "message": "Parameter error"}
                    self.send_to_system('SRV', f"gripper_{side}_{control}")
                    return {"status": "ok", "message": "Command forwarded to system"}
                elif command == 'move':
                    vel = msg.get('x')
                    ang = msg.get('y')
                    self.send_to_system('PUB', command, arg = [vel, ang])
                    return {"status": "ok", "message": "Command forwarded to system"}
                elif command == 'arm':
                    side = msg.get('side')
                    control = msg.get('control')
                    val = msg.get('val')
                    valid_controls = ["X", "Y", "Z", "RX", "RY", "RZ"]
                    if side not in ['L', 'R'] or control not in valid_controls:
                        return {"status": "error", "message": "Robot arm parameter error"}
                    self.send_to_system('PUB', command, arg = {"side":side, "control": control, "val": val})
                    return {"status": "ok", "message": "Command forwarded to system"}
                else:
                    return {"status": "error", "message": "Invalid command"}
            except json.JSONDecodeError:
                return {"status": "error", "message": "JSON parsing failed"}
            except Exception as e:
                logger.error(f"[PARSER] Processing failed: {type(e).__name__}, {e}")
                return {"status": "error", "message": f"Internal error: {e}"}

    def send_to_system(self, type, command, arg=None):
        # self.command_queue.put(command)  # 放入队列
        try:
            if type == "SRV":
                result = self.ros_client.send_command(command, arg)
                if isinstance(result, dict):  # 确保结果是字典
                    return result
                else:
                    raise ValueError(f"Unexpected result type: {type(result)}")
            elif type == "PUB":
                result = self.ros_client.pub_command(command, arg)
                if isinstance(result, dict):  
                    return result
                else:
                    raise ValueError(f"Unexpected result type: {type(result)}")
        except Exception as e:
            logger.error(f"[SEND_TO_SYSTEM] Lock or call failed: {e}")
            return {"status": "error", "message": f"Internal error: {e}"}
    

    def parse_flask(self, command):
        if self.ros_client.current_ctrl_mode == 2:
            logger.info(f"[FORWARD FROM FLASK] Command:", {command})
            return self.send_to_system(command)
        else:
            return {"status": "error", "message": "Current mode is not auto, start/stop/pause commands not allowed"}

    def extract_status(self):
        return self.ros_client.sys_status_info, self.ros_client.latest_info
