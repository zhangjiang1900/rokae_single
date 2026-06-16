import json
from .utils import logger

class JSONReader:
    """JSON配置文件读取器"""
    
    def __init__(self, config_path: str):
        self.config_path = config_path
        self.data_vr = {}
        self.load()
    
    def load(self):
        """加载JSON配置文件"""
        try:
            with open(self.config_path, 'r', encoding='utf-8') as f:
                self.data_vr = json.load(f)
        except FileNotFoundError:
            logger.error(f"Warning: Config file {self.config_path} not found, using defaults")
            self.data_vr = self._get_default_config()
    
    def save(self):
        """保存JSON配置文件"""
        with open(self.config_path, 'w', encoding='utf-8') as f:
            json.dump(self.data_vr, f, indent=4, ensure_ascii=False)
    
    def get_value(self, key_path: str, default=None):
        """获取配置值，支持点分隔的路径"""
        keys = key_path.split('.')
        current = self.data_vr
        
        try:
            for key in keys:
                current = current[key]
            return current
        except (KeyError, TypeError):
            return default
    
    def set_value(self, key_path: str, value):
        """设置配置值"""
        keys = key_path.split('.')
        current = self.data_vr
        
        for key in keys[:-1]:
            if key not in current:
                current[key] = {}
            current = current[key]
        
        current[keys[-1]] = value
    
    def _get_default_config(self):
        """获取默认配置"""
        return {
            "Network_config": {
                "VR_rev": {
                    "IP": "0.0.0.0",
                    "Port": 9999
                },
                "VR_broadcast": {
                    "IP": "255.255.255.255",
                    "Port": 9998
                },
                "connect_fail_cnt": 10
            },
            "pub_phase": 0.01,
            "publish_raw_data": False,
            "left_init_pos": [0.0, 0.0, 0.0],
            "left_init_ZYXeuler": [0.0, 0.0, 0.0],
            "right_init_pos": [0.0, 0.0, 0.0],
            "right_init_ZYXeuler": [0.0, 0.0, 0.0],
            "func_key_mapping": {
                "init_left_arm": {
                    "key": "Button_A",
                    "value": 1,
                    "Trigger": "short"
                },
                "init_right_arm": {
                    "key": "Button_B",
                    "value": 1,
                    "Trigger": "short"
                },
                "left_arm_action": {
                    "key": "Button_LT",
                    "value": -1,
                    "Trigger": "continuous"
                },
                "right_arm_action": {
                    "key": "Button_RT",
                    "value": -1,
                    "Trigger": "continuous"
                },
                "left_grab_action": {
                    "key": "Button_LB",
                    "value": 1,
                    "Trigger": "continuous"
                },
                "right_grab_action": {
                    "key": "Button_RB",
                    "value": 1,
                    "Trigger": "continuous"
                }
            }
        }