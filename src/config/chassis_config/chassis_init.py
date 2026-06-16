
import time
import os
import sys

INSTALL_PATH = "~/q_wheel/install"
_PKG_PATH = os.path.join(INSTALL_PATH, "chassis/lib/python3.10/site-packages")
PKG_PATH = os.path.expanduser(_PKG_PATH)

if os.path.exists(PKG_PATH):
    sys.path.insert(0, PKG_PATH)
else:
    raise FileNotFoundError(f"Package path not found: {PKG_PATH}, please build the package first.")


from chassis.chassis_api import ChassisAPI


def main():
    print("请确保机器人已经移动到初始点，且周围无障碍物，初始化定位过程中机器人会原地旋转")
    user_ready = input("输入 'y' 开始初始化定位，输入其他任意键退出: ").strip().lower()
    if user_ready != 'y':
        print("用户取消操作，程序退出。")
        return
    
    map_name = input("请输入地图名称：").strip()
    if not map_name:
        print("输入无效，程序退出。")
        return

    print("开始初始化定位")
    
    wheel_config_home = os.environ.get("WHEEL_CONFIG_HOME")
    if wheel_config_home is None or wheel_config_home == "":
        task_config_dir = "~/q_wheel/src/config/chassis_config"
    else:
        task_config_dir = os.path.join(wheel_config_home, "config/chassis_config")

    chassis = ChassisAPI(task_config_dir)
    successed = chassis.init_pose(map_name)
    if successed:
        for i in range(1, 6):
            successed2 = chassis.init_pose_result()
            if successed2:
                print("初始化定位成功")
                break
            else:
                time.sleep(5)
        else:
            successed3 = chassis.use_map('in')
            if successed3:
                successed4 = chassis.use_map(map_name)
                if successed4:
                    print("初始化定位失败,导航已重启")
                else:
                    print("初始化定位失败,导航重启失败，请联系开发人员")
            else:
                print("初始化定位失败,导航重启失败，请联系开发人员")
    else:
        print("初始化定位未正常运行")


if __name__ == "__main__":
    main()