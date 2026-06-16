import rclpy
from rclpy.action import CancelResponse
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from .task import TaskBase
from rclpy.node import Node
import time

class TestTask(TaskBase):
    def __init__(self, node: Node):
        super().__init__(node) 
        self.node = node
        self.cycle = 0
        print("TestTask 初始化成功")
        self.j1 = [0.0, -1.1, 0.0, 0.3, 0.0, 0.2, 0.0]
        self.j2 = [-0.0, -1.0, -0.0, -0.5, -0.0, -0.2, -0.0]
        self.p1l = [600, 500,  200,  0.0, 1.5707,  0.0]
        self.p1r = [600, -500, 200,  0.0, -1.5707, 0.0]
        self.p2l = [600, 500,  0.0,  0.0, 1.5707,  0.0]
        self.p2r = [600, -500, 0.0,  0.0, -1.5707, 0.0]

        self.pose1_left= [-711.43, 27.5157, 343.887, -3.0425, -1.375, 3.0091]
        self.pose1_right= [731.5922, -9.1283, 213.2118, -2.8665, 1.220, -2.8951]
        self.pose2_left= [-521.400, 14.273, 678.232, -0.0849, -1.44527, 0.0661]
        self.pose2_right= [647.6336, 19.753, 481.8073, -2.8537, 1.3273, -2.867]
    def run(self,** kwargs):
        # 自定义实现
        # self.cmd.arm_enable(True) # 机械臂使能
        count =0
        while 1:
            # self.cmd.movej(self.j1, self.j2, 0)
            # self.cmd.movej(self.j2, self.j1, 0)
            self.cmd.movel(self.pose1_left, self.pose1_right, 0)
            self.cmd.movel(self.pose2_left, self.pose2_right, 0)
            # for i in range(100):
            #     self.cmd.idle()
            #     self.cmd.idle()
            #     self.cmd.idle()
            #     self.cmd.idle()
                # count += 1
                # time.sleep(1)
            print("task running: ",count )
        print("TestTask 完成任务+1")


