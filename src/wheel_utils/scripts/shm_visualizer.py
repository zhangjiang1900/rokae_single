import sys
import sysv_ipc
import struct
import time
import numpy as np
from matplotlib import pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import RadioButtons, Button
from matplotlib import gridspec

# 忽略ftok警告
import warnings
warnings.filterwarnings("ignore", message="Use of ftok() is not recommended")

# 共享内存参数（必须与C++代码匹配）
KEY_BASE = sysv_ipc.ftok("/home", 2178)
ARM_IN_KEY = sysv_ipc.ftok("/home", 2179)
ARM_OUT_KEY = sysv_ipc.ftok("/home", 2180)

# 数据结构大小（与C++中的armStruct匹配）
ARM_STRUCT_FORMAT = "28d2?6x"
ARM_STRUCT_SIZE = struct.calcsize(ARM_STRUCT_FORMAT)

# 固定的角度显示范围 (-π 到 π)
MIN_ANGLE = -3.14
MAX_ANGLE = 3.14

class SharedMemoryReader:
    def __init__(self, key, data_size):
        self.data_size = data_size
        self.shm_size = 4 + 4 + 3 * data_size  # 4(pos) + 4(heartBeat) + 3*数据块
        try:
            self.shm = sysv_ipc.SharedMemory(key, size=self.shm_size)
        except sysv_ipc.ExistentialError:
            raise RuntimeError("共享内存不存在，请先启动C++程序")
    
    def read(self):
        raw_data = self.shm.read(self.shm_size)
        pos, heart_beat = struct.unpack("ii", raw_data[:8])
        data_offset = 8 + pos * self.data_size
        data_block = raw_data[data_offset:data_offset + self.data_size]
        # 解析armStruct: 关节、笛卡尔、左右elbow和启用标志。
        unpacked = struct.unpack(ARM_STRUCT_FORMAT, data_block)
        return {
            "left_arm": unpacked[:7],  # 左臂关节
            "right_arm": unpacked[7:14],  # 右臂关节
            "left_cart": unpacked[14:20],  # 左臂笛卡尔坐标
            "right_cart": unpacked[20:26],  # 右臂笛卡尔坐标
            "heart_beat": heart_beat
        }

def main():
    try:
        # 当前显示的手臂和关节，默认左臂和全部关节
        current_arm = "left_arm"
        current_joint = None  # None表示显示全部关节
        
        # 初始化共享内存读取器
        arm_in_reader = SharedMemoryReader(ARM_IN_KEY, ARM_STRUCT_SIZE)
        arm_out_reader = SharedMemoryReader(ARM_OUT_KEY, ARM_STRUCT_SIZE)
        
        # 使用可用的样式
        plt.style.use('seaborn')
        
        # 创建图形和网格布局
        fig = plt.figure(figsize=(10, 16))
        title = fig.suptitle('joints: target vs current (left - all joints)', fontsize=16)
        
        num_joints = 7
        max_points = 100  # 最大显示点数
        joint_labels = [f'joint {i+1}' for i in range(num_joints)]
        
        # 初始化数据存储
        time_points = []
        # 数据结构: [手臂][关节][指令/当前][数据点]
        arm_data = {
            "left_arm": [[[], []] for _ in range(num_joints)],
            "right_arm": [[[], []] for _ in range(num_joints)],
            "left_cart": [[[], []] for _ in range(6)],
            "right_cart": [[[], []] for _ in range(6)]
        }
        
        # 初始化子图和线条
        axes = []
        lines = []
        value_texts = []  # 用于显示当前值和实际值的文本
        
        # 初始布局 - 所有子图高度相同
        def create_axes(selected_idx=None):
            """创建子图，selected_idx为选中关节索引，会被拉高至3倍高度"""
            # 清除现有子图
            for ax in axes:
                ax.remove()
            axes.clear()
            lines.clear()
            value_texts.clear()
            
            # 根据选中状态设置高度比例
            if selected_idx is None:
                # 全部显示，高度相同
                gs = gridspec.GridSpec(num_joints, 1, figure=fig, hspace=0.5)
            else:
                # 选中关节高度是其他的3倍
                heights = [1.0 for _ in range(num_joints)]
                heights[selected_idx] = 3.0  # 仅修改此处，将2.0改为3.0
                gs = gridspec.GridSpec(num_joints, 1, figure=fig, hspace=0.5, height_ratios=heights)
            
            # 创建子图
            for i in range(num_joints):
                ax = fig.add_subplot(gs[i])
                axes.append(ax)
                
                # 初始化线条
                cmd_line, = ax.plot([], [], 'b-', label='target')
                curr_line, = ax.plot([], [], 'r--', label='current')
                lines.append((cmd_line, curr_line))
                
                # 添加数值显示文本框（左侧）
                text = ax.text(0.01, 0.95, "", transform=ax.transAxes, 
                              verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
                value_texts.append(text)
                
                # 配置子图
                ax.set_title(f'{joint_labels[i]}', fontsize=10)
                ax.set_ylabel('rad')
                ax.legend(loc='upper right', fontsize=8)
                ax.grid(True)
                ax.set_ylim(MIN_ANGLE, MAX_ANGLE)
                
                # 只在最后一个图设置x轴标签
                if i == num_joints - 1:
                    ax.set_xlabel('time (ms)')
                
                # 根据当前选择设置可见性
                if current_joint is not None and i != current_joint:
                    ax.set_visible(False)
        
        # 初始创建子图
        create_axes()

        # 调整布局，为按钮留出空间
        plt.tight_layout(rect=[0, 0.15, 1, 0.97])

        # 添加手臂选择单选按钮
        rax_arm = plt.axes([0.25, 0.1, 0.5, 0.03])
        radio_arm = RadioButtons(rax_arm, ('LeftArm', 'RightArm'), active=0)
        
        # 添加关节选择按钮 - 左臂
        left_joint_buttons = []
        for i in range(num_joints):
            ax = plt.axes([0.1 + i*0.07, 0.05, 0.06, 0.03])
            btn = Button(ax, f'L{i+1}', color='lightblue', hovercolor='0.975')
            left_joint_buttons.append(btn)
        
        # 添加关节选择按钮 - 右臂
        right_joint_buttons = []
        for i in range(num_joints):
            ax = plt.axes([0.1 + i*0.07, 0.01, 0.06, 0.03])
            btn = Button(ax, f'R{i+1}', color='lightgreen', hovercolor='0.975')
            right_joint_buttons.append(btn)
        
        # 添加"全部显示"按钮
        ax_all = plt.axes([0.6, 0.05, 0.15, 0.03])
        btn_all = Button(ax_all, 'All Joints', color='lightgrey', hovercolor='0.975')
        
        # 手臂选择回调函数
        def on_arm_selected(label):
            nonlocal current_arm
            current_arm = "left_arm" if label == 'LeftArm' else "right_arm"
            update_title()
        
        # 关节选择回调函数 - 调整图表高度
        def on_left_joint_selected(joint_idx):
            nonlocal current_arm, current_joint
            current_arm = "left_arm"
            current_joint = joint_idx
            radio_arm.set_active(0)  # 更新手臂选择按钮状态
            create_axes(joint_idx)  # 重新创建子图，拉高选中关节
            update_title()
            update_joint_visibility()
        
        def on_right_joint_selected(joint_idx):
            nonlocal current_arm, current_joint
            current_arm = "right_arm"
            current_joint = joint_idx
            radio_arm.set_active(1)  # 更新手臂选择按钮状态
            create_axes(joint_idx)  # 重新创建子图，拉高选中关节
            update_title()
            update_joint_visibility()
        
        # 全部显示回调函数 - 恢复正常高度
        def on_all_selected(event):
            nonlocal current_joint
            current_joint = None
            create_axes()  # 重新创建子图，所有关节高度相同
            update_title()
            update_joint_visibility()
        
        # 更新标题
        def update_title():
            arm_name = "left" if current_arm == "left_arm" else "right"
            joint_text = f" joint {current_joint+1}" if current_joint is not None else " all joints"
            title.set_text(f'joints: target vs current ({arm_name}{joint_text})')
        
        # 更新关节可见性
        def update_joint_visibility():
            for i in range(num_joints):
                if current_joint is None or i == current_joint:
                    axes[i].set_visible(True)
                    axes[i].set_title(f'{joint_labels[i]}', fontsize=10)
                else:
                    axes[i].set_visible(False)
            plt.tight_layout(rect=[0, 0.15, 1, 0.97])
        
        # 绑定事件处理函数
        radio_arm.on_clicked(on_arm_selected)
        
        for i in range(num_joints):
            left_joint_buttons[i].on_clicked(lambda event, idx=i: on_left_joint_selected(idx))
            right_joint_buttons[i].on_clicked(lambda event, idx=i: on_right_joint_selected(idx))
        
        btn_all.on_clicked(on_all_selected)

        def update(frame):
            try:
                start_time = time.time()
                
                # 从共享内存读取数据
                arm_in_data = arm_in_reader.read()
                arm_out_data = arm_out_reader.read()
                
                # 更新时间轴
                current_time = frame * 8
                time_points.append(current_time)
                if len(time_points) > max_points:
                    time_points.pop(0)
                
                # 更新左右臂数据
                for arm in ["left_arm", "right_arm", "left_cart", "right_cart"]:
                    num_elements = 7 if arm.endswith("_arm") else 6
                    for i in range(num_elements):
                        # 存储指令值和当前值
                        arm_data[arm][i][0].append(arm_in_data[arm][i])  # 指令值
                        arm_data[arm][i][1].append(arm_out_data[arm][i]) # 当前值
                        
                        # 保持数据大小
                        if len(arm_data[arm][i][0]) > max_points:
                            arm_data[arm][i][0].pop(0)
                            arm_data[arm][i][1].pop(0)
                
                # 根据当前选择的手臂和关节更新图表
                for i in range(num_joints):
                    # 只更新可见的关节
                    if current_joint is None or i == current_joint:
                        # 更新指令值和当前值的线条
                        lines[i][0].set_data(time_points, arm_data[current_arm][i][0])
                        lines[i][1].set_data(time_points, arm_data[current_arm][i][1])
                        
                        # 更新数值显示（左侧实时显示）
                        if arm_data[current_arm][i][0] and arm_data[current_arm][i][1]:
                            target_val = arm_data[current_arm][i][0][-1]
                            current_val = arm_data[current_arm][i][1][-1]
                            value_texts[i].set_text(f'Target: {target_val:.4f}\nCurrent: {current_val:.4f}')
                        
                        # 调整x轴范围
                        if time_points:
                            axes[i].set_xlim(time_points[0], time_points[-1] + 10)
                
                # 保持8ms的周期
                elapsed = (time.time() - start_time) * 1000
                if elapsed < 8:
                    time.sleep((8 - elapsed) / 1000)
                    
            except Exception as e:
                print(f"更新错误: {e}")
            
            # 返回所有可见线条用于blitting
            visible_elements = []
            for i in range(num_joints):
                if current_joint is None or i == current_joint:
                    visible_elements.extend(lines[i])
                    visible_elements.append(value_texts[i])
            return visible_elements

        ani = FuncAnimation(
            fig, 
            update, 
            interval=8,
            blit=True,
            cache_frame_data=False
        )

        plt.show()
        
    except Exception as e:
        print(f"程序错误: {e}")
        sys.exit(1)

if __name__ == "__main__":
    main()
