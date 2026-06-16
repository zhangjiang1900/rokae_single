#TaskInfo.msg
bool online
int32 current_state # 1: 运行  2: 暂停  3: 停止  和·sys_info·中的running_mode是相同的
int32 current_step
bool task_running  # 运行/未运行
string current_task

