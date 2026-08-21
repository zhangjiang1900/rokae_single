

## 使用限制

### 库共享内存特性 

cpp版本的共享内存的特性

`Data::dataCenterClass& dc = Data::dataCenterClass::instance();`

第一次创建共享内存的时候，会将共享内存的内容都清零。之后有其他进程attach到这里的话，不会执行清零。

在析构的时候，如果当前没有其他进程attach这个共享内存，则会删除共享内存。


python版本的共享内存特性参考了cpp版本的特性(仅用于内部测试)

包放在 `src/wheel_utils/src/tools/shm_py_tools`

使用方法参考：

`shm_manual_set.py`

`shm_manual_get.py`

特性参考了cpp版本进行开发

### 使用方法

当前部署环境还没更新，需要手动安装下：

```sh
sudo pip3 install sysv-ipc
```
待后续系统环境更新后，此依赖无需手动安装


```sh
colcon build --packages-up-to wheel_utils
source install/setup.bash
cd install/wheel_utils/local/lib/python3.10/dist-packages/shm_py_tools
python3 shm_toolkit.py
```

![](./shm_monitor.png)

每个共享内存都提供了当前值和设置值，当前值默认是400ms刷新一次，整体采用滚动条显示。

**User Current**表示将当前值赋值给写入面板，这样子不需要我们手动把每个值复制进去
**Write xxx**表示将设置值写入到共享内存中


注意事项：

1. vscode通过ssh远程到主控的docker中，打开界面会比较慢和卡
2. 在主控中用docker打开界面速度正常
3. 建议一次只开一个界面
4. 退出界面推荐用软件右上角的关闭按钮，比直接Ctrl+C好
5. 如果共享内存使用异常，可能有多个地方进行了set，或者是打开了多个界面等。必要的时候可以重启重置整体。


### 其他小工具

python读写脚本demo:

```sh
cd install/wheel_utils/local/lib/python3.10/dist-packages/shm_py_tools
# 用脚本写
# python3 shm_manual_set.py

# 用脚本读
# python3 shm_manual_get.py
```

cpp读写小工具
```sh
cd install/wheel_utils/lib/wheel_utils
ls

# 手动写
# 对应代码：shm_manual_set.cpp
# ./shm_manual_set

# 手动读
# 对应代码：shm_manual_get.cpp
# ./shm_manual_get
```

注意这几个是模板，临时测试请不要修改模板