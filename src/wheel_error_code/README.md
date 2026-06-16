
## 编译测试

```sh
# build and test
colcon build --packages-select wheel_error_code
colcon test --packages-select wheel_error_code --event-handlers console_cohesion+

# 只进行单元测试
cd src/wheel_error_code
python3 -m pytest test/test_error_code.py -v
```

## 模块设计说明

wheel_error_code模块管理整个项目所有模块的错误码信息，如sytem/bridge等。

错误信息维护在配置文件 `config/error_code.yaml`，开发者根据需要可以自行扩展。


`error_code.yaml`部分代码：

```yaml
01_SYSTEM:
  errors:
    1:
      key: "HEARTBEAT_ERROR"
      title_zh: "System节点心跳异常"
      title_en: "System node heartbeat error"
      description_zh: "System节点心跳异常，可能是节点崩溃或未启动引起的。"
      description_en: "The System node heartbeat error, possibly due to node crash or not started."
      solution_zh: "查看节点是否存活"
      solution_en: "Check if the node is alive"
    1000:
      key: "UNKNOWN_ERROR"
      title_zh: "系统未知错误"
      title_en: "Unknown system error"
      description_zh: "节点发生了未知错误，具体原因请参考额外信息。"
      description_en: "An unknown system error occurred. Please refer to extra information for details."
      solution_zh: "查看额外信息以获取详情"
      solution_en: "Refer to Extra Info for details"
```


一个错误信息包含：

模块编号（01~99）+ 错误代码（XXXX）+ key(代码中的枚举名称) + 错误标题 +  预定义的详细报错信息 + 错误解决方法

### 模块编号

01~99，当前System占用01，Bridge占用02，Arm_Driver占用10，99是给二次开发时候用。其他模块开发者可以自行添加上去

### 错误代码(xxxx)

0~9999(十进制)，其中0默认是没有错误，不需要在配置文件中定义，1000统一规定为模块的UNKNOWN_ERROR。

注意前面不要补零，如 0009 这种，因为00在解析的时候会被解析成8进制，从而造成问题

最新展示的错误码是 **模块编号** + **错误代码**，如10001表示system模块的心跳异常，20001表示Bridge模块的心跳异常

### key

为了方便代码中使用，key会被用于生成c++和python枚举中的key值。以 system模块为例，编译包后，会在对应的头文件中生成枚举类：


`error_code_types.hpp`

```cpp
namespace wheel_error_code
{

enum class SystemErrorCode : int
{
  kSuccess = 0,
  kHeartbeatError = 10001,
  kUnknownError = 11000,
};

}  // namespace wheel_error_code
```

`error_code_types.py`

```python

@unique
class SystemErrorCode(IntEnum):
    SUCCESS = 0
    HEARTBEAT_ERROR = 10001
    UNKNOWN_ERROR = 11000
```


注意字符串key不能包含空格等，否则解析会有问题。


### 错误标题 +  预定义的详细报错信息 + 错误解决方法

都需要预定义好，c++和python都提供了单例类，可以根据枚举值获得这些预定义好的东西。


---

### 与common包中的error关系

与`common/src/arm_common`中的msg为例

```ros.msg
#ArmInfo.msg
int32 heartbeat
utils_common/ErrorPair[] error_map

```

```ros.msg
# ErrorPair.msg
uint32 error_code
string error_msg
```


`ErrorPair`中的error_code等价于 **模块编号** + **错误代码**，如10001
`ErrorPair`中的error_msg 表示额外的报错信息，不需要重复额外传递上面提到的(错误标题 +  预定义的详细报错信息 + 错误解决方法)。如某个错误是CPU超温，配置文件中预定义的报错信息可能就是：CPU超温，但我们可以在error_msg中放当前的cpu温度或者cpu模块抛出来的报错信息。



## 用法

参考 `src/example.cpp` 和 `python/wheel_error_code/example.py`


### 用法：cpp包

`package.xml`

```xml
<depend>wheel_error_code</depend>
```

`CMakeLists.txt`

```CMake
find_package(wheel_error_code REQUIRED)
add_executable(test_example src/example.cpp)
ament_target_dependencies(test_example wheel_error_code)
```

demo代码参考: `src/example.cpp`


### 用法：python包


`package.xml`

```xml
<depend>wheel_error_code</depend>
```

demo代码参考: `python/wheel_error_code/example.py`


### 新增 error_code方法

修改`config/error_code.yaml`, 如新增夹爪模块的报错信息


```yaml
20_GRIPPER:
  errors:
    1:
      key: "HEARTBEAT_ERROR"
      title_zh: ""
      title_en: ""
      description_zh: ""
      description_en: ""
      solution_zh: ""
      solution_en: ""
    2:
      key: "LEFT_LIMIT"
      title_zh: "左夹爪行程超限"
      title_en: ""
      description_zh: ""
      description_en: ""
      solution_zh: ""
      solution_en: ""
    1000:
      key: "UNKNOWN_ERROR"
      title_zh: ""
      title_en: ""
      description_zh: ""
      description_en: ""
      solution_zh: ""
      solution_en: ""
```

之后重新编译下 wheel_error_code这个包，然后相关头文件就会新增这些枚举类。