#ifndef ERROR_CODE_H
#define ERROR_CODE_H

#include <string>
#include <unordered_map>
#include <stdexcept>
#include <sstream>

namespace QwheelErrorCode {
    // 错误码定义
    enum Code : int {
        // 成功状态码
        SUCCESS = 0,
        
        // 系统错误 (10000-19999)
        SYSINITERR = 10000,  // 系统初始化异常
        SWCTRLMODE = 10001,  // 模式切换异常
        AUTOPLAN_CONNECT_ERROR = 10002,  // 模式切换异常
        LOAD_TASK_CONNECT_ERR = 10003,


        // 组件错误 (1000-9999)
        ARM_DISCONNECT = 1000,       // 手臂未连接
        CHASSIS_DISCONNECT = 2000,   // 底盘未连接
        VISION_DISCONNECT = 3000,    // 视觉未连接
        GRIPPER_DISCONNECT = 4000,   // 夹爪未连接
        BRIDGE_DISCONNECT = 5000,    // bridge连接
        
        // 远程模式
        REMOTE_UNINIT_POS = 300001, // 遥操作设备未初始化
    };
    std::string getMessage(Code code);

    // QwheelError异常类 - 支持int和枚举类型的错误码
    class QwheelError : public std::runtime_error {
    private:
        int errorCode;
        std::string customMessage;
        mutable std::string combinedMessage; // 缓存组合后的错误信息

    public:
        // 使用int类型错误码的构造函数
        explicit QwheelError(int code) 
            : std::runtime_error(""), errorCode(code), customMessage("") {}
            
        // 使用枚举类型错误码的构造函数
        explicit QwheelError(Code code) 
            : QwheelError(static_cast<int>(code)) {}
            
        // 使用int类型错误码和自定义消息的构造函数
        QwheelError(int code, const std::string& message) 
            : std::runtime_error(""), errorCode(code), customMessage(message) {}
            
        // 使用枚举类型错误码和自定义消息的构造函数
        QwheelError(Code code, const std::string& message) 
            : QwheelError(static_cast<int>(code), message) {}

        // 返回错误码
        int getErrorCode() const noexcept {
            return errorCode;
        }

        // 返回原始错误消息（自定义或预定义）
        std::string getErrorMessage() const noexcept {
            if (!customMessage.empty()) {
                return customMessage;
            }
            return QwheelErrorCode::getMessage(static_cast<Code>(errorCode));
        }

        // 重写what()方法，返回组合后的错误信息
        const char* what() const noexcept override {
            if (combinedMessage.empty()) {
                std::ostringstream oss;
                oss << "[错误码: " << errorCode << "] " << getErrorMessage();
                combinedMessage = oss.str();
            }
            return combinedMessage.c_str();
        }
    };
    
    // 获取错误信息
    inline std::string getMessage(Code code) {
        static const std::unordered_map<int, std::string> errorMap = {
            {static_cast<int>(SUCCESS), "操作成功"},
            {static_cast<int>(SYSINITERR), "系统初始化异常"},
            {static_cast<int>(SWCTRLMODE), "模式切换异常，无法切换"},
            {static_cast<int>(ARM_DISCONNECT), "机械臂未连接"},
            {static_cast<int>(CHASSIS_DISCONNECT), "底盘未连接"},
            {static_cast<int>(VISION_DISCONNECT), "视觉系统未连接"},
            {static_cast<int>(GRIPPER_DISCONNECT), "夹爪未连接"},
            {static_cast<int>(BRIDGE_DISCONNECT), "Bridge未连接"},
            {static_cast<int>(REMOTE_UNINIT_POS), "遥操作设备未初始化"}
        };
        
        auto it = errorMap.find(static_cast<int>(code));
        return it != errorMap.end() ? it->second : "未知错误(" + std::to_string(static_cast<int>(code)) + ")";
    }
}

#endif // ERROR_CODE_H
