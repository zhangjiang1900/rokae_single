#ifndef QWHEEL_LOGGER_H
#define QWHEEL_LOGGER_H

#include <iostream>
#include <fstream>
#include <string>
#include <mutex>
#include <chrono>
#include <iomanip>
#include <ctime>
#include <sstream>
#include <queue>
#include <condition_variable>
#include <atomic>
#include <thread>
#include <memory>

class QwheelLogger {
public:
    // 删除拷贝构造函数和赋值运算符
    QwheelLogger(const QwheelLogger&) = delete;
    QwheelLogger& operator=(const QwheelLogger&) = delete;

    // 获取单例实例的静态方法
    static QwheelLogger& getInstance(const std::string &folderPath = "") {
        static QwheelLogger instance(folderPath);
        return instance;
    }

    void logWrite(const std::string &message) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // 如果未初始化，不记录日志
        if (!logFile_.is_open()) {
            return;
        }
        
        // 构建完整的日志条目
        std::ostringstream oss;
        oss << currentDateTime() << " - " << message;
        
        // 将日志条目添加到队列
        messageQueue_.push(oss.str());
        
        // 通知工作线程有新消息
        cv_.notify_one();
    }

    void flush() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (logFile_.is_open()) {
            logFile_.flush();
        }
    }

private:
    std::string filePath_;
    std::ofstream logFile_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::queue<std::string> messageQueue_;
    std::thread workerThread_;
    std::atomic<bool> running_{true};

    // 私有构造函数和析构函数
    explicit QwheelLogger(const std::string &folderPath) {
        if (!folderPath.empty()) {
            filePath_ = getLogFileName(folderPath);
            logFile_.open(filePath_, std::ios::app);
            if (!logFile_) {
                throw std::runtime_error("Failed to open log file: " + filePath_);
            }
            
            // 启动工作线程
            workerThread_ = std::thread([this] { worker(); });
        }
    }

    ~QwheelLogger() {
        running_ = false;
        cv_.notify_one();
        
        if (workerThread_.joinable()) {
            workerThread_.join();
        }
        
        if (logFile_.is_open()) {
            logFile_.close();
        }
    }

    void worker() {
        while (running_) {
            std::unique_lock<std::mutex> lock(mutex_);
            
            // 等待新消息或退出信号
            cv_.wait(lock, [this] { return !messageQueue_.empty() || !running_; });
            
            // 处理所有待处理的消息
            while (!messageQueue_.empty()) {
                if (logFile_.is_open()) {
                    logFile_ << messageQueue_.front() << std::endl;
                }
                messageQueue_.pop();
            }
            
            // 确保日志立即写入磁盘
            logFile_.flush();
        }
    }

    std::string currentDateTime() {
        auto now = std::chrono::system_clock::now();
        auto now_c = std::chrono::system_clock::to_time_t(now);
        std::tm local_tm = *std::localtime(&now_c);

        std::ostringstream oss;
        oss << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S");
        return oss.str();
    }

    std::string getLogFileName(const std::string &folderPath) {
        auto now = std::chrono::system_clock::now();
        auto now_c = std::chrono::system_clock::to_time_t(now);
        std::tm local_tm = *std::localtime(&now_c);

        std::ostringstream oss;
        oss << folderPath << "/qwheel_log_" << std::put_time(&local_tm, "%Y-%m-%d") << ".txt";
        return oss.str();
    }
};

#endif // QWHEEL_LOGGER_H
