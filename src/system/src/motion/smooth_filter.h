#include <queue>
#include <stdexcept>

class MeanSmoother {
private:
    std::queue<double> dataQueue;  // 存储数据的队列
    int windowSize;                // 滑动窗口大小
    double currentSum;             // 当前队列中所有元素的和，用于快速计算平均值

public:
    // 构造函数：默认窗口大小为10，支持自定义大小
    MeanSmoother(int size = 5) : windowSize(size), currentSum(0.0) {
        if (size <= 0) {
            throw std::invalid_argument("窗口大小必须为正数（默认值为10）");
        }
    }

    // 初始化方法，将队列中所有值初始化为指定的double值
    void init(double value) {
        // 清空队列
        while (!dataQueue.empty()) {
            dataQueue.pop();
        }
        currentSum = 0.0;

        // 填充队列（数量为windowSize，默认10）
        for (int i = 0; i < windowSize; ++i) {
            dataQueue.push(value);
            currentSum += value;
        }
    }

    // 更新方法：在队列尾部插入新值，移除头部值，返回当前队列的平均值
    double update(double joint) {
        // 检查队列是否已正确初始化
        if (dataQueue.size() != windowSize) {
            throw std::runtime_error("均值平滑器尚未正确初始化，请先调用init方法");
        }

        // 移除头部元素并从总和中减去
        double oldValue = dataQueue.front();
        dataQueue.pop();
        currentSum -= oldValue;

        // 添加新元素到尾部并加到总和中
        dataQueue.push(joint);
        currentSum += joint;

        // 返回平均值
        return currentSum / windowSize;
    }
};
