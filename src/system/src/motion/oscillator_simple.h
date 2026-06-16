#include <iostream>

class SimpleOscillator
{
private:
    double current;
    int direction; // 1: 增加, -1: 减少

public:
    SimpleOscillator() : current(0.0), direction(1) {}
    
    double get(double start, double max_offset, double min_offset, double d)
    {
        // 计算边界
        double min_val = start - min_offset;
        double max_val = start + max_offset;
        
        // 如果当前位置不在有效范围内，重置到起点
        if (current < min_val || current > max_val)
        {
            current = start;
            direction = 1;
        }
        
        // 获取当前值
        double result = current;
        
        // 计算下一个值
        double next_val = current + direction * d;
        
        // 检查是否需要改变方向
        if (direction == 1 && next_val > max_val)
        {
            direction = -1;
            current = max_val - d;  // 从最大值往回走
            printf("从最大值往回走");
        }
        else if (direction == -1 && next_val < min_val)
        {
            direction = 1;
            current = min_val + d;  // 从最小值往上走
            printf("从最小值往上走");
        }
        else
        {
            current = next_val;
        }
        printf("result: %g, current: %g, next_val:%g, direction: %d\n",result,current,next_val,direction);
        return result;
    }
    
    // 重置函数
    void reset()
    {
        current = 0.0;
        direction = 1;
    }
};