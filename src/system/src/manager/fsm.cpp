#include "fsm.h"
#include "plan.h"
#include <iostream>
#include <sstream>

namespace MNG
{

    // 单例实现
    FsmClass &FsmClass::instance()
    {
        static FsmClass singleton;
        return singleton;
    }

    // 私有构造函数
    FsmClass::FsmClass()
    {
        size = 0;
        id = 0;
        id_next = -1;
        key_old = 99;
        switch_flag = false;
        bye_flag = false;
        first_step = true;
        plans.reserve(16);
    }

    // 添加计划状态
    void FsmClass::addInit(Plan::PlanBaseClass &plan, const int &key, const std::string &name, bool enforce)
    {
        if (!plans.empty())
        {
            throw std::runtime_error("FSM: addInit must be called first!");
        }

        if (key != -1)
        {
            throw std::runtime_error("FSM: Key must be = -1!");
        }

        if (key_index.find(key) != key_index.end())
        {
            throw std::runtime_error("FSM: Duplicate key found!");
        }

        if (name_index.find(name) != name_index.end())
        {
            throw std::runtime_error("FSM: Duplicate name found!");
        }
        add(plan, key, name, enforce);
        cur_plan = &plan;
        next_plan = &plan;
    }

    void FsmClass::addIdle(Plan::PlanBaseClass &plan, const int &key, const std::string &name, bool enforce)
    {
        if (plans.size() != 1)
        {
            throw std::runtime_error("FSM: addIdle must be called after addInit!");
        }
        add(plan, key, name, enforce);
    }

    void FsmClass::addErr(Plan::PlanBaseClass &plan, const int &key, const std::string &name, bool enforce)
    {
        if (plans.size() != 2)
        {
            throw std::runtime_error("FSM: addErr must be called after addIdle!");
        }
        add(plan, key, name, enforce);
    }

    void FsmClass::addCommon(Plan::PlanBaseClass &plan, const int &key, const std::string &name, bool enforce)
    {
        if (plans.size() < 3)
        {
            throw std::runtime_error("FSM: addInit/addIdle/addErr must be called first!");
        }

        if (name.size() > 15)
        {
            throw std::runtime_error("FSM: Plan name length exceeds 15 characters!");
        }

        if (key < 1)
        {
            throw std::runtime_error("FSM: Key must be >= 1!");
        }

        if (key_index.find(key) != key_index.end())
        {
            throw std::runtime_error("FSM: Duplicate key found!");
        }

        if (name_index.find(name) != name_index.end())
        {
            throw std::runtime_error("FSM: Duplicate name found!");
        }
        add(plan, key, name, enforce);
    }

    // 初始化FSM
    void FsmClass::init()
    {
        for (auto &it : plans)
        {
            it.plan->init();
        }
        cur_plan = plans[0].plan;
        next_plan = cur_plan;
        id = 0;
        id_next = -1;
        switch_flag = false;
        bye_flag = false;
        first_step = true;
    }

    void FsmClass::step(QWheel::inputStruct &in, QWheel::outputStruct &out)
    {
        try
        {

            
            // 首次执行处理（保持不变）
            if (first_step)
            {
                key_old = in.bridge.ctrl_mode = 99;
                bool hey_success = cur_plan->hey(in, out);
                time_start = std::chrono::steady_clock::now();
                std::cout << ">> FSM: 首次启动等待hey完成,超时时间： " << time_out
                          << "秒，当前模式: " << plans[0].name
                          << " key_old: " << key_old
                          << ", in.bridge.ctrl_mode: " << in.bridge.ctrl_mode \
                          << " bye_flag: " << bye_flag << " switch_flag: " << switch_flag << std::endl;
                bye_flag = false;
                first_step = false;
            }
            // 命令键处理（保持不变）
            if (in.bridge.ctrl_mode != key_old && id != 0)
            {
                key_old = in.bridge.ctrl_mode;
                bye_flag = true;
                std::cout << ">> FSM: 接收到新的mode 从： " << key_old << " 到 " << in.bridge.ctrl_mode \
                << " bye_flag: " << bye_flag << " switch_flag: " << switch_flag << std::endl;
            }
            // if (count % 1000 == 0)
            // {
            //     std::cout << ">> FSM: in.bridge.ctrl_mode: " << in.bridge.ctrl_mode
            //               << ", in.bridge.running_mode: " << in.bridge.running_mode
            //               << ", in.task.running_state: " << in.task.running_state
            //               << ", bye_flag: " << bye_flag
            //               << ", switch_flag: " << switch_flag
            //               << ", id: " << id
            //               << ", id_next: " << id_next
            //               << ", key_old: " << key_old
            //               << std::endl;
            // }
            count++;
            if (bye_flag && in.bridge.ctrl_mode > 0)
            {
                auto it = key_index.find(in.bridge.ctrl_mode);
                if (it != key_index.end())
                {
                    int tmp_id = it->second;
                    if (static_cast<size_t>(tmp_id) != id)
                    {
                        if (plans[static_cast<size_t>(tmp_id)].enforce)
                        {
                            std::cout << ">> FSM: 强制切换plan 从: " << plans[id].name
                                      << " 到 " << plans[static_cast<size_t>(tmp_id)].name << std::endl;
                            id = static_cast<size_t>(tmp_id);
                            switch_flag = true;
                            bye_flag = false;
                            return;
                        }
                        else
                        {
                            std::cout << ">> FSM: 尝试切换从: " << plans[id].name << " 到 " << plans[tmp_id].name << std::endl;
                            if (!plans[id].plan->bye(in))
                            {
                                auto now = std::chrono::steady_clock::now();
                                auto duration = std::chrono::duration_cast<std::chrono::seconds>(now - time_start).count();
                                if (duration > time_out)
                                {
                                    std::cout << ">> FSM: bye超时,已等待 " << duration << "秒(超时阈值" << time_out << "秒),取消切换,保持 "
                                              << plans[id].name << std::endl;
                                    switch_flag = false;
                                    bye_flag = false;
                                    return;
                                }
                            }
                            else
                            {
                                std::cout << ">> FSM: 当前plan---" << plans[id].name << " bye成功 " << std::endl;
                                id_next = static_cast<int>(tmp_id);
                                time_start = std::chrono::steady_clock::now();
                                id = id_next;
                                switch_flag = true;
                                bye_flag = false;
                                return;
                            }
                        }
                    }
                    // else
                    // {
                    //     std::cout << ">> FSM: 复切换,原id: " << id
                    //               << " 新id: " << tmp_id << std::endl;
                    // }
                }
                // else
                // {
                //     std::cout << ">> FSM: 未找到 " << in.bridge.ctrl_mode << std::endl;
                // }
            }

            // 状态切换处理（保持不变）
            if (switch_flag)
            {
                if (plans[id].plan->hey(in, out))
                {
                    std::cout << ">> FSM: 成功进入 " << plans[id].name << std::endl;
                    switch_flag = false;
                    bye_flag = false;
                    return;
                }
                else
                {
                    auto now = std::chrono::steady_clock::now();
                    auto duration = std::chrono::duration_cast<std::chrono::seconds>(now - time_start).count();
                    if (duration > time_out)
                    {
                        id = 1; // 默认切换到idle状
                        switch_flag = true;
                        std::cout << ">> FSM: 进入 " << plans[id].name << " 超时,已等待 " << duration
                                  << "秒(超时阈值" << time_out << "秒),回退到： " << plans[id].name << std::endl;
                    }
                    return;
                }
            }
            try
            {
                if (plans[id].plan->run(in, out))
                {
                    // 正常完成：切换到下一个计划（保持原有逻辑）
                    if (id_next == -1)
                    {
                        id_next = 1; // 默认切换到idle状态
                    }
                    id_next = -1;
                    switch_flag = false;
                    bye_flag = true;
                    // if (count % 1000 == 0)
                        std::cout << ">> 准备退出 " << std::endl;
                    time_start = std::chrono::steady_clock::now();
                }
            }
            catch (const std::exception &e)
            {
                std::cout << "plan: " << id << "发生错误 " << e.what() << std::endl;
            }

            // 更新输出信息
            out.sys.step = count;
            out.sys.ctrl_mode = plans[id].key;
            strcpy(out.sys.plan_name, plans[id].name.data());
        }
        catch (QwheelErrorCode::QwheelError &e)
        {
            int err_code = e.getErrorCode();
            string err_msg = e.getErrorMessage();
            std::cout << "捕获错误，错误码：" << err_code << std::endl;
            std::cout << "错误信息：" << err_msg << std::endl;
            std::cout << "完整信息：" << e.what() << std::endl;
            out.sys.error_list[err_code] = err_msg;
        }
    }

    // 获取当前状态名称
    const std::string &FsmClass::whoNow() const
    {
        return plans[id].name;
    }

    // 强制切换状态
    bool FsmClass::enforceSwitchWithoutHighCmd(const int &tgtPlanKey, const std::string &switchReason)
    {
        auto it = key_index.find(tgtPlanKey);
        if (it != key_index.end())
        {
            size_t targetIndex = it->second;
            if (targetIndex != id)
            {
                std::cout << ">> FSM: Programatically forced switch from " << plans[id].name
                          << " to " << plans[targetIndex].name
                          << ". Reason: " << switchReason << std::endl;

                id_next = targetIndex;
                switch_flag = true;
                return true;
            }
        }
        return false;
    }

    bool FsmClass::enforceSwitchWithoutHighCmd(const std::string &tgtPlanName, const std::string &switchReason)
    {
        auto it = name_index.find(tgtPlanName);
        if (it != name_index.end())
        {
            int tmpId = it->second;
            if (tmpId != id)
            {
                std::cout << ">> FSM: 程序内强制 " << plans[id].name
                          << " 切换为 " << plans[tmpId].name
                          << ". 原因: " << switchReason << std::endl;
                next_plan = plans[tmpId].plan;
                id = tmpId;
                switch_flag = true;
                return true;
            }
        }
        return false;
    }

    void FsmClass::add(Plan::PlanBaseClass &plan, const int &key, const string &name, bool enforce)
    {
        if (name.size() > 15)
        {
            stringstream ss;
            ss << "fsm: 所add的plan其name长度不可>15,name=" << name;
        }
        if (key < 1)
        {
            stringstream ss;
            ss << "fsm: add()的key不可<1!";
        }
        auto it = key_index.find(key);
        if (it != key_index.end())
        {
            stringstream ss;
            ss << "fsm: add()的key重复,key=" << key;
        }
        auto itt = name_index.find(name);
        if (itt != name_index.end())
        {
            stringstream ss;
            ss << "fsm: add()的name重复,name=" << name; // name需要enforce switch用,不能重复
            ss << "\n>> 若需要为同一plan添加不同key而产生name重复,可将第二次添加的name稍作修改！\n===\n";
        }
        key_index.insert(pair<int, int>(key, size));
        name_index.insert(pair<string, int>(name, size));
        plans.emplace_back(key, &plan, name, enforce);
        plan.plan_name = name;
        size++;
    }

} // namespace MNG
