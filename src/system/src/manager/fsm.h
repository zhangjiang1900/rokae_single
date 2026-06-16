#pragma once

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <stdexcept>
#include <chrono> 
#include "qwheel_data.h"


using namespace std;


namespace Plan
{
    class PlanBaseClass;
}

namespace MNG
{

    class FsmClass
    {
    public:
        // 获取单例实例
        static FsmClass &instance();

        // 添加计划状态
        void addInit(Plan::PlanBaseClass &plan, const int &key, const std::string &name = "free", bool enforce = true);
        void addIdle(Plan::PlanBaseClass &plan, const int &key, const std::string &name = "idle", bool enforce = true);
        void addErr(Plan::PlanBaseClass &plan, const int &key, const std::string &name = "err", bool enforce = true);
        void addCommon(Plan::PlanBaseClass &plan, const int &key, const std::string &name, bool enforce);
        int count = 0;


        // 初始化和执行步骤
        void init();
        void step(QWheel::inputStruct &in, QWheel::outputStruct &out);

        // 获取当前状态名称
        const std::string &whoNow() const;

        // 强制切换状态
        bool enforceSwitchWithoutHighCmd(const int &tgtPlanKey, const std::string &switchReason);
        bool enforceSwitchWithoutHighCmd(const std::string &tgtPlanName, const std::string &switchReason);

    private:
        // 禁止外部实例化和拷贝
        FsmClass();
        FsmClass(const FsmClass &) = delete;
        FsmClass &operator=(const FsmClass &) = delete;

        // 存储计划状态的结构体
        struct PlanState
        {
            int key;
            Plan::PlanBaseClass *plan;
            std::string name;
            bool enforce;

            PlanState(int k, Plan::PlanBaseClass *p, const std::string &n, bool e)
                : key(k), plan(p), name(n), enforce(e) {}
        };

        // 内部数据
        std::vector<PlanState> plans;
        std::map<int, size_t> key_index;
        std::map<std::string, size_t> name_index;

        std::chrono::steady_clock::time_point time_start; 
        int time_out=15;


        int size, id, id_next, key_old, id_old;
        bool switch_flag,first_step,bye_flag;
        Plan::PlanBaseClass *cur_plan,*next_plan;
        void add(Plan::PlanBaseClass &plan,const int& key,const string& name,bool enforce);
    };
} // namespace MNG
