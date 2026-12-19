/**
 * @file fsm_task.cpp
 * @author ErenH
 * @brief 全局比赛流程状态机
 * @version 0.2
 * @date 2026-11-27
 *
 * 
 * @note 状态树：
 *
 *      Root
 *       ├─ Disabled        急停 / 遥控失联 / 未就绪：输出全零
 *       ├─ Idle            待命：底盘不动，等比赛阶段
 *       └─ Running{
 *               WaitCmd        
 *               PickExtend    
 *               PickBack       
 *               PlaceExtend   
 *               PlaceBack      
 */

#define HFSM2_DISABLE_TYPEINDEX
#include <hfsm2/machine.hpp>

#include "fsm_task.h"
#include "rm_pocket.hpp"
#include "topic_pool.h"
#include "topics.hpp"
#include "block_picker_task.h"

volatile uint8_t g_fsm_cmd  = 0;   // 1=PickExtend 2=PickBack 3=PlaceExtend 4=PlaceBack
volatile uint8_t g_fsm_stop = 0;
volatile uint8_t g_fsm_stage = 0;
volatile uint32_t g_fsm_beat = 0;

osThreadId_t FsmTaskHandle;

#include <cmath>

namespace {



//  Context：状态之间、状态与任务之间共享的数据
struct FsmContext {
   
    bool  rc_alive   = false;
    bool  estop      = false;
    int   stage      = 0;        // 0=待命 1=自动
   
    pub_chassis_cmd cmd{};
};


// 结构声明：编译期就固定下来，运行时不能增删状态
//    PeerRoot：根下面的几个并列分支
//    Composite：子状态机，同一时刻只有一个孩子活着

using M = hfsm2::MachineT<hfsm2::Config::ContextT<FsmContext&>>;

struct Disabled;
struct Idle;
struct Running;
struct WaitCmd;
struct PickExtend;
struct PickBack;
struct PlaceExtend;
struct PlaceBack;


using FSM = M::PeerRoot<
    Disabled,
    Idle,
    M::Composite<Running, WaitCmd, PickExtend, PickBack, PlaceExtend, PlaceBack>
>;
// 事件：遥控掉线，边沿事件适合用 react()
struct RcLostEvent {};

struct Disabled : FSM::State {
    void enter(Control& control) {
        control.context().cmd = pub_chassis_cmd{};   
    }
    void update(FullControl& control) {
        const auto& x = control.context();
        if (x.estop || !x.rc_alive) return;
        control.changeTo<Idle>();
    }
};



struct Idle : FSM::State {
    void enter(Control& control) {
        control.context().cmd = pub_chassis_cmd{};
    }
    void update(FullControl& control) {
        auto& x = control.context();
        x.cmd = pub_chassis_cmd{};
        if (x.estop) { control.changeTo<Disabled>(); return; }
        if (x.stage != 0) control.changeTo<Running>();
    }
    void react(const RcLostEvent&, EventControl& control) {
        control.changeTo<Disabled>();
    }
    using FSM::State::react; 
};


struct Running : FSM::State {
    void update(FullControl& control) {
        const auto& x = control.context();

        if (x.estop)
        {
            control.changeTo<Disabled>();
            return;
        }
        if (x.stage == 0)
        {
           control.changeTo<Idle>();
           return;
        }
        if (x.stage == 1)
        {
            control.changeTo<WaitCmd>(); 
            return;
        }   
    }
    void react(const RcLostEvent&, EventControl& control) {
        control.changeTo<Disabled>();
    }
    using FSM::State::react;
};

struct WaitCmd : FSM::State {
    void update(FullControl& control) {
         if (g_fsm_stop) { BlockPickerCmd::Stop(); g_fsm_stop = 0; return; }
        if (g_fsm_cmd == 1)      { g_fsm_cmd = 0; control.changeTo<PickExtend>(); }
        else if (g_fsm_cmd == 2) { g_fsm_cmd = 0; control.changeTo<PickBack>(); }
        else if (g_fsm_cmd == 3) { g_fsm_cmd = 0; control.changeTo<PlaceExtend>(); }
        else if (g_fsm_cmd == 4) { g_fsm_cmd = 0; control.changeTo<PlaceBack>(); }
    }
};

struct PickExtend : FSM::State {
    void enter(Control& control) {
        BlockPickerCmd::Start(BlockPicker::Action::kPickExtend, 1.57f, 0.199f, 0.120f); 
    }
    void update(FullControl& control) {
        if (BlockPickerCmd::Fault())     control.changeTo<WaitCmd>();
        else if (BlockPickerCmd::Done()) control.changeTo<WaitCmd>();
    }
};

struct PickBack : FSM::State {
    void enter(Control& control) {
        BlockPickerCmd::Start(BlockPicker::Action::kPickBack,  1.57f, 0.199f, 0.120f);
    }
    void update(FullControl& control) {
        if (BlockPickerCmd::Fault())     control.changeTo<WaitCmd>();
        else if (BlockPickerCmd::Done()) control.changeTo<WaitCmd>();
    }
};

struct PlaceExtend : FSM::State {
    void enter(Control& control) {
        BlockPickerCmd::Start(BlockPicker::Action::kPlaceExtend, 1.57f, 0.120f, 0.100f);
    }
    void update(FullControl& control) {
        if (BlockPickerCmd::Fault())     control.changeTo<WaitCmd>();
        else if (BlockPickerCmd::Done()) control.changeTo<WaitCmd>();
    }
};

struct PlaceBack : FSM::State {
        void enter(Control& control) {
            BlockPickerCmd::Start(BlockPicker::Action::kPlaceBack, 1.57f, 0.199f, 0.140f);
    }
    void update(FullControl& control) {
        if (BlockPickerCmd::Fault())     control.changeTo<WaitCmd>();
        else if (BlockPickerCmd::Done()) control.changeTo<WaitCmd>();
    }
};


//实例与通信
FsmContext g_context{};
FSM::Instance g_fsm{g_context};  

TypedTopicSubscriber<pub_RM_Data>     g_rm_sub("rm", 8);
TypedTopicPublisher<pub_chassis_cmd>  fsm_chassis_cmd("fsm_chassis_cmd");
pub_RM_Data g_rm{};

}  // namespace

// 调试器 watch 窗口里看状态用
volatile float fsm_watch[9] = {0};


void fsmTask(void *argument) {
    (void)argument;

    constexpr TickType_t kRcTimeout = pdMS_TO_TICKS(500);
    TickType_t currentTime = xTaskGetTickCount();
    TickType_t rcUpdateTime = currentTime - kRcTimeout - 1;
    
    for (;;) {
        const TickType_t now = xTaskGetTickCount();

        
        if (g_rm_sub.TryGet(&g_rm)) {
            rcUpdateTime = now;
            g_context.estop  = (g_rm.swA == RM_2_POS_SW_State_t::DOWN);
           
            switch (g_rm.swD) {
                case RM_2_POS_SW_State_t::UP:     g_context.stage = 0; break;
                case RM_2_POS_SW_State_t::DOWN:   g_context.stage = 1; break;
            }
        }
              
        /*const bool alive_now = (now - rcUpdateTime) <= kRcTimeout;
        if (g_context.rc_alive && !alive_now) {
            g_fsm.react(RcLostEvent{});  
        }
        g_context.rc_alive = alive_now;*/
         // Ozone 手动覆盖（没有遥控器时用）
        if (g_fsm_stage != 0)
        {
            // 调试模式：完全绕开遥控器
            g_context.stage    = 1;
            g_context.rc_alive = true;
            g_context.estop    = false;
        }
        else
        {
            const bool alive_now = (now - rcUpdateTime) <= kRcTimeout;
            if (g_context.rc_alive && !alive_now) {
                g_fsm.react(RcLostEvent{});
            }
            g_context.rc_alive = alive_now;
        }
        
        g_fsm.update();
        ++g_fsm_beat;
        fsm_chassis_cmd.Publish(g_context.cmd);

        fsm_watch[0] = g_fsm.isActive<Disabled>() ? 1.0f : 0.0f;
        fsm_watch[1] = g_fsm.isActive<Idle>() ? 1.0f : 0.0f;
        fsm_watch[2] = g_fsm.isActive<Running>() ? 1.0f : 0.0f;
        fsm_watch[3] = g_fsm.isActive<WaitCmd>() ? 1.0f : 0.0f;
        fsm_watch[4] = g_fsm.isActive<PickExtend>() ? 1.0f : 0.0f;
        fsm_watch[5] = g_fsm.isActive<PickBack>() ? 1.0f : 0.0f;
        fsm_watch[6] = g_fsm.isActive<PlaceExtend>() ? 1.0f : 0.0f;
        fsm_watch[7] = g_fsm.isActive<PlaceBack>() ? 1.0f : 0.0f;
        fsm_watch[8] = g_fsm.isActive<Running>() ? 1.0f : 0.0f;

        vTaskDelayUntil(&currentTime, pdMS_TO_TICKS(5));
    }
}