#define HFSM2_DISABLE_TYPEINDEX
#include <hfsm2/machine.hpp>
#include "auto_fsm.hpp"
#include "auto_route.hpp"
#include "chassis_solution.hpp"
#include "chassis_types.hpp"
#include "topic_pool.hpp"
#include "uart_struct.hpp"

extern pub_chassis_cmd chassis_pub_cmd;
extern pub_chassis_lift_cmd chassis_lift_pub_cmd;
extern pub_chassis_lift_feedback chassis_lift_feedback;
extern OmniChassisAxis<4> OmniChassisAxis_solve;
extern uart_LandPicker_cmd land_picker;
extern uart_SkyAndBallPicker_cmd sky_ball_picker;
extern uart_BoardDone board_done;
extern float control_dt;

inline constexpr float kLandTimeout_s = 5.0f;
inline constexpr float kSkyTimeout_s  = 10.0f;

struct AutoContext
{
    uint8_t step = 0;       // 当前 kRoute 下标
    float timer = 0.0f;     // Delay 用
    uint32_t done_base = 0; // 发完要等done的计数线
    bool armed = false;
    float wait_t = 0.0f;
};

using AutoM = hfsm2::MachineT<hfsm2::Config::ContextT<AutoContext&>>;

struct Move; struct Arrive1; struct Arrive2; struct Delay; struct Climb; struct Finished; struct Slope;
using AutoFSM = AutoM::PeerRoot<Move, Arrive1, Arrive2, Delay, Climb, Slope, Finished>;

void send_action(PickAction a) {
    switch (a) {
        case PickAction::Land_41: land_picker.sendStruct({4, 1}); break;
        case PickAction::Land_43: land_picker.sendStruct({4, 3}); break;
        case PickAction::Land_44: land_picker.sendStruct({4, 4}); break;
        case PickAction::Land_45: land_picker.sendStruct({4, 5}); break;
        case PickAction::Sky_11:  sky_ball_picker.sendStruct({1, 1, true}); break;
        case PickAction::Sky_12:  sky_ball_picker.sendStruct({1, 2, true}); break;
        case PickAction::None:
        default: break;
    }
}

inline float action_timeout_s(PickAction a) {
    switch (a) {
        case PickAction::Land_41:
        case PickAction::Land_43:
        case PickAction::Land_44:
        case PickAction::Land_45: return kLandTimeout_s;
        case PickAction::Sky_11:
        case PickAction::Sky_12:  return kSkyTimeout_s;
        case PickAction::None:
        default:                  return kLandTimeout_s;
    }
}

inline bool done_arrived(const AutoContext& ctx) {
    return board_done.getCount() != ctx.done_base;       
}

inline bool wait_timeout(AutoContext& ctx, float limit_s) {
    ctx.wait_t += control_dt;
    return ctx.wait_t >= limit_s;
}

template <class TControl>
void auto_next_step(AutoContext& ctx, TControl& control) {   
    ctx.step++;
    if (kRoute[ctx.step].type == StepType::Done) control.template restart<Finished>();
    else control.template restart<Move>();
}

template <class TControl>
void auto_after_arrive(AutoContext& ctx, const RouteStep& r, TControl& control) {
    if (r.delay_s > 0.0f) { control.template changeTo<Delay>(); return; }
    auto_next_step(ctx, control);
}

struct Move : AutoFSM::State {
   void enter(PlanControl& control) {
    AutoContext& ctx = control.context();             // 拿到共享数据
    const RouteStep& r = kRoute[ctx.step];            // 当前步的数据
    if (r.wait_enter_done) ctx.done_base = board_done.getCount();
    ctx.wait_t = 0.0f;
    if (r.on_enter != PickAction::None) send_action(r.on_enter);
    ctx.armed = false;                               
}
   void reenter(PlanControl& control) { enter(control); }
    void update(FullControl& control) {
    AutoContext& ctx = control.context();
    const RouteStep& r = kRoute[ctx.step];

    chassis_pub_cmd.mode = ChassisMode::PosCtrl;
    chassis_pub_cmd.vx = chassis_pub_cmd.vy = chassis_pub_cmd.w = 0.0f;
    chassis_pub_cmd.x = r.x; chassis_pub_cmd.y = r.y; chassis_pub_cmd.yaw = r.yaw;
    chassis_lift_pub_cmd.mode = LiftControl::COLLAPSE;

    if (!ctx.armed) {                                 
        if (!OmniChassisAxis_solve.getAxisfinish()) ctx.armed = true;
        return;                                       
    }
    if (!OmniChassisAxis_solve.getAxisfinish()) return;    

    if (r.wait_enter_done && !done_arrived(ctx)) { if (!wait_timeout(ctx, action_timeout_s(r.on_enter))) return;}
    if (r.type == StepType::Climb){ control.changeTo<Climb>(); return; }
    if (r.type == StepType::Slope){ control.changeTo<Slope>(); return; }
    if (r.on_arrive_1 != PickAction::None){ control.changeTo<Arrive1>(); return; }
    auto_after_arrive(ctx, r, control);
}
};

struct Arrive1 : AutoFSM::State {  
void enter(PlanControl& control) {
    AutoContext& ctx = control.context();
    const RouteStep& r = kRoute[ctx.step];
    ctx.done_base = board_done.getCount();  
    ctx.wait_t = 0.0f;
    send_action(r.on_arrive_1);             
}
 void update(FullControl& control) {
    AutoContext& ctx = control.context();
    const RouteStep& r = kRoute[ctx.step];
    if (r.wait_arrive_done && !done_arrived(ctx)){ if (!wait_timeout(ctx, action_timeout_s(r.on_arrive_1))) return;}
    if (r.on_arrive_2 != PickAction::None) { control.changeTo<Arrive2>(); return; }
    auto_after_arrive(ctx, r, control);
}
};

struct Arrive2 : AutoFSM::State { 
   void enter(PlanControl& control) {
    AutoContext& ctx = control.context();
    const RouteStep& r = kRoute[ctx.step];
    ctx.done_base = board_done.getCount();  
    ctx.wait_t = 0.0f;          
    send_action(r.on_arrive_2);             
}
 void update(FullControl& control) {
    AutoContext& ctx = control.context();
    const RouteStep& r = kRoute[ctx.step];
    if (r.wait_arrive_done && !done_arrived(ctx)){if (!wait_timeout(ctx, action_timeout_s(r.on_arrive_2))) return;}
    auto_after_arrive(ctx, r, control);
}
};

struct Delay : AutoFSM::State {
    void enter(PlanControl& control) {
        control.context().timer = 0.0f;         
    }
    void update(FullControl& control) {
        AutoContext& ctx = control.context();
        const RouteStep& r = kRoute[ctx.step];

        ctx.timer += control_dt;                
        if (ctx.timer < r.delay_s) return;       

        auto_next_step(ctx, control);
    }
};

struct Climb : AutoFSM::State {
    void enter(PlanControl& control) {
        control.context().armed = false;                      
        chassis_lift_pub_cmd.mode = LiftControl::AUTOUP;      
    }
    void update(FullControl& control) {
        AutoContext& ctx = control.context();
        const RouteStep& r = kRoute[ctx.step];

        chassis_pub_cmd.yaw = r.yaw;                          
        if (!ctx.armed) {
            if (!chassis_lift_feedback.is_auto_complete) ctx.armed = true;
            return;
        }
        if (!chassis_lift_feedback.is_auto_complete) return;  

        chassis_lift_pub_cmd.mode = LiftControl::COLLAPSE;   
        auto_next_step(ctx, control);
    }
};

struct Slope : AutoFSM::State {
    void enter(PlanControl& control) {
        control.context().armed = false;                      
        chassis_lift_pub_cmd.mode = LiftControl::AUTOUP;      
    }
    void update(FullControl& control) {
        AutoContext& ctx = control.context();
        const RouteStep& r = kRoute[ctx.step];

        chassis_pub_cmd.yaw = r.yaw;                          
        if (!ctx.armed) {
            if (!chassis_lift_feedback.is_auto_complete) ctx.armed = true;
            return;
        }
        if (!chassis_lift_feedback.is_auto_complete) return;  

        chassis_lift_pub_cmd.mode = LiftControl::COLLAPSE;   
        auto_next_step(ctx, control);
    }
};

struct Finished : AutoFSM::State {
    void update(FullControl& control) {
        chassis_pub_cmd.mode = ChassisMode::SpeedCtrl;
        chassis_pub_cmd.vx = chassis_pub_cmd.vy = chassis_pub_cmd.w = 0.0f;
        chassis_lift_pub_cmd.mode = LiftControl::COLLAPSE;
    }
};

static AutoContext g_auto_ctx{};
static AutoFSM::Instance g_auto_fsm{g_auto_ctx};
volatile uint8_t auto_step_watch = 0;

void auto_fsm_update(){ 
    g_auto_fsm.update();
    auto_step_watch = g_auto_ctx.step; 
}