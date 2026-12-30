#pragma once

#include "uart_statemachine.hpp"
#include "block_picker_task.h"
#include <cmath>
#include <cstring>

class uart_board_sample : public UartDevice{
public:

    struct sample {
        uint8_t sub;
        uint8_t pub;
    };

    uart_board_sample(UartStateMachine& manger, uint8_t id):UartDevice(id),manger_(manger){}

    void sendStruct(sample T){
        manger_.sendStruct(T,id_);
    };

    void onRx(const uint8_t* data, uint8_t len) override {

    };

private:
    UartStateMachine& manger_;
};

class Camera : public UartDevice{
public:
    struct Data
    {
        uint8_t id;
        uint8_t color;
        bool valid1;
        bool valid2;
        bool valid3;
        float area;
        float angle;
        float center;
    };

    struct Frame {
        Data slots[2];
    };

    Camera(UartStateMachine& manager, uint8_t id)
        : UartDevice(id), manger_(manager){}

    void sendStruct(Data data) {
        manger_.sendStruct(data, id_);
    }

    void onRx(const uint8_t* data, uint8_t len) override {
        float payload[14];
        if (!data || len != sizeof(payload)) return;
        std::memcpy(payload, data, sizeof(payload));

        Frame frame{};
        for (uint8_t color = 0; color < 2; ++color) {
            const float* p = payload + 7 * color;
            for (unsigned i = 1; i <= 3; ++i) {
                if (p[i] != 0.0f && p[i] != 1.0f) return;
                if (p[i] == 1.0f && !std::isfinite(p[i+3])) return;
            }
            frame.slots[color] = {id_, color, p[1] == 1, p[2] == 1, p[3] == 1,
                p[1] ? p[4] : 0.0f, p[2] ? p[5] : 0.0f, p[3] ? p[6] : 0.0f};
        }
        message_ = frame;
        updated_ = true;
    }

    bool getMessage(Frame& frame)
    {
        if (!updated_) return false;
        frame = message_;
        updated_ = false;
        return true;
    }

    Data getMessage(uint8_t color = 0) const {
        return color < 2 ? message_.slots[color] : Data{};
    }
private:
    UartStateMachine& manger_;
    bool updated_ = false;
    Frame message_{};
};

class CentralControl_ArmSkyandBall : public UartDevice{
public:
    struct Command
    {
        uint8_t id;
        uint8_t teamcolor;
        uint8_t target_type;
        uint8_t target_action;
        bool isPermitted;
    };

    CentralControl_ArmSkyandBall(UartStateMachine& manager, uint8_t id)
        : UartDevice(id), manger_(manager){}

    void sendStruct(Command command) {
        manger_.sendStruct(command, id_);
    }

    void onRx(const uint8_t* data, uint8_t len) override
    {
        if(!data || len != sizeof(command_)-1) return;
        std::memcpy(&command_.teamcolor, data, sizeof(command_)-1);
        updated_ = true;
    }

    bool getMessage(Command& command)
    {
        if(!updated_) return false;
        command = command_;
        updated_ = false;
        return true;
    }

private:
    UartStateMachine& manger_;
    bool updated_ = false;
    Command command_{};
};

class uart_picker_cmd : public UartDevice {
public:
    struct Payload {
        uint8_t part;    // 0=extend 1=align 2=lift 3=pump
        uint8_t cmd;
    };

    uart_picker_cmd(UartStateMachine& mgr, uint8_t id)
        : UartDevice(id), mgr_(mgr) {}

    void onRx(const uint8_t* data, uint8_t len) override {
        if (len != sizeof(Payload)) return;
        Payload p{};
        std::memcpy(&p, data, sizeof(Payload));
        BlockPickerCmd::Manual(p.part, p.cmd);
    }

private:
    UartStateMachine& mgr_;
};
