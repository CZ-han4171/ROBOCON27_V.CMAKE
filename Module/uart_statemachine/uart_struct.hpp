#pragma once

#include "uart_statemachine.hpp"
#include "block_picker_task.h"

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