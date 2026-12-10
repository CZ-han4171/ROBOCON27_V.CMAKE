#pragma once

#include "uart_statemachine.hpp"

class uart_board_sample : public UartDevice{
public:

    struct sample {
        std::size_t sub;
        std::size_t pub;
    };

    uart_board_sample(UartStateMachine& manger, uint8_t id):UartDevice(id),manger_(manger){}

    void sendStruct(sample& T){
        manger_.sendStruct(T,id_);
    };

    void onRx(const uint8_t* data, uint8_t len) override {

    };

private:
    UartStateMachine& manger_;
};