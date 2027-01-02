#pragma once

#include "LR1121_Regs.h"
#include "LR1121.h"

class LR1121Hal
{
public:
    static LR1121Hal *instance;

    LR1121Hal();

    void init();
    void enableInterrupts();
    void end();
    void reset(bool bootloader = false);
    bool answers(SX12XX_Radio_Number_t radioNumber);
    bool resetHanging(bool anyway);
#if defined(MURMUR_ENCRYPT)
    /// In flight a chip that hangs must not hold up the slots. While the chips are set up, some commands take their time
    void setInFlight(bool yes) { inFlight = yes; }
#else
    void setInFlight(bool) {}
#endif

    void ICACHE_RAM_ATTR WriteCommand(uint16_t opcode, SX12XX_Radio_Number_t radioNumber);
    void ICACHE_RAM_ATTR WriteCommand(uint16_t opcode, uint8_t *buffer, uint8_t size, SX12XX_Radio_Number_t radioNumber);

    void ICACHE_RAM_ATTR ReadCommand(uint8_t *buffer, uint8_t size, SX12XX_Radio_Number_t radioNumber);

    bool ICACHE_RAM_ATTR WaitOnBusy(SX12XX_Radio_Number_t radioNumber);

    static ICACHE_RAM_ATTR void dioISR_1();
    static ICACHE_RAM_ATTR void dioISR_2();
    void (*IsrCallback_1)();
    void (*IsrCallback_2)();

private:
    static constexpr uint8_t HANGS = 25; // so many timeouts in a row
    static constexpr uint32_t START_US = 300000; // a chip that starts is busy for 230 ms
    uint8_t busyTimeouts[2] = {};
    uint32_t busySince[2] = {};
    bool inFlight = false;
    bool ICACHE_RAM_ATTR WaitOnPin(int pin, uint8_t &timeouts, uint32_t &since);
};
