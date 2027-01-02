#ifndef UNIT_TEST

#include "LR1121_hal.h"
#include "LR1121_Regs.h"
#include "logging.h"
#include <SPIEx.h>

LR1121Hal *LR1121Hal::instance = NULL;

LR1121Hal::LR1121Hal()
{
    instance = this;
}

void LR1121Hal::end()
{
    detachInterrupt(GPIO_PIN_DIO1);
    if (GPIO_PIN_DIO1_2 != UNDEF_PIN)
    {
        detachInterrupt(GPIO_PIN_DIO1_2);
    }
    SPIEx.end();
    IsrCallback_1 = nullptr;
    IsrCallback_2 = nullptr;
}

void LR1121Hal::init()
{
    DBGLN("Hal Init");

    pinMode(GPIO_PIN_BUSY, INPUT);
    if (GPIO_PIN_BUSY_2 != UNDEF_PIN)
    {
        pinMode(GPIO_PIN_BUSY_2, INPUT);
    }

    pinMode(GPIO_PIN_DIO1, INPUT);
    if (GPIO_PIN_DIO1_2 != UNDEF_PIN)
    {
        pinMode(GPIO_PIN_DIO1_2, INPUT);
    }

    pinMode(GPIO_PIN_NSS, OUTPUT);
    digitalWrite(GPIO_PIN_NSS, HIGH);
    if (GPIO_PIN_NSS_2 != UNDEF_PIN)
    {
        pinMode(GPIO_PIN_NSS_2, OUTPUT);
        digitalWrite(GPIO_PIN_NSS_2, HIGH);
    }

#ifdef PLATFORM_ESP32
    SPIEx.begin(GPIO_PIN_SCK, GPIO_PIN_MISO, GPIO_PIN_MOSI, GPIO_PIN_NSS); // sck, miso, mosi, ss (ss can be any GPIO)
    gpio_pullup_en((gpio_num_t)GPIO_PIN_MISO);
    SPIEx.setFrequency(16000000);
    SPIEx.setHwCs(true);
    if (GPIO_PIN_NSS_2 != UNDEF_PIN)
    {
        pinMode(GPIO_PIN_NSS_2, OUTPUT);
        digitalWrite(GPIO_PIN_NSS_2, HIGH);
        spiAttachSS(SPIEx.bus(), 1, GPIO_PIN_NSS_2);
    }
    spiEnableSSPins(SPIEx.bus(), SX12XX_Radio_All);
#elif defined(PLATFORM_ESP8266)
    DBGLN("PLATFORM_ESP8266");
    SPIEx.begin();
    SPIEx.setHwCs(true);
    SPIEx.setBitOrder(MSBFIRST);
    SPIEx.setDataMode(SPI_MODE0);
    SPIEx.setFrequency(16000000);
#endif
}

void LR1121Hal::enableInterrupts()
{
    attachInterrupt(digitalPinToInterrupt(GPIO_PIN_DIO1), this->dioISR_1, RISING);
    if (GPIO_PIN_DIO1_2 != UNDEF_PIN)
    {
        attachInterrupt(digitalPinToInterrupt(GPIO_PIN_DIO1_2), this->dioISR_2, RISING);
    }
}

void LR1121Hal::reset(bool bootloader)
{
    DBGLN("LR1121 Reset");
    setInFlight(false);

    if (GPIO_PIN_RST != UNDEF_PIN)
    {
        if (bootloader)
        {
            pinMode(GPIO_PIN_BUSY, OUTPUT);
            digitalWrite(GPIO_PIN_BUSY, LOW);
        }
        pinMode(GPIO_PIN_RST, OUTPUT);
        digitalWrite(GPIO_PIN_RST, LOW);
        if (GPIO_PIN_RST_2 != UNDEF_PIN)
        {
            if (bootloader)
            {
                pinMode(GPIO_PIN_BUSY_2, OUTPUT);
                digitalWrite(GPIO_PIN_BUSY_2, LOW);
            }
            pinMode(GPIO_PIN_RST_2, OUTPUT);
            digitalWrite(GPIO_PIN_RST_2, LOW);
        }
        delay(1);
        digitalWrite(GPIO_PIN_RST, HIGH);
        if (GPIO_PIN_RST_2 != UNDEF_PIN)
        {
            digitalWrite(GPIO_PIN_RST_2, HIGH);
        }
        delay(300); // LR1121 busy is high for 230ms after reset.  The WaitOnBusy timeout is only 1ms.  So this long delay is required.
        if (bootloader)
        {
            pinMode(GPIO_PIN_BUSY, INPUT);
            if (GPIO_PIN_RST_2 != UNDEF_PIN)
            {
                pinMode(GPIO_PIN_BUSY_2, INPUT);
            }
            delay(100);
        }
    }

    WaitOnBusy(SX12XX_Radio_All);
}

bool LR1121Hal::answers(const SX12XX_Radio_Number_t radioNumber)
{
    uint8_t version[5] = {}; // status, hardware, type and two bytes of the firmware's version
    WriteCommand(LR11XX_SYSTEM_GET_VERSION_OC, radioNumber);
    ReadCommand(version, sizeof(version), radioNumber);
    return version[2] != 0 && version[2] != 0xFF;
}

/**
 * @brief Only a reset brings back a chip that hangs: its BUSY pin stays up, or it doesn't answer. But one that has just lost
 * its supply starts by itself, so wait for that first. After the reset the chip doesn't listen for a while, so set it up later.
 * @param anyway also a chip that seems to be ready
 * @return true if it has reset a chip
 */
bool LR1121Hal::resetHanging(const bool anyway)
{
    WaitOnBusy(SX12XX_Radio_All); // it may be back by now
    const uint32_t now = micros();
    const auto hangs = [&](const uint8_t chip, const SX12XX_Radio_Number_t radio) {
        if (anyway && busyTimeouts[chip] == 0)
            return true;
        if (now - busySince[chip] <= START_US)
            return false;
        return busyTimeouts[chip] ? busyTimeouts[chip] >= HANGS : !answers(radio) && !answers(radio); // one transfer can get lost
    };
    bool first = hangs(0, SX12XX_Radio_1);
    bool second = GPIO_PIN_NSS_2 != UNDEF_PIN && hangs(1, SX12XX_Radio_2);
    if (GPIO_PIN_RST_2 == UNDEF_PIN)
    {
        // The same pin for both: leave the other one alone if it works
        first = first && (GPIO_PIN_NSS_2 == UNDEF_PIN || second);
        second = false;
    }
    if (GPIO_PIN_RST == UNDEF_PIN || !(first || second))
    {
        return false;
    }
    busySince[0] = busySince[1] = now;
    if (first) digitalWrite(GPIO_PIN_RST, LOW);
    if (second) digitalWrite(GPIO_PIN_RST_2, LOW);
    delay(1);
    if (first) digitalWrite(GPIO_PIN_RST, HIGH);
    if (second) digitalWrite(GPIO_PIN_RST_2, HIGH);
    return true;
}

void ICACHE_RAM_ATTR LR1121Hal::WriteCommand(uint16_t command, uint8_t *buffer, uint8_t size, SX12XX_Radio_Number_t radioNumber)
{
    WORD_ALIGNED_ATTR uint8_t OutBuffer[WORD_PADDED(size + 2)] = {
        (uint8_t)((command & 0xFF00) >> 8),
        (uint8_t)(command & 0x00FF),
    };

    memcpy(OutBuffer + 2, buffer, size);

    WaitOnBusy(radioNumber);
    SPIEx.write(radioNumber, OutBuffer, size + 2);
}

void ICACHE_RAM_ATTR LR1121Hal::WriteCommand(uint16_t command, SX12XX_Radio_Number_t radioNumber)
{
    WORD_ALIGNED_ATTR uint8_t OutBuffer[WORD_PADDED(2)] = {
        (uint8_t)((command & 0xFF00) >> 8),
        (uint8_t)(command & 0x00FF)
    };

    WaitOnBusy(radioNumber);
    SPIEx.write(radioNumber, OutBuffer, 2);
}

void ICACHE_RAM_ATTR LR1121Hal::ReadCommand(uint8_t *buffer, uint8_t size, SX12XX_Radio_Number_t radioNumber)
{
    WORD_ALIGNED_ATTR uint8_t InBuffer[WORD_PADDED(size)] = {0};

    memcpy(InBuffer, buffer, size);

    WaitOnBusy(radioNumber);
    SPIEx.read(radioNumber, InBuffer, size);

    memcpy(buffer, InBuffer, size);
}

bool ICACHE_RAM_ATTR LR1121Hal::WaitOnPin(const int pin, uint8_t &timeouts, uint32_t &since)
{
    constexpr uint32_t wtimeoutUS = 2000U; // changed due to unknown issues in a small percentage of LR1121s that some
                                           // commands may have extremely long busy times during startup, exceeding 1ms
    uint32_t startTime = 0;

    while (digitalRead(pin) != LOW)
    {
#if defined(MURMUR_ENCRYPT)
        // A chip that hangs keeps its pin up for good. Don't wait for it on and on. In flight wait only once, or slots get
        // lost. Then the link wouldn't go on with the other chip, or with this one when it is back
        if (timeouts >= (inFlight ? 1 : HANGS))
        {
            if (timeouts < HANGS) timeouts++;
            return false;
        }
#endif
        // Use this time to call micros().
        uint32_t now = micros();
        if (startTime == 0) startTime = now;
        if ((now - startTime) > (inFlight ? 500U : wtimeoutUS)) // in flight no command takes longer than 0.2 ms
        {
            if (timeouts == 0) since = startTime;
            timeouts++;
            return false;
        }
    }
    timeouts = 0;
    return true;
}

bool ICACHE_RAM_ATTR LR1121Hal::WaitOnBusy(SX12XX_Radio_Number_t radioNumber)
{
    bool ready = true;
    if (radioNumber & SX12XX_Radio_1)
    {
        ready = WaitOnPin(GPIO_PIN_BUSY, busyTimeouts[0], busySince[0]);
    }
    if ((radioNumber & SX12XX_Radio_2) && GPIO_PIN_BUSY_2 != UNDEF_PIN)
    {
        ready = WaitOnPin(GPIO_PIN_BUSY_2, busyTimeouts[1], busySince[1]) && ready;
    }
    return ready;
}

void ICACHE_RAM_ATTR LR1121Hal::dioISR_1()
{
    if (instance->IsrCallback_1)
        instance->IsrCallback_1();
}

void ICACHE_RAM_ATTR LR1121Hal::dioISR_2()
{
    if (instance->IsrCallback_2)
        instance->IsrCallback_2();
}

#endif // UNIT_TEST
