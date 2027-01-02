#pragma once

#include "targets.h"

/**
 * @brief For devices with two radio chips: if one of them can't send, the other one sends for it.
 *
 * A packet always ends before the next slot. If its chip hasn't said so by then, it has lost its settings, it hangs, or only
 * an interrupt got lost. After two such packets in a row the other chip sends for a while, then this one gets another try.
 * The chips are bits, as in SX12xxDriverCommon.h.
 */
class SendingChip
{
public:
    static constexpr uint8_t REST = UINT8_MAX; // packets

    /// @return the chip that sends when it is the turn of this one
    uint8_t ICACHE_RAM_ATTR inTurnOf(const uint8_t chip)
    {
        if (rest == 0 || chip != failed)
            return chip;
        --rest;
        return chip ^ BOTH;
    }

    /// A packet starts on this chip, or on both. None, if nothing is sent
    void ICACHE_RAM_ATTR starts(const uint8_t chip) { sends = chip; }

    /// The chip says that its packet is out
    void ICACHE_RAM_ATTR ended()
    {
        if (sends == failed)
            failed = NONE;
        sends = NONE;
    }

    /// Call it in the next slot. @return true if the packet hasn't ended
    bool ICACHE_RAM_ATTR missed()
    {
        if (sends == NONE)
            return false;
        rest = sends == failed && sends != BOTH ? REST : 0;
        failed = sends;
        sends = NONE;
        return true;
    }

    /// After missed(): the chip has failed again, and its rest begins
    bool restBegins() const { return rest == REST; }

private:
    static constexpr uint8_t NONE = 0;
    static constexpr uint8_t BOTH = 3;

    uint8_t sends = NONE;  // the chip with a packet that hasn't ended yet
    uint8_t failed = NONE; // the chip that didn't end its last packet
    uint8_t rest = 0;      // so many packets go to the other chip
};
