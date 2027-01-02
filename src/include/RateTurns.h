#pragma once

#include <algorithm>
#include <cstdint>

/**
 * @brief The timetable by which both ends look for each other on two packet rates.
 *
 * When the TX doesn't hear the RX after a change of the packet rate, the RX may have missed the change, or the new rate
 * may not reach it. Then both look on the old and on the new rate in turns. If each changed rates in its own time, they
 * could miss each other for half a minute.
 *
 * The TX looks for about a second on each rate. Both know when the change was, so at first the RX goes with it: as soon as
 * the TX announces that it goes, so that the RX is there when it comes. They can get out of step, for example when one of
 * them has restarted or has just heard the other one. So after four looks the TX stays on each rate until the RX has been
 * on both. However the two are out of step, the next look on a rate that works then finds the RX. It is the TX that stays,
 * because the RX may have control and only the telemetry doesn't arrive. Then each move of the TX interrupts the control.
 *
 * Without a link the RX only listens on the sync channel. The hop sequence can take 3 s to come there again, so until the RX
 * answers, the TX also goes there in between.
 */
class RateTurns
{
public:
    /// Every so many hops the TX calls the RX on the sync channel. Not every fourth: in wide mode that would always take
    /// the same switches from an RX that does have control, and it gives out no sticks until it has had all of them.
    static constexpr uint8_t hopsPerCall = 5;
    /// After a start of the TX no RX has control yet, so then it calls more often. An RX that hasn't noticed the start still
    /// hops and comes to the sync channel once in as many hops as there are channels. Without a common factor the two meet there.
    static constexpr uint8_t hopsPerFirstCall(const uint32_t channels) { return channels % 3 ? 3 : hopsPerCall; }
    /// It starts after so many slots without an answer, because an RX that has just heard the TX needs every packet
    static constexpr uint8_t slotsBeforeCalls = 32;

    struct Rate
    {
        uint32_t interval; // between two packets, in us
        uint32_t hopCycle; // until the hop sequence starts over, in us
        uint32_t timeout;  // how long an RX keeps a link without packets, in ms
    };

    /// Long enough for an RX on a weak link to hear a SYNC and to answer, in ms
    static uint32_t look(const uint32_t interval) { return std::max<uint32_t>(1000, 64 * interval / 1000); }

    /**
     * @brief How many SYNCs announce that the TX goes to another rate. An RX that misses them all stays on this one, so send
     * up to 10, or at fast rates as many as fit in 90ms: the RX also saves the new rate in that time. One that hears the
     * first has no RC until the TX follows. So send more than 3 only if the last goes out within 120ms and one hop
     * cycle of the first.
     */
    static uint8_t announcements(const Rate &rate, const Rate &next)
    {
        const uint32_t most = std::max<uint32_t>(10, 1 + 90000 / apart(rate));
        return std::min(std::max<uint32_t>(3, 1 + std::min<uint32_t>(120000, next.hopCycle) / apart(rate)), most);
    }

    /**
     * @brief How long the TX waits for an answer before it announces that it goes to the other rate, in ms.
     * @param early the TX has come so much before its turn, because the pilot has gone back to the old rate. The RX can't
     * know that and comes when the turn starts.
     * @param looks how many it has had since the change. After a start of the TX see looksAtStart()
     */
    static uint32_t txLook(const Rate &rate, const Rate &other, const uint32_t early, const uint8_t looks)
    {
        if (looks < shortLooks)
            return look(rate.interval) + early;
        // Until the RX must have come, even if that still had a link on this rate, and has had time to answer
        return std::max(turn(rate, other) + turn(other, rate) + 800, rate.timeout);
    }

    /**
     * @brief After a start the TX doesn't know the turns of the RX, so it would stay on each rate at once. But if the RX still has its
     * link, it is on one of the two and hears a call there within a second. So first a short look on each, except at 25 and 50Hz,
     * where the calls come too seldom.
     * @return how many looks count as done
     */
    static uint8_t looksAtStart(const Rate &rate, const Rate &other)
    {
        return std::max(look(rate.interval), look(other.interval)) > 1000 ? shortLooks : shortLooks - 2;
    }

    /// How long the RX waits for a SYNC before it goes to the other rate, in ms. cameWithTx: because the TX has announced it
    static uint32_t rxLook(const Rate &rate, const Rate &other, const bool cameWithTx)
    {
        return cameWithTx ? look(rate.interval) : turn(rate, other);
    }

private:
    static constexpr uint8_t shortLooks = 4;

    // The SYNCs go out in slots 1 and 3 of a hop, or 1 if it has only two
    static uint32_t apart(const Rate &rate) { return 2 * rate.interval; }

    // The RX is on a rate before the TX comes, by the time that the TX takes to announce it
    static uint32_t turn(const Rate &rate, const Rate &other)
    {
        return look(rate.interval) + announcements(rate, other) * apart(rate) / 1000;
    }
};
