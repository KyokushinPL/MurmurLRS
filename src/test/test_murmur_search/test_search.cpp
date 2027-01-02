#include <RateSearch.h>
#include <RateTurns.h>
#include <algorithm>
#include <unity.h>

void setUp() {}
void tearDown() {}

static constexpr uint8_t RATES = 18;
// How long a receiver looks at each rate, in ms: about the 18 rates of an LR1121 with 40 channels
static const uint16_t usual[RATES] = {180, 710, 880, 880, 1760, 1760, 3520, 7040, 3520, 180, 180, 360, 710, 1060, 1410, 2350, 3520, 7040};

// The receiver's side of it, as in cycleRfMode()
struct Search
{
    RateSearch search;
    uint16_t looks[RATES];
    uint32_t now = 1000;
    uint8_t rate, turn;
    unsigned round[RATES] = {}; // visits in turn
    unsigned extra[RATES] = {}; // visits in between
    uint32_t inTurn = 0, inBetween = 0; // ms

    explicit Search(const uint8_t start) : rate(start), turn((start + 1) % RATES)
    {
        for (uint8_t i = 0; i < RATES; ++i)
            looks[i] = usual[i];
    }

    void step()
    {
        now += looks[rate];
        rate = search.next(rate, looks[rate], turn, now);
        if (rate == turn)
        {
            ++round[rate];
            inTurn += looks[rate];
            turn = (turn + 1) % RATES;
        }
        else
        {
            ++extra[rate];
            inBetween += looks[rate];
        }
    }

    // All rates come in turn, none is left out or comes twice, and a round takes at most a third longer
    void check() const
    {
        for (uint8_t i = 0; i < RATES; ++i)
            TEST_ASSERT_UINT_WITHIN(1, round[0], round[i]);
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(inTurn / 3 + 7040, inBetween);
    }
};

void test_the_last_rate_comes_in_between()
{
    for (uint8_t home = 0; home < RATES; ++home)
    {
        Search s(home);
        s.search.setHome(home);
        const uint32_t away = 3 * usual[home] > 2500 ? 3 * usual[home] : 2500;
        uint32_t left = s.now + usual[home];
        for (int i = 0; i < 1000; ++i)
        {
            const uint8_t before = s.rate;
            const unsigned extra = s.extra[home];
            s.step();
            if (before == home)
                left = s.now;
            // It goes back as soon as the time is over, and not before
            if (s.extra[home] != extra)
                TEST_ASSERT_GREATER_OR_EQUAL_UINT32(away, s.now - left);
            else if (s.rate != home)
            {
                TEST_ASSERT_LESS_THAN_UINT32(away, s.now - left);
                TEST_ASSERT_EQUAL_UINT(0, s.extra[s.rate]);
            }
        }
        TEST_ASSERT_GREATER_THAN_UINT(20, s.extra[home]);
        s.check();
    }
}

// Another pilot's packets hold the receiver for five seconds on each visit
void test_a_long_look_is_paid_for()
{
    Search s(2);
    s.search.setHome(2);
    s.looks[2] = 5000;
    for (int i = 0; i < 1000; ++i)
        s.step();
    TEST_ASSERT_GREATER_THAN_UINT(20, s.extra[2]);
    s.check();
}

void test_without_a_last_rate_all_come_in_turn()
{
    Search s(0);
    for (int i = 0; i < 1000; ++i)
        s.step();
    TEST_ASSERT_EQUAL_UINT32(0, s.inBetween);
    s.check();
}

void test_the_last_rate_can_change()
{
    Search s(2);
    s.search.setHome(2);
    for (int i = 0; i < 100; ++i)
        s.step();
    TEST_ASSERT_GREATER_THAN_UINT(0, s.extra[2]);
    const unsigned before = s.extra[2];
    s.search.setHome(13);
    for (int i = 0; i < 100; ++i)
        s.step();
    TEST_ASSERT_EQUAL_UINT(before, s.extra[2]);
    TEST_ASSERT_GREATER_THAN_UINT(0, s.extra[13]);
}

// Both ends after a change of the packet rate, as in CheckOldRate() and cycleRfMode(), in ms since the TX came to the new rate
struct Turns
{
    static constexpr uint32_t saving = 50; // the TX also saves before it goes
    static constexpr uint32_t off = 600;   // a restart of the TX takes longer

    RateTurns::Rate rate[2]; // old, new
    uint32_t hop[2]; // us on one channel
    bool reaches[2] = {true, true}; // the RX hears the TX there
    uint32_t signalBack = 0;
    uint32_t rxTime = 0; // the RX comes to the new one
    bool rxIsLate = false; // it doesn't know when the TX came
    uint32_t goesBack = 0; // the pilot goes back to the old rate at this time
    uint32_t restart = 0; // the TX starts again at this time, on the old rate. If it isn't 0
    bool hasLink = false; // the RX still had a link on the old rate then, and keeps it for a while

    uint32_t announcing(const bool on) const
    {
        return RateTurns::announcements(rate[on], rate[!on]) * 2 * rate[on].interval / 1000;
    }
    uint32_t txLook(const bool on, const uint8_t looks = 0, const uint32_t early = 0) const
    {
        return RateTurns::txLook(rate[on], rate[!on], early, looks);
    }
    uint32_t txStay(const bool on, const uint8_t looks = 0) const { return txLook(on, looks) + announcing(on) + saving; }
    uint32_t round() const { return txStay(false) + txStay(true); }

    // When the RX hears a SYNC: the TX sends it when it comes to a rate, each time the hop sequence starts over, and when it
    // calls the RX
    uint32_t meet() const
    {
        bool tx = !restart, rx = !hasLink;
        uint32_t rxSince = hasLink ? restart + rate[0].timeout - off : rxTime;
        bool cameWithTx = !rxIsLate && !hasLink;
        uint8_t looks = restart ? RateTurns::looksAtStart(rate[0], rate[1]) : 0;
        uint32_t early = 0, stay;
        for (uint32_t txSince = restart; txSince < 300000; txSince += stay, tx = !tx)
        {
            uint32_t look = txLook(tx, looks, early);
            early = 0;
            looks += looks < UINT8_MAX;
            if (goesBack && txSince == 0)
            {
                early = look - goesBack; // as in PacketRateWillChange()
                look = goesBack;
            }
            stay = look + announcing(tx) + saving;
            const uint32_t cycle = rate[tx].hopCycle / 1000;
            const uint32_t hops = restart ? RateTurns::hopsPerFirstCall(rate[tx].hopCycle / hop[tx]) : RateTurns::hopsPerCall;
            const uint32_t call = hops * hop[tx] / 1000, calls = txSince + RateTurns::slotsBeforeCalls * rate[tx].interval / 1000;
            for (uint32_t sync = txSince; sync < txSince + look;
                 sync = std::min(sync + cycle - (sync - txSince) % cycle, sync < calls ? calls : sync + call - (sync - calls) % call))
            {
                for (uint32_t look; rxSince + (look = RateTurns::rxLook(rate[rx], rate[!rx], cameWithTx)) <= sync; rx = !rx)
                {
                    rxSince += look;
                    cameWithTx = false;
                }
                if (rx == tx && rxSince < sync && reaches[tx] && sync >= signalBack)
                    return sync;
            }
        }
        return UINT32_MAX;
    }
};

// Every change between two of the rates of an LR1121 in the same band, or from 900 MHz to 2.4 GHz
template <typename F>
static void forAllChanges(const F &f)
{
    static const struct
    {
        uint32_t interval;
        uint8_t hop;
        bool is2G4;
        uint16_t timeout;
    } rates[] = {{1000, 2, false, 2500}, {4000, 4, false, 3500}, {5000, 4, false, 3000}, {10000, 4, false, 3500}, {20000, 4, false, 4000},
        {40000, 2, false, 6000}, {5000, 2, false, 3000}, {1000, 2, true, 2500}, {2000, 4, true, 2500}, {3003, 4, true, 2500}, {4000, 4, true, 3000},
        {6666, 4, true, 3500}, {10000, 4, true, 3500}, {20000, 2, true, 4000}};
    for (const uint32_t channels : {3, 4, 13, 40}) // EU433, IN866, EU868, FCC915
        for (const auto &from : rates)
            for (const auto &to : rates)
                if (&from != &to && (to.is2G4 || !from.is2G4))
                {
                    Turns t;
                    t.hop[0] = from.hop * from.interval;
                    t.hop[1] = to.hop * to.interval;
                    t.rate[0] = {from.interval, (from.is2G4 ? 80 : channels) * t.hop[0], from.timeout};
                    t.rate[1] = {to.interval, (to.is2G4 ? 80 : channels) * t.hop[1], to.timeout};
                    f(t);
                }
}

// The TX finds the RX as soon as it is back on the old rate
void test_a_new_rate_that_does_not_work_costs_one_look()
{
    forAllChanges([](Turns t) {
        t.reaches[1] = false;
        for (t.rxTime = 0; t.rxTime <= 50; t.rxTime += 10) // it may still have had to save the new rate
            TEST_ASSERT_LESS_OR_EQUAL_UINT32(t.txStay(true) + 50, t.meet());
    });
}

// An RX that goes with the TX is always there just before it, earlier only by the first announcement and the time for saving
void test_together_the_RX_comes_just_before_the_TX()
{
    forAllChanges([](const Turns &t) {
        uint32_t rx = RateTurns::rxLook(t.rate[1], t.rate[0], true), tx = t.txStay(true);
        bool on = false;
        for (uint8_t looks = 1; looks < 4; looks++, on = !on)
        {
            TEST_ASSERT_LESS_OR_EQUAL_UINT32(tx, rx);
            TEST_ASSERT_LESS_OR_EQUAL_UINT32(rx + t.announcing(true) + looks * t.saving, tx);
            rx += RateTurns::rxLook(t.rate[on], t.rate[!on], false);
            tx += t.txStay(on, looks);
        }
    });
}

// There is no signal for some seconds
void test_together_they_meet_within_a_round()
{
    forAllChanges([](Turns t) {
        for (t.rxTime = 0; t.rxTime <= 50; t.rxTime += 50)
            for (t.signalBack = 100; t.signalBack < t.round() + t.txStay(true); t.signalBack += 100)
                for (const bool oldWorks : {false, true})
                {
                    t.reaches[0] = oldWorks;
                    TEST_ASSERT_LESS_OR_EQUAL_UINT32(t.signalBack + t.round(), t.meet());
                }
    });
}

// Later the TX stays longer: if the RX can't come in the rest of this look, it does in the next one on a rate that works
void test_out_of_step_they_meet_as_well()
{
    forAllChanges([](Turns t) {
        t.rxIsLate = true;
        const uint32_t look[2] = {t.txStay(false, 4), t.txStay(true, 4)};
        const uint32_t rxRound = RateTurns::rxLook(t.rate[0], t.rate[1], false) + RateTurns::rxLook(t.rate[1], t.rate[0], false);
        for (const bool on : {false, true})
            TEST_ASSERT_GREATER_OR_EQUAL_UINT32(rxRound + 500, t.txLook(on, 4)); // it still has to answer
        for (t.rxTime = 1; t.rxTime < t.round(); t.rxTime += 211)
            for (t.signalBack = 2 * t.round(); t.signalBack < 25000; t.signalBack += 373)
                for (const int dead : {0, 1, 2}) // 2: both rates work
                {
                    t.reaches[0] = dead != 0;
                    t.reaches[1] = dead != 1;
                    TEST_ASSERT_LESS_OR_EQUAL_UINT32(t.signalBack + look[0] + look[1] + (dead == 2 ? 0 : look[!dead]), t.meet());
                }
    });
}

// The RX can't know that the pilot has gone back to the old rate
void test_the_TX_waits_for_the_RX_when_the_pilot_goes_back()
{
    forAllChanges([](Turns t) {
        t.reaches[1] = false;
        const uint32_t usually = t.txStay(true) + 50;
        const uint32_t untilCall = RateTurns::slotsBeforeCalls * t.rate[0].interval / 1000 + RateTurns::hopsPerCall * t.hop[0] / 1000;
        for (t.rxTime = 0; t.rxTime <= 50; t.rxTime += 50)
            for (t.goesBack = 1; t.goesBack < t.txLook(true); t.goesBack += 97)
                TEST_ASSERT_LESS_OR_EQUAL_UINT32(usually + untilCall, t.meet());
    });
}

// It doesn't know the turns of the RX then
void test_the_TX_finds_the_RX_after_a_restart()
{
    forAllChanges([](Turns t) {
        const uint32_t calls = RateTurns::slotsBeforeCalls * t.rate[0].interval / 1000 + 2 * RateTurns::hopsPerCall * t.hop[0] / 1000;
        for (const int dead : {0, 1, 2}) // 2: both rates work
        {
            t.reaches[0] = dead != 0;
            t.reaches[1] = dead != 1;
            // The RX may have been on the other rate for longer and longer
            const uint8_t looks = RateTurns::looksAtStart(t.rate[0], t.rate[1]);
            const uint32_t both = looks < 4 ? t.txStay(false, looks) + t.txStay(true, looks + 1) : 0;
            const uint32_t first = t.txLook(false, 4), second = t.txLook(true, 4);
            for (t.restart = 500; t.restart < 12 * t.round(); t.restart += 97)
                TEST_ASSERT_LESS_OR_EQUAL_UINT32(t.restart + both + (dead ? t.round() + 300 + calls : first + second + t.round()), t.meet());
            // or it still had a link
            t.hasLink = true;
            t.restart = 10000;
            if (dead)
                TEST_ASSERT_LESS_OR_EQUAL_UINT32(t.restart + std::max<uint32_t>(t.rate[0].timeout, both), t.meet());
            t.hasLink = false;
        }
    });
}

// An RX that has a link hops until that times out. It hears a call when both are on the sync channel in the same hop
void test_a_restarted_TX_soon_calls_an_RX_that_still_hops()
{
    for (const uint32_t channels : {3, 4, 8, 13, 20, 29, 40, 80}) // of all regulatory domains
    {
        const uint32_t call = RateTurns::hopsPerFirstCall(channels);
        for (uint32_t ahead = 0; ahead < channels; ++ahead)
        {
            uint32_t hop = 0;
            while (hop % call || (hop + ahead) % channels)
                TEST_ASSERT_LESS_THAN_UINT32(5 * channels, ++hop);
        }
    }
    forAllChanges([](const Turns &t) {
        const uint8_t looks = RateTurns::looksAtStart(t.rate[0], t.rate[1]);
        if (t.rate[0].interval <= 10000 && t.rate[1].interval <= 10000) // it can be on either
            TEST_ASSERT_LESS_OR_EQUAL_UINT32(1300, t.txStay(false, looks));
        else
            TEST_ASSERT_GREATER_OR_EQUAL_UINT32(t.rate[0].timeout, t.txStay(false, looks));
    });
}

// In wide mode the switches take turns in 16 slots. Calls that always take the same slots would leave out some of them
void test_every_switch_comes_between_the_calls()
{
    const uint32_t calls[] = {RateTurns::hopsPerCall, RateTurns::hopsPerFirstCall(40), RateTurns::hopsPerFirstCall(3)}; // in so many hops
    for (const unsigned slots : {2, 4}) // per hop
        for (const uint32_t call : calls)
            for (unsigned first = 0; first < 16; first += slots)
            {
                bool came[8] = {};
                for (unsigned slot = 0; slot < 32 * call; ++slot)
                    if (slot / slots % call) // no call in this hop
                        came[((slot + first & 7) + (slot + first >> 3 & 1)) % 8] = true;
                for (const bool one : came)
                    TEST_ASSERT_TRUE(one);
            }
}

// A weak signal needs some packets until a SYNC and an answer get through
void test_a_look_is_long_enough()
{
    forAllChanges([](const Turns &t) {
        for (const auto &rate : t.rate)
        {
            TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1000, RateTurns::look(rate.interval));
            TEST_ASSERT_GREATER_OR_EQUAL_UINT32(64 * rate.interval, 1000 * RateTurns::look(rate.interval));
        }
        for (uint8_t looks = 0; looks < 6; ++looks)
            for (const bool on : {false, true})
                TEST_ASSERT_GREATER_OR_EQUAL_UINT32(RateTurns::look(t.rate[on].interval), t.txLook(on, looks));
    });
}

void test_announcements_fit_into_a_moment()
{
    forAllChanges([](const Turns &t) {
        const uint8_t count = RateTurns::announcements(t.rate[0], t.rate[1]);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT8(3, count);
        // More than 10 only while they fit in 90 ms
        if (count > 10)
            TEST_ASSERT_LESS_OR_EQUAL_UINT32(90000, (count - 1) * 2 * t.rate[0].interval);
        if (count > 3)
        {
            TEST_ASSERT_LESS_OR_EQUAL_UINT32(120000, (count - 1) * 2 * t.rate[0].interval);
            TEST_ASSERT_LESS_OR_EQUAL_UINT32(t.rate[1].hopCycle, (count - 1) * 2 * t.rate[0].interval);
        }
    });
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_last_rate_comes_in_between);
    RUN_TEST(test_a_long_look_is_paid_for);
    RUN_TEST(test_without_a_last_rate_all_come_in_turn);
    RUN_TEST(test_the_last_rate_can_change);
    RUN_TEST(test_a_new_rate_that_does_not_work_costs_one_look);
    RUN_TEST(test_together_the_RX_comes_just_before_the_TX);
    RUN_TEST(test_together_they_meet_within_a_round);
    RUN_TEST(test_out_of_step_they_meet_as_well);
    RUN_TEST(test_the_TX_waits_for_the_RX_when_the_pilot_goes_back);
    RUN_TEST(test_the_TX_finds_the_RX_after_a_restart);
    RUN_TEST(test_a_restarted_TX_soon_calls_an_RX_that_still_hops);
    RUN_TEST(test_every_switch_comes_between_the_calls);
    RUN_TEST(test_a_look_is_long_enough);
    RUN_TEST(test_announcements_fit_into_a_moment);
    return UNITY_END();
}
