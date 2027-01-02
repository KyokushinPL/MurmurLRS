#include <SendingChip.h>
#include <unity.h>

void setUp() {}
void tearDown() {}

static constexpr uint8_t FIRST = 1, SECOND = 2, BOTH = 3, NONE = 0; // as in SX12xxDriverCommon.h

// Two chips that send in turns, as the TX does in the antenna mode "Switch"
struct Device
{
    SendingChip sending;
    bool works[BOTH] = {false, true, true};
    bool turn = false;
    unsigned sent[BOTH] = {}, lost = 0, rests = 0;

    void slot()
    {
        const uint8_t chip = sending.inTurnOf((turn ^= true) ? FIRST : SECOND);
        sending.starts(chip);
        ++sent[chip];
        if (works[chip])
            sending.ended();
        else
            ++lost;
        // The next slot begins
        TEST_ASSERT_EQUAL(!works[chip], sending.missed());
        if (!works[chip] && sending.restBegins())
            ++rests;
    }
    void slots(unsigned n) { while (n--) slot(); }
};

void test_two_good_chips_take_turns()
{
    Device d;
    d.slots(1000);
    TEST_ASSERT_EQUAL(500, d.sent[FIRST]);
    TEST_ASSERT_EQUAL(500, d.sent[SECOND]);
}

void test_one_lost_packet_is_chance()
{
    for (const uint8_t bad : {FIRST, SECOND})
    {
        Device d;
        d.slots(10);
        d.works[bad] = false;
        d.slots(2);
        d.works[bad] = true;
        d.slots(988);
        TEST_ASSERT_EQUAL(1, d.lost);
        TEST_ASSERT_EQUAL(500, d.sent[FIRST]);
        TEST_ASSERT_EQUAL(500, d.sent[SECOND]);
    }
}

void test_a_chip_that_fails_twice_rests()
{
    for (const uint8_t bad : {FIRST, SECOND})
    {
        Device d;
        d.slots(10);
        d.works[bad] = false;
        d.slots(10000);
        // One packet at first, then one after each rest. Each rest takes two slots for each packet
        TEST_ASSERT_LESS_OR_EQUAL(2 + 10000 / (2 * SendingChip::REST), d.lost);
        TEST_ASSERT_EQUAL(d.lost - 1, d.rests);
    }
}

void test_a_chip_that_works_again_comes_back()
{
    Device d;
    d.works[FIRST] = false;
    d.slots(10);
    TEST_ASSERT_EQUAL(2, d.lost);
    d.works[FIRST] = true;
    d.slots(2 * SendingChip::REST);
    const unsigned before = d.sent[FIRST];
    d.slots(100);
    TEST_ASSERT_EQUAL(before + 50, d.sent[FIRST]);
    TEST_ASSERT_EQUAL(2, d.lost);
}

// Then there is no chip that could send for the other one, and the caller has to set them up
void test_if_both_fail_none_rests()
{
    Device d;
    d.slots(10);
    d.works[FIRST] = d.works[SECOND] = false;
    d.slots(1000);
    TEST_ASSERT_EQUAL(1000, d.lost);
    TEST_ASSERT_EQUAL(505, d.sent[FIRST]);
    TEST_ASSERT_EQUAL(505, d.sent[SECOND]);
}

// Devices with one chip, and both at once in Gemini mode
void test_nobody_sends_for_both()
{
    SendingChip sending;
    for (unsigned i = 0; i < 1000; ++i)
    {
        TEST_ASSERT_EQUAL(BOTH, sending.inTurnOf(BOTH));
        sending.starts(BOTH);
        TEST_ASSERT_TRUE(sending.missed());
        TEST_ASSERT_FALSE(sending.restBegins());
    }
}

void test_a_slot_without_a_packet_is_no_failure()
{
    SendingChip sending;
    TEST_ASSERT_FALSE(sending.missed());
    sending.starts(FIRST);
    TEST_ASSERT_TRUE(sending.missed());
    for (unsigned i = 0; i < 10; ++i)
    {
        sending.starts(NONE); // the channel was busy
        TEST_ASSERT_FALSE(sending.missed());
    }
    TEST_ASSERT_EQUAL(FIRST, sending.inTurnOf(FIRST));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_two_good_chips_take_turns);
    RUN_TEST(test_one_lost_packet_is_chance);
    RUN_TEST(test_a_chip_that_fails_twice_rests);
    RUN_TEST(test_a_chip_that_works_again_comes_back);
    RUN_TEST(test_if_both_fail_none_rests);
    RUN_TEST(test_nobody_sends_for_both);
    RUN_TEST(test_a_slot_without_a_packet_is_no_failure);
    return UNITY_END();
}
