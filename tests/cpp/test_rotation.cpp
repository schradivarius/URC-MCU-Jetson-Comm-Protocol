#include "../../firmware/src/rover_rotation.h"
#include "test_framework.h"

using namespace rover;

static const int16_t TURN = 300;

static void nothing_is_valid_before_the_first_update() {
    RotationTracker rot;
    const RotationFeedback f = rot.feedback(0);
    CHECK(!f.valid);
    CHECK_EQ(f.measured, static_cast<int16_t>(0));
    CHECK_EQ(f.commanded, static_cast<int16_t>(0));
    CHECK_EQ(f.error, static_cast<int16_t>(0));
}

static void a_matched_wheel_pair_is_not_rotating() {
    RotationTracker rot;
    rot.update(0, 600, 600, 10);
    CHECK_EQ(rot.measured(), static_cast<int16_t>(0));
    CHECK(rot.feedback(10).valid);
}

static void opposite_wheels_are_a_turn_in_place() {
    RotationTracker rot;
    rot.update(TURN, TURN, -TURN, 10);
    CHECK_EQ(rot.measured(), TURN);
}

static void rotation_is_half_the_difference_between_the_sides() {
    RotationTracker rot;
    rot.update(TURN, 800, 200, 10);
    CHECK_EQ(rot.measured(), TURN);
}

static void driving_forward_does_not_change_the_rotation() {
    RotationTracker rot;
    for (int16_t drive = CMD_MIN / 2; drive <= CMD_MAX / 2; drive += 100) {
        rot.update(TURN, static_cast<int16_t>(drive + TURN),
                   static_cast<int16_t>(drive - TURN), 10);
        CHECK_EQ(rot.measured(), TURN);
    }
}

static void rotating_the_other_way_reads_negative() {
    RotationTracker rot;
    rot.update(-TURN, -TURN, TURN, 10);
    CHECK_EQ(rot.measured(), static_cast<int16_t>(-TURN));
}

static void counter_rotating_at_full_scale_is_full_scale_rotation() {
    RotationTracker rot;
    rot.update(CMD_MAX, CMD_MAX, CMD_MIN, 10);
    CHECK_EQ(rot.measured(), CMD_MAX);
    rot.update(CMD_MIN, CMD_MIN, CMD_MAX, 20);
    CHECK_EQ(rot.measured(), CMD_MIN);
}

static void the_mix_and_the_tracker_are_inverses() {
    DriveModule drv;
    RotationTracker rot;
    uint32_t t = 0;
    for (int d = -500; d <= 500; d += 100) {
        for (int r = -500; r <= 500; r += 100) {
            const DriveOutputs& o = drv.update(static_cast<int16_t>(d),
                                               static_cast<int16_t>(r), true);
            rot.update(o.rotate_effort, o.left_effort, o.right_effort, ++t);
            CHECK_EQ(rot.measured(), static_cast<int16_t>(r));
            CHECK_EQ(rot.feedback(t).error, static_cast<int16_t>(0));
        }
    }
}

static void lagging_wheels_show_up_as_error_that_closes() {
    RotationTracker rot;
    rot.update(TURN, 60, -60, 10);
    const RotationFeedback lagging = rot.feedback(10);
    CHECK(lagging.measured > 0);
    CHECK(lagging.measured < TURN);
    CHECK_EQ(lagging.error, static_cast<int16_t>(TURN - lagging.measured));

    rot.update(TURN, TURN, -TURN, 20);
    CHECK_EQ(rot.feedback(20).error, static_cast<int16_t>(0));
}

static void error_is_signed_the_way_a_controller_expects() {
    RotationTracker rot;
    rot.update(-TURN, -60, 60, 10);
    CHECK(rot.feedback(10).error < 0);
}

static void a_wheel_reading_the_rover_could_not_produce_is_passed_through() {
    RotationTracker rot;
    rot.update(0, static_cast<int16_t>(CMD_MAX * 3), CMD_MIN, 10);
    CHECK(!isValidCommand(rot.measured()));
}

static void the_update_time_is_recorded() {
    RotationTracker rot;
    rot.update(0, 0, 0, 1234);
    CHECK_EQ(rot.lastUpdateMs(), 1234u);
    CHECK_EQ(rot.feedback(1300).last_update_ms, 1234u);
}

static void feedback_goes_invalid_once_it_stops_being_refreshed() {
    RotationTracker rot;
    rot.update(0, 0, 0, 1000);
    CHECK(rot.feedback(1000).valid);
    CHECK(rot.feedback(1000 + ROTATION_STALE_MS).valid);
    CHECK(!rot.feedback(1000 + ROTATION_STALE_MS + 1).valid);
    rot.update(0, 0, 0, 1000 + ROTATION_STALE_MS + 1);
    CHECK(rot.feedback(1000 + ROTATION_STALE_MS + 1).valid);
}

static void timing_is_correct_across_millis_wraparound() {
    RotationTracker rot;
    const uint32_t before = 0xFFFFFFF0u;
    rot.update(0, 0, 0, before);
    CHECK(rot.feedback(before + 10).valid);
    CHECK(!rot.feedback(before + ROTATION_STALE_MS + 1).valid);

    RotationTracker turning;
    turning.update(TURN, TURN, -TURN, before);
    turning.update(TURN, TURN, -TURN, before + 50);
    CHECK_EQ(turning.measured(), TURN);
    CHECK_EQ(turning.lastUpdateMs(), static_cast<uint32_t>(before + 50));
}

static void a_repeated_update_at_the_same_time_changes_nothing() {
    RotationTracker rot;
    rot.update(TURN, 800, 200, 500);
    const int16_t first = rot.measured();
    rot.update(TURN, 800, 200, 500);
    CHECK_EQ(rot.measured(), first);
    CHECK_EQ(rot.lastUpdateMs(), 500u);
}

int main() {
    std::printf("test_rotation\n");
    RUN_TEST(nothing_is_valid_before_the_first_update);
    RUN_TEST(a_matched_wheel_pair_is_not_rotating);
    RUN_TEST(opposite_wheels_are_a_turn_in_place);
    RUN_TEST(rotation_is_half_the_difference_between_the_sides);
    RUN_TEST(driving_forward_does_not_change_the_rotation);
    RUN_TEST(rotating_the_other_way_reads_negative);
    RUN_TEST(counter_rotating_at_full_scale_is_full_scale_rotation);
    RUN_TEST(the_mix_and_the_tracker_are_inverses);
    RUN_TEST(lagging_wheels_show_up_as_error_that_closes);
    RUN_TEST(error_is_signed_the_way_a_controller_expects);
    RUN_TEST(a_wheel_reading_the_rover_could_not_produce_is_passed_through);
    RUN_TEST(the_update_time_is_recorded);
    RUN_TEST(feedback_goes_invalid_once_it_stops_being_refreshed);
    RUN_TEST(timing_is_correct_across_millis_wraparound);
    RUN_TEST(a_repeated_update_at_the_same_time_changes_nothing);
    return testing::summary("test_rotation");
}
