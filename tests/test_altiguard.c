#include "altiguard.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_pressure_altitude(void) {
    float sea = ag_pressure_to_altitude(101325.0f, 101325.0f);
    assert(fabsf(sea) < 0.01f);

    float high = ag_pressure_to_altitude(90000.0f, 101325.0f);
    assert(high > 950.0f && high < 1050.0f);

    assert(ag_pressure_to_altitude(0.0f, 101325.0f) == 0.0f);
}

static void test_apogee_state_machine(void) {
    ag_config_t cfg = {
        .alpha = 1.0f,
        .launch_threshold_m = 20.0f,
        .descent_margin_m = 3.0f,
        .confirm_samples = 3U
    };

    ag_tracker_t tracker;
    ag_tracker_init(&tracker, cfg);

    assert(ag_tracker_update(&tracker, 0.0f) == AG_STATE_PAD);
    assert(ag_tracker_update(&tracker, 10.0f) == AG_STATE_PAD);
    assert(ag_tracker_update(&tracker, 25.0f) == AG_STATE_ASCENT);
    assert(ag_tracker_update(&tracker, 100.0f) == AG_STATE_ASCENT);

    /* Three consecutive drops below (max_alt - 3.0m) trigger apogee */
    assert(ag_tracker_update(&tracker, 96.0f) == AG_STATE_ASCENT);
    assert(ag_tracker_update(&tracker, 94.0f) == AG_STATE_ASCENT);
    assert(ag_tracker_update(&tracker, 91.0f) == AG_STATE_APOGEE);

    /* Subsequent sample transitions to descent */
    assert(ag_tracker_update(&tracker, 85.0f) == AG_STATE_DESCENT);
}

static void test_telemetry_framing(void) {
    ag_telemetry_t in_pkt = {
        .timestamp_ms = 987654U,
        .altitude_cm = -425,
        .temp_c_x100 = 2375,
        .state = AG_STATE_ASCENT
    };

    uint8_t frame[AG_FRAME_SIZE];
    assert(ag_pack_telemetry(&in_pkt, frame, sizeof(frame)) == AG_FRAME_SIZE);

    ag_telemetry_t out_pkt;
    assert(ag_unpack_telemetry(frame, sizeof(frame), &out_pkt) == true);
    assert(out_pkt.timestamp_ms == in_pkt.timestamp_ms);
    assert(out_pkt.altitude_cm == in_pkt.altitude_cm);
    assert(out_pkt.temp_c_x100 == in_pkt.temp_c_x100);
    assert(out_pkt.state == in_pkt.state);

    /* Corrupt payload byte and verify CRC rejection */
    frame[6] ^= 0xFFU;
    assert(ag_unpack_telemetry(frame, sizeof(frame), &out_pkt) == false);
}

int main(void) {
    test_pressure_altitude();
    test_apogee_state_machine();
    test_telemetry_framing();
    printf("All altiguard tests passed.\n");
    return 0;
}
