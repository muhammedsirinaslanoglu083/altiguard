#include "altiguard.h"
#include <stdio.h>

static const char *state_name(ag_flight_state_t s) {
    switch (s) {
        case AG_STATE_PAD:     return "PAD";
        case AG_STATE_ASCENT:  return "ASCENT";
        case AG_STATE_APOGEE:  return "APOGEE";
        case AG_STATE_DESCENT: return "DESCENT";
        default:               return "UNKNOWN";
    }
}

int main(void) {
    ag_config_t cfg = {
        .alpha = 0.5f,
        .launch_threshold_m = 15.0f,
        .descent_margin_m = 2.5f,
        .confirm_samples = 3U
    };

    ag_tracker_t tracker;
    ag_tracker_init(&tracker, cfg);

    float profile[] = {
        0.0f, 0.2f, 5.0f, 22.0f, 65.0f, 120.0f, 185.0f,
        240.0f, 255.0f, 254.0f, 249.0f, 241.0f, 230.0f, 210.0f
    };

    size_t count = sizeof(profile) / sizeof(profile[0]);
    for (size_t i = 0; i < count; i++) {
        ag_flight_state_t st = ag_tracker_update(&tracker, profile[i]);
        printf("t=%2zus | raw=%6.1fm | filtered=%6.1fm | max=%6.1fm | state=%s\n",
               i, profile[i], tracker.filtered_alt, tracker.max_alt, state_name(st));
    }

    ag_telemetry_t pkt = {
        .timestamp_ms = 14000U,
        .altitude_cm = (int32_t)(tracker.filtered_alt * 100.0f),
        .temp_c_x100 = 2150,
        .state = (uint8_t)tracker.state
    };

    uint8_t frame[AG_FRAME_SIZE];
    size_t n = ag_pack_telemetry(&pkt, frame, sizeof(frame));
    printf("\nPacked telemetry frame (%zu bytes):", n);
    for (size_t i = 0; i < n; i++) {
        printf(" %02X", frame[i]);
    }
    printf("\n");

    return 0;
}
