#include "altiguard.h"
#include <math.h>

float ag_pressure_to_altitude(float pressure_pa, float sea_level_pa) {
    if (pressure_pa <= 0.0f || sea_level_pa <= 0.0f) {
        return 0.0f;
    }
    return 44330.0f * (1.0f - powf(pressure_pa / sea_level_pa, 0.1902949f));
}

void ag_tracker_init(ag_tracker_t *tracker, ag_config_t cfg) {
    if (!tracker) {
        return;
    }
    if (cfg.alpha <= 0.0f || cfg.alpha > 1.0f) {
        cfg.alpha = 0.25f;
    }
    if (cfg.confirm_samples == 0U) {
        cfg.confirm_samples = 3U;
    }

    tracker->cfg = cfg;
    tracker->filtered_alt = 0.0f;
    tracker->max_alt = 0.0f;
    tracker->descent_count = 0U;
    tracker->initialized = false;
    tracker->state = AG_STATE_PAD;
}

ag_flight_state_t ag_tracker_update(ag_tracker_t *tracker, float raw_altitude_m) {
    if (!tracker) {
        return AG_STATE_PAD;
    }

    if (!tracker->initialized) {
        tracker->filtered_alt = raw_altitude_m;
        tracker->max_alt = raw_altitude_m;
        tracker->initialized = true;
        tracker->state = AG_STATE_PAD;
        return tracker->state;
    }

    tracker->filtered_alt = (tracker->cfg.alpha * raw_altitude_m) +
                            ((1.0f - tracker->cfg.alpha) * tracker->filtered_alt);

    if (tracker->filtered_alt > tracker->max_alt) {
        tracker->max_alt = tracker->filtered_alt;
    }

    switch (tracker->state) {
        case AG_STATE_PAD:
            if (tracker->filtered_alt >= tracker->cfg.launch_threshold_m) {
                tracker->state = AG_STATE_ASCENT;
            }
            break;

        case AG_STATE_ASCENT:
            if (tracker->filtered_alt < (tracker->max_alt - tracker->cfg.descent_margin_m)) {
                tracker->descent_count++;
                if (tracker->descent_count >= tracker->cfg.confirm_samples) {
                    tracker->state = AG_STATE_APOGEE;
                }
            } else {
                tracker->descent_count = 0U;
            }
            break;

        case AG_STATE_APOGEE:
            tracker->state = AG_STATE_DESCENT;
            break;

        case AG_STATE_DESCENT:
        default:
            break;
    }

    return tracker->state;
}

uint8_t ag_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0x00U;
    if (!data) {
        return crc;
    }

    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8U; bit++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1U) ^ 0x07U);
            } else {
                crc <<= 1U;
            }
        }
    }
    return crc;
}

size_t ag_pack_telemetry(const ag_telemetry_t *pkt, uint8_t *out_buf, size_t buf_size) {
    if (!pkt || !out_buf || buf_size < AG_FRAME_SIZE) {
        return 0U;
    }

    uint32_t ts = pkt->timestamp_ms;
    uint32_t alt = (uint32_t)pkt->altitude_cm;
    uint16_t temp = (uint16_t)pkt->temp_c_x100;

    out_buf[0] = AG_SYNC_BYTE_1;
    out_buf[1] = AG_SYNC_BYTE_2;

    out_buf[2] = (uint8_t)(ts & 0xFFU);
    out_buf[3] = (uint8_t)((ts >> 8U) & 0xFFU);
    out_buf[4] = (uint8_t)((ts >> 16U) & 0xFFU);
    out_buf[5] = (uint8_t)((ts >> 24U) & 0xFFU);

    out_buf[6] = (uint8_t)(alt & 0xFFU);
    out_buf[7] = (uint8_t)((alt >> 8U) & 0xFFU);
    out_buf[8] = (uint8_t)((alt >> 16U) & 0xFFU);
    out_buf[9] = (uint8_t)((alt >> 24U) & 0xFFU);

    out_buf[10] = (uint8_t)(temp & 0xFFU);
    out_buf[11] = (uint8_t)((temp >> 8U) & 0xFFU);

    out_buf[12] = pkt->state;
    out_buf[13] = ag_crc8(&out_buf[2], 11U);

    return AG_FRAME_SIZE;
}

bool ag_unpack_telemetry(const uint8_t *buf, size_t len, ag_telemetry_t *out_pkt) {
    if (!buf || !out_pkt || len < AG_FRAME_SIZE) {
        return false;
    }
    if (buf[0] != AG_SYNC_BYTE_1 || buf[1] != AG_SYNC_BYTE_2) {
        return false;
    }

    uint8_t expected_crc = ag_crc8(&buf[2], 11U);
    if (buf[13] != expected_crc) {
        return false;
    }

    uint32_t ts = ((uint32_t)buf[2]) |
                  ((uint32_t)buf[3] << 8U) |
                  ((uint32_t)buf[4] << 16U) |
                  ((uint32_t)buf[5] << 24U);

    uint32_t alt = ((uint32_t)buf[6]) |
                   ((uint32_t)buf[7] << 8U) |
                   ((uint32_t)buf[8] << 16U) |
                   ((uint32_t)buf[9] << 24U);

    uint16_t temp = (uint16_t)(((uint16_t)buf[10]) | ((uint16_t)buf[11] << 8U));

    out_pkt->timestamp_ms = ts;
    out_pkt->altitude_cm = (int32_t)alt;
    out_pkt->temp_c_x100 = (int16_t)temp;
    out_pkt->state = buf[12];

    return true;
}
