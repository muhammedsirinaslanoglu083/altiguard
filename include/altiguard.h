#ifndef ALTIGUARD_H
#define ALTIGUARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AG_FRAME_SIZE 14U
#define AG_SYNC_BYTE_1 0xAAU
#define AG_SYNC_BYTE_2 0x55U

typedef enum {
    AG_STATE_PAD = 0,
    AG_STATE_ASCENT = 1,
    AG_STATE_APOGEE = 2,
    AG_STATE_DESCENT = 3
} ag_flight_state_t;

typedef struct {
    float alpha;              /* EMA smoothing factor (0.0 < alpha <= 1.0) */
    float launch_threshold_m; /* Altitude above baseline to enter ASCENT */
    float descent_margin_m;   /* Drop from max altitude to count as descent */
    uint8_t confirm_samples;  /* Consecutive samples required to confirm apogee */
} ag_config_t;

typedef struct {
    ag_config_t cfg;
    float filtered_alt;
    float max_alt;
    uint8_t descent_count;
    bool initialized;
    ag_flight_state_t state;
} ag_tracker_t;

typedef struct {
    uint32_t timestamp_ms;
    int32_t altitude_cm;
    int16_t temp_c_x100;
    uint8_t state;
} ag_telemetry_t;

/* Barometric pressure (Pa) to relative altitude (meters) */
float ag_pressure_to_altitude(float pressure_pa, float sea_level_pa);

/* Initialize flight tracker with given configuration */
void ag_tracker_init(ag_tracker_t *tracker, ag_config_t cfg);

/* Feed new altitude sample (meters) and update flight state machine */
ag_flight_state_t ag_tracker_update(ag_tracker_t *tracker, float raw_altitude_m);

/* Compute CRC-8 (polynomial 0x07) over a byte buffer */
uint8_t ag_crc8(const uint8_t *data, size_t len);

/* Serialize telemetry struct into a 14-byte framed packet; returns AG_FRAME_SIZE or 0 on error */
size_t ag_pack_telemetry(const ag_telemetry_t *pkt, uint8_t *out_buf, size_t buf_size);

/* Validate sync bytes and CRC-8, then deserialize telemetry packet */
bool ag_unpack_telemetry(const uint8_t *buf, size_t len, ag_telemetry_t *out_pkt);

#ifdef __cplusplus
}
#endif

#endif /* ALTIGUARD_H */
