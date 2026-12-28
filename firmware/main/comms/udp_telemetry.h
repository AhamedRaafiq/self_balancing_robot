#ifndef UDP_TELEMETRY_H
#define UDP_TELEMETRY_H

#include <stdint.h>
#include "esp_err.h"

#define SBR_UDP_PORT          9000
#define SBR_UDP_TARGET_IP     "192.168.4.2"
#define SBR_UDP_BROADCAST_IP  "192.168.4.255"

typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;
    float pitch_deg;
    float gyro_dps;
    float pos_m;
    float vel_mps;
    float duty_left;
    float duty_right;
    uint16_t loop_hz;
    uint8_t armed;
    uint8_t reserved;
} robot_telemetry_pkt_t;

typedef struct __attribute__((packed)) {
    float target_vel_mps;
    float target_yaw_dps;
    uint8_t enable_motors;
    uint8_t reserved[3];
} robot_command_pkt_t;

esp_err_t udp_telemetry_init(void);
esp_err_t udp_telemetry_send_packet(const robot_telemetry_pkt_t *pkt);
esp_err_t udp_telemetry_receive_cmd(robot_command_pkt_t *cmd);

#endif // UDP_TELEMETRY_H
