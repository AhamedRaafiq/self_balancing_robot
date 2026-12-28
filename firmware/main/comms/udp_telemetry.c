#include "udp_telemetry.h"
#include <string.h>
#include <fcntl.h>
#include <errno.h>
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

static const char *TAG = "UDP_COMM";
static int s_sock = -1;
static struct sockaddr_in s_broadcast_addr;

esp_err_t udp_telemetry_init(void)
{
    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (s_sock < 0) {
        ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
        return ESP_FAIL;
    }

    // Enable SO_REUSEADDR
    int opt = 1;
    setsockopt(s_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    // Enable Broadcast so telemetry reaches the laptop without ARP delays
    int broadcast_en = 1;
    setsockopt(s_sock, SOL_SOCKET, SO_BROADCAST, &broadcast_en, sizeof(broadcast_en));

    // Bind socket to 0.0.0.0:9000
    struct sockaddr_in bind_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(SBR_UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(s_sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGE(TAG, "Socket unable to bind: errno %d", errno);
        close(s_sock);
        s_sock = -1;
        return ESP_FAIL;
    }

    // Set socket to STRICT NON-BLOCKING mode
    int flags = fcntl(s_sock, F_GETFL, 0);
    if (flags < 0 || fcntl(s_sock, F_SETFL, flags | O_NONBLOCK) < 0) {
        ESP_LOGE(TAG, "Failed to set non-blocking mode: errno %d", errno);
        close(s_sock);
        s_sock = -1;
        return ESP_FAIL;
    }

    // Configure Subnet Broadcast target (192.168.4.255:9000)
    memset(&s_broadcast_addr, 0, sizeof(s_broadcast_addr));
    s_broadcast_addr.sin_family = AF_INET;
    s_broadcast_addr.sin_port = htons(SBR_UDP_PORT);
    s_broadcast_addr.sin_addr.s_addr = inet_addr(SBR_UDP_BROADCAST_IP);

    ESP_LOGI(TAG, "UDP Socket ready on port %d (Subnet Broadcast: %s)",
             SBR_UDP_PORT, SBR_UDP_BROADCAST_IP);
    return ESP_OK;
}

esp_err_t udp_telemetry_send_packet(const robot_telemetry_pkt_t *pkt)
{
    if (s_sock < 0 || pkt == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    ssize_t sent = sendto(s_sock, pkt, sizeof(robot_telemetry_pkt_t), 0,
                          (struct sockaddr *)&s_broadcast_addr, sizeof(s_broadcast_addr));

    if (sent < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return ESP_ERR_TIMEOUT;
        }
        return ESP_FAIL;
    }

    return (sent == sizeof(robot_telemetry_pkt_t)) ? ESP_OK : ESP_FAIL;
}

esp_err_t udp_telemetry_receive_cmd(robot_command_pkt_t *cmd)
{
    if (s_sock < 0 || cmd == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    struct sockaddr_in source_addr;
    socklen_t socklen = sizeof(source_addr);

    ssize_t len = recvfrom(s_sock, cmd, sizeof(robot_command_pkt_t), 0,
                           (struct sockaddr *)&source_addr, &socklen);

    if (len < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return ESP_ERR_NOT_FOUND; // No packet waiting (normal)
        }
        return ESP_FAIL;
    }

    if (len == sizeof(robot_command_pkt_t)) {
        return ESP_OK;
    }

    return ESP_ERR_INVALID_SIZE;
}
