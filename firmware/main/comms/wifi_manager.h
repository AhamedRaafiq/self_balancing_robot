#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include "esp_err.h"
#include <stdbool.h>

#define SBR_WIFI_SSID      "ESP_WiFi_RFQ"
#define SBR_WIFI_PASS      "680410283"
#define SBR_WIFI_CHANNEL   1
#define SBR_MAX_STA_CONN   4

esp_err_t wifi_manager_init_softap(void);
bool wifi_manager_has_clients(void);
const char *wifi_manager_get_ip(void);

#endif // WIFI_MANAGER_H
