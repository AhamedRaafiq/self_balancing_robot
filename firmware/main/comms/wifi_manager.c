#include "wifi_manager.h"
#include <string.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "lwip/inet.h"

static const char *TAG = "WIFI_MGR";

static esp_netif_t *s_ap_netif = NULL;
static uint8_t s_connected_clients = 0;
static char s_robot_ip_str[16] = "192.168.4.1";

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT) {
        if (event_id == WIFI_EVENT_AP_STACONNECTED) {
            wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *)event_data;
            s_connected_clients++;
            ESP_LOGI(TAG, "Client connected: MAC=" MACSTR ", AID=%d (Total: %d)",
                     MAC2STR(event->mac), event->aid, s_connected_clients);
        } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
            wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)event_data;
            if (s_connected_clients > 0) s_connected_clients--;
            ESP_LOGI(TAG, "Client disconnected: MAC=" MACSTR ", AID=%d (Total: %d)",
                     MAC2STR(event->mac), event->aid, s_connected_clients);
        }
    }
}

esp_err_t wifi_manager_init_softap(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    s_ap_netif = esp_netif_create_default_wifi_ap();
    if (s_ap_netif == NULL) {
        ESP_LOGE(TAG, "Failed to create default SoftAP netif");
        return ESP_FAIL;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = SBR_WIFI_SSID,
            .ssid_len = strlen(SBR_WIFI_SSID),
            .channel = SBR_WIFI_CHANNEL,
            .password = SBR_WIFI_PASS,
            .max_connection = SBR_MAX_STA_CONN,
            .authmode = WIFI_AUTH_WPA_WPA2_PSK,
            .beacon_interval = 100, // Standard 100 ms beacon
            .pmf_cfg = {
                .required = false,
            },
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Disable Wi-Fi power save mode so radio is always fully active
    esp_wifi_set_ps(WIFI_PS_NONE);
    // Set RF power to maximum (78 = 19.5 dBm)
    esp_wifi_set_max_tx_power(78);

    ESP_LOGI(TAG, "SoftAP active. SSID: %s, Channel: %d, IP: %s",
             SBR_WIFI_SSID, SBR_WIFI_CHANNEL, s_robot_ip_str);

    return ESP_OK;
}

bool wifi_manager_has_clients(void)
{
    return (s_connected_clients > 0);
}

const char *wifi_manager_get_ip(void)
{
    return s_robot_ip_str;
}
