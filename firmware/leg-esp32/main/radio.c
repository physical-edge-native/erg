/*
 * ESP-NOW for the command messages (Issue #238): see radio.h. Written with an AI assistant; not yet run on a board.
 */
#include "radio.h"

#include <string.h>

#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "nvs_flash.h"

static const char *TAG = "radio";
static const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct {
    uint8_t len;
    uint8_t data[ERGM_MAX];
} packet_t;

static QueueHandle_t s_queue;
static volatile uint32_t s_overflows;

static void on_receive(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    (void)info;
    if (len <= 0 || len > ERGM_MAX) return;
    packet_t p;
    p.len = (uint8_t)len;
    memcpy(p.data, data, (size_t)len);
    if (xQueueSend(s_queue, &p, 0) != pdTRUE) s_overflows++;
}

bool radio_init(uint8_t channel)
{
    s_queue = xQueueCreate(RADIO_QUEUE, sizeof(packet_t));
    if (!s_queue) return false;
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_receive));
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, BROADCAST, 6);
    peer.channel = channel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    ESP_LOGI(TAG, "ESP-NOW on channel %u", channel);
    return true;
}

size_t radio_take(uint8_t buf[ERGM_MAX])
{
    packet_t p;
    if (!s_queue || xQueueReceive(s_queue, &p, 0) != pdTRUE) return 0;
    memcpy(buf, p.data, p.len);
    return p.len;
}

bool radio_broadcast(const uint8_t *data, size_t len)
{
    return esp_now_send(BROADCAST, data, len) == ESP_OK;
}

uint32_t radio_overflows(void) { return s_overflows; }
