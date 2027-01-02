/*
 * erg bridge (Issue #244): the PC's command messages to the legs and the legs' telemetry to the PC.
 *
 * PC --USB (SLIP frames)--> this board --ESP-NOW broadcast--> legs, and back. Every packet passes unchanged; the
 * bridge makes no message of its own and checks nothing but the frame's length. So it cannot keep the legs alive by
 * itself: if the PC stops sending, the legs' alive timeout (0.3 s) damps them, and the same if this board loses power
 * or its USB link. Runs on a Seeed XIAO ESP32C6 (borrowed from dyne's equipment list). Written with an AI assistant;
 * built in CI, not yet run on a board.
 */
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "ergm.h"

static const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct {
    uint8_t len;
    uint8_t data[ERGM_MAX];
} packet_t;

static QueueHandle_t s_to_pc;

static void on_receive(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    (void)info;
    if (len <= 0 || len > ERGM_MAX) return;
    packet_t p;
    p.len = (uint8_t)len;
    memcpy(p.data, data, (size_t)len);
    xQueueSend(s_to_pc, &p, 0); /* dropped if the PC does not read: telemetry only */
}

static void radio_start(void)
{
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
    ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_ERG_RADIO_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_receive));
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, BROADCAST, 6);
    peer.channel = CONFIG_ERG_RADIO_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
}

/* The legs' packets to the PC, SLIP-framed. */
static void to_pc_task(void *arg)
{
    (void)arg;
    packet_t p;
    uint8_t framed[2 * ERGM_MAX + 2];
    for (;;) {
        if (xQueueReceive(s_to_pc, &p, portMAX_DELAY) == pdTRUE) {
            size_t n = slip_encode(p.data, p.len, framed, sizeof framed);
            if (n) usb_serial_jtag_write_bytes(framed, n, pdMS_TO_TICKS(20));
        }
    }
}

void app_main(void)
{
    s_to_pc = xQueueCreate(32, sizeof(packet_t));
    usb_serial_jtag_driver_config_t uc = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    uc.rx_buffer_size = 1024;
    uc.tx_buffer_size = 1024;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&uc));
    radio_start();
    xTaskCreate(to_pc_task, "to_pc", 4096, NULL, 5, NULL);
    slip_decoder_t d;
    slip_init(&d);
    uint8_t buf[64];
    for (;;) { /* the PC's frames to the radio, unchanged */
        int n = usb_serial_jtag_read_bytes(buf, sizeof buf, pdMS_TO_TICKS(10));
        for (int i = 0; i < n; i++) {
            size_t k = slip_feed(&d, buf[i]);
            if (k) esp_now_send(BROADCAST, d.buf, k);
        }
    }
}
