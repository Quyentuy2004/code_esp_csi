/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "nvs_flash.h"

#include "esp_mac.h"
#include "rom/ets_sys.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_csi_gain_ctrl.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include <inttypes.h>

// ==========================================
// THÊM THƯ VIỆN QUẢN LÝ NGUỒN VÀ SERIAL
#include "driver/uart.h"
#include "esp_sleep.h"
// ==========================================

// Tạo một RingBuffer kích thước 32KB
RingbufHandle_t csi_ringbuf = NULL;

// Định nghĩa chiều dài tối đa của mảng CSI data
#define MAX_CSI_LEN 256

typedef struct {
    uint32_t rx_id;
    uint8_t mac[6];
    int8_t rssi;
    int8_t noise_floor;
    uint8_t rate;
    uint8_t channel;
    uint32_t timestamp;
    uint16_t sig_len;
    uint8_t cur_bb_format;
    uint8_t agc_gain;
    int8_t fft_gain;
    float compensate_gain;
    
    // Dữ liệu mảng CSI
    uint16_t buf_len;
    uint8_t first_word_invalid;
    int8_t csi_buf[MAX_CSI_LEN];
} csi_raw_packet_t;

#define CONFIG_LESS_INTERFERENCE_CHANNEL   11
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61 || (CONFIG_IDF_TARGET_ESP32C6 && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0))
#define CONFIG_WIFI_BAND_MODE               WIFI_BAND_MODE_2G_ONLY
#define CONFIG_WIFI_2G_BANDWIDTHS           WIFI_BW_HT40
#define CONFIG_WIFI_5G_BANDWIDTHS           WIFI_BW_HT40
#define CONFIG_WIFI_2G_PROTOCOL             WIFI_PROTOCOL_11N
#define CONFIG_WIFI_5G_PROTOCOL             WIFI_PROTOCOL_11N
#else
#define CONFIG_WIFI_BANDWIDTH           WIFI_BW_HT40
#endif

#define CONFIG_ESP_NOW_PHYMODE           WIFI_PHY_MODE_HT40
#define CONFIG_ESP_NOW_RATE             WIFI_PHY_RATE_MCS0_LGI
#define CONFIG_FORCE_GAIN                   0

#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61
#define CSI_FORCE_LLTF                      0
#endif

#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32C3 || CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C61
#define CONFIG_GAIN_CONTROL                 1
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define ESP_IF_WIFI_STA ESP_MAC_WIFI_STA
#endif

static const uint8_t CONFIG_CSI_SEND_MAC[] = {0x1a, 0x00, 0x00, 0x00, 0x00, 0x00};
static const char *TAG = "csi_recv";

static void wifi_init()
{
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_init());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

#if CONFIG_IDF_TARGET_ESP32C5
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_band_mode(CONFIG_WIFI_BAND_MODE);
    wifi_protocols_t protocols = {
        .ghz_2g = CONFIG_WIFI_2G_PROTOCOL,
        .ghz_5g = CONFIG_WIFI_5G_PROTOCOL
    };
    ESP_ERROR_CHECK(esp_wifi_set_protocols(ESP_IF_WIFI_STA, &protocols));
    wifi_bandwidths_t bandwidth = {
        .ghz_2g = CONFIG_WIFI_2G_BANDWIDTHS,
        .ghz_5g = CONFIG_WIFI_5G_BANDWIDTHS
    };
    ESP_ERROR_CHECK(esp_wifi_set_bandwidths(ESP_IF_WIFI_STA, &bandwidth));
#elif (CONFIG_IDF_TARGET_ESP32C6 && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)) || CONFIG_IDF_TARGET_ESP32C61
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_band_mode(CONFIG_WIFI_BAND_MODE);
    wifi_protocols_t protocols = {
        .ghz_2g = CONFIG_WIFI_2G_PROTOCOL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_protocols(ESP_IF_WIFI_STA, &protocols));
    wifi_bandwidths_t bandwidth = {
        .ghz_2g = CONFIG_WIFI_2G_BANDWIDTHS,
    };
    ESP_ERROR_CHECK(esp_wifi_set_bandwidths(ESP_IF_WIFI_STA, &bandwidth));
#else
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(ESP_IF_WIFI_STA, CONFIG_WIFI_BANDWIDTH));
    ESP_ERROR_CHECK(esp_wifi_start());
#endif

    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
#if CONFIG_IDF_TARGET_ESP32C5
    if ((CONFIG_WIFI_BAND_MODE == WIFI_BAND_MODE_2G_ONLY && CONFIG_WIFI_2G_BANDWIDTHS == WIFI_BW_HT20)
            || (CONFIG_WIFI_BAND_MODE == WIFI_BAND_MODE_5G_ONLY && CONFIG_WIFI_5G_BANDWIDTHS == WIFI_BW_HT20)) {
        ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_LESS_INTERFERENCE_CHANNEL, WIFI_SECOND_CHAN_NONE));
    } else {
        ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_LESS_INTERFERENCE_CHANNEL, WIFI_SECOND_CHAN_BELOW));
    }
#elif (CONFIG_IDF_TARGET_ESP32C6 && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)) || CONFIG_IDF_TARGET_ESP32C61
    if (CONFIG_WIFI_BAND_MODE == WIFI_BAND_MODE_2G_ONLY && CONFIG_WIFI_2G_BANDWIDTHS == WIFI_BW_HT20) {
        ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_LESS_INTERFERENCE_CHANNEL, WIFI_SECOND_CHAN_NONE));
    } else {
        ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_LESS_INTERFERENCE_CHANNEL, WIFI_SECOND_CHAN_BELOW));
    }
#else
    if (CONFIG_WIFI_BANDWIDTH == WIFI_BW_HT20) {
        ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_LESS_INTERFERENCE_CHANNEL, WIFI_SECOND_CHAN_NONE));
    } else {
        ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_LESS_INTERFERENCE_CHANNEL, WIFI_SECOND_CHAN_BELOW));
    }
#endif

    ESP_ERROR_CHECK(esp_wifi_set_mac(WIFI_IF_STA, CONFIG_CSI_SEND_MAC));
}

static void wifi_esp_now_init(esp_now_peer_info_t peer)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_set_pmk((uint8_t *)"pmk1234567890123"));
    esp_now_rate_config_t rate_config = {
        .phymode = CONFIG_ESP_NOW_PHYMODE,
        .rate = CONFIG_ESP_NOW_RATE,
        .ersu = false,
        .dcm = false
    };
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    ESP_ERROR_CHECK(esp_now_set_peer_rate_config(peer.peer_addr, &rate_config));

}

static void wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info->buf || memcmp(info->mac, CONFIG_CSI_SEND_MAC, 6)) return;

    const wifi_pkt_rx_ctrl_t *rx_ctrl = &info->rx_ctrl;
    static uint8_t agc_gain = 0;
    static int8_t fft_gain = 0;
    float compensate_gain = 1.0f;

    // 1. Khởi tạo struct dữ liệu thô
    csi_raw_packet_t raw_pkt;
    raw_pkt.rx_id = *(uint32_t *)(info->payload + 15);
    memcpy(raw_pkt.mac, info->mac, 6);
    raw_pkt.rssi = rx_ctrl->rssi;
    raw_pkt.noise_floor = rx_ctrl->noise_floor;
    raw_pkt.rate = rx_ctrl->rate;
    raw_pkt.channel = rx_ctrl->channel;
    raw_pkt.timestamp = rx_ctrl->timestamp;
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C61
    raw_pkt.cur_bb_format = rx_ctrl->cur_bb_format;
#else
    raw_pkt.cur_bb_format = rx_ctrl->sig_mode;
#endif
    raw_pkt.agc_gain = agc_gain;
    raw_pkt.fft_gain = fft_gain;
    raw_pkt.compensate_gain = compensate_gain;
    
    raw_pkt.first_word_invalid = info->first_word_invalid;
    
    // 2. Copy mảng CSI (giới hạn độ dài để không tràn bộ nhớ)
    raw_pkt.buf_len = (info->len > MAX_CSI_LEN) ? MAX_CSI_LEN : info->len;
    memcpy(raw_pkt.csi_buf, info->buf, raw_pkt.buf_len);

    // 3. Đẩy nguyên Struct nhị phân vào RingBuffer
    if (csi_ringbuf) {
        xRingbufferSend(csi_ringbuf, &raw_pkt, sizeof(csi_raw_packet_t), 0);
    }
}

static void wifi_csi_init()
{
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61
    wifi_csi_config_t csi_config = {
        .enable                   = true,
        .acquire_csi_legacy       = false,
        .acquire_csi_force_lltf   = CSI_FORCE_LLTF,
        .acquire_csi_ht20         = true,
        .acquire_csi_ht40         = true,
        .acquire_csi_vht          = false,
        .acquire_csi_su           = false,
        .acquire_csi_mu           = false,
        .acquire_csi_dcm          = false,
        .acquire_csi_beamformed   = false,
        .acquire_csi_he_stbc_mode = 2,
        .val_scale_cfg            = 0,
        .dump_ack_en              = false,
        .reserved                 = false
    };
#elif CONFIG_IDF_TARGET_ESP32C6
    wifi_csi_config_t csi_config = {
        .enable                 = true,
        .acquire_csi_legacy     = false,
        .acquire_csi_ht20       = true,
        .acquire_csi_ht40       = true,
        .acquire_csi_su         = true,
        .acquire_csi_mu         = true,
        .acquire_csi_dcm        = true,
        .acquire_csi_beamformed = true,
        .acquire_csi_he_stbc    = 2,
        .val_scale_cfg          = false,
        .dump_ack_en            = false,
        .reserved               = false
    };
#else
    wifi_csi_config_t csi_config = {
        .lltf_en           = true,
        .htltf_en          = true,
        .stbc_htltf2_en    = true,
        .ltf_merge_en      = true,
        .channel_filter_en = true,
        .manu_scale        = false,
        .shift             = false,
    };
#endif
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_config));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(wifi_csi_rx_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));
}

// =========================================================================
// TASK LẮNG NGHE LỆNH 'Z' ĐƯỢC CHẠY SONG SONG VỚI TASK IN CSI
// =========================================================================
static void power_management_task(void *pvParameters)
{
    // Cài đặt UART0 để đọc mà không làm hỏng cấu hình ghi nhị phân của bạn
    uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);

    while (1) {
        uint8_t incomingByte = 0;
        // Đọc cực nhanh cổng USB (Timeout = 0)
        int len = uart_read_bytes(UART_NUM_0, &incomingByte, 1, 0);
        
        if (len > 0 && incomingByte == 'Z') {
            // Khi nhận được lệnh, ta dừng phát CSI và bắn trả ACK
            const char* ack_msg = "SLEEP_ACK\n";
            uart_write_bytes(UART_NUM_0, ack_msg, strlen(ack_msg));
            
            vTaskDelay(100 / portTICK_PERIOD_MS); // Chờ 100ms để in nốt log
            
            esp_wifi_stop(); // Tắt Wi-Fi
            esp_deep_sleep_start(); // Đi ngủ!
        }

        vTaskDelay(50 / portTICK_PERIOD_MS); // Nghỉ 50ms tránh tốn CPU
    }
}

static void csi_print_task(void *pvParameters)
{
    size_t item_size;
    static uint8_t bin_buf[512]; 

    while (1) {
        csi_raw_packet_t *pkt = (csi_raw_packet_t *)xRingbufferReceive(csi_ringbuf, &item_size, portMAX_DELAY);
        
        if (pkt != NULL) {
            int offset = 0;

            // 1. Header Đồng Bộ
            bin_buf[offset++] = 0xAA;
            bin_buf[offset++] = 0xBB;

            // 2. CSI ID 
            memcpy(&bin_buf[offset], &pkt->rx_id, 4);
            offset += 4;

            // 3. Chiều dài mảng CSI
            memcpy(&bin_buf[offset], &pkt->buf_len, 2);
            offset += 2;

            // 4. Mảng dữ liệu CSI
            for (int i = 0; i < pkt->buf_len; i++) {
                bin_buf[offset++] = (int8_t)(pkt->compensate_gain * pkt->csi_buf[i]);
            }

            // Bắn nhị phân qua cáp USB
            fwrite(bin_buf, 1, offset, stdout);
            fflush(stdout); 
            
            vRingbufferReturnItem(csi_ringbuf, (void *)pkt);
        }
    }
}

void app_main()
{
    // 1. Tạo RingBuffer
    csi_ringbuf = xRingbufferCreate(64 * 1024, RINGBUF_TYPE_NOSPLIT);
    if (csi_ringbuf == NULL) {
        ESP_LOGE(TAG, "Loi khoi tao RingBuffer! Khong the tiep tuc.");
        return;
    }

    // 2. Chạy Task in CSI nhị phân (Mức độ ưu tiên cao: 5)
    xTaskCreatePinnedToCore(csi_print_task, "csi_print_task", 4096, NULL, 5, NULL, tskNO_AFFINITY);

    // 3. Chạy Task lắng nghe lệnh Ru Ngủ (Mức độ ưu tiên thấp hơn: 2)
    xTaskCreatePinnedToCore(power_management_task, "power_mgmt_task", 2048, NULL, 2, NULL, tskNO_AFFINITY);

    /** Initialize NVS & Wi-Fi */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_init();

    esp_now_peer_info_t peer = {
        .channel   = CONFIG_LESS_INTERFERENCE_CHANNEL,
        .ifidx     = WIFI_IF_STA,
        .encrypt   = false,
        .peer_addr = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
    };

    wifi_esp_now_init(peer);

    /** Khởi động bắt sóng CSI */
    wifi_csi_init();
}