#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "driver/i2s_std.h"

// --- CẤU HÌNH TỪ CODE CŨ ---
#define WIFI_SSID "P906"
#define WIFI_PASS "10112006"

#define I2S_BCLK 12
#define I2S_LRCL 11
#define I2S_DIN  10
#define SAMPLE_RATE 16000

static const char *TAG = "AUDIO_WS";

// Các biến toàn cục
static httpd_handle_t server = NULL;
static i2s_chan_handle_t rx_chan;

/* ==========================================
 * 1. CẤU HÌNH WI-FI
 * ========================================== */
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGI(TAG, "Mất kết nối Wi-Fi. Đang thử lại...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Đã kết nối Wi-Fi! IP: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

void wifi_init_sta(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}

/* ==========================================
 * 2. CẤU HÌNH WEBSOCKET SERVER
 * ========================================== */
// Hàm xử lý khi có client kết nối tới
static esp_err_t ws_handler(httpd_req_t *req) {
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "Client mới đã kết nối WebSocket");
        return ESP_OK;
    }
    return ESP_OK;
}

void start_websocket_server(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 81; // Giữ nguyên port 81 như code cũ

    ESP_LOGI(TAG, "Khởi động WebSockets Server trên port %d", config.server_port);
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t ws_uri = {
            .uri        = "/", // URL gốc
            .method     = HTTP_GET,
            .handler    = ws_handler,
            .user_ctx   = NULL,
            .is_websocket = true
        };
        httpd_register_uri_handler(server, &ws_uri);
    }
}

/* ==========================================
 * 3. CẤU HÌNH I2S (CHUẨN MỚI ESP-IDF V5)
 * ========================================== */
void i2s_init(void) {
    i2s_chan_config_t rx_chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&rx_chan_cfg, NULL, &rx_chan));

    i2s_std_config_t rx_std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_BCLK,
            .ws   = I2S_LRCL,
            .dout = I2S_GPIO_UNUSED,
            .din  = I2S_DIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };
    rx_std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT; // Chỉ lấy kênh trái
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &rx_std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));
}

/* ==========================================
 * 4. TASK TRUYỀN ÂM THANH (TƯƠNG ĐƯƠNG VỚI loop)
 * ========================================== */
void audio_stream_task(void *pvParameters) {
    int32_t buf[256];
    int16_t out[256];
    size_t bytesRead;

    while (1) {
        // Đọc dữ liệu từ I2S
        if (i2s_channel_read(rx_chan, buf, sizeof(buf), &bytesRead, portMAX_DELAY) == ESP_OK) {
            int samples = bytesRead / 4;
            
            // Ép kiểu và dịch bit từ 32-bit sang 16-bit
            for (int i = 0; i < samples; i++) {
                out[i] = buf[i] >> 14; 
            }

            // Gửi Broadcast tới tất cả client đang kết nối
            if (server != NULL) {
                size_t max_clients = 10; // Giới hạn tối đa 10 client
                int client_fds[10];
                size_t client_count = max_clients;

                // Lấy danh sách File Descriptor (FD) của các client
                if (httpd_get_client_list(server, &client_count, client_fds) == ESP_OK) {
                    for (int i = 0; i < client_count; i++) {
                        httpd_ws_frame_t ws_pkt;
                        memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
                        ws_pkt.type = HTTPD_WS_TYPE_BINARY;
                        ws_pkt.payload = (uint8_t*)out;
                        ws_pkt.len = samples * 2;
                        
                        // Gửi frame bất đồng bộ
                        httpd_ws_send_frame_async(server, client_fds[i], &ws_pkt);
                    }
                }
            }
        }
    }
}

/* ==========================================
 * 5. HÀM MAIN
 * ========================================== */
void app_main(void) {
    // Khởi tạo NVS (bắt buộc cho Wi-Fi)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "Đang khởi tạo Wi-Fi...");
    wifi_init_sta();

    ESP_LOGI(TAG, "Đang khởi tạo I2S...");
    i2s_init();

    ESP_LOGI(TAG, "Đang khởi tạo WebSockets Server...");
    start_websocket_server();

    // Tạo Task chạy ngầm để lấy âm thanh và gửi đi liên tục
    xTaskCreate(audio_stream_task, "audio_stream_task", 4096, NULL, 5, NULL);
}