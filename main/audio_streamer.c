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

#define WIFI_SSID "P906"
#define WIFI_PASS "10112006"

#define I2S_BCLK 7
#define I2S_LRCL 15
#define I2S_DIN  16
#define SAMPLE_RATE 16000

static const char *TAG = "AUDIO_WS_STEREO";

static httpd_handle_t server = NULL;
static i2s_chan_handle_t rx_chan;

static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0

static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGI(TAG, "Attempting to reconnect to Wi-Fi...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "IP obtained: " IPSTR, IP2STR(&event->ip_info.ip));
        // IP
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

void wifi_init_sta(void) {
    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));
    wifi_config_t wifi_config = { .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS, }, };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    ESP_LOGI(TAG, "Awaiting Wi-Fi connection to acquire an IP address...");
    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
}

static esp_err_t ws_handler(httpd_req_t *req) {
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "WebSocket client connected (FD: %d)", httpd_req_to_sockfd(req));
        return ESP_OK;
    }
    return ESP_OK;
}

void start_websocket_server(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_open_sockets = 7; 
    
    ESP_LOGI(TAG, "Starting WebSockets Server on port %d", config.server_port);
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t ws_uri = { 
            .uri = "/ws",
            .method = HTTP_GET, 
            .handler = ws_handler, 
            .user_ctx = NULL, 
            .is_websocket = true 
        };
        httpd_register_uri_handler(server, &ws_uri);
        ESP_LOGI(TAG, "URI registered: /ws");
    } else {
        ESP_LOGE(TAG, "ERROR: Failed to start the HTTP server!");
    }
}

void i2s_init(void) {
    i2s_chan_config_t rx_chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&rx_chan_cfg, NULL, &rx_chan));

    i2s_std_config_t rx_std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED, .bclk = I2S_BCLK, .ws   = I2S_LRCL, .dout = I2S_GPIO_UNUSED, .din  = I2S_DIN,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv   = false, },
        },
    };
    rx_std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT | I2S_STD_SLOT_RIGHT; 
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &rx_std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));
}

void audio_stream_task(void *pvParameters) {
    int32_t buf[1024]; 
    int16_t out[1024]; 
    size_t bytesRead;

    while (1) {
        if (i2s_channel_read(rx_chan, buf, sizeof(buf), &bytesRead, portMAX_DELAY) == ESP_OK) {
            int total_samples = bytesRead / 4; 
            
            for (int i = 0; i < total_samples; i++) {
                out[i] = buf[i] >> 14; 
            }

            if (server != NULL) {
                size_t max_clients = 7;
                int client_fds[7];
                size_t client_count = max_clients;

                if (httpd_get_client_list(server, &client_count, client_fds) == ESP_OK) {
                    for (int i = 0; i < client_count; i++) {
                        httpd_ws_frame_t ws_pkt;
                        memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
                        ws_pkt.type = HTTPD_WS_TYPE_BINARY;
                        ws_pkt.payload = (uint8_t*)out;
                        
                        ws_pkt.len = total_samples * 2; 
                        
                        httpd_ws_send_frame_async(server, client_fds[i], &ws_pkt);
                    }
                }
            }
        }
    }
}
void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_init_sta();         
    i2s_init();               
    start_websocket_server(); 
    
    xTaskCreate(audio_stream_task, "audio_stream_task", 8192, NULL, 5, NULL); 
}