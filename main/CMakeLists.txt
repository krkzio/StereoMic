idf_component_register(SRCS "audio_streamer.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_http_server driver nvs_flash esp_wifi)