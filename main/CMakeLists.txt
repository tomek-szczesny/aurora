idf_component_register(SRCS "aurora.c"
                    PRIV_REQUIRES esp_driver_rmt esp_driver_ledc esp_driver_i2c esp_wifi
                    INCLUDE_DIRS ".")
