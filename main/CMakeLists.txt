idf_component_register(SRCS "app_main.c" "mpu9250.c" "fusion.c"
                       PRIV_REQUIRES driver esp_timer
                       INCLUDE_DIRS ".")
