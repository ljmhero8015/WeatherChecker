idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_lcd esp_driver_spi esp_driver_i2c esp_adc esp_driver_gpio)
