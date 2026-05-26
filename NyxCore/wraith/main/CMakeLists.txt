idf_component_register(
    SRCS "wraith.c" "anomaly.c" "autoencoder.c" "multi_monitor.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES micro_ros_espidf_component esp_timer
)
