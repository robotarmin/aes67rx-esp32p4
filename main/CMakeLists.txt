# A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
idf_component_register(
    SRCS "main.c" "sdp.c" "rx.c" "jitter.c" "net.c" "ptp_esp.c" "ptp_mgmt.c" "audio_i2s.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_eth esp_netif esp_event esp_driver_i2s esp_timer esp_mm pthread
                  esp_hw_support esp_hal_clock
    EMBED_TXTFILES "stream.sdp")
