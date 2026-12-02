# 复制自 ESP-ADF 官方组件 audio_sal 的 audio_mem.c,
# 仅保留 audio_calloc/audio_free/audio_calloc_inner 等内存分配符号的实现,
# 供 libesp_processing.a / libesp_codec.a / libesp_audio.a 链接时补全未定义引用。
# 源码: D:/esp/v5.4.3/esp-adf/components/audio_sal/audio_mem.c (ESPRESSIF MIT License)
idf_component_register(
    SRCS "audio_mem.c"
    INCLUDE_DIRS "include"
    REQUIRES heap
)
