# 参考 ESP-ADF 官方 esp-adf-libs/esp_h264 (esp32s3) 的链接写法:
# - add_prebuilt_library 用 PRIV_REQUIRES 而非 COMPONENT
# - 用 ${COMPONENT_LIB} + INTERFACE 链接 prebuilt 库
# audio_calloc/audio_calloc_inner/audio_free 由 components/audio_sal (复制自 ESP-ADF
# audio_sal/audio_mem.c 的源码组件) 提供, 补全 libesp_processing.a/libesp_codec.a/
# libesp_audio.a 的未定义引用。libesp_audio.a 本身不提供这些符号, 仅作算法库链接。
IF (${IDF_TARGET} STREQUAL "esp32s3")
idf_component_register(INCLUDE_DIRS "include" PRIV_INCLUDE_DIRS "include/processing" REQUIRES heap audio_sal)
get_filename_component(BASE_DIR ${CMAKE_CURRENT_SOURCE_DIR} NAME)
add_prebuilt_library(esp_codec_processing "${CMAKE_CURRENT_SOURCE_DIR}/lib/${CONFIG_IDF_TARGET}/libesp_processing.a"
                    PRIV_REQUIRES ${BASE_DIR})
add_prebuilt_library(esp_codec_audio "${CMAKE_CURRENT_SOURCE_DIR}/lib/${CONFIG_IDF_TARGET}/libesp_audio.a"
                    PRIV_REQUIRES ${BASE_DIR})
target_link_libraries(${COMPONENT_LIB} INTERFACE "-L ${CMAKE_CURRENT_SOURCE_DIR}/lib/${CONFIG_IDF_TARGET}")
# --start-group/--end-group 让链接器在组内循环扫描,
# 解决 libesp_processing.a 先引用 libesp_audio.a 符号(因扫描顺序导致的 undefined reference)。
target_link_libraries(${COMPONENT_LIB} INTERFACE
    "-Wl,--start-group"
    esp_codec_processing
    esp_codec_audio
    "-Wl,--end-group")
ENDIF ()
