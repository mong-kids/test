# 78__esp-opus — libopus SILK resampler 子集 (H500 裁剪版)
#
# 移植自 xiaozhi-esp32 的 managed_components/78__esp-opus (v1.0.5, MIT/BSD-3),
# 仅保留 SILK resampler 所需文件, 目录布局与上游一一对应, 便于对比:
#   include/  — opus_types.h, opus_defines.h
#   celt/     — arch.h, ecintrin.h, stack_alloc.h, cpu_support.h
#   silk/     — SILK resampler 源码 + 依赖头
#   src/      — H500 封装: h5xx_resample_silk.{c,h}
#
# 注意: 与上游完整组件不同, 此处不启用 FIXED_POINT(减少依赖面),
# 仅定义 OPUS_BUILD / USE_ALLOCA / HAVE_ALLOCA_H。

# SILK resampler 源文件 (与上游 silk/ 目录一一对应)
set(SILK_RESAMPLER_SOURCES
    silk/resampler.c
    silk/resampler_rom.c
    silk/resampler_private_IIR_FIR.c
    silk/resampler_private_down_FIR.c
    silk/resampler_private_AR2.c
    silk/resampler_private_up2_HQ.c
)

set(PRIV_INCLUDES "include/" "celt/" "silk/" "src/" ".")

set(OPUS_COMPILE_OPTIONS
    -DHAVE_ALLOCA_H
    -DUSE_ALLOCA
    -DOPUS_BUILD
)

idf_component_register(SRCS ${SILK_RESAMPLER_SOURCES} "src/h5xx_resample_silk.c"
                       INCLUDE_DIRS "include" "src"
                       PRIV_INCLUDE_DIRS ${PRIV_INCLUDES})

target_compile_options(${COMPONENT_LIB} PRIVATE ${OPUS_COMPILE_OPTIONS})
