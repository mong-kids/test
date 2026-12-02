/* [DSCNN-LAND-0929] 嵌入模型 C 接口 (C/C++ 双链) */
#ifndef DSCNN_MODEL_H
#define DSCNN_MODEL_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
extern const unsigned char dscnn_model_tflite[];
extern const unsigned int  dscnn_model_tflite_len;
#ifdef __cplusplus
}
#endif
#endif
