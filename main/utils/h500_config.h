#ifndef H500_CONFIG_H
#define H500_CONFIG_H
#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
esp_err_t h500_config_init(void);
uint8_t   h500_config_get_volume(void);
void      h500_config_set_volume(uint8_t pct);
bool      h500_config_get_aec(void);
void      h500_config_set_aec(bool on);
bool      h500_config_get_ai(void);
void      h500_config_set_ai(bool on);
uint8_t   h500_config_get_node_id(void);
void      h500_config_set_node_id(uint8_t id);
uint32_t  h500_config_get_call_count(void);
void      h500_config_inc_call_count(void);
void      h500_config_set_call_count(uint32_t v);
uint32_t  h500_config_get_err_count(void);
void      h500_config_inc_err_count(void);
void      h500_config_set_err_count(uint32_t v);
uint16_t  h500_config_get_location_id(void);   /* [LOC-ID-0915] S04:164 */
void      h500_config_set_location_id(uint16_t v);
esp_err_t h500_config_get_str(const char *key, char *buf, size_t *len);
esp_err_t h500_config_set_str(const char *key, const char *value);
esp_err_t h500_config_get_blob(const char *key, void *buf, size_t *len);
esp_err_t h500_config_set_blob(const char *key, const void *buf, size_t len);
esp_err_t h500_config_force_identity(uint8_t id, uint16_t location);
esp_err_t h500_config_modify_clear_identity(void);

#ifdef __cplusplus
}
#endif
#endif

