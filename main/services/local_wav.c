#include "local_wav.h"
#include "adpcm_codec.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "h500_log.h"
#include <string.h>
#include <math.h>
extern const uint8_t wav_assets_start[] asm("_binary_wav_assets_bin_start");
extern const uint8_t wav_assets_end[] asm("_binary_wav_assets_bin_end");
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static bool claimed,playing,looped,failed;
static bool synthetic;
static uint32_t note_phase,note_step;
static int16_t note_table[256];
static bool note_table_ready;
static uint8_t selected,level;
static uint32_t rate,samples,codec,lease;
static uint64_t position;
static const uint8_t *data;
static adpcm_dec_t decoder;
static uint32_t decoded;
static int16_t before,last;
static uint32_t u32(const uint8_t *p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static uint32_t now_ms(void){return (uint32_t)(xTaskGetTickCount()*portTICK_PERIOD_MS);}
static void rewind_clip(void){position=0;decoded=0;before=last=0;adpcm_dec_init(&decoder);}
void h500_local_wav_hold(void){portENTER_CRITICAL(&lock);claimed=true;playing=false;failed=false;synthetic=false;selected=0;lease=now_ms()+5000;portEXIT_CRITICAL(&lock);}
void h500_local_wav_stop(void){portENTER_CRITICAL(&lock);claimed=playing=false;selected=0;portEXIT_CRITICAL(&lock);}
bool h500_local_wav_claimed(void){portENTER_CRITICAL(&lock);bool value=claimed;portEXIT_CRITICAL(&lock);return value;}
static esp_err_t local_wav_command_impl(uint8_t asset,uint8_t gain,uint8_t flags){
 if(gain>100 || (flags&~3))return ESP_ERR_INVALID_ARG;
 portENTER_CRITICAL(&lock);
 if(!claimed){portEXIT_CRITICAL(&lock);return ESP_ERR_INVALID_STATE;}
 if(flags&2){
  bool ok=!failed && selected==asset;lease=now_ms()+5000;
  portEXIT_CRITICAL(&lock);return ok?ESP_OK:ESP_FAIL;
 }
 size_t size=(size_t)(wav_assets_end-wav_assets_start);
 if(size<16 || memcmp(wav_assets_start,"HJWV",4) || u32(wav_assets_start+4)!=1 ||
    u32(wav_assets_start+12)!=size || !asset || asset>u32(wav_assets_start+8) ||
    16u+(size_t)asset*32u>size){portEXIT_CRITICAL(&lock);return ESP_ERR_NOT_FOUND;}
 const uint8_t *e=wav_assets_start+16+(asset-1)*32;
 uint32_t c=u32(e+4),r=u32(e+8),n=u32(e+12),off=u32(e+16),len=u32(e+20);
 if(u32(e)!=asset || c>1 || r<8000 || r>48000 || !n || off>size || len>size-off ||
    (c==0?(uint64_t)n*2>len:((uint64_t)n+1)/2>len)){
  portEXIT_CRITICAL(&lock);return ESP_ERR_INVALID_SIZE;
 }
 synthetic=false;selected=asset;level=gain;looped=(flags&1)!=0;codec=c;rate=r;samples=n;data=wav_assets_start+off;
 rewind_clip();failed=false;playing=true;lease=now_ms()+5000;portEXIT_CRITICAL(&lock);
 H500_LOGI(LOG_AUDIO,"LOCAL WAV start asset=%u gain=%u loop=%u build=HJ-20261027-LOCAL-WAV",asset,gain,(flags&1)!=0);
 return ESP_OK;
}
esp_err_t h500_local_wav_command(uint8_t asset,uint8_t gain,uint8_t flags){
 esp_err_t rc=local_wav_command_impl(asset,gain,flags);
 if(rc!=ESP_OK){
  portENTER_CRITICAL(&lock);
  bool c=claimed,p=playing,f=failed;uint8_t a=selected;
  int32_t remaining=(int32_t)(lease-now_ms());
  portEXIT_CRITICAL(&lock);
  H500_LOGW(LOG_AUDIO,"LOCAL WAV reject op=%s asset=%u gain=%u flags=0x%02x err=%s(0x%x) claimed=%u playing=%u failed=%u selected=%u lease_remaining_ms=%ld",
   (flags&2)?"check":"start",asset,gain,flags,esp_err_to_name(rc),(unsigned)rc,c,p,f,a,(long)remaining);
 }
 return rc;
}
esp_err_t h500_local_wav_assignment_note(uint8_t id,uint8_t gain){
 static const uint16_t hz[16]={262,294,330,349,392,440,494,523,587,659,698,784,880,988,1047,1175};
 if(id<1 || id>16 || gain>100)return ESP_ERR_INVALID_ARG;
 // Initialized by the serialized MODIFY handler, outside the audio critical section.
 if(!note_table_ready){
  for(int i=0;i<256;i++)note_table[i]=(int16_t)(16000.0f*sinf(6.28318530718f*i/256.0f));
  note_table_ready=true;
 }
 uint32_t step=(uint32_t)(((uint64_t)hz[id-1]<<32)/48000u);
 portENTER_CRITICAL(&lock);
 claimed=true;playing=true;failed=false;synthetic=true;looped=false;selected=0;
 level=gain;rate=48000;samples=14400;position=0;note_phase=0;note_step=step;lease=now_ms()+5000;
 portEXIT_CRITICAL(&lock);
 H500_LOGI(LOG_AUDIO,"MODIFY note index=%u hz=%u gain=%u duration=300ms build=HJ-20261103-SCAN-SCALE-ALL-FINISH",id,hz[id-1],gain);
 return ESP_OK;
}
static int16_t sample_at(uint32_t index){
 if(index>=samples)index=samples-1;
 if(codec==0)return (int16_t)((uint16_t)data[index*2]|((uint16_t)data[index*2+1]<<8));
 while(decoded<=index){
  uint8_t packed=data[decoded/2];
  before=last;last=adpcm_decode_sample(&decoder,(decoded&1)?packed>>4:packed&15);decoded++;
 }
 return index+1==decoded?last:before;
}
size_t h500_local_wav_render(int16_t *pcm,size_t capacity,uint8_t node_volume){
 portENTER_CRITICAL(&lock);
 if(!claimed){portEXIT_CRITICAL(&lock);return 0;}
 if((int32_t)(now_ms()-lease)>=0){playing=false;failed=true;}
 if(capacity>960)capacity=960;
 if(node_volume>100)node_volume=100;
 for(size_t i=0;i<capacity;i++){
  int32_t value=0;
  if(playing){
   uint64_t scaled=position*rate;uint32_t index=(uint32_t)(scaled/48000);
   if(index>=samples){
    if(looped){rewind_clip();scaled=0;index=0;}else playing=false;
   }
   if(playing){
    if(synthetic){
     value=note_table[note_phase>>24];note_phase+=note_step;
     // Five-millisecond fades avoid a click at the start/end of each note.
     uint32_t edge=(uint32_t)position;
     if(samples-position<edge)edge=(uint32_t)(samples-position);
     if(edge<240)value=value*(int32_t)edge/240;
    }else{
     int32_t a=sample_at(index),b=sample_at(index+1);
     value=a+(int32_t)(((int64_t)(b-a)*(int64_t)(scaled%48000))/48000);
    }
    value=(int32_t)((int64_t)value*level*node_volume/10000);position++;
   }
  }
  pcm[i]=(int16_t)value;
 }
 portEXIT_CRITICAL(&lock);return capacity;
}
void h500_local_wav_output_error(void){portENTER_CRITICAL(&lock);playing=false;failed=true;portEXIT_CRITICAL(&lock);}
