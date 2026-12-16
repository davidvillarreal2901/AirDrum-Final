#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "radio.h"
#include "inference.h"
/* Original receiver protocol; model inference is entirely local to the C6. */
typedef struct {ad_packet_t packet;uint8_t mac[6];int rssi;} received_t;
static QueueHandle_t queue;
static uint8_t source[6];static bool have_source=false,have_prev=false;
static uint32_t boot,prev_seq;static uint64_t prev_t;
static float prev[6],window[WN][6];static int filled=0,since_peak=COOLDOWN;
static uint32_t predictions=0,missing=0,resets=0;
static void receive(const esp_now_recv_info_t *info,const uint8_t *data,int len){
    if(!info||!data||len!=sizeof(ad_packet_t))return;
    received_t r;memcpy(&r.packet,data,sizeof(r.packet));
    if(r.packet.magic!=AD_MAGIC||r.packet.version!=AD_VERSION||r.packet.count!=AD_BATCH)return;
    memcpy(r.mac,info->src_addr,6);r.rssi=info->rx_ctrl?info->rx_ctrl->rssi:0;xQueueSend(queue,&r,0);
}
static float energy(const float *x){return .070f*sqrtf(x[3]*x[3]+x[4]*x[4]+x[5]*x[5]);}
static void push(const float *x,uint64_t timestamp){
    if(filled<WN)memcpy(window[filled++],x,6*sizeof(float));
    else {memmove(window,window+1,(WN-1)*6*sizeof(float));memcpy(window[WN-1],x,6*sizeof(float));}
    if(since_peak<COOLDOWN)since_peak++;
    if(filled<WN||since_peak<COOLDOWN)return;
    float e=energy(window[CENTER]);if(e<NN_THRESHOLD)return;
    for(int i=CENTER-RADIUS;i<=CENTER+RADIUS;i++)if(energy(window[i])>e)return;
    since_peak=0;float confidence;int cls=ad_predict(window,&confidence);predictions++;
    printf("PRED,%s,%.3f,peak_dps=%.1f,t_us=%"PRIu64"\n",confidence>=NN_CONFIDENCE?nn_labels[cls]:"incierto",confidence,e,timestamp);
}
static void reset_window(void){filled=0;since_peak=COOLDOWN;have_prev=false;resets++;}
static void ingest(ad_sample_t s){
    float x[6]={s.ax,s.ay,s.az,s.gx,s.gy,s.gz};
    for(int i=0;i<6;i++)if(fabsf(x[i])>=32760){reset_window();return;}
    if(have_prev){
        uint32_t step=s.seq-prev_seq;
        if(!step||step>0x7fffffffu||s.t_us<=prev_t)return;
        uint64_t dt=s.t_us-prev_t;missing+=step-1;
        if(step>5||dt<2000ull*step||dt>6500ull*step)reset_window();
        else for(uint32_t j=1;j<step;j++){
            float y[6];for(int k=0;k<6;k++)y[k]=prev[k]+(x[k]-prev[k])*((float)j/step);
            push(y,prev_t+dt*j/step);
        }
    }
    push(x,s.t_us);memcpy(prev,x,sizeof(prev));prev_seq=s.seq;prev_t=s.t_us;have_prev=true;
}
void app_main(void){
    setvbuf(stdout,NULL,_IOLBF,0);queue=xQueueCreate(96,sizeof(received_t));configASSERT(queue);
    ad_radio_init();ESP_ERROR_CHECK(esp_now_register_recv_cb(receive));
    printf("# AIRDRUM NN READY ch=%d classes=%d threshold=%.1f dps confidence=%.2f\n",AD_CHANNEL,NN_OUT,NN_THRESHOLD,NN_CONFIDENCE);
    printf("# Inference runs on ESP32-C6. PRED,label,confidence,peak_dps,t_us\n");
    received_t r;uint32_t packets=0;
    for(;;)if(xQueueReceive(queue,&r,portMAX_DELAY)==pdTRUE){
        if(!have_source){memcpy(source,r.mac,6);have_source=true;boot=r.packet.boot_id;printf("# STICK CONNECTED %02x:%02x:%02x:%02x:%02x:%02x\n",source[0],source[1],source[2],source[3],source[4],source[5]);}
        if(memcmp(source,r.mac,6))continue;
        if(boot!=r.packet.boot_id){boot=r.packet.boot_id;reset_window();}
        for(int i=0;i<r.packet.count;i++)ingest(r.packet.samples[i]);
        if(++packets%300==0)printf("# packets=%"PRIu32" predictions=%"PRIu32" missing=%"PRIu32" resets=%"PRIu32" rssi=%d\n",packets,predictions,missing,resets,r.rssi);
    }
}
