#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "radio.h"
typedef struct { ad_packet_t packet; uint8_t mac[6]; int rssi; } received_t;
static QueueHandle_t queue;
static void receive(const esp_now_recv_info_t *info,const uint8_t *data,int len) {
    if(!info || !data || len!=sizeof(ad_packet_t)) return;
    received_t r; memcpy(&r.packet,data,sizeof(r.packet));
    if(r.packet.magic!=AD_MAGIC || r.packet.version!=AD_VERSION || r.packet.count!=AD_BATCH) return;
    memcpy(r.mac,info->src_addr,6); r.rssi=info->rx_ctrl?info->rx_ctrl->rssi:0;
    /* Never print or block in Wi-Fi callback. Dropped queue items appear as sequence gaps. */
    xQueueSend(queue,&r,0);
}
void app_main(void) {
    setvbuf(stdout,NULL,_IOLBF,0);
    queue=xQueueCreate(96,sizeof(received_t)); configASSERT(queue);
    ad_radio_init(); ESP_ERROR_CHECK(esp_now_register_recv_cb(receive));
    uint8_t mac[6]; ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA,mac));
    printf("# AIRDRUM C6 READY ch=%d MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",AD_CHANNEL,mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
    received_t r;
    for(;;) if(xQueueReceive(queue,&r,portMAX_DELAY)==pdTRUE) {
        for(int i=0;i<r.packet.count;i++) {
            ad_sample_t s=r.packet.samples[i];
            printf("AD1,%02x%02x%02x%02x%02x%02x,%"PRIu32",%u,%"PRIu32",%"PRIu64",%d,%d,%d,%d,%d,%d,%d\n",r.mac[0],r.mac[1],r.mac[2],r.mac[3],r.mac[4],r.mac[5],r.packet.boot_id,(unsigned)r.packet.stick_id,s.seq,s.t_us,s.ax,s.ay,s.az,s.gx,s.gy,s.gz,r.rssi);
        }
    }
}
