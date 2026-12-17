#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <errno.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "radio.h"
#include "control.h"
#include "net_config.h"
#include "esp_log.h"
_Static_assert(sizeof(AD_WIFI_PASSWORD)>=9, "Run configure_wifi.py first");
#define IP_READY BIT0
static EventGroupHandle_t events;
static QueueHandle_t queue,acks;
static SemaphoreHandle_t tx_slot;
typedef struct { ad_packet_t packet; int rssi; } received_t;
static const uint8_t stick[]={0x44,0xbd,0x8d,0xcd,0xfb,0xac};
static const uint8_t dest[]={0xff,0xff,0xff,0xff,0xff,0xff};
static const char *TAG="AD_UDP";
static void wifi_event(void *arg,esp_event_base_t base,int32_t id,void *data) {
    (void)arg;
    if(base==WIFI_EVENT && id==WIFI_EVENT_STA_START) esp_wifi_connect();
    if(base==WIFI_EVENT && id==WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(events,IP_READY); esp_wifi_connect();
    }
    if(base==IP_EVENT && id==IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e=data;
        ESP_LOGI(TAG,"IP=" IPSTR,IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(events,IP_READY);
    }
}
static void wifi_init(void) {
    esp_err_t e=nvs_flash_init();
    if(e==ESP_ERR_NVS_NO_FREE_PAGES || e==ESP_ERR_NVS_NEW_VERSION_FOUND) {ESP_ERROR_CHECK(nvs_flash_erase());e=nvs_flash_init();}
    ESP_ERROR_CHECK(e); ESP_ERROR_CHECK(esp_netif_init()); ESP_ERROR_CHECK(esp_event_loop_create_default());
    configASSERT(esp_netif_create_default_wifi_sta());
    wifi_init_config_t cfg=WIFI_INIT_CONFIG_DEFAULT(); ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,wifi_event,NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,wifi_event,NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM)); ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    // Compatibilidad con la baqueta programada para el gateway C6.
    const uint8_t legacy_mac[6] = {
        0xe4, 0xb0, 0x63, 0x42, 0xc8, 0xc4
    };
    ESP_ERROR_CHECK(esp_wifi_set_mac(WIFI_IF_STA, legacy_mac));
    printf("# GATEWAY MAC COMPATIBLE C6\\n");

    wifi_config_t wc={.sta={.ssid=AD_WIFI_SSID,.password=AD_WIFI_PASSWORD,.channel=AD_CHANNEL,.threshold.authmode=WIFI_AUTH_WPA2_PSK}};
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA,&wc)); ESP_ERROR_CHECK(esp_wifi_start()); ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
}
static void sent(const esp_now_send_info_t *info,esp_now_send_status_t status) {(void)info;(void)status;xSemaphoreGive(tx_slot);}
static void receive(const esp_now_recv_info_t *info,const uint8_t *data,int len) {
    if(!info || !data || memcmp(info->src_addr,stick,6)) return;
    if(len==sizeof(ack_t)) {ack_t a; memcpy(&a,data,sizeof(a)); if(a.magic==ACK_MAGIC) xQueueSend(acks,&a,0); return;}
    if(len!=sizeof(ad_packet_t)) return;
    received_t r; memcpy(&r.packet,data,sizeof(r.packet));
    if(r.packet.magic!=AD_MAGIC || r.packet.version!=AD_VERSION || r.packet.count!=AD_BATCH) return;
    r.rssi=info->rx_ctrl?info->rx_ctrl->rssi:0; xQueueSend(queue,&r,0);
}
static void forward_command(const char *line) {
    unsigned long id; unsigned op; char extra;
    if(sscanf(line,"CMD,%lu,%u %c",&id,&op,&extra)!=2 || op<1 || op>6) return;
    command_t c={.magic=CMD_MAGIC,.id=(uint32_t)id,.op=op,.target=1};
    if(xSemaphoreTake(tx_slot,pdMS_TO_TICKS(20))==pdTRUE) {
        if(esp_now_send(dest,(const uint8_t*)&c,sizeof(c))!=ESP_OK) xSemaphoreGive(tx_slot);
    }
}
void app_main(void) {
    events=xEventGroupCreate(); queue=xQueueCreate(96,sizeof(received_t)); acks=xQueueCreate(16,sizeof(ack_t)); tx_slot=xSemaphoreCreateBinary();
    configASSERT(events && queue && acks && tx_slot); xSemaphoreGive(tx_slot); wifi_init();
    xEventGroupWaitBits(events,IP_READY,pdFALSE,pdTRUE,portMAX_DELAY);
    ESP_ERROR_CHECK(esp_now_init()); ESP_ERROR_CHECK(esp_now_register_recv_cb(receive)); ESP_ERROR_CHECK(esp_now_register_send_cb(sent));
    esp_now_peer_info_t peer={0}; memcpy(peer.peer_addr,dest,6); peer.channel=AD_CHANNEL; peer.ifidx=WIFI_IF_STA; ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    struct sockaddr_in pi={.sin_family=AF_INET,.sin_port=htons(AD_PI_PORT)}; inet_pton(AF_INET,AD_PI_IP,&pi.sin_addr);
    for(;;) {
        xEventGroupWaitBits(events,IP_READY,pdFALSE,pdTRUE,portMAX_DELAY);
        uint8_t ch=0; wifi_second_chan_t second; ESP_ERROR_CHECK(esp_wifi_get_channel(&ch,&second));
        if(ch!=AD_CHANNEL) {ESP_LOGE(TAG,"AP channel %u; must be %d",ch,AD_CHANNEL);vTaskDelay(pdMS_TO_TICKS(2000));continue;}
        int fd=socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
        if(fd<0) {vTaskDelay(pdMS_TO_TICKS(1000));continue;}
        struct sockaddr_in local={.sin_family=AF_INET,.sin_port=htons(AD_GATEWAY_PORT),.sin_addr.s_addr=htonl(INADDR_ANY)};
        if(bind(fd,(struct sockaddr*)&local,sizeof(local))<0) {close(fd);vTaskDelay(pdMS_TO_TICKS(1000));continue;}
        xQueueReset(queue);xQueueReset(acks);
        printf("# AIRDRUM MINI2 WIFI READY ch=%u UDP %s:%d\n",ch,AD_PI_IP,AD_PI_PORT);
        TickType_t last=xTaskGetTickCount()-pdMS_TO_TICKS(1000);
        while(xEventGroupGetBits(events)&IP_READY) {
            char buf[768]; struct sockaddr_in from; socklen_t flen=sizeof(from);
            int n=recvfrom(fd,buf,sizeof(buf)-1,MSG_DONTWAIT,(struct sockaddr*)&from,&flen);
            if(n>0 && from.sin_addr.s_addr==pi.sin_addr.s_addr && from.sin_port==pi.sin_port) {buf[n]=0; forward_command(buf);}
            ack_t a;
            while(xQueueReceive(acks,&a,0)==pdTRUE) {
                n=snprintf(buf,sizeof(buf),"ACK,%"PRIu32",%u,%u,%u,%u\n",a.id,a.op,a.ok,a.running,a.led);
                if(n>0 && (size_t)n<sizeof(buf)) sendto(fd,buf,n,0,(struct sockaddr*)&pi,sizeof(pi));
            }
            if(xTaskGetTickCount()-last>=pdMS_TO_TICKS(1000)) {const char hello[]="HELLO,MINI2,C6\n";sendto(fd,hello,sizeof(hello)-1,0,(struct sockaddr*)&pi,sizeof(pi));last=xTaskGetTickCount();}
            received_t r;
            if(xQueueReceive(queue,&r,pdMS_TO_TICKS(5))==pdTRUE) {
                size_t used=0;
                for(int i=0;i<r.packet.count;i++) {
                    ad_sample_t s=r.packet.samples[i];
                    n=snprintf(buf+used,sizeof(buf)-used,"AD1,44bd8dcdfbac,%"PRIu32",%u,%"PRIu32",%"PRIu64",%d,%d,%d,%d,%d,%d,%d\n",r.packet.boot_id,(unsigned)r.packet.stick_id,s.seq,s.t_us,s.ax,s.ay,s.az,s.gx,s.gy,s.gz,r.rssi);
                    if(n<0 || (size_t)n>=sizeof(buf)-used) {used=0;break;} used+=n;
                }
                if(used) sendto(fd,buf,used,0,(struct sockaddr*)&pi,sizeof(pi));
            }
        }
        close(fd);
    }
}
