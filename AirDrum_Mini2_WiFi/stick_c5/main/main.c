#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "radio.h"
#include "control.h"
#include "freertos/queue.h"
#include <stdatomic.h>
#define STICK_ID 1 /* set to 2 when programming the second stick */
#define LED GPIO_NUM_6
#define SDA GPIO_NUM_2
#define SCL GPIO_NUM_3
static const char *TAG="AD_STICK";
static const uint8_t dest[6]={0xff,0xff,0xff,0xff,0xff,0xff};
static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t imu;
static SemaphoreHandle_t tx_slot;
static void sent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
    (void)info; (void)status; xSemaphoreGive(tx_slot);
}
static QueueHandle_t commands;
static atomic_int led_mode=2;
static void receive(const esp_now_recv_info_t *info,const uint8_t *data,int len) {
    if (!info || !data || len!=sizeof(command_t)) return;
    command_t c; memcpy(&c,data,sizeof(c));
    const uint8_t gateway[]={0xe4,0xb0,0x63,0x42,0xc8,0xc4};
    if (memcmp(info->src_addr,gateway,6) || c.magic!=CMD_MAGIC || c.target!=STICK_ID) return;
    xQueueSend(commands,&c,0);
}
static void led_task(void *arg) {
    (void)arg; int v=0; gpio_reset_pin(LED); gpio_set_direction(LED,GPIO_MODE_OUTPUT);
    int64_t last=0;
    for (;;) { int mode=atomic_load(&led_mode); int64_t now=esp_timer_get_time();
        if(mode==2) { if(now-last>=500000) {v^=1; last=now;} } else v=mode;
        gpio_set_level(LED,v); vTaskDelay(pdMS_TO_TICKS(10)); }
}
static esp_err_t wr(uint8_t r,uint8_t v) { uint8_t b[]={r,v}; return i2c_master_transmit(imu,b,2,30); }
static esp_err_t rd(uint8_t r,uint8_t *b,size_t n) { return i2c_master_transmit_receive(imu,&r,1,b,n,30); }
static int16_t val(const uint8_t *p) { return (int16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8)); }
static esp_err_t configure(void) {
    uint8_t v=0; esp_err_t e;
#define TRY(x) do { if ((e=(x))!=ESP_OK) return e; } while(0)
    TRY(rd(0x0f,&v,1)); if(v!=0x70) return ESP_ERR_INVALID_RESPONSE;
    TRY(wr(0x12,0x45)); /* SW_RESET + default BDU/IF_INC */
    for(int i=0;i<50;i++) { vTaskDelay(pdMS_TO_TICKS(5)); TRY(rd(0x12,&v,1)); if(!(v&1)) break; }
    if(v&1) return ESP_ERR_TIMEOUT;
    TRY(wr(0x12,0x44)); /* BDU, IF_INC */
    TRY(wr(0x15,0x04)); /* gyro +/-2000 dps, 70 mdps/LSB */
    TRY(wr(0x17,0x06)); /* accel +/-16 g, mandatory bit 2 = 1 */
    TRY(wr(0x10,0x07)); TRY(wr(0x11,0x07)); /* 240 Hz */
    const uint8_t regs[]={0x10,0x11,0x12,0x15,0x17}, expected[]={7,7,0x44,4,6};
    for(int i=0;i<5;i++) { TRY(rd(regs[i],&v,1)); if(v!=expected[i]) { ESP_LOGE(TAG,"Register %02x: %02x != %02x",regs[i],v,expected[i]); return ESP_ERR_INVALID_RESPONSE; } }
    return ESP_OK;
#undef TRY
}
void app_main(void) {
    xTaskCreate(led_task,"led",2048,NULL,2,NULL);
    i2c_master_bus_config_t bc={.i2c_port=I2C_NUM_0,.sda_io_num=SDA,.scl_io_num=SCL,.clk_source=I2C_CLK_SRC_DEFAULT,.glitch_ignore_cnt=7,.flags.enable_internal_pullup=true};
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc,&bus));
    vTaskDelay(pdMS_TO_TICKS(200));
    uint8_t addr=0x6a;
    while (i2c_master_probe(bus,0x6a,50)!=ESP_OK) {
        if (i2c_master_probe(bus,0x6b,50)==ESP_OK) { addr=0x6b; break; }
        ESP_LOGE(TAG,"No IMU ACK at 0x6a/0x6b; retry"); vTaskDelay(pdMS_TO_TICKS(1000));
    }
    i2c_device_config_t dc={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=addr,.scl_speed_hz=400000};
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus,&dc,&imu));
    while(configure()!=ESP_OK) { ESP_LOGE(TAG,"IMU setup failed at 0x%02x; retry",addr); vTaskDelay(pdMS_TO_TICKS(1000)); }
    ESP_LOGI(TAG,"IMU 0x%02x, 240 Hz, +/-16g, +/-2000dps",addr);
    tx_slot=xSemaphoreCreateBinary(); configASSERT(tx_slot); xSemaphoreGive(tx_slot);
    commands=xQueueCreate(8,sizeof(command_t)); configASSERT(commands);
    ad_radio_init(); ESP_ERROR_CHECK(esp_now_register_send_cb(sent)); ESP_ERROR_CHECK(esp_now_register_recv_cb(receive));
    esp_now_peer_info_t peer={0}; memcpy(peer.peer_addr,dest,6); peer.channel=AD_CHANNEL; peer.ifidx=WIFI_IF_STA; peer.encrypt=false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    ad_packet_t p={.magic=AD_MAGIC,.boot_id=esp_random(),.version=AD_VERSION,.stick_id=STICK_ID,.count=AD_BATCH};
    uint8_t n=0, st=0, b[12]; uint32_t seq=0, errors=0, drops=0, acquired=0; int64_t report=esp_timer_get_time();
    bool running=true;
    command_t c;
    for (;;) {
        if(xQueueReceive(commands,&c,0)==pdTRUE) {
            bool ok=true;
            if(c.op==CMD_START || c.op==CMD_STOP) {
                bool want=c.op==CMD_START;
                { /* verify sensor registers even on repeated commands */
                    uint8_t odr=want?7:0;
                    esp_err_t a=wr(0x10,odr), b0=wr(0x11,odr);
                    uint8_t x=0xff,y=0xff;
                    esp_err_t rx=rd(0x10,&x,1), ry=rd(0x11,&y,1);
                    ok=(a==ESP_OK && b0==ESP_OK && rx==ESP_OK && ry==ESP_OK && x==odr && y==odr);
                    if(ok) running=want;
                    else { /* best effort rollback to last confirmed state */
                        wr(0x10,running?7:0); wr(0x11,running?7:0);
                    }
                    n=0;
                }
            } else if(c.op==CMD_LED_ON) atomic_store(&led_mode,1);
            else if(c.op==CMD_LED_OFF) atomic_store(&led_mode,0);
            else if(c.op==CMD_LED_BLINK) atomic_store(&led_mode,2);
            else if(c.op!=CMD_STATUS) ok=false;
            ack_t ack={.magic=ACK_MAGIC,.id=c.id,.op=c.op,.ok=ok,.running=running,.led=atomic_load(&led_mode)};
            if(xSemaphoreTake(tx_slot,pdMS_TO_TICKS(100))==pdTRUE) {
                if(esp_now_send(dest,(const uint8_t*)&ack,sizeof(ack))!=ESP_OK) xSemaphoreGive(tx_slot);
            }
        }
        if(!running) {vTaskDelay(pdMS_TO_TICKS(10)); continue;}
        if(rd(0x1e,&st,1)!=ESP_OK) { errors++; vTaskDelay(1); continue; }
        if((st&3)==3) {
            int64_t t=esp_timer_get_time();
            if(rd(0x22,b,12)==ESP_OK) {
                ad_sample_t s={.seq=seq++,.t_us=t,.gx=val(b),.gy=val(b+2),.gz=val(b+4),.ax=val(b+6),.ay=val(b+8),.az=val(b+10)};
                p.samples[n++]=s; acquired++;
                if(n==AD_BATCH) {
                    if(xSemaphoreTake(tx_slot,0)==pdTRUE) {
                        if(esp_now_send(dest,(const uint8_t*)&p,sizeof(p))!=ESP_OK) { drops++; xSemaphoreGive(tx_slot); }
                    } else drops++;
                    n=0;
                }
            } else errors++;
        }
        int64_t now=esp_timer_get_time();
        if(now-report>=5000000) { ESP_LOGI(TAG,"acquired=%"PRIu32" i2c_errors=%"PRIu32" dropped_batches=%"PRIu32,acquired,errors,drops); report=now; }
        vTaskDelay(1);
    }
}
