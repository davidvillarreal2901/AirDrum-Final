#pragma once
#include <stdint.h>
#define AD_MAGIC 0x41445231u
#define AD_VERSION 1
#define AD_CHANNEL 6
#define AD_BATCH 4
#define AD_ODR 240
/* ESP32-C5 and C6 are little endian. Only v1 frames accepted. */
typedef struct __attribute__((packed)) {
    uint32_t seq;
    uint64_t t_us; /* ESP32-C5 read time, not synchronized to gateway */
    int16_t ax, ay, az, gx, gy, gz;
} ad_sample_t;
typedef struct __attribute__((packed)) {
    uint32_t magic, boot_id;
    uint8_t version, stick_id, count, reserved;
    ad_sample_t samples[AD_BATCH];
} ad_packet_t;
_Static_assert(sizeof(ad_sample_t)==24, "sample wire size");
_Static_assert(sizeof(ad_packet_t)==108, "packet wire size");
