#pragma once
#include <stdint.h>
#define CMD_MAGIC 0x41444332u
#define ACK_MAGIC 0x41444132u
enum { CMD_STATUS=1, CMD_START, CMD_STOP, CMD_LED_ON, CMD_LED_OFF, CMD_LED_BLINK };
typedef struct __attribute__((packed)) {uint32_t magic,id; uint8_t op,target; uint16_t reserved;} command_t;
typedef struct __attribute__((packed)) {uint32_t magic,id; uint8_t op,ok,running,led;} ack_t;
_Static_assert(sizeof(command_t)==12,"cmd size");
_Static_assert(sizeof(ack_t)==12,"ack size");
