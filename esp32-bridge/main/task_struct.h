#ifndef TASK_STRUCT_H
#define TASK_STRUCT_H

#include "errno.h"
#include "network.h"
#include "mavlink.h"
#include "socket_def.h"
#include "uart_functions.h"
#include "esp_mac.h"

#define MAV_CMD_USER_10 10010

extern int mode;

void send_heartBeat(void *pvParameter);
void clearBuff(uint8_t *buff, int size);
void Receive(void *pvParameter);
void send_global_position(void *pvParameter);
void parse_heartbeat(uint8_t *buffer, mavlink_heartbeat_t *heartbeat);
void parse_global_position(uint8_t *buffer, mavlink_global_position_int_t *position);


#endif