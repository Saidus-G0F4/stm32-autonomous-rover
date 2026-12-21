#ifndef UART_FUNC_H
#define UART_FUNC_H


#include "esp_log.h"
#include <stdio.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_mac.h"
#include "driver/uart.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "driver/gpio.h"


#include "mavlink.h"
#include "socket_def.h"

#define GPIO5 GPIO_NUM_5
#define GPIO23 GPIO_NUM_23

// uart defs
#define MY_UART UART_NUM_2
#define TX_PIN GPIO_NUM_17
#define RX_PIN GPIO_NUM_16

// mavlink buffer def
#define BUFFER_SIZE 5000



void uart_event_task(void *pvParamter);
void uart_sendME(void);
void init_uart(void);

#endif