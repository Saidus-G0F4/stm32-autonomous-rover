#ifndef NETWORK_H
#define NETWORK_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_flash.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "freertos/event_groups.h"



static const char *TAG = "Saidus_ESP";

// Wi-Fi name and password are in wifi_secrets.h (not in git).
// Copy wifi_secrets.example.h to wifi_secrets.h and fill it in.
#include "wifi_secrets.h"

// Set config to mavproxy
#define GCS_IP "192.168.55.164"
#define MAVLINK_PORT 16000
#define MAVLINK_POR2 16001

// Set config to my esp
#define MY_IP "192.168.55.1"

// Set config to another esp
#define ESP2_IP "192.168.55.128"

#define BROADCAST_IP "192.168.100.255"


extern char ipAddr1[20];
extern char ipNetmask[20];
extern char ipGw[20];

void net_handler(void *args, esp_event_base_t event_base, uint32_t event_id, void *event_data);
void wifi_init(void);
void init_nvs(void);
void initAllWifi(void);



#endif