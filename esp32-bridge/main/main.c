#include <stdio.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_flash.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "driver/gpio.h"
#include "freertos/event_groups.h"

// include my files
#include "mavlink.h"
#include "network.h"
#include "task_struct.h"
#include "socket_def.h"
#include "uart_functions.h"
// @param synch task Send | Receive
#define KEY 1

int mode = 0;   // 0 => GCS     || 1 => ESP2    || 2 => MyESP   || 3 => Broadcast
// EventGroupHandle_t syncHandle;



void app_main(void)
{
    initAllWifi();
    init_uart();
    // uart_sendME();
    vTaskDelay(pdMS_TO_TICKS(5000));
    // Init the udp sockets
    init_udp_socket(&udp_socket_gcs, &GCS_ADDR, GCS_IP, MAVLINK_PORT);
    init_udp_socket(&udp_socket_esp, &ESP_ADDR, ESP2_IP, MAVLINK_PORT);
    init_udp_socket(&udp_socket_Myesp, &MYESP_ADDR, MY_IP, MAVLINK_PORT);
    init_udp_socket(&udp_socket_broadcast, &BROAD_ADDR, BROADCAST_IP, MAVLINK_PORT);

    // just for the test heartbeat disabled
    xTaskCreate(send_heartBeat, "send heartbeat", 4096, NULL, 2, NULL);
    // ESP_LOGE(TAG, "XTASK CREATE");
    xTaskCreate(Receive, "Receive position", 4096, NULL, 3, NULL);
    xTaskCreate(uart_event_task, "uart task", 8192, NULL, 3, NULL);
    // xTaskCreate(sendPos, "Receive position", 4096, NULL, 3, NULL);
    // xTaskCreate(send_global_position, "gp", 4096, NULL, 3, NULL);
}
