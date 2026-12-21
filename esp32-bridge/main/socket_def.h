#ifndef SOCKET_DEF_H
#define SOCKET_DEF_H
// #include "freertos/semphr.h"

#include "lwip/sockets.h"
#include "esp_log.h"

// extern SemaphoreHandle_t mutex;


// Set up the udp socket
extern int udp_socket_gcs, udp_socket_esp, udp_socket_Myesp, udp_socket_broadcast;
// Parameters for sending
extern struct sockaddr_in GCS_ADDR, ESP_ADDR, MYESP_ADDR, BROAD_ADDR;
extern int len, lenS;
extern socklen_t addr_len;
extern uint8_t buffer[1024], buff2[1024];

void init_udp_socket(int *sock, struct sockaddr_in *addr, const char *ip, int port);

#endif