#include "socket_def.h"

// #include "freertos/semphr.h"


// SemaphoreHandle_t mutex;

// Set up the udp socket
int udp_socket_gcs, udp_socket_esp, udp_socket_Myesp, udp_socket_broadcast;
// Parameters for sending
struct sockaddr_in GCS_ADDR, ESP_ADDR, MYESP_ADDR, BROAD_ADDR;
int len, lenS;
socklen_t addr_len = sizeof(struct sockaddr_in);
uint8_t buffer[1024], buff2[1024];




void init_udp_socket(int *sock, struct sockaddr_in *addr, const char *ip, int port)
{
    *sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (*sock < 0)
    {
        printf("Unable to create UDP socket: errno %d\n", errno);
        return;
    }
    memset(addr, 0, sizeof(*addr));
    addr->sin_family = AF_INET;
    addr->sin_port = htons(port);
    addr->sin_addr.s_addr = inet_addr(ip);


    int send_buf_size = 4096; // Adjust size as needed
if (setsockopt(*sock, SOL_SOCKET, SO_SNDBUF, &send_buf_size, sizeof(send_buf_size)) < 0) {
    if (errno != ENOPROTOOPT) {
        printf("Failed to set send buffer size: %s\n", strerror(errno));
    }
}
// if (setsockopt(*sock, SOL_SOCKET, SO_SNDBUF, &send_buf_size, sizeof(send_buf_size)) < 0) {
//     printf("Failed to set send buffer size: %s\n", strerror(errno));
// }
//   if(inet_pton(AF_INET,ip,addr->sin_addr.s_addr)){
//     printf("socket initialise \n");
//   }else{
//     ESP_LOGE("SOCKET","INITIALISATION ERROR");
//   }
   printf("Socket create successfully !\n");
}
