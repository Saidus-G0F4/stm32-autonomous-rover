#include "uart_functions.h"

static QueueHandle_t uart_queue;
extern int mode;
int oldMode;
bool ODM = 0;
uart_config_t uart_conf = {
    .baud_rate = 115200,
    .data_bits = UART_DATA_8_BITS,
    .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    .parity = UART_PARITY_DISABLE,
    .stop_bits = UART_STOP_BITS_1
};

void uart_event_task(void *pvParameter) {
    uart_event_t event;
    uint8_t data[BUFFER_SIZE];
    mavlink_message_t msg;
    mavlink_status_t status;
    static uint8_t send_buf[MAVLINK_MAX_PACKET_LEN];

    gpio_reset_pin(GPIO5);
    gpio_set_direction(GPIO5, GPIO_MODE_OUTPUT);
    gpio_reset_pin(GPIO23);
    gpio_set_direction(GPIO23, GPIO_MODE_OUTPUT);

    while (1) {
        if(udp_socket_gcs <0)
        {
            continue;
        }
        // if(xSemaphoreTake(mutex,10)==pdTRUE)
        // { 
        if (xQueueReceive(uart_queue, &event, 20)) {
            switch (event.type) {
            case UART_DATA: {
                int len = uart_read_bytes(MY_UART, data, event.size, 100);

                for (int i = 0; i < len; i++) {
                    if (mavlink_parse_char(MAVLINK_COMM_0, data[i], &msg, &status)) {
                        // Message complet reçu
                        printf("MAVLink msgid: %d\n", msg.msgid);

                        // // Just for test YOU HEARD

                        // if (msg.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
                        //     mavlink_local_position_ned_t pos;
                        //     mavlink_msg_local_position_ned_decode(&msg, &pos);
                        //     printf("POS X: %f Y: %f\n", pos.x, pos.y);
                        // } else if (msg.msgid == MAVLINK_MSG_ID_VISION_POSITION_ESTIMATE) {
                        //     mavlink_vision_position_estimate_t vis;
                        //     mavlink_msg_vision_position_estimate_decode(&msg, &vis);
                        //     printf("OBS X: %f Y: %f\n", vis.x, vis.y);
                        // }

                        // if (msg.msgid == MAVLINK_MSG_ID_DEBUG_VECT)
                        // {
                        //     oldMode = mode;
                        //     mode = 1;
                        //     ODM = 1;
                        // }


                        // Transmission selon le mode
                        struct sockaddr_in *target_addr = NULL;
                        int socket_fd = -1;
                        switch (mode) {
                        case 0:
                            socket_fd = udp_socket_gcs;
                            target_addr = &GCS_ADDR;
                            break;
                        case 1:
                            socket_fd = udp_socket_esp;
                            target_addr = &ESP_ADDR;
                            break;
                        case 2:
                            socket_fd = udp_socket_Myesp;
                            target_addr = &MYESP_ADDR;
                            break;
                        case 3:
                            socket_fd = udp_socket_broadcast;
                            target_addr = &BROAD_ADDR;
                            break;
                        default:
                            printf("Unknown mode: %d\n", mode);
                            continue;
                        }

                        int send_len = mavlink_msg_to_send_buffer(send_buf, &msg);
                        int ret = sendto(socket_fd, send_buf, send_len, 0, (struct sockaddr *)target_addr, addr_len);
                       socket_fd = udp_socket_esp;
                       target_addr = &ESP_ADDR;
                        vTaskDelay(pdMS_TO_TICKS(50));
                        send_len = mavlink_msg_to_send_buffer(send_buf, &msg);
                        ret = sendto(socket_fd, send_buf, send_len, 0, (struct sockaddr *)target_addr, addr_len);
                        vTaskDelay(pdMS_TO_TICKS(50));
                        if (ret == -1) {
                            gpio_set_level(GPIO23, 1);
                            printf("sendto error: %s\n", strerror(errno));
                        } else {
                            gpio_set_level(GPIO5, 1);
                            printf("Message sent (mode %d)\n", mode);
                        }

                        if(ODM)
                        {
                            mode = oldMode;
                        }
                    }
                }
                break;
            }

            case UART_FIFO_OVF:
                printf("UART FIFO Overflow\n");
                uart_flush_input(MY_UART);
                xQueueReset(uart_queue);
                break;

            default:
                break;
            }
        }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
}

void uart_sendME(void) {
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack_chan(
        1, 1, MAVLINK_COMM_0, &msg,
        MAV_TYPE_GENERIC, MAV_AUTOPILOT_GENERIC,
        0, 0, MAV_STATE_STANDBY
    );

    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    int len = mavlink_msg_to_send_buffer(buffer, &msg);
    const char *text = "hi my name is";

    while (1) {
        uart_write_bytes(MY_UART, text, strlen(text));
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void init_uart() {
    uart_param_config(MY_UART, &uart_conf);
    uart_set_pin(MY_UART, TX_PIN, RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(MY_UART, BUFFER_SIZE , BUFFER_SIZE , 10, &uart_queue, 0);
    // mutex=xSemaphoreCreateMutex();
    // if(mutex==NULL){
    //     printf("erreur dans la creartion mutex \n");
    // }
}
