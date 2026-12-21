#include "task_struct.h"



void send_heartBeat(void *pvParameter)
{
    mavlink_message_t message;
    while (1)
    {
        int ret;
        mavlink_msg_heartbeat_pack_chan(
            1,
            1,
            MAVLINK_COMM_0,
            &message,
            MAV_TYPE_GENERIC,
            MAV_AUTOPILOT_GENERIC,
            0,
            0,
            MAV_STATE_STANDBY);

        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        const int len = mavlink_msg_to_send_buffer(buffer, &message);
        switch (mode)
        {
        case 0:
            ret = sendto(udp_socket_gcs, buffer, len, 0, (const struct sockaddr *)&GCS_ADDR, addr_len);
            if (ret != len)
            {
                printf("sendto GCS HEARTBEAT error: %s\n", strerror(errno));
            }
            else
            {
                printf("Heartbeat Sent to GCS\n");
            }
            break;

        case 1:
            ret = sendto(udp_socket_esp, buffer, len, 0, (const struct sockaddr *)&ESP_ADDR, addr_len);
            if (ret != len)
            {
                printf("sendto ESP2 HEARTBEAT error: %s\n", strerror(errno));
            }
            else
            {
                printf("Heartbeat Sent to ESP2\n");
            }
             break;

        case 2:
        ret = sendto(udp_socket_Myesp, buffer, len, 0, (const struct sockaddr *)&MYESP_ADDR, addr_len);
        if (ret != len)
        {
            printf("sendto MYESP HEARTBEAT error: %s\n", strerror(errno));
        }
        else
        {
            printf("Heartbeat Sent to MYESP\n");
        }
             break;
        case 3:
            ret = sendto(udp_socket_broadcast, buffer, len, 0, (const struct sockaddr *)&BROAD_ADDR, addr_len);
            if (ret != len)
            {
                printf("sendto BROADCAST HEARTBEAT error: %s\n", strerror(errno));
            }
            else
            {
                printf("Heartbeat Sent to everyone\n");
            }
            break;

        default:
            printf("What the hell ?!\n");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// Reception des donnees

void clearBuff(uint8_t *buff, int size)
{
    for (int i = 0; i < size; i++)
    {
        buff[i] = 255;
    }
}

void Receive(void *pvParameter)
{
    // int lenS, buff2[1024];
    if(bind(udp_socket_Myesp, (struct sockaddr *)&MYESP_ADDR, sizeof(MYESP_ADDR))){
        ESP_LOGW(TAG, "BIND SUCCESS");
    }
    else
    {
        ESP_LOGE(TAG, "BIND ERROR %s", strerror(errno));
    }

    while (1)
    {
        if(udp_socket_Myesp < 0){
            continue;
        }

        //  if(xSemaphoreTake(mutex,10)==pdTRUE)
        // { 
        len = recvfrom(udp_socket_Myesp, buffer, sizeof(buffer), 0, NULL, NULL);
        if (len > 0)
        {
            mavlink_message_t msg;
            mavlink_status_t status;
            for (int i = 0; i < len; i++)
            {
                if (mavlink_parse_char(MAVLINK_COMM_0, buffer[i], &msg, &status))
                {
                    switch (msg.msgid)
                    {
                    case MAVLINK_MSG_ID_HEARTBEAT:
                        mavlink_heartbeat_t heart;
                        mavlink_msg_heartbeat_decode(&msg, &heart);
                        printf("Heartbeat received \nFlags : %ld\nType : %d\nAutopilot : %d\nBase Mode : %d\nSystem status : %d\nMavlink version : %d\n\n\n",
                               heart.custom_mode, heart.type, heart.autopilot, heart.base_mode, heart.system_status, heart.mavlink_version);
                        break;

                        case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
                        mavlink_local_position_ned_t position;
                        mavlink_msg_local_position_ned_decode(&msg, &position);
                        // ESP_LOGE(TAG, "POST DECODE");
                        printf("Position received \n\n");
                        printf("X : %f\nY : %f\n\n", position.x, position.y);
                            // Sending it using uart to the stm32
                        uint8_t tempBuff[MAVLINK_MAX_PACKET_LEN];
                        int lenB = mavlink_msg_to_send_buffer(tempBuff, &msg);
                        uart_write_bytes(MY_UART, (const char *)tempBuff, lenB);
                        break;
                    case MAVLINK_MSG_ID_VISION_POSITION_ESTIMATE:
                        mavlink_vision_position_estimate_t est;
                        mavlink_msg_vision_position_estimate_decode(&msg, &est);
                        printf("Recevied obstacle position\n\n");
                        printf("X : %f\nY : %f\n\n",est.x, est.y);
                        uint8_t tempBuff2[MAVLINK_MAX_PACKET_LEN];
                        int lenE = mavlink_msg_to_send_buffer(tempBuff2, &msg);
                        uart_write_bytes(MY_UART, (const char *)tempBuff2, lenE);
                        break;

                    case MAVLINK_MSG_ID_BATTERY_STATUS:
                        mavlink_battery_status_t battery;
                        mavlink_msg_battery_status_decode(&msg, &battery);
                        printf("\nBattery infos:\nID : %d\nFunction : %d\nBattery remaining : %d\nTime remaining : %ld\n\n",
                        battery.id, battery.battery_function, battery.battery_remaining, battery.time_remaining);
                        break;

                    case MAVLINK_MSG_ID_COMMAND_INT:
                            mavlink_command_int_t cmd;
                            mavlink_msg_command_int_decode(&msg, &cmd);
                            printf("Command received : %d\n", cmd.command);
                            switch (cmd.command)
                            {
                            case MAV_CMD_NAV_WAYPOINT:
                                printf("Go to waypoint :\nLat : %f\nLon :%f\nAlt : %f", 
                                    cmd.x / 1E7, cmd.y / 1E7, cmd.z);   
                                break;
                            case MAV_CMD_DO_SET_MODE:
                                printf("Changing the mode : %d\n", (int)cmd.param1);
                                break;
                            default:
                                printf("Unmanaged MAVLINK_MSG_ID_COMMAND_INT type\n\n");
                                break;
                            }

                        break;

                    case MAVLINK_MSG_ID_COMMAND_LONG:
                            mavlink_command_long_t lcmd;
                            mavlink_msg_command_long_decode(&msg, &lcmd);
                            printf("Command received : %d\n", lcmd.command);
                            switch (lcmd.command)
                            {
                                case MAV_CMD_REQUEST_MESSAGE:
                                    switch ((int)lcmd.param1)
                                    {
                                        case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
                                        // Do whatever processing you want IDC
                                            // we responding to the request using infos in buffers
                                        break;
                
                                    case MAVLINK_MSG_ID_BATTERY_STATUS:
                                        // en plus 
                                    break;
                                    default:
                                        break;
                                    }
                                    break;
                                case MAV_CMD_NAV_WAYPOINT:
                                printf("Go to waypoint :\nLat : %f\nLon :%f\nAlt : %f\n",
                                    lcmd.param5, lcmd.param6, lcmd.param7);  
                                    break;

                                case MAV_CMD_NAV_RETURN_TO_LAUNCH:
                                    printf("Returing to launch\n");
                                    // do the necessary processing to go back home
                                    break;
                                
                                case MAV_CMD_DO_CHANGE_SPEED:
                                    printf("Changing the speed : %f m/s\n",lcmd.param2);
                                    break;
                                
                                case MAV_CMD_DO_SET_SERVO:
                                    printf("setting the servo %d to %f\n",(int)lcmd.param1, lcmd.param2);
                                    break;
                                    
                                case MAV_CMD_USER_10:
                                    switch ((int)lcmd.param1)
                                    {
                                    case 0:
                                        mode = 0;
                                        break;
                                    
                                    case 1:
                                        mode = 1;
                                        break;
                                    
                                    case 2:
                                        mode = 2;
                                        break;
                                    
                                    case 3:
                                        mode = 3;
                                        break;
                                    
                                    default:
                                        printf("Wrong value given to @param1\n");
                                        break;
                                    }
                                    break;
                                default:
                                    printf("Unmanaged MAVLINK_MSG_ID_COMMAND_LONG type.\n\n");
                                    break;
                            }
                        break;
                    default:
                        printf("\n\nUnmanaged message type.\n\n");
                        break;
                    }
                }
            }
        }
        else
        {
            printf("\n LEN error\n\n");
        }
        vTaskDelay(pdMS_TO_TICKS(50));
       }
    // }
}


void send_global_position(void *pvParameter)
{
    mavlink_message_t msg;
    mavlink_global_position_int_t pos2;
    mavlink_local_position_ned_t lpos;

    while (1)
    {
    int ret;
        // mavlink_msg_global_position_int_pack_chan(
        //     1,
        //     1,
        //     MAVLINK_COMM_1,
        //     &msg,
        //     pos2.time_boot_ms,
        //     pos2.lat,
        //     pos2.lon,
        //     pos2.alt,
        //     pos2.relative_alt,
        //     pos2.vx,
        //     pos2.vy,
        //     pos2.vz,
        //     pos2.hdg);
        mavlink_msg_local_position_ned_pack_chan(
            2,
            10,
            MAVLINK_COMM_0,
            &msg,
            0,
            90,
            10,
            0,
            0,
            0.8,
            0
        );
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        const int len = mavlink_msg_to_send_buffer(buffer, &msg);
        switch (mode)
        {
        case 0:
            ret = sendto(udp_socket_gcs, buffer, len, 0, (const struct sockaddr *)&GCS_ADDR, addr_len);
            if (ret != len)
            {
                printf("sendto GCS POSITION error: %s\n", strerror(errno));
            }
            else
            {
                printf("Position Sent to GCS\n");
            }
            break;

        case 1:
            ret = sendto(udp_socket_esp, buffer, len, 0, (const struct sockaddr *)&ESP_ADDR, addr_len);
            if (len > 1400) { // Example threshold for MTU
                printf("Packet size exceeds MTU. Consider splitting the data.\n");
                return;
            }
            else if (ret != len)
            {
                printf("sendto ESP2 POSITION error: %s\n", strerror(errno));
            }
            else
            {
                printf("Position Sent to ESP2\n");
            }
            break;
        case 2:
            ret = sendto(udp_socket_Myesp, buffer, len, 0, (const struct sockaddr *)&MYESP_ADDR, addr_len);
            if (ret != len)
            {
                printf("sendto MYESP POSITION error: %s\n", strerror(errno));
            }
            else
            {
                printf("Position Sent to MYESP\n");
            }
            break;
        case 3:
            ret = sendto(udp_socket_broadcast, buffer, len, 0, (const struct sockaddr *)&BROAD_ADDR, addr_len);
            if (ret != len)
            {
                printf("sendto BROADCAST Position error: %s\n", strerror(errno));
            }
            else
            {
                printf("Position Sent to everyone\n");
            }
            break;    
        default:
            printf("What the hell is even that !?\n\n\n");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1500));
    }
}


void parse_heartbeat(uint8_t *buffer, mavlink_heartbeat_t *heartbeat)
{
    if (!buffer || !heartbeat)
    {
        return;
    }

    // On copie les données du buffer vers la structure en respectant les tailles et alignements
    memcpy(&heartbeat->custom_mode, &buffer[0], sizeof(uint32_t)); // 4 octets
    heartbeat->type = buffer[4];                                   // 1 octet
    heartbeat->autopilot = buffer[5];                              // 1 octet
    heartbeat->base_mode = buffer[6];                              // 1 octet
    heartbeat->system_status = buffer[7];                          // 1 octet
    heartbeat->mavlink_version = buffer[8];                        // 1 octet
}

void parse_global_position(uint8_t *buffer, mavlink_global_position_int_t *position)
{
    if (!buffer || !position)
    {
        return;
    }

    memcpy(&position->time_boot_ms, &buffer[0], sizeof(uint32_t));
    memcpy(&position->lat, &buffer[4], sizeof(int32_t));
    memcpy(&position->lon, &buffer[8], sizeof(int32_t));
    memcpy(&position->alt, &buffer[12], sizeof(int32_t));
    memcpy(&position->relative_alt, &buffer[16], sizeof(int32_t));
    memcpy(&position->vx, &buffer[20], sizeof(int16_t));
    memcpy(&position->vy, &buffer[22], sizeof(int16_t));
    memcpy(&position->vz, &buffer[24], sizeof(int16_t));
    memcpy(&position->hdg, &buffer[26], sizeof(uint16_t));
}
