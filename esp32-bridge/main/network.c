#include "network.h"


char ipAddr1[20];
char ipNetmask[20];
char ipGw[20];

// Set event handler interface to ip and wifi events
esp_event_handler_instance_t interface_wifi_event;
esp_event_handler_instance_t interface_ip_event;


// Wifi and IP event handler
void net_handler(void *args, esp_event_base_t event_base, uint32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT)
    {
        switch (event_id)
        {
        case WIFI_EVENT_STA_START:
            ESP_LOGI(TAG, "Starting the wifi...");
            esp_wifi_connect();
            break;
        case WIFI_EVENT_STA_CONNECTED:
            ESP_LOGE(TAG, "Sta connected !");
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            ESP_LOGI(TAG, "Sta disconnected, trying to reconnect");
            esp_wifi_connect();
            break;
        default:
            ESP_LOGE(TAG, "Unknown Wifi error :/");
            break;
        }
    }
    if (event_base == IP_EVENT)
    {
        switch (event_id)
        {
        case IP_EVENT_STA_GOT_IP:
            ESP_LOGE(TAG, "got and IP address !");
            ip_event_got_ip_t *ip_data = (ip_event_got_ip_t *)event_data;
            esp_ip4addr_ntoa(&ip_data->ip_info.ip, ipAddr1, sizeof(ipAddr1));
            esp_ip4addr_ntoa(&ip_data->ip_info.netmask, ipNetmask, sizeof(ipNetmask));
            esp_ip4addr_ntoa(&ip_data->ip_info.gw, ipGw, sizeof(ipGw));
            printf("IP Address : %s\nNetmask : %s\nGateway : %s\n\n", ipAddr1, ipNetmask, ipGw);
            break;
        case IP_EVENT_STA_LOST_IP:
            ESP_LOGI(TAG, "lost its IP address !");
            break;
        default:
            ESP_LOGE(TAG, "Unknown IP error :/");
            break;
        }
    }
}

// Init wifi function
void wifi_init(void)
{
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(ESP_IF_WIFI_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}


void init_nvs(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}


void initAllWifi(void)
{
    init_nvs();
    esp_netif_init();
    esp_event_loop_create_default();
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &net_handler, NULL, &interface_wifi_event));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &net_handler, NULL, &interface_ip_event));
    wifi_init();
}