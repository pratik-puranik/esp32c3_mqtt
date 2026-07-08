#include "mqtt_devices.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "tuya_protocol.h"
#include "wifi_provisioning.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

uint8_t num_switches = 0;
uint8_t num_buttons = 0;
static bool *switchStates = NULL;
static bool *lastSwitchStates = NULL;
// Map instance index -> dp_id (16-bit) for publishing/subscribing unique topics
static uint16_t *dpid_by_instance = NULL;

int fanSpeed = 0;

static esp_mqtt_client_handle_t mqtt_client = NULL;
static bool mqtt_connected = false;
static bool mqtt_config_received = false;
static bool wifi_is_connected = false;
static char *mqtt_uri_dynamic = NULL; // allocated URI string for mqtt client
static bool wifi_started = false;

char device_mac_str[13] = {0};

// =============================
// Helper Functions
// =============================
void device_id_init(void) {
  if (device_mac_str[0] != '\0')
    return;

  uint8_t mac[6] = {0};
  // Read primary Wi-Fi MAC (will succeed on ESP32-family)
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  // Format as lowercase hex without separators (12 chars)
  snprintf(device_mac_str, sizeof(device_mac_str), "%02x%02x%02x%02x%02x%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// =============================
// Discovery Helper Functions
// =============================
// Subscribing code
void send_subscribe() {
  esp_mqtt_client_subscribe(mqtt_client, "homeassistant/status", 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  esp_mqtt_client_subscribe(mqtt_client, "homeassistant/KIPL/status", 1);
  vTaskDelay(pdMS_TO_TICKS(20));
  char topic[64];
  extern uint16_t mqtt_parameter_array[TUYA_MAX_PANEL_SWITCHES];
  extern size_t mqtt_parameter_count;
  extern uint8_t mqtt_parameter_devnum[TUYA_MAX_PANEL_SWITCHES];

  for (uint8_t i = 0; i < mqtt_parameter_count && mqtt_parameter_count < 256;
       i++) {
    uint16_t dp = mqtt_parameter_array[i];

    if (dp == 0)
      break; // End of array

    uint8_t func_code = (dp >> 8) & 0xFF;
    uint8_t devnum = mqtt_parameter_devnum[i];
    if (mqtt_parameter_array[i])
      switch (func_code) {
      case 0x00: // Switch
        snprintf(topic, sizeof(topic), "KIPL/%s/switch%02u/set", device_mac_str,
                 devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x03: // Occupancy
        snprintf(topic, sizeof(topic), "KIPL/%s/service%02u/set", device_mac_str, 
                 devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x04: // DND
        snprintf(topic, sizeof(topic), "KIPL/%s/service%02u/set", device_mac_str, 
                 devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x05: // MMR
        snprintf(topic, sizeof(topic), "KIPL/%s/service%02u/set", device_mac_str, 
                 devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x06: // Laundry
        snprintf(topic, sizeof(topic), "KIPL/%s/service%02u/set", device_mac_str, 
                 devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x41: // Curtain
        snprintf(topic, sizeof(topic), "KIPL/%s/curtain%02u/set",
                 device_mac_str, devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x51: // Fan on/off
        snprintf(topic, sizeof(topic), "KIPL/%s/fan%02u/set", device_mac_str,
                 devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        snprintf(topic, sizeof(topic), "KIPL/%s/fan%02u/percentage/set",
                 device_mac_str, devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x61: // Dimmer
        snprintf(topic, sizeof(topic), "KIPL/%s/dimmer%02u/set", device_mac_str,
                 devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        snprintf(topic, sizeof(topic), "KIPL/%s/dimmer%02u/brightness/set",
                 device_mac_str, devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x71: // Thermostat
        snprintf(topic, sizeof(topic), "KIPL/%s/thermostat%02u/set",
                 device_mac_str, devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      case 0x81: // Scene
        snprintf(topic, sizeof(topic), "KIPL/%s/scene%02u/activate",
                 device_mac_str, devnum);
        esp_mqtt_client_subscribe(mqtt_client, topic, 1);
        break;
      default:
        break;
      }
    if ((mqtt_parameter_array[i + 1] == 0) &&
        (mqtt_parameter_array[i + 2] == 0) &&
        (mqtt_parameter_array[i + 3] == 0)) {
      break; // End of array
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Publish switch discovery
static void publish_switch_discovery(uint8_t devnum) {
  char *payload = malloc(800);
  if (!payload)
    return;

  char topic[150];
  snprintf(topic, sizeof(topic), "homeassistant/switch/%s/Switch%02u/config",
           device_mac_str, devnum);
  snprintf(payload, 512,
           "{"
           "\"name\": \"Switch%02u\","
           "\"unique_id\": \"%s_switch%02u\","
           "\"state_topic\": \"KIPL/%s/switch%02u/state\","
           "\"command_topic\": \"KIPL/%s/switch%02u/set\","
           "\"payload_on\": \"ON\","
           "\"payload_off\": \"OFF\","
           "\"device_class\": \"switch\","
           "\"device\": {"
           "\"identifiers\": [\"%s\"],"
           "\"name\": \"KIPL\","
           "\"model\": \"KIPL TP\","
           "\"manufacturer\": \"Keetronics\""
           "}"
           "}",
           devnum, device_mac_str, devnum, device_mac_str, devnum,
           device_mac_str, devnum, device_mac_str);
  esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
  free(payload);
  vTaskDelay(pdMS_TO_TICKS(20));
}

// Publish curtain discovery
static void publish_curtain_discovery(uint8_t devnum) {
  char *payload = malloc(512);
  if (!payload)
    return;

  char topic[150];
  snprintf(topic, sizeof(topic), "homeassistant/cover/%s/Curtain%02u/config",
           device_mac_str, devnum);
  snprintf(payload, 512,
           "{"
           "\"name\": \"Curtain%02u\","
           "\"unique_id\": \"%s_curtain%02u\","
           "\"state_topic\": \"KIPL/%s/curtain%02u/state\","
           "\"command_topic\": \"KIPL/%s/curtain%02u/set\","
           "\"payload_open\": \"OPEN\","
           "\"payload_close\": \"CLOSE\","
           "\"payload_stop\": \"STOP\","
           "\"state_open\": \"open\","
           "\"state_closed\": \"close\","
           "\"state_stopped\": \"stop\","
           "\"device_class\": \"curtain\","
           "\"device\": {"
           "\"identifiers\": [\"%s\"],"
           "\"name\": \"KIPL\","
           "\"model\": \"KIPL TP\","
           "\"manufacturer\": \"Keetronics\""
           "}"
           "}",
           devnum, device_mac_str, devnum, device_mac_str, devnum,
           device_mac_str, devnum, device_mac_str);
  esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
  free(payload);
  vTaskDelay(pdMS_TO_TICKS(20));
}

// Publish fan discovery with speed percentage support
static void publish_fan_discovery(uint8_t devnum) {
  char *payload = malloc(800);
  if (!payload)
    return;

  char topic[150];
  snprintf(topic, sizeof(topic), "homeassistant/fan/%s/Fan%02u/config",
           device_mac_str, devnum);
  snprintf(payload, 800,
           "{"
           "\"name\": \"Fan%02u\","
           "\"unique_id\": \"%s_fan%02u\","
           "\"command_topic\": \"KIPL/%s/fan%02u/set\","
           "\"state_topic\": \"KIPL/%s/fan%02u/state\","
           "\"percentage_state_topic\": \"KIPL/%s/fan%02u/percentage/state\","
           "\"percentage_command_topic\": \"KIPL/%s/fan%02u/percentage/set\","
           "\"speed_range_min\": 1,"
           "\"speed_range_max\": 4,"
           "\"payload_on\": \"ON\","
           "\"payload_off\": \"OFF\","
           "\"device_class\": \"fan\","
           "\"device\": {"
           "\"identifiers\": [\"%s\"],"
           "\"name\": \"KIPL\","
           "\"model\": \"KIPL TP\","
           "\"manufacturer\": \"Keetronics\""
           "}"
           "}",
           devnum, device_mac_str, devnum, device_mac_str, devnum,
           device_mac_str, devnum, device_mac_str, devnum, device_mac_str,
           devnum, device_mac_str);
  esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
  free(payload);
  vTaskDelay(pdMS_TO_TICKS(20));
}

// Publish dimmer discovery
static void publish_dimmer_discovery(uint8_t devnum) {
  char *payload = malloc(512);
  if (!payload)
    return;

  char topic[150];
  snprintf(topic, sizeof(topic), "homeassistant/light/%s/Dimmer%02u/config",
           device_mac_str, devnum);
  snprintf(
      payload, 512,
      "{"
      "\"name\": \"Dimmer%02u\","
      "\"unique_id\": \"%s_dimmer%02u\","
      "\"command_topic\": \"KIPL/%s/dimmer%02u/set\","
      "\"state_topic\": \"KIPL/%s/dimmer%02u/state\","
      "\"brightness_state_topic\": \"KIPL/%s/dimmer%02u/brightness/state\","
      "\"brightness_command_topic\": \"KIPL/%s/dimmer%02u/brightness/set\","
      "\"brightness_scale\": 10,"
      "\"payload_on\": \"ON\","
      "\"payload_off\": \"OFF\","
      "\"device_class\": \"light\","
      "\"device\": {"
      "\"identifiers\": [\"%s\"],"
      "\"name\": \"KIPL\","
      "\"model\": \"KIPL TP\","
      "\"manufacturer\": \"Keetronics\""
      "}"
      "}",
      devnum, device_mac_str, devnum, device_mac_str, devnum, device_mac_str,
      devnum, device_mac_str, devnum, device_mac_str, devnum, device_mac_str);
  esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
  free(payload);
  vTaskDelay(pdMS_TO_TICKS(20));
}

// Publish thermostat (HVAC) discovery
static void publish_hvac_discovery(uint8_t devnum) {
  char *payload = malloc(1024);
  if (!payload)
    return;

  char topic[150];
  snprintf(topic, sizeof(topic), "homeassistant/climate/%s/thermostat%02u/config",
           device_mac_str, devnum);
  snprintf(payload, 1024,
           "{"
           "\"name\": \"Thermostat%02u\","
           "\"unique_id\": \"%s_thermostat%02u\","
           "\"mode_cmd_t\": \"KIPL/%s/thermostat%02u/mode/set\","
           "\"mode_state_t\": \"KIPL/%s/thermostat%02u/mode/state\","
           "\"mode_stat_tpl\":\"{{value_json.mode}}\","
           "\"temp_cmd_t\": \"KIPL/%s/thermostat%02u/temperature/set\","
           "\"temp_state_t\": \"KIPL/%s/thermostat%02u/temperature/state\","
           "\"temp_stat_tpl\":\"{{value_json.temperature}}\","
           "\"fan_mode_cmd_t\": \"KIPL/%s/thermostat%02u/fan_mode/set\","
           "\"fan_mode_state_t\": \"KIPL/%s/thermostat%02u/fan_mode/state\","
           "\"fan_mode_stat_tpl\":\"{{value_json.fan_mode}}\","
           "\"curr_temp_t\": \"KIPL/%s/thermostat%02u/current_temperature\","
           "\"curr_temp_tpl\":\"{{value_json.current_temperature}}\","
           "\"min_temp\":16,"
           "\"max_temp\":32,"
           "\"temp_step\":1,"
           "\"precision\":1,"
           "\"temperature_unit\":\"C\","
           "\"modes\":[\"off\",\"auto\",\"heat\",\"dry\",\"fan_only\",\"cool\"],"
           "\"fan_modes\":[\"auto\",\"low\",\"medium\",\"high\"],"
           "\"device\": {"
           "\"identifiers\": [\"%s\"],"
           "\"name\": \"KIPL\","
           "\"model\": \"KIPL TP\","
           "\"manufacturer\": \"Keetronics\""
           "}"
           "}",
           devnum, device_mac_str, devnum, device_mac_str, devnum, device_mac_str,
           devnum, device_mac_str, devnum, device_mac_str, devnum, device_mac_str, 
           devnum, device_mac_str, devnum, device_mac_str, devnum, device_mac_str);
  esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
  free(payload);
  vTaskDelay(pdMS_TO_TICKS(20));
}

// Publish service discovery
static void publish_service_discovery(int devnum) {
  char *payload = malloc(512);
  if (!payload)
    return;

  char topic[150];
  snprintf(topic, sizeof(topic),
           "homeassistant/switch/%s/Service%02u/config", device_mac_str, devnum);

  const char *service_name;
  if (devnum == 1) {
    service_name = "Occupancy";
  } else if (devnum == 2) {
    service_name = "DND";
  } else if (devnum == 3) {
    service_name = "MMR";
  } else if (devnum == 4) {
    service_name = "Laundry";
  } else {
    service_name = "Service";
  }

  snprintf(payload, 512,
           "{"
           "\"unique_id\": \"%s_service%02u\","
           "\"name\": \"%s\","
           "\"state_topic\": \"KIPL/%s/service%02u/state\","
           "\"command_topic\": \"KIPL/%s/service%02u/set\","
           "\"payload_on\": \"ON\","
           "\"payload_off\": \"OFF\","
           "\"device_class\": \"switch\","
           "\"device\": {"
           "\"identifiers\": [\"%s\"],"
           "\"name\": \"KIPL\","
           "\"model\": \"KIPL TP\","
           "\"manufacturer\": \"Keetronics\""
           "}"
           "}",
           device_mac_str, devnum, service_name, device_mac_str, devnum, device_mac_str, devnum, device_mac_str);
  esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
  free(payload);
  vTaskDelay(pdMS_TO_TICKS(20));
}

// Publish scene discovery
static void publish_scene_discovery(uint8_t devnum) {
  char *payload = malloc(512);
  if (!payload)
    return;

  char topic[150];
  snprintf(topic, sizeof(topic), "homeassistant/switch/%s/scene%02u/config",
           device_mac_str, devnum);
  snprintf(payload, 512,
           "{"
           "\"name\": \"Scene%02u\","
           "\"unique_id\": \"%s_scene%02u\","
           "\"state_topic\": \"KIPL/%s/scene%02u/state\","
           "\"command_topic\": \"KIPL/%s/scene%02u/set\","
           "\"payload_on\": \"ON\","
           "\"payload_off\": \"OFF\","
           "\"device_class\": \"switch\","
           "\"device\": {"
           "\"identifiers\": [\"%s\"],"
           "\"name\": \"KIPL\","
           "\"model\": \"KIPL TP\","
           "\"manufacturer\": \"Keetronics\""
           "}"
           "}",
           devnum, device_mac_str, devnum, device_mac_str, devnum,
           device_mac_str, devnum, device_mac_str);
  esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
  free(payload);
  vTaskDelay(pdMS_TO_TICKS(20));
}

// Send discovery for all devices in mqtt_parameter_array
static void send_discovery(void) {
  // printf("Sending discovery for %d devices\n", mqtt_parameter_count);
  extern uint16_t mqtt_parameter_array[TUYA_MAX_PANEL_SWITCHES];
  extern size_t mqtt_parameter_count;
  extern uint8_t mqtt_parameter_devnum[TUYA_MAX_PANEL_SWITCHES];

  for (uint8_t i = 0; i < mqtt_parameter_count && mqtt_parameter_count < 256;
       i++) {
    uint16_t dp = mqtt_parameter_array[i];

    if (dp == 0)
      break; // End of array

    uint8_t func_code = (dp >> 8) & 0xFF;
    uint8_t devnum = mqtt_parameter_devnum[i];

    switch (func_code) {
    case 0x00: // Switch
      publish_switch_discovery(devnum);
      break;
    case 0x03: // Occupancy
      publish_service_discovery(1);
      break;
    case 0x04: // DND
      publish_service_discovery(2);
      break;
    case 0x05: // MMR
      publish_service_discovery(3);
      break;
    case 0x06: // Laundry
      publish_service_discovery(4);
      break;
    case 0x41: // Curtain
      publish_curtain_discovery(devnum);
      break;
    case 0x51: // Fan on/off
      publish_fan_discovery(devnum);
      break;
    case 0x61: // Dimmer
      publish_dimmer_discovery(devnum);
      break;
    case 0x71: // Thermostat
      publish_hvac_discovery(devnum);
      break;
    case 0x81: // Scene
      publish_scene_discovery(devnum);
      break;
    default:
      break;
    }
  }
}

void mqtt_update_discovery_from_device_info(void) {
  // Parse parameter entries and send discovery
  tuya_parse_parameter_entries();

  extern size_t mqtt_parameter_count;
  // printf("Parameter count: %d\n", mqtt_parameter_count);

  if (mqtt_parameter_count == 0) {
    // No product parameters available yet
    // Query for product info and defer discovery publication
    tuya_query_product_info();
    return;
  }

  // Send discovery for all devices
  send_discovery();
}

// Forward declaration
static void mqtt_start_client_with_config(const tuya_mqtt_config_t *cfg);
// Forward declare mqtt event handler so it can be registered from functions
// above
static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data);
// Forward declare Wi-Fi/IP event handler so it can be registered from
// on_mqtt_config_received
static void mqtt_wifi_event_handler(void *arg, esp_event_base_t event_base,
                                    int32_t event_id, void *event_data);
// Forward declare retry discovery task
// static void mqtt_retry_discovery_task(void *pvParameters);

// Task to start Wi-Fi from MQTT callback context (runs in its own task)
static void wifi_start_from_mqtt_task(void *arg) {
  (void)arg;

  wifi_init();

  // Register MQTT-specific Wi-Fi/IP event handler now that
  // Wi-Fi init should have created the default event loop
  // and netif instances.
  esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                             mqtt_wifi_event_handler, NULL);
  esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                             mqtt_wifi_event_handler, NULL);
  vTaskDelete(NULL);
}

// Called when STM32 provides MQTT configuration
static void on_mqtt_config_received(const tuya_mqtt_config_t *cfg) {
  // printf("MQTT config received from STM32\n");
  if (cfg == NULL) {
    // printf("MQTT config is NULL\n");
    return;
  }
  // printf("MQTT config valid: %d, address: %s, port: %u\n", cfg->valid,
  // cfg->address, cfg->port);
  mqtt_config_received = cfg->valid;
  if (!wifi_started) {
    wifi_started = true;
    xTaskCreate(wifi_start_from_mqtt_task, "wifi_start_mqtt", 4096, NULL, 5,
                NULL);
    // printf("Started WiFi provisioning task\n");
  }
  if (cfg->valid && wifi_is_connected) {
    // printf("WiFi connected and config valid, starting MQTT client\n");
    mqtt_start_client_with_config(cfg);
  }
}

// IP event handler - start MQTT if config already available
static void mqtt_wifi_event_handler(void *arg, esp_event_base_t event_base,
                                    int32_t event_id, void *event_data) {
  if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
    wifi_is_connected = true;
    const tuya_mqtt_config_t *cfg = tuya_get_mqtt_config();
    if (cfg && cfg->valid) {
      mqtt_config_received = true;
      mqtt_start_client_with_config(cfg);
    }
  } else if (event_base == WIFI_EVENT &&
             event_id == WIFI_EVENT_STA_DISCONNECTED) {
    wifi_is_connected = false;
  }
}

// MQTT event handler
static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data) {
  esp_mqtt_event_handle_t event = event_data;
  switch (event_id) {
  case MQTT_EVENT_CONNECTED:
    // printf("MQTT connected\n");
    mqtt_connected = true;
    // Check for parameters and send discovery/subscribe
    mqtt_update_discovery_from_device_info();
    send_subscribe();
    // Query current state of all devices from STM32
    tuya_query_state();
    break;
  case MQTT_EVENT_DISCONNECTED:
    // printf("MQTT disconnected\n");
    mqtt_connected = false;
    break;
  case MQTT_EVENT_DATA: {
     uint32_t start_time = xTaskGetTickCount();
    // Copy topic and payload to null-terminated strings
    char topic[event->topic_len + 1];
    memcpy(topic, event->topic, event->topic_len);
    topic[event->topic_len] = '\0';

    char message[event->data_len + 1];
    memcpy(message, event->data, event->data_len);
    message[event->data_len] = '\0';

    // Handle Home Assistant status messages
    if (strcmp(topic, "homeassistant/status") == 0) {
      if (strcmp(message, "online") == 0) {
        // printf("Home Assistant came online, re-sending discovery\n");
        mqtt_update_discovery_from_device_info();
        tuya_query_state(); // Re-query and publish current states
      }
    }
    // Handle device commands
    if (strncmp(topic, "KIPL/", 5) == 0) {
      // Parse device type and devnum
      char *mac_part = topic + 5; // After "KIPL/"
      char *device_part = strchr(mac_part, '/');
      if (device_part) {
        device_part++; // Skip '/'
        if (strncmp(device_part, "switch", 6) == 0) {
          // Switch command: KIPL/mac/switchXX/set
          char *set_part = strstr(device_part, "/set");
          if (set_part) {
            *set_part = '\0';                       // Null terminate at /set
            uint8_t devnum = atoi(device_part + 6); // After "switch"
            // printf("Switch command for devnum: %d\n", devnum);
            //  Find dp_id for this devnum and func 0x00
            extern uint16_t mqtt_parameter_array[TUYA_MAX_PANEL_SWITCHES];
            extern size_t mqtt_parameter_count;
            extern uint8_t mqtt_parameter_devnum[TUYA_MAX_PANEL_SWITCHES];
            uint16_t dp_id = 0;
            for (size_t i = 0; i < mqtt_parameter_count; i++) {
              if (mqtt_parameter_devnum[i] == devnum &&
                  ((mqtt_parameter_array[i] >> 8) & 0xFF) == 0x00) {
                dp_id = mqtt_parameter_array[i];
                break;
              }
            }
            if (dp_id) {
              //printf("[DEBUG] Found dp_id %d, sending to STM32 at %lu ms\n", dp_id, xTaskGetTickCount() * 1000 / configTICK_RATE_HZ);
              // printf("Found dp_id: %d for devnum: %d\n", dp_id, devnum);
              if (strcmp(message, "ON") == 0) {
                tuya_send_switch_state(dp_id, true);
                // printf("Sent switch ON for dp_id: %d\n", dp_id);
              } else if (strcmp(message, "OFF") == 0) {
                tuya_send_switch_state(dp_id, false);
                // printf("Sent switch OFF for dp_id: %d\n", dp_id);
              }
              //printf("[DEBUG] tuya_send_switch_state completed at %lu ms\n", xTaskGetTickCount() * 1000 / configTICK_RATE_HZ);
            }
          }
        } else if (strncmp(device_part, "fan", 3) == 0) {
          // Fan command: KIPL/mac/fanXX/set or KIPL/mac/fanXX/percentage/set
          if (strstr(device_part, "/percentage/set")) {
            char *percent_part = strstr(device_part, "/percentage/set");
            *percent_part = '\0';
            uint8_t devnum = atoi(device_part + 3);
            // printf("Fan percentage command for devnum: %d\n", devnum);
            uint16_t dp_id = 0;
            for (size_t i = 0; i < mqtt_parameter_count; i++) {
              if (mqtt_parameter_devnum[i] == devnum &&
                  ((mqtt_parameter_array[i] >> 8) & 0xFF) == 0x52) {
                dp_id = mqtt_parameter_array[i];
                break;
              }
            }
            if (dp_id) {
              uint8_t speed = atoi(message);
              tuya_send_fan_speed(dp_id, speed);
              // printf("Sent fan speed %d for dp_id: %d\n", speed, dp_id);
            }
          } else {
            char *set_part = strstr(device_part, "/set");
            if (set_part) {
              *set_part = '\0';                       // Null terminate at /set
              uint8_t devnum = atoi(device_part + 3); // After "fan"
              // printf("Fan command for devnum: %d\n", devnum);
              uint16_t dp_id = 0;
              for (size_t i = 0; i < mqtt_parameter_count; i++) {
                if (mqtt_parameter_devnum[i] == devnum &&
                    ((mqtt_parameter_array[i] >> 8) & 0xFF) == 0x51) {
                  dp_id = mqtt_parameter_array[i];
                  break;
                }
              }
              if (dp_id) {
                // printf("Found dp_id: %d for devnum: %d\n", dp_id, devnum);
                if (strcmp(message, "ON") == 0) {
                  tuya_send_fan_state(dp_id, 1);
                  // printf("Sent fan ON for dp_id: %d\n", dp_id);
                } else if (strcmp(message, "OFF") == 0) {
                  tuya_send_fan_state(dp_id, 0);
                  // printf("Sent fan OFF for dp_id: %d\n", dp_id);
                }
              }
            }
          }
        } else if (strncmp(device_part, "dimmer", 6) == 0) {
          // Dimmer command: KIPL/mac/dimmerXX/set or
          // KIPL/mac/dimmerXX/brightness/set
          if (strstr(device_part, "/brightness/set")) {
            char *bright_part = strstr(device_part, "/brightness/set");
            *bright_part = '\0';
            uint8_t devnum = atoi(device_part + 6);
            // printf("Dimmer brightness command for devnum: %d\n", devnum);
            uint16_t dp_id = 0;
            for (size_t i = 0; i < mqtt_parameter_count; i++) {
              if (mqtt_parameter_devnum[i] == devnum &&
                  ((mqtt_parameter_array[i] >> 8) & 0xFF) == 0x62) {
                dp_id = mqtt_parameter_array[i];
                break;
              }
            }
            if (dp_id) {
              uint8_t brightness = atoi(message);
              tuya_send_dimmer_brightness(dp_id, brightness);
              // printf("Sent dimmer brightness %d for dp_id: %d\n", brightness,
              // dp_id);
            }
          } else if (strstr(device_part, "/set")) {
            char *set_part = strstr(device_part, "/set");
            *set_part = '\0';
            uint8_t devnum = atoi(device_part + 6);
            // printf("Dimmer command for devnum: %d\n", devnum);
            uint16_t dp_id = 0;
            for (size_t i = 0; i < mqtt_parameter_count; i++) {
              if (mqtt_parameter_devnum[i] == devnum &&
                  ((mqtt_parameter_array[i] >> 8) & 0xFF) == 0x61) {
                dp_id = mqtt_parameter_array[i];
                break;
              }
            }
            if (dp_id) {
              if (strcmp(message, "ON") == 0) {
                tuya_send_dimmer_state(dp_id, true);
                // printf("Sent dimmer ON for dp_id: %d\n", dp_id);
              } else if (strcmp(message, "OFF") == 0) {
                tuya_send_dimmer_state(dp_id, false);
                // printf("Sent dimmer OFF for dp_id: %d\n", dp_id);
              }
            }
          }
        } else if (strncmp(device_part, "curtain", 7) == 0) {
          // Curtain command: KIPL/mac/curtainXX/set
          char *set_part = strstr(device_part, "/set");
          if (set_part) {
            *set_part = '\0';
            uint8_t devnum = atoi(device_part + 7);
            // printf("Curtain command for devnum: %d\n", devnum);
            uint16_t dp_id = 0;
            for (size_t i = 0; i < mqtt_parameter_count; i++) {
              if (mqtt_parameter_devnum[i] == devnum &&
                  ((mqtt_parameter_array[i] >> 8) & 0xFF) == 0x41) {
                dp_id = mqtt_parameter_array[i];
                break;
              }
            }
            if (dp_id) {
              uint8_t state = 0; // stop
              if (strcmp(message, "OPEN") == 0)
                state = 1;
              else if (strcmp(message, "CLOSE") == 0)
                state = 2;
              tuya_send_curtain_state(dp_id, state);
              // printf("Sent curtain %s for dp_id: %d\n", message, dp_id);
            }
          }
        }
      }
    }
  } break;
  default:
    // printf("MQTT event: %ld\n", event_id);
    break;
  }
}

static void mqtt_start_client_with_config(const tuya_mqtt_config_t *cfg) {
  // printf("Starting MQTT client with config\n");
  if (mqtt_client != NULL) {
    // printf("MQTT client already exists\n");
    return;
  }

  if (cfg == NULL || !cfg->valid) {
    // printf("Config is NULL or invalid\n");
    return;
  }

  // Build URI: mqtt://[user:pass@]host:port
  if (mqtt_uri_dynamic) {
    free(mqtt_uri_dynamic);
    mqtt_uri_dynamic = NULL;
  }

  const char *scheme = "mqtt://";
  if (cfg->username[0]) {
    // include credentials
    size_t needed = strlen(scheme) + strlen(cfg->username) + 1 +
                    strlen(cfg->password) + 1 + strlen(cfg->address) + 6;
    mqtt_uri_dynamic = malloc(needed);
    if (mqtt_uri_dynamic == NULL) {
      // printf("Failed to allocate URI memory\n");
      return;
    }
    snprintf(mqtt_uri_dynamic, needed, "%s%s:%s@%s:%u", scheme, cfg->username,
             cfg->password, cfg->address, cfg->port);
  } else {
    size_t needed = strlen(scheme) + strlen(cfg->address) + 6;
    mqtt_uri_dynamic = malloc(needed);
    if (mqtt_uri_dynamic == NULL) {
      // printf("Failed to allocate URI memory\n");
      return;
    }
    snprintf(mqtt_uri_dynamic, needed, "%s%s:%u", scheme, cfg->address,
             cfg->port);
  }
  // printf("Built MQTT URI: %s\n", mqtt_uri_dynamic);

  esp_mqtt_client_config_t mqtt_cfg = {
      .broker.address.uri = mqtt_uri_dynamic,
      .session.keepalive = 15,              // Shorter keepalive for faster detection
      .network.timeout_ms = 1000,          // 2 second timeout for faster failover
      .network.refresh_connection_after_ms = 0,  // Disable connection refresh for stability
      .network.reconnect_timeout_ms = 1000,     // Fast reconnect
      .buffer.size = 2048,                 // 2KB receive buffer for burst handling
      .buffer.out_size = 2048,             // 2KB outgoing buffer for immediate sends
      .task.priority = 23,                 // Highest priority task (max 23)
      .task.stack_size = 4096,             // Larger stack to prevent crashes
      .network.tcp_keep_alive_cfg = {
          .keep_alive_enable = true,       // Enable TCP keepalive
          .keep_alive_idle = 10,           // 10 seconds idle
          .keep_alive_interval = 5,        // 5 second interval
          .keep_alive_count = 3            // 3 retries
      }
  };

  mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
  // printf("MQTT client initialized\n");
  esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID,
                                 mqtt_event_handler, NULL);
  // printf("MQTT event handler registered\n");
  esp_mqtt_client_start(mqtt_client);
  // printf("MQTT client started\n");
}

// =============================
// Initialization
// =============================
void mqtt_devices_init(void) {

  // Initialize Tuya protocol first to query device info
  esp_err_t err = tuya_protocol_init();
  if (err != ESP_OK) {
    return;
  }

  // Initialize device ID (MAC->prefix) for topic names
  device_id_init();

  // Start Tuya receive task
  tuya_start_receive_task();

  // Register callback for switch state updates from STM32
  tuya_register_switch_callback(mqtt_handle_switch_state_update);

  tuya_register_fan_callback(mqtt_handle_fan_state_update);

  tuya_register_dimmer_callback(mqtt_handle_dimmer_state_update);

  tuya_register_curtain_callback(mqtt_handle_curtain_state_update);

  // Start Tuya heartbeat task (sends every 1s until ACK, then every 15s)
  tuya_start_heartbeat_task();

  // Send initial query for device info
  vTaskDelay(pdMS_TO_TICKS(500));

  // Wait a bit for device info response
  vTaskDelay(pdMS_TO_TICKS(1000));

  // Get device info and allocate memory for switches
  const tuya_device_info_t *dev_info = tuya_get_device_info();
  if (dev_info->num_switches > 0 || dev_info->num_buttons > 0) {
    num_switches = dev_info->num_switches;
    num_buttons = dev_info->num_buttons;
  } else {
    // Default values if device info not received
    num_switches = 6;
    num_buttons = 2;
  }

  // Allocate memory for switch states
  if (num_switches > 0) {
    switchStates = (bool *)malloc(num_switches * sizeof(bool));
    lastSwitchStates = (bool *)malloc(num_switches * sizeof(bool));
    dpid_by_instance = (uint16_t *)malloc(num_switches * sizeof(uint16_t));

    if (switchStates == NULL || lastSwitchStates == NULL) {
      return;
    }

    // Initialize all switch states to OFF
    for (uint8_t i = 0; i < num_switches; i++) {
      switchStates[i] = false;
      lastSwitchStates[i] = false;
      if (dpid_by_instance)
        dpid_by_instance[i] = 0;
    }
  }
  // Query for device parameters if not received
  mqtt_update_discovery_from_device_info();

  // Defer registration of MQTT Wi-Fi/IP event handler until Wi‑Fi is started
  // (registration requires the default event loop and netif instances)

  // Register callback to receive MQTT config from STM32
  tuya_register_mqtt_config_callback(on_mqtt_config_received);

  // printf("Registered MQTT config callback\n");

  // Register Tuya state update callbacks
  tuya_register_switch_callback(mqtt_handle_switch_state_update);
  tuya_register_fan_callback(mqtt_handle_fan_state_update);
  tuya_register_dimmer_callback(mqtt_handle_dimmer_state_update);
  tuya_register_curtain_callback(mqtt_handle_curtain_state_update);

  // printf("Registered Tuya state update callbacks\n");

  // Ask STM32 for MQTT configuration (it may reply asynchronously)
  vTaskDelay(pdMS_TO_TICKS(200));
  tuya_query_mqtt_config();
  // printf("Sent MQTT config query to STM32\n");

  // No GPIO polling task — state updates come from STM32 via Tuya UART
}

// Callback handler for switch state updates from Tuya protocol
void mqtt_handle_switch_state_update(const tuya_switch_state_t *switch_state) {
  //printf("[DEBUG] Switch state callback received: dev=%d, state=%d at %lu ms\n",
    //switch_state->switch_id, switch_state->value, xTaskGetTickCount() * 1000 / configTICK_RATE_HZ);
  // printf("Received switch state update: switch_id=%d, type=%d, value=%d\n",
  // switch_state->switch_id, switch_state->type, switch_state->value);
  uint8_t devnum = switch_state->switch_id;
  // printf("Using devnum: %d\n", devnum);
  if (devnum >= 1 && devnum <= 150) { // Assume max 150 switches
    uint8_t instance = devnum - 1;
    // Update local state only if within allocated array bounds
    if (instance < num_switches && switchStates != NULL &&
        lastSwitchStates != NULL) {
      lastSwitchStates[instance] = switchStates[instance];
      switchStates[instance] = switch_state->value != 0;
    }
    // Always publish to MQTT if connected (even if beyond num_switches)
    if (mqtt_connected && mqtt_client) {
      //printf("[DEBUG] Publishing MQTT state at %lu ms\n", xTaskGetTickCount() * 1000 / configTICK_RATE_HZ);
      char topic[64];
      char mac[13];
      device_id_init();
      snprintf(mac, sizeof(mac), "%s", device_mac_str);
      snprintf(topic, sizeof(topic), "KIPL/%s/switch%02u/state", mac, devnum);
      const char *payload = switch_state->value != 0 ? "ON" : "OFF";
      esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 1);
      // printf("Published to %s: %s\n", topic, payload);
    } else {
      // printf("MQTT not connected, skipping publish\n");
    }
  } else {
    // printf("Invalid devnum: %d\n", devnum);
  }
}

// Callback handler for fan state updates from Tuya protocol
void mqtt_handle_fan_state_update(const tuya_fan_state_t *fan_state) {
  // printf("DEBUG: mqtt_handle_fan_state_update called: fan_id=%d type=0x%02u
  // value=%d\n", fan_state->fan_id, fan_state->type, fan_state->value);
  uint8_t devnum = fan_state->fan_id;
  // printf("DEBUG: computed percentage=%d (value*25) mqtt_connected=%d
  // mqtt_client=%p\n", fan_state->value, mqtt_connected, (void*)mqtt_client);
  // printf("Using devnum: %d\n", devnum);
  if (devnum >= 1 && devnum <= 20) { // Assume max 20 fans
    if (mqtt_connected && mqtt_client) {
      char topic[64];
      char mac[13];
      device_id_init();
      snprintf(mac, sizeof(mac), "%s", device_mac_str);
      if (fan_state->type == DP_TYPE_BOOL) {
        // Publish state
        snprintf(topic, sizeof(topic), "KIPL/%s/fan%02u/state", mac, devnum);
        const char *payload = fan_state->value != 0 ? "ON" : "OFF";
        // printf("DEBUG: publishing fan state topic=%s payload=%s\n", topic,
        // payload);
        esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 1);
        // printf("Published to %s: %s\n", topic, payload);
      } else if (fan_state->type == DP_TYPE_VALUE) {
        // Publish percentage
        snprintf(topic, sizeof(topic), "KIPL/%s/fan%02u/percentage/state", mac,
                 devnum);
        char speed_payload[4];
        snprintf(speed_payload, sizeof(speed_payload), "%d", fan_state->value);
        // printf("DEBUG: publishing fan percentage topic=%s payload=%s (raw
        // value=%d)\n", topic, speed_payload, fan_state->value);
        esp_mqtt_client_publish(mqtt_client, topic, speed_payload, 0, 1, 1);
        // printf("Published to %s: %s\n", topic, speed_payload);
      }
    }
  }
}

// Callback handler for dimmer state updates from Tuya protocol
void mqtt_handle_dimmer_state_update(const tuya_dimmer_state_t *dimmer_state) {
  // printf("Received dimmer state update: dimmer_id=%d, type=%d, value=%d\n",
  // dimmer_state->dimmer_id, dimmer_state->type, dimmer_state->value);
  uint8_t devnum = dimmer_state->dimmer_id;
  // printf("Using devnum: %d\n", devnum);
  if (devnum >= 1 && devnum <= 20) { // Assume max 20 dimmers
    if (mqtt_connected && mqtt_client) {
      char topic[64];
      char mac[13];
      device_id_init();
      snprintf(mac, sizeof(mac), "%s", device_mac_str);
      if (dimmer_state->type == DP_TYPE_BOOL) {
        // Publish state
        snprintf(topic, sizeof(topic), "KIPL/%s/dimmer%02u/state", mac, devnum);
        const char *payload = dimmer_state->value != 0 ? "ON" : "OFF";
        esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 1);
        // printf("Published to %s: %s\n", topic, payload);
      } else if (dimmer_state->type == DP_TYPE_VALUE) {
        // Publish brightness
        snprintf(topic, sizeof(topic), "KIPL/%s/dimmer%02u/brightness/state",
                 mac, devnum);
        char brightness_payload[4];
        snprintf(brightness_payload, sizeof(brightness_payload), "%d",
                 dimmer_state->value);
        esp_mqtt_client_publish(mqtt_client, topic, brightness_payload, 0, 1, 1);
        // printf("Published to %s: %s\n", topic, brightness_payload);
      }
    }
  }
}

// Callback handler for curtain state updates from Tuya protocol
void mqtt_handle_curtain_state_update(
    const tuya_curtain_state_t *curtain_state) {
  // printf("Received curtain state update: curtain_id=%d, type=%d, value=%d\n",
  // curtain_state->curtain_id, curtain_state->type, curtain_state->value);
  uint8_t devnum = curtain_state->curtain_id;
  // printf("Using devnum: %d\n", devnum);
  if (devnum >= 1 && devnum <= 20) { // Assume max 20 curtains
    if (mqtt_connected && mqtt_client) {
      char topic[64];
      char mac[13];
      device_id_init();
      snprintf(mac, sizeof(mac), "%s", device_mac_str);
      snprintf(topic, sizeof(topic), "KIPL/%s/curtain%02u/state", mac, devnum);
      const char *payload;
      if (curtain_state->value == 0)
        payload = "stop";
      else if (curtain_state->value == 1)
        payload = "open";
      else if (curtain_state->value == 2)
        payload = "close";
      else
        payload = "unknown";
      esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 1);
      // printf("Published to %s: %s\n", topic, payload);
    }
  }
}