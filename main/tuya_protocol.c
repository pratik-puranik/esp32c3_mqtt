#include "tuya_protocol.h"
#include "wifi_provisioning.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_rom_uart.h"
#include "gap.h"

// Device state variables
static tuya_device_info_t device_info = {0};
static tuya_switch_callback_t switch_callback = NULL;
static tuya_fan_callback_t fan_callback = NULL;
static tuya_dimmer_callback_t dimmer_callback = NULL;
static tuya_curtain_callback_t curtain_callback = NULL;
// MQTT config and callback
static tuya_mqtt_config_t mqtt_config = {0};
static tuya_mqtt_config_callback_t mqtt_config_callback = NULL;

// Heartbeat state
static bool heartbeat_ack_received = false;
// Track query phases
static bool product_info_queried = false;
static bool mqtt_info_queried = false;

// Product parameter entries (collected lines)
static tuya_param_entry_t *param_entries = NULL;
static size_t param_entries_count = 0;

// Ring Buffer for UART reception
#define RING_BUF_SIZE 1024
static uint8_t rx_ring_buffer[RING_BUF_SIZE];
static volatile uint32_t rx_head = 0;
static volatile uint32_t rx_tail = 0;

// =============================
// UART Initialization
// =============================
esp_err_t tuya_protocol_init(void) {
  const uart_config_t uart_config = {
      .baud_rate = TUYA_UART_BAUD_RATE,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_DEFAULT,
  };

  // UART is already configured by docklight_init() with same settings
  // (9600 baud, 8N1, no flow control), so we can skip reconfiguration
  ESP_LOGI("TUYA", "UART already configured by docklight_init");

  // UART driver is already installed by docklight_init(), so skip installation
  ESP_LOGI("TUYA", "UART driver already installed by docklight_init");

  return ESP_OK;
}

// =============================
// Frame helpers
// =============================

uint8_t tuya_calculate_checksum(const uint8_t *data, uint16_t len) {
  uint8_t sum = 0;
  for (uint16_t i = 0; i < len; i++) {
    sum = (uint8_t)(sum + data[i]);
  }
  return sum;
}

uint16_t tuya_build_frame(tuya_frame_t *frame, uint8_t command,
                          const uint8_t *data, uint16_t data_len) {
  if (!frame || data_len > TUYA_MAX_DATA_SIZE)
    return 0;

  frame->header[0] = TUYA_FRAME_HEADER_H;
  frame->header[1] = TUYA_FRAME_HEADER_L;
  frame->version = TUYA_VERSION;
  frame->command = command;
  frame->data_len = data_len;

  if (data != NULL && data_len > 0) {
    memcpy(frame->data, data, data_len);
  }

  // Build checksum: mod256 of entire frame (header + version + command +
  // data_len + data)
  uint8_t checksum_buf[2 + 4 + TUYA_MAX_DATA_SIZE];
  uint16_t checksum_idx = 0;
  checksum_buf[checksum_idx++] = frame->header[0];
  checksum_buf[checksum_idx++] = frame->header[1];
  checksum_buf[checksum_idx++] = frame->version;
  checksum_buf[checksum_idx++] = frame->command;
  checksum_buf[checksum_idx++] = (uint8_t)((frame->data_len >> 8) & 0xFF);
  checksum_buf[checksum_idx++] = (uint8_t)(frame->data_len & 0xFF);
  if (data_len > 0)
    memcpy(&checksum_buf[checksum_idx], frame->data, data_len);
  checksum_idx += data_len;

  frame->checksum = tuya_calculate_checksum(checksum_buf, checksum_idx);

  return (uint16_t)(7 + data_len);
}

// =============================
// Frame Sending
// =============================
esp_err_t tuya_send_frame(const tuya_frame_t *frame) {
  //printf("[DEBUG] tuya_send_frame started at %lu ms\n", xTaskGetTickCount() * 1000 / configTICK_RATE_HZ);
  uint8_t tx_buffer[TUYA_MAX_FRAME_SIZE];
  uint16_t idx = 0;

  // Build transmit buffer
  tx_buffer[idx++] = frame->header[0];
  tx_buffer[idx++] = frame->header[1];
  tx_buffer[idx++] = frame->version;
  tx_buffer[idx++] = frame->command;
  tx_buffer[idx++] = (frame->data_len >> 8) & 0xFF; // Big-endian
  tx_buffer[idx++] = frame->data_len & 0xFF;

  for (uint16_t i = 0; i < frame->data_len; i++) {
    tx_buffer[idx++] = frame->data[i];
  }

  tx_buffer[idx++] = frame->checksum;

  // Send over UART
  int written = uart_write_bytes(TUYA_UART_NUM, tx_buffer, idx);
  //printf("[DEBUG] uart_write_bytes completed at %lu ms, written=%d\n", xTaskGetTickCount() * 1000 / configTICK_RATE_HZ, written);
  ESP_LOGI("TUYA", "UART write: %d bytes sent, expected %d", written, idx);
  if (written != idx) {
    // ESP_LOGE("TUYA", "UART write failed!");
    return ESP_FAIL;
  }

  ESP_LOGI("TUYA", "Frame sent successfully");
  return ESP_OK;
}

static void tuya_send_ble_ctrl_ack(uint8_t requested, uint8_t result,
                                   uint8_t applied) {
  tuya_frame_t frame;
  uint8_t payload[3] = {requested, result, applied};
  tuya_build_frame(&frame, TUYA_CMD_BLE_CTRL, payload, sizeof(payload));
  tuya_send_frame(&frame);
}

// =============================
// Build and Send Data Point
// =============================
static esp_err_t tuya_send_dp(uint16_t dp_id, uint8_t dp_type,
                              const uint8_t *dp_data, uint8_t dp_data_len) {
  tuya_frame_t frame;
  uint8_t payload[TUYA_MAX_DATA_SIZE];
  uint16_t payload_idx = 0;

  // Build DP structure:
  // [DP_ID][DP_TYPE][00][DATA_LEN][DP_DATA...]
  payload[payload_idx++] = (uint8_t)(dp_id & 0xFF);  // Low byte of dp_id
  payload[payload_idx++] = dp_type;
  payload[payload_idx++] = 0x00;  // Fixed
  payload[payload_idx++] = dp_data_len;

  for (uint8_t i = 0; i < dp_data_len; i++) {
    payload[payload_idx++] = dp_data[i];
  }

  // Build frame
  tuya_build_frame(&frame, TUYA_CMD_SWITCH_STATE, payload, payload_idx);

  // Send frame
  return tuya_send_frame(&frame);
}

// =============================
// Public API Functions
// =============================
esp_err_t tuya_send_switch_state(uint16_t dp_id, bool state) {
  uint8_t dp_data[1] = {state ? 0x01 : 0x00};

  return tuya_send_dp(dp_id, DP_TYPE_BOOL, dp_data, 1);
}

esp_err_t tuya_send_fan_state(uint16_t dp_id, uint8_t state) {
  uint8_t dp_data[1] = {state};

  return tuya_send_dp(dp_id, DP_TYPE_BOOL, dp_data, 1);
}

esp_err_t tuya_send_fan_speed(uint16_t dp_id, uint8_t speed_percent) {
  if (speed_percent > 100) {
    return ESP_ERR_INVALID_ARG;
  }

  // Send as 4-byte little-endian integer
  uint8_t dp_data[4] = {0x00, 0x00, 0x00, speed_percent};

  return tuya_send_dp(dp_id, DP_TYPE_VALUE, dp_data, 4);
}

esp_err_t tuya_send_dimmer_state(uint16_t dp_id, bool state) {
  uint8_t dp_data[1] = {state ? 0x01 : 0x00};

  return tuya_send_dp(dp_id, DP_TYPE_BOOL, dp_data, 1);
}

esp_err_t tuya_send_dimmer_brightness(uint16_t dp_id, uint8_t brightness) {
  if (brightness > 100) {
    return ESP_ERR_INVALID_ARG;
  }

  // Send as 4-byte little-endian integer
  uint8_t dp_data[4] = {0x00, 0x00, 0x00, brightness};

  return tuya_send_dp(dp_id, DP_TYPE_VALUE, dp_data, 4);
}

esp_err_t tuya_send_curtain_state(uint16_t dp_id, uint8_t state) {
  uint8_t dp_data[1] = {state};

  return tuya_send_dp(dp_id, DP_TYPE_ENUM, dp_data, 1);
}

esp_err_t tuya_send_heartbeat(uint8_t counter) {
  tuya_frame_t frame;
  uint8_t payload[1] = {counter};
  tuya_build_frame(&frame, TUYA_CMD_HEARTBEAT, payload, 1);

  return tuya_send_frame(&frame);
}

esp_err_t tuya_query_mqtt_config(void) {
  tuya_frame_t frame;
  tuya_build_frame(&frame, TUYA_CMD_MQTT_CONFIG, NULL, 0);

  return tuya_send_frame(&frame);
}

esp_err_t tuya_send_heartbeat_query(void) {
  ESP_LOGI("TUYA", "Sending heartbeat query");
  tuya_frame_t frame;
  // send heartbeat query with no data
  tuya_build_frame(&frame, TUYA_CMD_HEARTBEAT, NULL, 0);
  return tuya_send_frame(&frame);
}

esp_err_t tuya_send_wifi_status(uint8_t status) {
  tuya_frame_t frame;
  uint8_t payload[1] = {status};
  tuya_build_frame(&frame, TUYA_CMD_WIFI_STATUS, payload, 1);
  return tuya_send_frame(&frame);
}

esp_err_t tuya_query_product_info(void) {
  tuya_frame_t frame;
  // Query product info: use command 0x01 as request
  tuya_build_frame(&frame, 0x01, NULL, 0);
  return tuya_send_frame(&frame);
}

esp_err_t tuya_query_state(void) {
  tuya_frame_t frame;
  // Send query command 0x08 to request full state update from STM32
  tuya_build_frame(&frame, 0x08, NULL, 0);
  return tuya_send_frame(&frame);
}

esp_err_t tuya_query_mqtt_info(void) {
  tuya_frame_t frame;
  // Query MQTT info: use command 0x02 as request (STM32 answers with pieces)
  tuya_build_frame(&frame, 0x02, NULL, 0);
  return tuya_send_frame(&frame);
}

void tuya_register_mqtt_config_callback(tuya_mqtt_config_callback_t callback) {
  mqtt_config_callback = callback;
}

const tuya_mqtt_config_t *tuya_get_mqtt_config(void) { return &mqtt_config; }

void tuya_register_switch_callback(tuya_switch_callback_t callback) {
  switch_callback = callback;
}

void tuya_register_fan_callback(tuya_fan_callback_t callback) {
  fan_callback = callback;
}

void tuya_register_dimmer_callback(tuya_dimmer_callback_t callback) {
  dimmer_callback = callback;
}

void tuya_register_curtain_callback(tuya_curtain_callback_t callback) {
  curtain_callback = callback;
}

const tuya_device_info_t *tuya_get_device_info(void) { return &device_info; }

// =============================
// Frame Parsing Functions
// =============================

static void append_param_entry(const uint8_t *data, uint16_t len) {
  tuya_param_entry_t *new_entries = realloc(
      param_entries, (param_entries_count + 1) * sizeof(tuya_param_entry_t));
  if (!new_entries) {
    return;
  }
  param_entries = new_entries;
  param_entries[param_entries_count].data = malloc(len);
  if (!param_entries[param_entries_count].data) {
    return;
  }
  memcpy(param_entries[param_entries_count].data, data, len);
  param_entries[param_entries_count].len = len;
  param_entries_count++;
}

// Simple DP array for discovery
uint16_t mqtt_parameter_array[TUYA_MAX_PANEL_SWITCHES] = {0};
size_t mqtt_parameter_count = 0;
// Per-entry device number extracted from STM32 parameter entries
uint8_t mqtt_parameter_devnum[TUYA_MAX_PANEL_SWITCHES] = {0};

void tuya_parse_parameter_entries(void) {
  if (mqtt_parameter_count > 0)
    return;

  mqtt_parameter_count = 0;
  if (param_entries_count == 0)
    return;

  // Each device entry is 4 bytes: [device_number][function_code][dp_low][dp_high]
  for (size_t e = 0; e < param_entries_count && mqtt_parameter_count < TUYA_MAX_PANEL_SWITCHES; e++) {
    const uint8_t *d = param_entries[e].data;
    uint16_t len = param_entries[e].len;

    for (uint16_t i = 0; i + 3 < len && mqtt_parameter_count < TUYA_MAX_PANEL_SWITCHES; i += 4) {
      uint8_t devnum = d[i];
      uint8_t func_code = d[i + 1];
      uint8_t dp_low = d[i + 2];
      uint8_t dp_high = d[i + 3];

      // Terminator/padding: stop if device_number is 0xFF (explicit end) or
      // if the 4 bytes are all zero (padding)
      if (devnum == 0xFF)
        break;
      if (devnum == 0x00 && func_code == 0x00 && dp_low == 0x00 && dp_high == 0x00)
        break;

      // Store parsed entry: function code in high byte, dp_low in low byte.
      // Note: dp_high is currently ignored by consumers; preserve dp_high
      // handling here if needed later.
      mqtt_parameter_array[mqtt_parameter_count] = ((uint16_t)func_code << 8) | dp_low;
      mqtt_parameter_devnum[mqtt_parameter_count] = devnum;
      mqtt_parameter_count++;
    }
  }

  // We've consumed raw parameter entries into mqtt_parameter_array; free the
  // raw buffers to avoid holding memory and to prevent re-parsing later.
  tuya_free_parameter_entries();
}

static void parse_product_info(const uint8_t *data, uint16_t data_len) {
  // If termination (single 0xFF) - mark end
  if (data_len == 1 && data[0] == 0xFF) {
    return;
  }

  // Append raw payload as one parameter entry
  append_param_entry(data, data_len);
}

static void parse_mqtt_info_frame(const uint8_t *data, uint16_t data_len) {
  if (data_len == 0)
    return;

  // Clear previous config before parsing a new frame
  memset(&mqtt_config, 0, sizeof(mqtt_config));

  // Parse quoted strings sequentially:
  // ["address"]["port"]["username"]["password"] Each quoted field is followed
  // by padding (0x00)
  uint16_t i = 0;
  int field_index = 0; // 0=address, 1=port, 2=username, 3=password

  // Scan forward to find the first opening quote (0x22)
  // This handles cases where the payload starts with unexpected bytes (e.g.
  // 0x11)
  while (i < data_len && data[i] != 0x22) {
    i++;
  }

  while (i < data_len && field_index < 4) {
    // Skip null padding (if any, though we usually land on a quote or just past
    // one)
    while (i < data_len && data[i] == 0x00) {
      i++;
    }
    if (i >= data_len)
      break;

    // Expect opening quote (0x22)
    if (data[i] != 0x22) {
      // If we hit something else, maybe more garbage? Try to find next quote?
      // For now, strict: if not quote, abort 
      break;
    }
    i++; // Move past opening quote

    // Find closing quote
    uint16_t start = i;
    while (i < data_len && data[i] != 0x22) {
      i++;
    }
    if (i >= data_len) {
      break; // No closing quote
    }

    uint16_t len = i - start;
    if (len > 127) {
      break; // Field too long
    }

    // Extract field value
    char temp[128];
    if (len > 0) {
      memcpy(temp, &data[start], len);
    }
    temp[len] = '\0';

    // Process based on field index
    if (field_index == 0) { // Address
      strncpy(mqtt_config.address, temp, sizeof(mqtt_config.address) - 1);
      mqtt_config.address[sizeof(mqtt_config.address) - 1] = '\0';
    } else if (field_index == 1) { // Port
      mqtt_config.port = (uint16_t)atoi(temp);
    } else if (field_index == 2) { // Username
      strncpy(mqtt_config.username, temp, sizeof(mqtt_config.username) - 1);
      mqtt_config.username[sizeof(mqtt_config.username) - 1] = '\0';
    } else if (field_index == 3) { // Password
      strncpy(mqtt_config.password, temp, sizeof(mqtt_config.password) - 1);
      mqtt_config.password[sizeof(mqtt_config.password) - 1] = '\0';
    }

    field_index++;
    i++; // Move past closing quote
  }

  // Mark config valid if we have at least address and port; always call
  // callback
  if (mqtt_config.address[0] != '\0' && mqtt_config.port != 0) {
    mqtt_config.valid = true;
  } else {
    mqtt_config.valid = false;
  }

  // Always call callback so provisioning/wifi init is triggered on MQTT info
  // arrival
  if (mqtt_config_callback)
    mqtt_config_callback(&mqtt_config);
}

static void parse_state_report(const uint8_t *data, uint16_t data_len) {
  if (data_len < 5) {
    return;
  }

  // State report format:
  // [DP_ID][DP_TYPE][00][DATA_LEN][DATA...]
  // Can contain multiple DPs in one report

  uint16_t offset = 0;
  while (offset + 4 <= data_len) {
    uint8_t dp_id_byte = data[offset];
    uint8_t dp_type = data[offset + 1];
    uint8_t zero = data[offset + 2];
    uint8_t data_len_field = data[offset + 3];

    offset += 4;

    if (zero != 0x00 || offset + data_len_field > data_len) {
      break;
    }

    uint8_t value = 0;
    if (data_len_field == 1) {
      value = data[offset];
    } else if (data_len_field == 4) {
      value = data[offset + 3];  // Last byte for little-endian uint32
    }

    offset += data_len_field;

    // Lookup the device from parameter array
    extern uint16_t mqtt_parameter_array[TUYA_MAX_PANEL_SWITCHES];
    extern size_t mqtt_parameter_count;
    uint8_t devnum = 0;
    uint8_t func_code = 0;
    bool found = false;
    for (size_t i = 0; i < mqtt_parameter_count; i++) {
      if ((mqtt_parameter_array[i] & 0xFF) == dp_id_byte) {
        func_code = (mqtt_parameter_array[i] >> 8) & 0xFF;
        devnum = mqtt_parameter_devnum[i];
        found = true;
        break;
      }
    }

    if (!found) {
      //printf("Unknown dp_id: %d\n", dp_id_byte);
      continue;
    }

    // Route based on func_code
    if (func_code == TUYA_FUNC_LAMP) {  // Switch
      tuya_switch_state_t switch_state = {
          .switch_id = devnum,
          .type = dp_type,
          .value = value
      };
      if (switch_callback != NULL) {
        switch_callback(&switch_state);
      }
    } else if (func_code == TUYA_FUNC_DIMMER_ONOFF || func_code == TUYA_FUNC_DIMMER_BRIGHTNESS) {  // Dimmer
      tuya_dimmer_state_t dimmer_state = {
          .dimmer_id = devnum,
          .type = dp_type,
          .value = value
      };
      if (dimmer_callback != NULL) {
        dimmer_callback(&dimmer_state);
      }
    } else if (func_code == TUYA_FUNC_FAN_ONOFF || func_code == TUYA_FUNC_FAN_SPEED) {  // Fan
      tuya_fan_state_t fan_state = {
          .fan_id = devnum,
          .type = dp_type,
          .value = value
      };
      if (fan_callback != NULL) {
        fan_callback(&fan_state);
      }
    } else if (func_code == TUYA_FUNC_CURTAIN_OPEN || func_code == TUYA_FUNC_CURTAIN_CLOSE) {  // Curtain
      tuya_curtain_state_t curtain_state = {
          .curtain_id = devnum,
          .type = dp_type,
          .value = value
      };
      if (curtain_callback != NULL) {
        curtain_callback(&curtain_state);
      }
    }
  }
}

// =============================
// Receive Task
// =============================
// =============================
// Process Task (consumes ring buffer)
// =============================
void tuya_process_task(void *pvParameters) {
  while (1) {
    // We need at least 7 bytes for a minimal frame (Header 2 + Ver 1 + Cmd 1 +
    // Len 2 + Checksum 1)
    uint32_t available = rx_head - rx_tail;
    if (available == 0) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    // 1. Look for Header 0x55
    if (rx_ring_buffer[rx_tail & (RING_BUF_SIZE - 1)] != TUYA_FRAME_HEADER_H) {
      rx_tail++;
      continue;
    }

    // 2. Check next byte 0xAA
    if (rx_head - rx_tail < 2) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    if (rx_ring_buffer[(rx_tail + 1) & (RING_BUF_SIZE - 1)] !=
        TUYA_FRAME_HEADER_L) {
      rx_tail++; // Consume 0x55 and try again
      continue;
    }

    // 3. We have 0x55 0xAA. Need 6 bytes for header (55 AA Ver Cmd LenH LenL)
    if (rx_head - rx_tail < 6) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    uint8_t version = rx_ring_buffer[(rx_tail + 2) & (RING_BUF_SIZE - 1)];
    uint8_t command = rx_ring_buffer[(rx_tail + 3) & (RING_BUF_SIZE - 1)];
    uint16_t data_len =
        (rx_ring_buffer[(rx_tail + 4) & (RING_BUF_SIZE - 1)] << 8) |
        rx_ring_buffer[(rx_tail + 5) & (RING_BUF_SIZE - 1)];

    // Accept STM32->ESP frames with version 0x00 or 0x01.
    if (version != 0x01) {
      // Skip the leading 0x55 to resynchronize the ring buffer.
      rx_tail++;
      continue;
    }

    // 4. Validate length
    if (data_len > TUYA_MAX_DATA_SIZE) {
      // Invalid length, skip header
      rx_tail++;
      continue;
    }

    // 5. Check if full frame is available
    // Total frame size = 6 (header) + data_len + 1 (checksum)
    uint32_t frame_len = 7 + data_len;

    if (rx_head - rx_tail < frame_len) {
      // Wait for rest of frame
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    // 6. Extract full frame to linear buffer for processing/checksum
    uint8_t frame_buf[300];
    if (frame_len > sizeof(frame_buf)) {
      // Should not happen due to TUYA_MAX_DATA_SIZE check, but safety first
      rx_tail++;
      continue;
    }

    for (uint32_t i = 0; i < frame_len; i++) {
      frame_buf[i] = rx_ring_buffer[(rx_tail + i) & (RING_BUF_SIZE - 1)];
    }

    // 7. Verify checksum
    uint8_t calc_checksum = tuya_calculate_checksum(frame_buf, frame_len - 1);
    uint8_t recv_checksum = frame_buf[frame_len - 1];

    if (calc_checksum == recv_checksum) {
      // Valid frame! Process it.
     // printf("[DEBUG] Valid frame processed, command=0x%02X at %lu ms\n", 
            // command, xTaskGetTickCount() * 1000 / configTICK_RATE_HZ);
      switch (command) {
      case TUYA_CMD_ACK:
        if (data_len == 1) {
          if (!heartbeat_ack_received) {
            heartbeat_ack_received = true;
            ESP_LOGI("TUYA", "Heartbeat ACK received!");
           // printf("Heartbeat ACK received\n");
          }
        }
        break;

      case TUYA_CMD_MQTT_PARAMETER_ARRAY:
        if (data_len > 0) {
          parse_product_info(&frame_buf[6], data_len);
          //printf("Product info received\n");
        }
        break;

      case TUYA_CMD_SWITCH_STATE_REPORT:
        parse_state_report(&frame_buf[6], data_len);
        break;

      case TUYA_CMD_WIFI_RESET:
        // Clear credentials and reboot to provisioning mode
        clear_wifi_credentials();
        esp_restart();
        break;

      case TUYA_CMD_MQTT_CONFIG:
        parse_mqtt_info_frame(&frame_buf[6], data_len);
       // printf("MQTT config received\n");
        break;

      case TUYA_CMD_BLE_CTRL:
        if (data_len == 1) {
          uint8_t requested = frame_buf[6] ? 1 : 0;
          gap_set_ble_enabled(requested == 1);
          tuya_send_ble_ctrl_ack(requested, 1, gap_is_ble_enabled() ? 1 : 0);
        } else {
          tuya_send_ble_ctrl_ack(0xFF, 0, gap_is_ble_enabled() ? 1 : 0);
        }
        break;

      default:
        //printf("Unknown command: 0x%02X\n", command);
        break;
      }
      // Consume frame
      rx_tail += frame_len;
    } else {
      // Invalid checksum. Consume 0x55 and search again
      rx_tail++;
    }
  }
}

// =============================
// Receive Task (fills ring buffer)
// =============================
void tuya_receive_task(void *pvParameters) {
  uint8_t buf[128];
  while (1) {
    int len =
        uart_read_bytes(TUYA_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(20));
    if (len > 0) {
      for (int i = 0; i < len; i++) {
        rx_ring_buffer[rx_head & (RING_BUF_SIZE - 1)] = buf[i];
        rx_head++;
      }
    }
  }
}

void tuya_start_receive_task(void) {
  xTaskCreate(tuya_receive_task, "tuya_receive", 2048, NULL, 5, NULL);
  xTaskCreate(tuya_process_task, "tuya_process", 4096, NULL, 5, NULL);
}

bool tuya_is_heartbeat_acked(void) { return heartbeat_ack_received; }

// =============================
// Heartbeat Task
// Heartbeat Task Handle for suspend/resume during BLE transfer
static TaskHandle_t heartbeat_task_handle = NULL;

// =============================
void tuya_heartbeat_task(void *pvParameters) {
  (void)pvParameters;

  ESP_LOGI("TUYA", "Heartbeat task started");

  // Phase 1: Send heartbeat query every 1 second until ACK received
  while (!heartbeat_ack_received) {
    ESP_LOGI("TUYA", "Sending heartbeat (waiting for ACK)");
    tuya_send_heartbeat_query(); // send empty query frame
    vTaskDelay(pdMS_TO_TICKS(1000));
  }

  // ACK has been received, delay before phase 2
  vTaskDelay(pdMS_TO_TICKS(1000));

  // Phase 2: Query product info (only once, after ACK)
  if (!product_info_queried) {
    tuya_query_product_info();
    product_info_queried = true;
    vTaskDelay(pdMS_TO_TICKS(1500));
  }

  // Phase 3: Query MQTT config (only once, after product info)
  if (!mqtt_info_queried) {
    tuya_query_mqtt_info();
    mqtt_info_queried = true;
    vTaskDelay(pdMS_TO_TICKS(1500));
  }

  // Phase 4: Send heartbeat every 15 seconds after all queries are done
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(15000));
    tuya_send_heartbeat_query(); // periodic empty query frame
  }
}

void tuya_start_heartbeat_task(void) {
  xTaskCreate(tuya_heartbeat_task, "tuya_heartbeat", 4096, NULL, 4, &heartbeat_task_handle);
}

// Suspend heartbeat task during BLE hex transfer to prevent UART conflicts
void tuya_suspend_heartbeat(void) {
  if (heartbeat_task_handle != NULL) {
    vTaskSuspend(heartbeat_task_handle);
    // ESP_LOGI(TAG, "Tuya heartbeat suspended for BLE hex transfer");
  }
}

// Resume heartbeat task after BLE hex transfer completes
void tuya_resume_heartbeat(void) {
  if (heartbeat_task_handle != NULL) {
    vTaskResume(heartbeat_task_handle);
    // ESP_LOGI(TAG, "Tuya heartbeat resumed after BLE hex transfer");
  }
}

const tuya_param_entry_t *tuya_get_parameter_entries(size_t *out_count) {
  if (out_count)
    *out_count = param_entries_count;
  return param_entries;
}

void tuya_free_parameter_entries(void) {
  for (size_t i = 0; i < param_entries_count; i++) {
    free(param_entries[i].data);
  }
  free(param_entries);
  param_entries = NULL;
  param_entries_count = 0;
}
