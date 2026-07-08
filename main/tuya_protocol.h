#ifndef TUYA_PROTOCOL_H
#define TUYA_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// Tuya Protocol Frame Structure
// [Header(2)] [Version(1)] [Command(1)] [Data Length(2)] [Data(N)] [Checksum(1)]

#define TUYA_FRAME_HEADER_H     0x55
#define TUYA_FRAME_HEADER_L     0xAA
#define TUYA_VERSION            0x00

// Command codes for ESP32 to STM32 communication
#define TUYA_CMD_SWITCH_STATE   0x06  // Switch state update
#define TUYA_CMD_HEARTBEAT      0x00  // Heartbeat/keepalive

// Command codes for STM32 to ESP32 (responses)
#define TUYA_CMD_ACK            0x00  // Acknowledgment (version 0x01)
#define TUYA_CMD_MQTT_PARAMETER_ARRAY  0x01  // Product parameter array (255-byte payload)
#define TUYA_CMD_MQTT_CONFIG    0x02  // MQTT broker address/port/credentials (255-byte payload)
#define TUYA_CMD_WIFI_STATUS    0x03  // WiFi status update
#define TUYA_CMD_WIFI_RESET     0x04  // WiFi reset and provisioning mode
#define TUYA_CMD_SWITCH_STATE_REPORT   0x07  // State report from STM32 (switch pressed)
#define TUYA_CMD_BLE_CTRL       0xFA  // BLE enable/disable control from STM32

// WiFi Status Codes
#define TUYA_WIFI_STATUS_PROVISIONING   0x01
#define TUYA_WIFI_STATUS_DISCONNECTED   0x02
#define TUYA_WIFI_STATUS_CONNECTED      0x03

// Data Point (DP) IDs - matches typical Tuya convention
#define DP_ID_SWITCH_1          0x01
#define DP_ID_SWITCH_2          0x02
#define DP_ID_SWITCH_3          0x03
#define DP_ID_SWITCH_4          0x04
#define DP_ID_SWITCH_5          0x05
#define DP_ID_SWITCH_6          0x06  // Fan switch
#define DP_ID_FAN_SPEED         0x0A  // Fan speed percentage

// Maximum dynamic device limits
#define MAX_SWITCHES            32
#define MAX_BUTTONS             8

// DP Types
#define DP_TYPE_BOOL            0x01
#define DP_TYPE_VALUE           0x02
#define DP_TYPE_STRING          0x03
#define DP_TYPE_ENUM            0x04

// Maximum frame size (supports 0xFF = 255 byte payloads from STM32)
#define TUYA_MAX_FRAME_SIZE     270  // header(2) + version(1) + command(1) + data_len(2) + data(255) + checksum(1) = 262
#define TUYA_MAX_DATA_SIZE      255  // Maximum payload size (0xFF from STM32 frames)

// UART Configuration
#define TUYA_UART_NUM           UART_NUM_0
#define TUYA_UART_TX_PIN        21
#define TUYA_UART_RX_PIN        20
#define TUYA_UART_BAUD_RATE     9600
#define TUYA_UART_BUF_SIZE      1024

// Tuya Frame Structure
typedef struct {
    uint8_t header[2];      // 0x55AA
    uint8_t version;        // 0x00
    uint8_t command;        // Command type
    uint16_t data_len;      // Length of data (big-endian)
    uint8_t data[TUYA_MAX_DATA_SIZE];  // Payload
    uint8_t checksum;       // Sum of all bytes including header through end of data
} tuya_frame_t;

// Data Point structure for switch states (DP ID is two bytes big-endian)
typedef struct {
    uint16_t dp_id;         // Data Point ID (16-bit: high=function, low=device id)
    uint8_t dp_type;        // Data Point Type
    uint16_t dp_len;        // Data length (big-endian)
    uint8_t dp_data[4];     // Data value
} tuya_dp_t;

// Device information structure received from STM32
typedef struct {
    uint8_t num_switches;   // Number of switches (0-16)
    uint8_t num_buttons;    // Number of buttons (0-8)
    uint8_t device_type;    // Device type identifier
    uint8_t version;        // Device firmware version
} tuya_device_info_t;

// Enumerate function types for switches/panels (wire protocol codes)
typedef enum {
    TUYA_FUNC_LAMP = 0x00,
    TUYA_FUNC_OCCUPANCY = 0x03,
    TUYA_FUNC_DND = 0x04,
    TUYA_FUNC_MMR = 0x05,
    TUYA_FUNC_LAUNDRY = 0x06,
    TUYA_FUNC_CURTAIN_OPEN = 0x41,
    TUYA_FUNC_CURTAIN_CLOSE = 0x42,
    TUYA_FUNC_FAN_ONOFF = 0x51,
    TUYA_FUNC_FAN_SPEED = 0x52,
    TUYA_FUNC_DIMMER_ONOFF = 0x61,
    TUYA_FUNC_DIMMER_BRIGHTNESS = 0x62,
    TUYA_FUNC_SCENE = 0x81,
    TUYA_FUNC_UNKNOWN = 0xFF
} tuya_function_t;

// Parsed switch parameter (Node ID = 16-bit big-endian)
typedef uint16_t tuya_node_id_t;

typedef struct {
    tuya_node_id_t dp_id;   // Data point id reported by STM32 (high=function, low=device id)
    tuya_function_t func;   // Function code
    bool is_master;         // True if this entry is a master that controls a group
    char name[32];          // Optional human-readable name
} tuya_switch_param_t;

// Max switches per panel
#define TUYA_MAX_PANEL_SWITCHES 256

// Simple DP array: stores raw 16-bit values (high byte = function, low byte = device id)
extern uint16_t mqtt_parameter_array[TUYA_MAX_PANEL_SWITCHES];
extern size_t mqtt_parameter_count;
// Per-entry device number extracted from STM32 parameter entries
extern uint8_t mqtt_parameter_devnum[TUYA_MAX_PANEL_SWITCHES];

/**
 * @brief Parse collected parameter entries into mqtt_parameter_array
 *
 * This will populate `mqtt_parameter_array` with raw 16-bit DP values.
 */
void tuya_parse_parameter_entries(void);

// Generic parameter entry (stores raw payload lines for product info)
typedef struct {
    uint8_t *data;
    uint16_t len;
} tuya_param_entry_t;

// MQTT configuration received from STM32

// MQTT configuration received from STM32
typedef struct {
    char address[128];      // Broker hostname or IP (no scheme)
    uint16_t port;          // Broker port (e.g. 1883)
    char username[64];      // Optional username
    char password[64];      // Optional password
    bool valid;             // True if config has been received and parsed
} tuya_mqtt_config_t;

// Switch state information structure
typedef struct {
    uint16_t switch_id;     // Switch ID (1-based) - uses 16-bit Node ID
    uint8_t type;           // DP type
    uint8_t value;          // Value
} tuya_switch_state_t;

// Fan state information structure
typedef struct {
    uint16_t fan_id;        // Fan ID (1-based) - uses 16-bit Node ID
    uint8_t type;           // DP type
    uint8_t value;          // Value
} tuya_fan_state_t;

// Dimmer state information structure
typedef struct {
    uint16_t dimmer_id;     // Dimmer ID (1-based) - uses 16-bit Node ID
    uint8_t type;           // DP type
    uint8_t value;          // Value
} tuya_dimmer_state_t;

// Curtain state information structure
typedef struct {
    uint16_t curtain_id;    // Curtain ID (1-based) - uses 16-bit Node ID
    uint8_t type;           // DP type
    uint8_t value;          // Value
} tuya_curtain_state_t;

/**
 * @brief Initialize Tuya UART protocol
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_protocol_init(void);

/**
 * @brief Send switch state to STM32 using dp_id (node ID)
 * 
 * @param dp_id Data Point ID (16-bit node ID: high byte = function, low byte = instance)
 * @param state Switch state (true = ON, false = OFF)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_send_switch_state(uint16_t dp_id, bool state);

/**
 * @brief Send fan speed to STM32 for a specific Data Point ID
 * 
 * @param dp_id Data Point ID (16-bit node ID: high byte = function, low byte = instance)
 * @param state Fan state (0 = OFF, 1 = ON)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_send_fan_state(uint16_t dp_id, uint8_t state);

/**
 * @brief Send fan speed to STM32 for a specific Data Point ID
 * 
 * @param dp_id Data Point ID (16-bit node ID: high byte = function, low byte = instance)
 * @param speed_percent Fan speed percentage (0-100)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_send_fan_speed(uint16_t dp_id, uint8_t speed_percent);

/**
 * @brief Send dimmer state to STM32 using dp_id
 * 
 * @param dp_id Data Point ID (16-bit node ID: high byte = function, low byte = instance)
 * @param state Dimmer state (true = ON, false = OFF)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_send_dimmer_state(uint16_t dp_id, bool state);

/**
 * @brief Send dimmer brightness to STM32 for a specific Data Point ID
 * 
 * @param dp_id Data Point ID (16-bit node ID: high byte = function, low byte = instance)
 * @param brightness Brightness level (0-100)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_send_dimmer_brightness(uint16_t dp_id, uint8_t brightness);

/**
 * @brief Send curtain state to STM32 using dp_id
 * 
 * @param dp_id Data Point ID (16-bit node ID: high byte = function, low byte = instance)
 * @param state Curtain state (0=close, 1=open, 2=stop)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_send_curtain_state(uint16_t dp_id, uint8_t state);

/**
 * @brief Send heartbeat packet to STM32 with counter
 * 
 * @param counter Heartbeat counter (0 before ACK, 1 after ACK)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_send_heartbeat(uint8_t counter);

/**
 * @brief Query state from STM32
 * 
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_query_state(void);

/**
 * @brief Callback function type for receiving switch state updates
 * 
 * @param switch_state Pointer to switch state information
 */
typedef void (*tuya_switch_callback_t)(const tuya_switch_state_t *switch_state);

/**
 * @brief Callback function type for receiving fan state updates
 * 
 * @param fan_state Pointer to fan state information
 */
typedef void (*tuya_fan_callback_t)(const tuya_fan_state_t *fan_state);

/**
 * @brief Callback function type for receiving dimmer state updates
 * 
 * @param dimmer_state Pointer to dimmer state information
 */
typedef void (*tuya_dimmer_callback_t)(const tuya_dimmer_state_t *dimmer_state);

/**
 * @brief Callback function type for receiving curtain state updates
 * 
 * @param curtain_state Pointer to curtain state information
 */
typedef void (*tuya_curtain_callback_t)(const tuya_curtain_state_t *curtain_state);

/**
 * @brief Register callback for switch state updates
 * 
 * @param callback Function to call when switch state is received
 */
void tuya_register_switch_callback(tuya_switch_callback_t callback);

/**
 * @brief Register callback for fan state updates
 * 
 * @param callback Function to call when fan state is received
 */
void tuya_register_fan_callback(tuya_fan_callback_t callback);

/**
 * @brief Register callback for dimmer state updates
 * 
 * @param callback Function to call when dimmer state is received
 */
void tuya_register_dimmer_callback(tuya_dimmer_callback_t callback);

/**
 * @brief Register callback for curtain state updates
 * 
 * @param callback Function to call when curtain state is received
 */
void tuya_register_curtain_callback(tuya_curtain_callback_t callback);

/**
 * @brief Get the current device info received from STM32
 * 
 * @return Pointer to device info structure
 */
const tuya_device_info_t* tuya_get_device_info(void);

/**
 * @brief Query MQTT configuration from STM32
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_query_mqtt_config(void);

/**
 * @brief Send a heartbeat query (no payload) to STM32
 */
esp_err_t tuya_send_heartbeat_query(void);

/**
 * @brief Send WiFi status to STM32
 * 
 * @param status Status code (0x01=Provisioning, 0x02=Disconnected, 0x03=Connected)
 */
esp_err_t tuya_send_wifi_status(uint8_t status);

/**
 * @brief Query product (switch panel) information from STM32
 */
esp_err_t tuya_query_product_info(void);

/**
 * @brief Query MQTT information from STM32 (alternative to tuya_query_mqtt_config)
 */
esp_err_t tuya_query_mqtt_info(void);

/**
 * @brief Start the Tuya heartbeat task
 */
void tuya_start_heartbeat_task(void);

/**
 * @brief Suspend heartbeat task during BLE hex transfer
 */
void tuya_suspend_heartbeat(void);

/**
 * @brief Resume heartbeat task after BLE hex transfer
 */
void tuya_resume_heartbeat(void);

/**
 * @brief Access product parameter entries collected from STM32
 *
 * @param out_count Pointer to receive number of entries
 * @return Pointer to array of entries (owned by tuya module)
 */
const tuya_param_entry_t* tuya_get_parameter_entries(size_t *out_count);

/**
 * @brief Free parameter entries buffer (if needed)
 */
void tuya_free_parameter_entries(void);

/**
 * @brief Callback type for MQTT config arrival
 * @param cfg Pointer to parsed MQTT config
 */
typedef void (*tuya_mqtt_config_callback_t)(const tuya_mqtt_config_t *cfg);

/**
 * @brief Register callback for MQTT configuration received from STM32
 */
void tuya_register_mqtt_config_callback(tuya_mqtt_config_callback_t callback);

/**
 * @brief Get the last-received MQTT configuration
 *
 * @return Pointer to MQTT config (may be invalid until received)
 */
const tuya_mqtt_config_t* tuya_get_mqtt_config(void);

/**
 * @brief Build a Tuya protocol frame
 * 
 * @param frame Pointer to frame structure
 * @param command Command byte
 * @param data Pointer to data payload
 * @param data_len Length of data
 * @return Total frame length
 */
uint16_t tuya_build_frame(tuya_frame_t *frame, uint8_t command, 
                          const uint8_t *data, uint16_t data_len);

/**
 * @brief Calculate checksum for Tuya frame
 * 
 * @param data Pointer to data (from version byte)
 * @param len Length of data
 * @return Checksum byte
 */
uint8_t tuya_calculate_checksum(const uint8_t *data, uint16_t len);

/**
 * @brief Send a complete Tuya frame over UART
 * 
 * @param frame Pointer to frame structure
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t tuya_send_frame(const tuya_frame_t *frame);

/**
 * @brief Start the Tuya receive task
 */
void tuya_start_receive_task(void);

/**
 * @brief Start the Tuya heartbeat task (1s until ACK, then 15s)
 */
void tuya_start_heartbeat_task(void);

/**
 * @brief Check if heartbeat ACK has been received
 * 
 * @return true if STM32 has acknowledged, false otherwise
 */
bool tuya_is_heartbeat_acked(void);

#endif // TUYA_PROTOCOL_H
