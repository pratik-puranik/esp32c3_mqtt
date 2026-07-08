#ifndef MQTT_DEVICES_H
#define MQTT_DEVICES_H

#include "mqtt_client.h"
#include "tuya_protocol.h"

// Initialize the MQTT client and Home Assistant discovery publishing
void mqtt_devices_init(void);

// Function to publish fan speed updates
void mqtt_publish_fan_speed(void);

// Function to publish Home Assistant discovery configuration
void mqtt_publish_discovery_configs(void);

// (No GPIO switch polling task — STM32 sends state over Tuya UART)

// Callback handler for switch state updates from Tuya protocol
void mqtt_handle_switch_state_update(const tuya_switch_state_t *switch_state);

// Callback handler for fan state updates from Tuya protocol
void mqtt_handle_fan_state_update(const tuya_fan_state_t *fan_state);

// Callback handler for dimmer state updates from Tuya protocol
void mqtt_handle_dimmer_state_update(const tuya_dimmer_state_t *dimmer_state);

// Callback handler for curtain state updates from Tuya protocol
void mqtt_handle_curtain_state_update(const tuya_curtain_state_t *curtain_state);

// Function to update discovery configs based on received device info
void mqtt_update_discovery_from_device_info(void);

// Optional: Expose fan speed variable (for use elsewhere)
extern int fanSpeed;

// Get number of switches from device info
extern uint8_t num_switches;
extern uint8_t num_buttons;

#endif // MQTT_DEVICES_H