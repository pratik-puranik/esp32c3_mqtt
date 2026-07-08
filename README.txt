================================================================================
                    PROGRAMMABLE SWITCHES - ESP32C3 FIRMWARE
================================================================================

PROJECT NAME:    Programmable Switches ESP Final v5
TARGET DEVICE:   ESP32-C3
FRAMEWORK:       ESP-IDF v5.5.4 (dependencies may vary according to version)
BUILD SYSTEM:    CMake

================================================================================
PROJECT OVERVIEW
================================================================================

This project implements a smart home IoT controller based on the ESP32-C3 
microcontroller. It acts as a bridge between Home Assistant and the 
STM32 microcontroller that controls physical devices. The firmware provides:

  • Bluetooth Low Energy (BLE) connectivity for uploading new configuration to 
    switch board
  • WiFi provisioning for network configuration
  • MQTT communication with Home Assistant
  • Tuya protocol communication with STM32 co-processor
  • Support for multiple device types: switches, fans, dimmers, and curtains

WiFi AP Access Point:
  SSID:     YOUR_PROVISIONING_AP_SSID
  Password: YOUR_PROVISIONING_AP_PASSWORD
  IP:       192.168.4.1 (provisioning web server)

================================================================================
FIRMWARE INITIALIZATION SEQUENCE
================================================================================

At startup, the firmware performs the following steps:

1. NVS Flash Initialization
   - Initializes Non-Volatile Storage for configuration
   - Erases and reinitializes if corrupted

2. MQTT Devices Initialization
   - Initializes MQTT client
   - Tuya protocol UART configuration
   - Prepares device discovery messaging

3. NimBLE Stack Initialization
   - Initializes BLE controller and host
   - Configures GATT services
   - Starts BLE advertising

4. WiFi Initialization
   - Checks for stored WiFi credentials
   - If credentials exist: Connects as STA (Station mode)
   - If no credentials: Starts AP mode for provisioning
   - Provisioning mode timeout: 3 minutes
   - If still disconnected after timeout: Stops provisioning

================================================================================
WIFI PROVISIONING PROCESS
================================================================================

FIRST-TIME SETUP:

1. Device powers on without saved WiFi credentials

2. Device starts WiFi Access Point:
   SSID:     YOUR_PROVISIONING_AP_SSID
   Password: YOUR_PROVISIONING_AP_PASSWORD
   Mode:     802.11 b/g/n
   Max Clients: 4
   Security: WPA2-PSK

3. Connect to device's WiFi from client device:
   - Search for "YOUR_PROVISIONING_AP_SSID" network
   - Enter password: YOUR_PROVISIONING_AP_PASSWORD

4. Open web browser and navigate to:
   http://192.168.4.1

5. Web Interface (Auto-refreshed, rescans networks every 10 seconds):
   - Shows available WiFi networks in dropdown
   - Enter target WiFi password
   - Click "Connect"

6. Device stores credentials in NVS and restarts

7. Device connects as WiFi Station to saved network

SUBSEQUENT STARTUPS:
  - Device automatically connects to saved WiFi network
  - Provisioning AP is not started

CLEARING CREDENTIALS:
  - Press switch 1 and 2 of switch board of 8 seconds.
    the switch led will flash and the blue LED will 
    start blinking.
  - Repeate the first steps to connect to wifi again.

================================================================================
MQTT COMMUNICATION
================================================================================

MQTT BROKER CONFIGURATION:
  • Client connects as: "programmable-switches"
  • Supports discovery integration with Home Assistant

PUBLISHED TOPICS:
  • homeassistant/light/programmable_switches/*/config
  • homeassistant/light/programmable_switches/*/state
  • homeassistant/fan/programmable_switches/*/config
  • homeassistant/fan/programmable_switches/*/state
  • homeassistant/cover/programmable_switches/*/config
  • homeassistant/cover/programmable_switches/*/state

DEVICE TYPES PUBLISHED:
  • Switches (Light entities in Home Assistant)
  • Fans (Fan entities with speed control)
  • Dimmers (Light entities with brightness)
  • Curtains (Cover entities with position)

HOME ASSISTANT INTEGRATION:
  - Automatic discovery via MQTT Discovery protocol
  - Device states updated via Tuya protocol messages from STM32
  - Commands received and forwarded to STM32

================================================================================
TUYA PROTOCOL INTERFACE
================================================================================

PURPOSE:
  Communication bridge between ESP32-C3 and STM32 microcontroller

PHYSICAL INTERFACE:
  UART Serial Communication (default 9600 bps)

PROTOCOL FEATURES:
  • Binary packet format
  • Checksums for error detection
  • Support for multiple device state types
  • WiFi status reporting
  • Device information exchange

MESSAGE TYPES:
  • WiFi status updates (provisioning, connected, disconnected)
  • Switch state updates (on/off)
  • Fan state updates (speed: 1-4)
  • Dimmer state updates (brightness: 1-10)
  • Curtain state updates (open, close, stop)

STM32 COMMUNICATION HANDLERS:
  • mqtt_handle_switch_state_update()
  • mqtt_handle_fan_state_update()
  • mqtt_handle_dimmer_state_update()
  • mqtt_handle_curtain_state_update()

WiFi Status Codes Sent to STM32:
  • TUYA_WIFI_STATUS_PROVISIONING
  • TUYA_WIFI_STATUS_CONNECTED
  • TUYA_WIFI_STATUS_DISCONNECTED

================================================================================
SOURCE CODE MODULES
================================================================================

main.c
  - Application entry point (app_main)
  - BLE stack initialization and task management
  - Component initialization sequence
  - NVS and memory initialization

wifi_provisioning.c/h
  - WiFi STA and AP mode setup
  - HTTP provisioning server
  - Network scanning
  - SSID/password storage in NVS
  - URL decoding and form parsing

tuya_protocol.c/h
  - Tuya protocol implementation
  - UART communication with STM32
  - Device state serialization/deserialization
  - WiFi status reporting functions

mqtt_devices.c/h
  - MQTT client initialization
  - Home Assistant discovery publishing
  - Device state callback handlers
  - Dynamic discovery configuration

gap.c/h
  - BLE GAP layer configuration
  - Advertising initialization
  - Advertisement data setup

gatt_svc.c/h
  - GATT service definitions
  - Characteristic definitions
  - Service registration

docklight.c/h
  - Debug UART initialization
  - String transmission interface
  - Character-by-character output

common.h
  - Common constants and macros
  - Device naming
  - Shared type definitions

================================================================================
                              END OF README
================================================================================
