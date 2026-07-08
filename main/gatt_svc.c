/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
/* Includes */
#include "gatt_svc.h" // Include the corresponding header file
#include "common.h"  // Include the common header file for logging etc.
#include "docklight.h" // Include docklight module header file if needed 
#include "tuya_protocol.h" // Include Tuya protocol for heartbeat control
#include "os/os_mbuf.h" // Include os_mbuf for mbuf operations 
#include "freertos/queue.h"  // Include FreeRTOS queue for ACK queue handling 
#include "esp_log.h"
#include "driver/uart.h" // Include UART driver for STM communication
#include <string.h>

#define TAG "gatt_svc"

// Set log level for this component to INFO
static void __attribute__((constructor)) set_log_level(void) {
    esp_log_level_set(TAG, ESP_LOG_INFO);
}

/* Private function declarations */
static int hex_file_rx_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                                  struct ble_gatt_access_ctxt *ctxt, void *arg);
static int hex_file_tx_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                                  struct ble_gatt_access_ctxt *ctxt, void *arg);

/* Private variables */
/* Hex File Transfer service (matches Flutter BLE manager) */
static const ble_uuid128_t hex_file_svc_uuid =
    BLE_UUID128_INIT(0xab, 0x90, 0x78, 0x56, 0x34, 0x12, 0x34, 0x12, 0x34, 0x12,
                     0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

/* RX characteristic (write from Flutter) */
static uint16_t hex_file_rx_chr_val_handle;
static const ble_uuid128_t hex_file_rx_chr_uuid =
    BLE_UUID128_INIT(0xac, 0x90, 0x78, 0x56, 0x34, 0x12, 0x34, 0x12, 0x34, 0x12,
                     0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

/* TX characteristic (notify to Flutter with ACK) */
static uint16_t hex_file_tx_chr_val_handle;
static const ble_uuid128_t hex_file_tx_chr_uuid =
    BLE_UUID128_INIT(0xad, 0x90, 0x78, 0x56, 0x34, 0x12, 0x34, 0x12, 0x34, 0x12,
                     0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

static uint16_t hex_file_tx_chr_conn_handle = 0;  // Connection handle for TX characteristic notifications 
static bool hex_file_tx_chr_conn_handle_inited = false; // Flag to indicate if conn handle is initialized 
static bool hex_file_tx_notif_status = false; // Notification status for TX characteristic
bool ble_hex_transfer_active = false; // Flag to track if BLE hex transfer is in progress

/* ACK queue item */
struct ack_item { // Structure to hold ACK notification details 
    uint16_t conn_handle; // Connection handle 
    uint16_t att_handle;  // Attribute handle
    char message[10];     // Message to send ("OK\n" or "ERR\n")
};

static QueueHandle_t ack_queue = NULL; // FreeRTOS queue for ACK notifications 
static QueueHandle_t packet_queue = NULL; // Queue for processing HEX packets

/* Packet queue item */
struct packet_item {
    char hex_line[100];
    uint16_t conn_handle;
    uint16_t att_handle;
};

/* Buffer for reassembling BLE HEX data */
#define BLE_BUFFER_SIZE 512
static char bleBuffer[BLE_BUFFER_SIZE];
static int bleIndex = 0;
static bool packetReady = false;
static char hexLine[100];   // One HEX record

static void ack_task(void *arg) { // Task to process and send ACK notifications 
    struct ack_item item; // Item to hold ACK notification details 
    while (1) {
        if (xQueueReceive(ack_queue, &item, portMAX_DELAY) == pdTRUE) { // Wait for an item from the queue 
            const int max_retries = 3;
            int attempt = 0;
            bool sent = false;

            while (attempt <= max_retries && !sent) {
                struct os_mbuf *txom = ble_hs_mbuf_from_flat((uint8_t *)item.message, strlen(item.message)); // Create mbuf from message
                if (txom) { // Check if mbuf allocation was successful 
                    int rc = ble_gatts_notify_custom(item.conn_handle, // Send notification 
                                                    item.att_handle,
                                                    txom);
                    if (rc == 0) { // Check if notification was sent successfully
                        ESP_LOGI(TAG, "Notification sent: %s to conn_handle=%d", item.message, item.conn_handle);
                        sent = true;
                    } else { // Log warning if notification failed
                        ESP_LOGW(TAG, "Notification failed rc=%d (attempt %d/%d)", rc, attempt + 1, max_retries + 1);
                    }
                } else { // Log warning if mbuf allocation failed
                    ESP_LOGW(TAG, "ack_task: failed to alloc mbuf (attempt %d/%d)", attempt + 1, max_retries + 1);
                }

                if (!sent) {
                    if (attempt >= max_retries) {
                        ESP_LOGW(TAG, "Giving up on ACK notify after %d attempts", max_retries + 1);
                        break;
                    }
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
                attempt++;
            }
        }
    }
}

static void packet_task(void *arg) { // Task to process HEX packets
    struct packet_item item;
    while (1) {
        if (xQueueReceive(packet_queue, &item, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG, "Processing hex packet: %s", item.hex_line);
            
            // Send to STM over UART
            uart_write_bytes(DOCKLIGHT_UART_PORT, item.hex_line, strlen(item.hex_line));
            uart_write_bytes(DOCKLIGHT_UART_PORT, "\n", 1);

            // NOTE: Temporarily skip waiting for STM ACK so the BLE sender
            // can continue sending lines during diagnostics. This assumes the
            // STM accepts the forwarded line. If this proves the ACK was the
            // blocker, we'll implement a robust timeout/retry later.
            struct ack_item ack_item = {
                .conn_handle = item.conn_handle,
                .att_handle = item.att_handle
            };
            strcpy(ack_item.message, "OK\n");
            ESP_LOGI(TAG, "Assuming STM accepted packet (ACK check skipped)");

            if (xQueueSend(ack_queue, &ack_item, pdMS_TO_TICKS(10)) != pdTRUE) {
                ESP_LOGW(TAG, "Failed to queue notification");
            }
        }
    }
}

/*Initialize ACK queue and task 
 This function creates a FreeRTOS queue for ACK notifications and starts the ACK task
 It ensures that the queue is created only once and logs a warning if the queue creation fails
 This function should be called during GATT service initialization
 It does not return any value
 It uses FreeRTOS APIs for queue and task management */ 
 
void gatt_ack_init(void) { // Initialize ACK queue and task
    if (ack_queue == NULL) {
        ack_queue = xQueueCreate(16, sizeof(struct ack_item));
    }
    if (ack_queue != NULL) {
        xTaskCreate(ack_task, "ACK Task", 2*1024, NULL, 5, NULL);
    } else {
        ESP_LOGW(TAG, "gatt_ack_init: failed to create ack_queue");
    }
    
    if (packet_queue == NULL) {
        packet_queue = xQueueCreate(16, sizeof(struct packet_item));
    }
    if (packet_queue != NULL) {
        xTaskCreate(packet_task, "Packet Task", 2*1024, NULL, 5, NULL);
    } else {
        ESP_LOGW(TAG, "gatt_ack_init: failed to create packet_queue");
    }
}

/* GATT services table */
static const struct ble_gatt_svc_def gatt_svr_svcs[] = { // Define GATT services  
   
    /* Hex File Transfer service */
    {.type = BLE_GATT_SVC_TYPE_PRIMARY,  
     .uuid = &hex_file_svc_uuid.u, // Service UUID 
     .characteristics =
         (struct ble_gatt_chr_def[]){
             /* RX characteristic (write from Flutter) */
             {.uuid = &hex_file_rx_chr_uuid.u, // Characteristic UUID 
              .access_cb = hex_file_rx_chr_access, // Access callback function 
              .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP, // Characteristic properties 
              .val_handle = &hex_file_rx_chr_val_handle}, // Value handle pointer 
             /* TX characteristic (notify ACK to Flutter) */
             {.uuid = &hex_file_tx_chr_uuid.u,  
              .access_cb = hex_file_tx_chr_access,
              .flags = BLE_GATT_CHR_F_NOTIFY,
              .val_handle = &hex_file_tx_chr_val_handle},
             {0, /* No more characteristics in this service. */
             }}},

    {
        0, /* No more services. */
    },
};

/* Private functions */
// RX characteristic access callback 
static int hex_file_rx_chr_access(uint16_t conn_handle, uint16_t attr_handle, // Function to handle access to RX characteristic 
                                  struct ble_gatt_access_ctxt *ctxt, void *arg) { // Access context and argument
    /* Handle access events */
    /* Note: RX characteristic is write only */
    switch (ctxt->op) { // Switch based on access operation type

    /* Write characteristic event */
    case BLE_GATT_ACCESS_OP_WRITE_CHR:
        /* Verify connection handle */
        if (conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ESP_LOGI(TAG, "hex file RX write; conn_handle=%d attr_handle=%d data_len=%d",
                     conn_handle, attr_handle, ctxt->om->om_len);
        } else {
            ESP_LOGI(TAG,
                     "hex file RX write by nimble stack; attr_handle=%d data_len=%d",
                     attr_handle, ctxt->om->om_len);
        }

        /* Verify attribute handle */
        if (attr_handle == hex_file_rx_chr_val_handle) {
            /* Verify data length */
            if (ctxt->om->om_len > 0) {
                /* Copy mbuf data safely into a local buffer */
                uint16_t len = ctxt->om->om_len;
                if (len > 1024) {
                    ESP_LOGW(TAG, "incoming chunk too large: %d, truncating to 1024", len);
                    len = 1024;
                }
                uint8_t tmpbuf[1024];
                int copied = os_mbuf_copydata(ctxt->om, 0, len, tmpbuf);
                if (copied != 0) {
                    ESP_LOGW(TAG, "os_mbuf_copydata failed: %d", copied);
                    return BLE_ATT_ERR_UNLIKELY;
                }

                ESP_LOGI(TAG, "BLE received data: %.*s", len, tmpbuf);

                /* Process BLE data for HEX records */
                for (int i = 0; i < len; i++) {
                    char c = (char)tmpbuf[i];

                    if (c == '<') {            // Start marker
                        bleIndex = 0;
                    }
                    else if (c == '>') {       // End marker
                        bleBuffer[bleIndex] = '\0';
                        strcpy(hexLine, bleBuffer);
                        packetReady = true;
                        
                        // Queue the packet for processing
                        if (packetReady && hex_file_tx_notif_status && hex_file_tx_chr_conn_handle_inited) {
                            packetReady = false;
                            
                            ESP_LOGI(TAG, "Queuing hex packet: %s", hexLine);
                            
                            struct packet_item item = {
                                .conn_handle = hex_file_tx_chr_conn_handle,
                                .att_handle = hex_file_tx_chr_val_handle
                            };
                            strcpy(item.hex_line, hexLine);
                            
                            if (xQueueSend(packet_queue, &item, pdMS_TO_TICKS(10)) != pdTRUE) {
                                ESP_LOGW(TAG, "Failed to queue packet");
                            }
                        }
                    }
                    else {
                        if (bleIndex < BLE_BUFFER_SIZE - 1)
                            bleBuffer[bleIndex++] = c;
                    }
                }
                
                return 0; // Successful write operation
            }
        }
        goto error; // Fall through to error handling if conditions are not met

    /* Unknown event */
    default:
        goto error; // Fall through to error handling for unknown operations
    }

error:
    ESP_LOGE(TAG,
             "unexpected access operation to hex file RX characteristic, opcode: %d",
             ctxt->op);
    return BLE_ATT_ERR_UNLIKELY;
}

static int hex_file_tx_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                                  struct ble_gatt_access_ctxt *ctxt, void *arg) {
    /* Handle access events */
    /* Note: TX characteristic is read/notify only */
    switch (ctxt->op) {

    /* Read characteristic event */
    case BLE_GATT_ACCESS_OP_READ_CHR:
        ESP_LOGI(TAG, "hex file TX read; conn_handle=%d attr_handle=%d",
                 conn_handle, attr_handle);
        /* Return empty response for read */
        return 0;

    /* Unknown event */
    default:
        goto error;
    }

error:
    ESP_LOGE(TAG,
             "unexpected access operation to hex file TX characteristic, opcode: %d",
             ctxt->op);
    return BLE_ATT_ERR_UNLIKELY;
}

/* Public functions */
/*
 *  Handle GATT attribute register events
 *      - Service register event
 *      - Characteristic register event
 *      - Descriptor register event
 */
void gatt_svr_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg) {
    /* Local variables */
    char buf[BLE_UUID_STR_LEN];

    /* Handle GATT attributes register events */
    switch (ctxt->op) {

    /* Service register event */
    case BLE_GATT_REGISTER_OP_SVC:
        ESP_LOGD(TAG, "registered service %s with handle=%d",
                 ble_uuid_to_str(ctxt->svc.svc_def->uuid, buf),
                 ctxt->svc.handle);
        break;

    /* Characteristic register event */
    case BLE_GATT_REGISTER_OP_CHR:
        ESP_LOGD(TAG,
                 "registering characteristic %s with "
                 "def_handle=%d val_handle=%d",
                 ble_uuid_to_str(ctxt->chr.chr_def->uuid, buf),
                 ctxt->chr.def_handle, ctxt->chr.val_handle);
        break;

    /* Descriptor register event */
    case BLE_GATT_REGISTER_OP_DSC:
        ESP_LOGD(TAG, "registering descriptor %s with handle=%d",
                 ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, buf),
                 ctxt->dsc.handle);
        break;

    /* Unknown event */
    default:
        assert(0);
        break;
    }
}

/*
 *  GATT server subscribe event callback
 *    - Handle subscription to characteristics
 *   - Specifically track subscription to hex file TX characteristic
 *     - Update connection handle and notification status
 *    - Log subscription events
 *      - conn_handle: Connection handle of the subscribing client
 */

void gatt_svr_subscribe_cb(struct ble_gap_event *event) {
    /* Check connection handle */
    if (event->subscribe.conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGI(TAG, "subscribe event; conn_handle=%d attr_handle=%d",
                 event->subscribe.conn_handle, event->subscribe.attr_handle);
    } else {
        ESP_LOGI(TAG, "subscribe by nimble stack; attr_handle=%d",
                 event->subscribe.attr_handle);
    }

    /* Check for hex file TX characteristic subscription */
    if (event->subscribe.attr_handle == hex_file_tx_chr_val_handle) {
        ESP_LOGI(TAG, "hex file TX subscription; conn_handle=%d attr_handle=%d",
                 event->subscribe.conn_handle, event->subscribe.attr_handle);
        hex_file_tx_chr_conn_handle = event->subscribe.conn_handle;
        hex_file_tx_chr_conn_handle_inited = true;
        hex_file_tx_notif_status = event->subscribe.cur_notify;
        ESP_LOGI(TAG, "hex file TX notifications %s", 
                 hex_file_tx_notif_status ? "enabled" : "disabled");
    }
}

/*
 *  GATT server initialization
 *      1. Initialize GATT service
 *      2. Update NimBLE host GATT services counter
 *      3. Add GATT services to server
 */
int gatt_svc_init(void) {
    /* Local variables */
    int rc;

    /* 1. GATT service initialization */
    ble_svc_gatt_init();

    /* 2. Update GATT services counter */
    rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0) {
        return rc;
    }

    /* 3. Add GATT services */
    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    if (rc != 0) {
        return rc;
    }

    return 0;
}
