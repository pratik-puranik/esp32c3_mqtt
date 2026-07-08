/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
/* Includes */
#include "docklight.h"
#include "common.h"
#include "driver/uart.h"
#include "esp_log.h"
#include <string.h>
#include "tuya_protocol.h"

#define TAG "docklight"

/* Public functions */
void docklight_init(void) {
    /* Configure UART parameters */
    const uart_config_t uart_config = {
        .baud_rate = DOCKLIGHT_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };

    /* Install UART driver */
    uart_driver_install(DOCKLIGHT_UART_PORT, DOCKLIGHT_UART_BUF_SIZE,
                        DOCKLIGHT_UART_BUF_SIZE, 0, NULL, 0);

    /* Configure UART parameters */
    uart_param_config(DOCKLIGHT_UART_PORT, &uart_config);

    /* Set UART pins */
    uart_set_pin(DOCKLIGHT_UART_PORT, DOCKLIGHT_UART_TXD_PIN,
                 DOCKLIGHT_UART_RXD_PIN, UART_PIN_NO_CHANGE,
                 UART_PIN_NO_CHANGE);

    ESP_LOGI(TAG, "DockLight UART initialized on port %d, baud rate: %d",
             DOCKLIGHT_UART_PORT, DOCKLIGHT_UART_BAUD_RATE);
}

void docklight_send_data(uint8_t *data, uint16_t len) {
    if (data == NULL || len == 0) {
        ESP_LOGW(TAG, "Invalid data for DockLight");
        return;
    }

    /* Write data to UART ring buffer */
    int bytes_sent = uart_write_bytes(DOCKLIGHT_UART_PORT, (const char *)data, len);
    if (bytes_sent != len) {
        ESP_LOGW(TAG, "DockLight UART: sent %d/%d bytes", bytes_sent, len);
    }
}

void docklight_send_string(const char *str) {
    if (str == NULL) {
        return;
    }
    docklight_send_data((uint8_t *)str, strlen(str));
}
