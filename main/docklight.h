/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
#ifndef DOCKLIGHT_H
#define DOCKLIGHT_H

/* Includes */
#include <stdint.h>
#include <stddef.h>

/* Defines */
#define DOCKLIGHT_UART_PORT UART_NUM_0
#define DOCKLIGHT_UART_TXD_PIN 21
#define DOCKLIGHT_UART_RXD_PIN 20
#define DOCKLIGHT_UART_BAUD_RATE 9600
#define DOCKLIGHT_UART_BUF_SIZE (1024 * 2)

/* Public function declarations */
void docklight_init(void);
void docklight_send_data(uint8_t *data, uint16_t len);
void docklight_send_string(const char *str);

#endif // DOCKLIGHT_H
