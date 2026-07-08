#ifndef WIFI_PROVISIONING_H
#define WIFI_PROVISIONING_H

#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Initializes Wi-Fi: starts provisioning AP if credentials not found, or connects to saved Wi-Fi
void wifi_init(void);

// Clears stored Wi-Fi credentials from NVS
void clear_wifi_credentials(void);

// Returns true if credentials exist in NVS
bool wifi_credentials_exist(void);

// Internal: used by main to start in STA or provisioning mode
void wifi_init_sta(void);
void wifi_init_provisioning(void);

#ifdef __cplusplus
}
#endif

#endif // WIFI_PROVISIONING_H