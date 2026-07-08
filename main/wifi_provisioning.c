#include "wifi_provisioning.h"
#include "tuya_protocol.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#define PROVISIONING_AP_SSID "YOUR_AP_SSID"
#define PROVISIONING_AP_PASS "YOUR_AP_PASSWORD"
#define NVS_NAMESPACE "wifi_config"

// to open provisioning web server: after connecting to the provisioning AP: on
// browser open http://192.168.4.1

static bool provisioned = false;
static bool wifi_connected = false;
static httpd_handle_t server = NULL;

// ---------- NVS Functions ----------
bool wifi_credentials_exist(void) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
  if (err != ESP_OK)
    return false;

  size_t required_size;
  err = nvs_get_str(nvs_handle, "ssid", NULL, &required_size);
  nvs_close(nvs_handle);

  //printf("TRACE: wifi_credentials_exist: %s\n", (err == ESP_OK) ? "YES" : "NO");
  return (err == ESP_OK);
}

static esp_err_t save_wifi_credentials(const char *ssid, const char *password) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK)
    return err;

  err = nvs_set_str(nvs_handle, "ssid", ssid);
  if (err == ESP_OK)
    err = nvs_set_str(nvs_handle, "password", password);

  if (err == ESP_OK)
    err = nvs_commit(nvs_handle);

  nvs_close(nvs_handle);
  return err;
}

static esp_err_t load_wifi_credentials(char *ssid, char *password) {
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
  if (err != ESP_OK)
    return err;

  size_t ssid_len = 32, pass_len = 64;
  err = nvs_get_str(nvs_handle, "ssid", ssid, &ssid_len);
  if (err == ESP_OK)
    err = nvs_get_str(nvs_handle, "password", password, &pass_len);

  nvs_close(nvs_handle);
  return err;
}

void clear_wifi_credentials(void) {
  nvs_handle_t nvs_handle;
  if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle) == ESP_OK) {
    nvs_erase_all(nvs_handle);
    nvs_commit(nvs_handle);
    nvs_close(nvs_handle);
  }
}

// ---------- HTML & Web Handlers ----------
static esp_err_t root_handler(httpd_req_t *req) {
  const char *html =
      "<!DOCTYPE html><html><head>"
      "<meta name='viewport' content='width=device-width, initial-scale=1'>"
      "<style>"
      "body{font-family:Arial;margin:20px;background:#f0f0f0}"
      ".container{max-width:400px;margin:auto;background:white;padding:20px;"
      "border-radius:10px;box-shadow:0 2px 10px rgba(0,0,0,0.1)}"
      "h2{color:#333;text-align:center}"
      "input,select,button{width:100%;padding:12px;margin:8px 0;border:1px "
      "solid #ddd;border-radius:5px;box-sizing:border-box}"
      "button{background:#4CAF50;color:white;border:none;cursor:pointer;font-"
      "size:16px}"
      "button:hover{background:#45a049}"
      ".status{padding:10px;margin:10px 0;border-radius:5px;display:none}"
      ".success{background:#d4edda;color:#155724;border:1px solid #c3e6cb}"
      ".error{background:#f8d7da;color:#721c24;border:1px solid #f5c6cb}"
      "</style></head><body>"
      "<div class='container'>"
      "<h2>Wi-fi Provisioning</h2>"
      "<form id='wifiForm'>"
      "<label>WiFi Network:</label>"
      "<select id='ssid' name='ssid' required>"
      "<option value=''>Scanning...</option>"
      "</select>"
      "<label>Password:</label>"
      "<input type='password' id='password' name='password' placeholder='Enter "
      "WiFi password' required>"
      "<button type='submit'>Connect</button>"
      "</form>"
      "<div id='status' class='status'></div>"
      "</div>"
      "<script>"
      "function scanNetworks(){"
      "  fetch('/scan').then(r=>r.json()).then(data=>{"
      "    let sel=document.getElementById('ssid');"
      "    sel.innerHTML=data.networks.map(n=>`<option "
      "value='${n}'>${n}</option>`).join('');"
      "  });"
      "}"
      "document.getElementById('wifiForm').onsubmit=function(e){"
      "e.preventDefault();"
      "let status=document.getElementById('status');"
      "status.style.display='block';"
      "status.className='status';"
      "status.textContent='Connecting...';"
      "fetch('/connect',{"
      "method:'POST',"
      "headers:{'Content-Type':'application/x-www-form-urlencoded'},"
      "body:'ssid='+encodeURIComponent(document.getElementById('ssid').value)+"
      "'&password='+encodeURIComponent(document.getElementById('password')."
      "value)"
      "}).then(r=>r.json()).then(data=>{"
      "if(data.success){"
      "status.className='status success';"
      "status.textContent='Connected! Device will reboot...';"
      "setTimeout(()=>{window.location.href='/'},3000);"
      "}else{"
      "status.className='status error';"
      "status.textContent='Connection failed: '+data.message;"
      "}"
      "});"
      "return false;"
      "};"
      "scanNetworks();"
      "setInterval(scanNetworks,10000);"
      "</script></body></html>";

  httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
  return ESP_OK;
}

static esp_err_t scan_handler(httpd_req_t *req) {
  wifi_scan_config_t scan_config = {.show_hidden = false};
  esp_wifi_scan_start(&scan_config, true);

  uint16_t ap_count = 0;
  esp_wifi_scan_get_ap_num(&ap_count);

  wifi_ap_record_t *ap_list = malloc(sizeof(wifi_ap_record_t) * ap_count);
  esp_wifi_scan_get_ap_records(&ap_count, ap_list);

  char *json = malloc(2048);
  strcpy(json, "{\"networks\":[");

  for (int i = 0; i < ap_count && i < 20; i++) {
    char temp[128];
    snprintf(temp, sizeof(temp), "%s\"%s\"", i > 0 ? "," : "", ap_list[i].ssid);
    strcat(json, temp);
  }
  strcat(json, "]}");

  httpd_resp_set_type(req, "application/json");
  httpd_resp_send(req, json, strlen(json));

  free(ap_list);
  free(json);
  return ESP_OK;
}

static void url_decode(char *dst, const char *src) {
  char a, b;
  while (*src) {
    if ((*src == '%') && ((a = src[1]) && (b = src[2])) &&
        (isxdigit(a) && isxdigit(b))) {
      if (a >= 'a')
        a -= 'a' - 'A';
      a = (a >= 'A') ? (a - 'A' + 10) : (a - '0');
      if (b >= 'a')
        b -= 'a' - 'A';
      b = (b >= 'A') ? (b - 'A' + 10) : (b - '0');
      *dst++ = 16 * a + b;
      src += 3;
    } else if (*src == '+') {
      *dst++ = ' ';
      src++;
    } else {
      *dst++ = *src++;
    }
  }
  *dst = '\0';
}

static esp_err_t connect_handler(httpd_req_t *req) {
  char buf[256];
  int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
  if (ret <= 0) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  buf[ret] = '\0';

  char ssid[32] = {0};
  char password[64] = {0};
  char ssid_encoded[64] = {0};
  char password_encoded[128] = {0};

  char *ssid_start = strstr(buf, "ssid=");
  char *pass_start = strstr(buf, "password=");

  if (ssid_start && pass_start) {
    ssid_start += 5;
    char *ssid_end = strchr(ssid_start, '&');
    if (ssid_end) {
      int len = ssid_end - ssid_start;
      strncpy(ssid_encoded, ssid_start, len < 63 ? len : 63);
      ssid_encoded[len] = '\0';

      pass_start += 9;
      int pass_len = strlen(pass_start);
      strncpy(password_encoded, pass_start, pass_len < 127 ? pass_len : 127);

      url_decode(ssid, ssid_encoded);
      url_decode(password, password_encoded);

      if (save_wifi_credentials(ssid, password) == ESP_OK) {
        const char *resp =
            "{\"success\":true,\"message\":\"Credentials saved\"}";
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, resp, strlen(resp));
        vTaskDelay(pdMS_TO_TICKS(2000));
        // Ensure a small delay before calling restart to allow response sent
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();
        return ESP_OK;
      }
    }
  }

  const char *resp = "{\"success\":false,\"message\":\"Invalid data\"}";
  httpd_resp_set_type(req, "application/json");
  httpd_resp_send(req, resp, strlen(resp));
  return ESP_FAIL;
}

// ---------- Web Server ----------
static void start_webserver(void) {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.lru_purge_enable = true;

  if (httpd_start(&server, &config) == ESP_OK) {
    httpd_uri_t root = {
        .uri = "/", .method = HTTP_GET, .handler = root_handler};
    httpd_uri_t scan = {
        .uri = "/scan", .method = HTTP_GET, .handler = scan_handler};
    httpd_uri_t connect = {
        .uri = "/connect", .method = HTTP_POST, .handler = connect_handler};
    httpd_register_uri_handler(server, &root);
    httpd_register_uri_handler(server, &scan);
    httpd_register_uri_handler(server, &connect);
  }
}

static void __attribute__((unused)) stop_webserver(void) {
  if (server) {
    httpd_stop(server);
    server = NULL;
  }
}

// ---------- Wi-Fi Event Handler ----------
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
  if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
    if (provisioned)
      esp_wifi_connect();
  } else if (event_base == WIFI_EVENT &&
             event_id == WIFI_EVENT_STA_DISCONNECTED) {
    wifi_connected = false;
    tuya_send_wifi_status(TUYA_WIFI_STATUS_DISCONNECTED);
    if (provisioned)
      esp_wifi_connect();
  } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
    wifi_connected = true;
    tuya_send_wifi_status(TUYA_WIFI_STATUS_CONNECTED);
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    (void)event;
  } else if (event_base == WIFI_EVENT &&
             event_id == WIFI_EVENT_AP_STACONNECTED) {
  }
}

// ---------- WiFi Setup ----------
void wifi_init_provisioning(void) {
  //printf("TRACE: wifi_init_provisioning: STARTING\n");
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();
  esp_netif_create_default_wifi_sta();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_event_handler_instance_register(
      WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
  ESP_ERROR_CHECK(esp_event_handler_instance_register(
      IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

  wifi_config_t ap_config = {
      .ap = {.ssid = PROVISIONING_AP_SSID,
             .ssid_len = strlen(PROVISIONING_AP_SSID),
             .password = PROVISIONING_AP_PASS,
             .max_connection = 4,
             .authmode = WIFI_AUTH_WPA2_PSK},
  };

  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
  ESP_ERROR_CHECK(esp_wifi_start());

  tuya_send_wifi_status(TUYA_WIFI_STATUS_PROVISIONING);
  start_webserver();
}

void wifi_init_sta(void) {
 // printf("TRACE: wifi_init_sta: STARTING\n");
  char ssid[32] = {0};
  char password[64] = {0};

  if (load_wifi_credentials(ssid, password) != ESP_OK) {
    return;
  }

  provisioned = true;
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_sta();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_event_handler_instance_register(
      WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
  ESP_ERROR_CHECK(esp_event_handler_instance_register(
      IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

  wifi_config_t wifi_config = {0};
  strncpy((char *)wifi_config.sta.ssid, ssid, sizeof(wifi_config.sta.ssid) - 1);
  strncpy((char *)wifi_config.sta.password, password,
          sizeof(wifi_config.sta.password) - 1);
  wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
  wifi_config.sta.pmf_cfg.capable = true;
  wifi_config.sta.pmf_cfg.required = false;

  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
  ESP_ERROR_CHECK(esp_wifi_start());

  esp_wifi_set_ps(WIFI_PS_NONE);
}

void wifi_init(void) {
  if (wifi_credentials_exist()) {
    wifi_init_sta();
  } else {
    wifi_init_provisioning();

    // Allow provisioning for 3 minutes
    vTaskDelay(pdMS_TO_TICKS(180000));

    // Still not connected -> stop provisioning
    if (!wifi_connected) {
      tuya_send_wifi_status(TUYA_WIFI_STATUS_DISCONNECTED); // notify STM/LED logic
      stop_webserver();
      esp_wifi_stop();
    }
  }
}