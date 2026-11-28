#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_idf_version.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

/* Disable Brownout Detector at Linker Level */
extern "C" void esp_brownout_init(void) {
    // No-op: Completely override ESP-IDF brownout
}

/* Common Control Packet */
typedef struct __attribute__((packed)) {
    uint32_t seq;
    char cmd;           // 'w', 'a', 'd', 's', 'x'
    int16_t x_err;
    uint8_t flags;
} control_packet_t;

/* Telemetry Packet from Robot */
typedef struct __attribute__((packed)) {
    char tlm_line[96];
} telemetry_packet_t;

static uint8_t s_broadcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint32_t s_seq = 0;
static char s_active_cmd = 'x';
static uint32_t s_last_tx_tick = 0;

/* Camera Pin Definitions (Dual-USB ESP32-S3 CAM) */
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     15
#define SIOD_GPIO_NUM      4
#define SIOC_GPIO_NUM      5
#define Y9_GPIO_NUM       16
#define Y8_GPIO_NUM       17
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       12
#define Y5_GPIO_NUM       10
#define Y4_GPIO_NUM        8
#define Y3_GPIO_NUM        9
#define Y2_GPIO_NUM       11
#define VSYNC_GPIO_NUM     6
#define HREF_GPIO_NUM      7
#define PCLK_GPIO_NUM     13

const uint8_t SYNC_START[4] = { 0xAA, 0x55, 0xAA, 0x55 };
const uint8_t SYNC_END[4]   = { 0x55, 0xAA, 0x55, 0xAA };

bool camera_initialized = false;

/* ESP-NOW Receive Callback (Receives telemetry from Robot) */
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void on_data_recv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
#else
void on_data_recv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
    // If robot sent telemetry, we could process it here
}

void setup() {
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

    // High-speed Serial at 921600 baud for video stream and control commands
    Serial.begin(921600);
    delay(200);

    // 1. Initialize Wi-Fi & ESP-NOW Wireless Link
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    WiFi.setTxPower(WIFI_POWER_11dBm);

    if (esp_now_init() == ESP_OK) {
        esp_now_peer_info_t peerInfo = {};
        memcpy(peerInfo.peer_addr, s_broadcast_mac, 6);
        peerInfo.channel = 1;
        peerInfo.encrypt = false;
        esp_now_add_peer(&peerInfo);
        esp_now_register_recv_cb(on_data_recv);
    }

    // 2. Configure OV2640 Camera for Internal DRAM (Zero Brownout)
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = Y2_GPIO_NUM;
    config.pin_d1       = Y3_GPIO_NUM;
    config.pin_d2       = Y4_GPIO_NUM;
    config.pin_d3       = Y5_GPIO_NUM;
    config.pin_d4       = Y6_GPIO_NUM;
    config.pin_d5       = Y7_GPIO_NUM;
    config.pin_d6       = Y8_GPIO_NUM;
    config.pin_d7       = Y9_GPIO_NUM;
    config.pin_xclk     = XCLK_GPIO_NUM;
    config.pin_pclk     = PCLK_GPIO_NUM;
    config.pin_vsync    = VSYNC_GPIO_NUM;
    config.pin_href     = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn     = PWDN_GPIO_NUM;
    config.pin_reset    = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size   = FRAMESIZE_QVGA; // 320x240 fast internal DRAM
    config.jpeg_quality = 12;
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_DRAM;
    config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;

    esp_err_t err = esp_camera_init(&config);
    if (err == ESP_OK) {
        sensor_t *s = esp_camera_sensor_get();
        if (s != NULL) {
            s->set_vflip(s, 1);
            s->set_hmirror(s, 0);
        }
        camera_initialized = true;
    }
}

void loop() {
    uint32_t now = millis();

    // 1. Ingest commands sent from Python over USB
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'w' || c == 'W' || c == 'a' || c == 'A' ||
            c == 'd' || c == 'D' || c == 's' || c == 'S' ||
            c == 'x' || c == 'X' || c == ' ') {
            s_active_cmd = tolower(c);
        }
    }

    // 2. Transmit wireless control packet at 30 Hz (every 33ms) over ESP-NOW
    if (now - s_last_tx_tick >= 33) {
        s_last_tx_tick = now;
        s_seq++;

        control_packet_t pkt;
        pkt.seq = s_seq;
        pkt.cmd = s_active_cmd;
        pkt.x_err = 0;
        pkt.flags = 0;

        esp_now_send(s_broadcast_mac, (uint8_t *)&pkt, sizeof(pkt));
    }

    // 3. Capture and stream camera frame over USB Serial
    if (camera_initialized) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) {
            if (fb->len > 4 && fb->buf[0] == 0xFF && fb->buf[1] == 0xD8) {
                uint32_t frame_len = (uint32_t)fb->len;
                Serial.write(SYNC_START, 4);
                Serial.write((uint8_t*)&frame_len, sizeof(frame_len));
                Serial.write(fb->buf, fb->len);
                Serial.write(SYNC_END, 4);
            }
            esp_camera_fb_return(fb);
        }
    }

    delay(1);
}
