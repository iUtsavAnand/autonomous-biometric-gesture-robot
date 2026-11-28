#include <Arduino.h>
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

/* Telemetry Packet sent back from Robot */
typedef struct __attribute__((packed)) {
    char tlm_line[96];
} telemetry_packet_t;

static uint8_t s_broadcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint32_t s_seq = 0;
static char s_active_cmd = 'x';
static uint32_t s_last_tx_tick = 0;

/* ESP-NOW Receive Callback (Receives telemetry from Robot) */
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void on_data_recv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
#else
void on_data_recv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
    if (len == (int)sizeof(telemetry_packet_t)) {
        telemetry_packet_t *tlm = (telemetry_packet_t *)data;
        // Forward directly to Laptop Python via USB Serial
        Serial.println(tlm->tlm_line);
    }
}

void setup() {
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
    setCpuFrequencyMhz(80); // 80 MHz clock saves power and prevents brownout
    
    Serial.begin(115200);   // Laptop USB Serial Link
    delay(400);

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    WiFi.setTxPower(WIFI_POWER_11dBm);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERROR] ESP-NOW init failed!");
        return;
    }

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, s_broadcast_mac, 6);
    peerInfo.channel = 1;
    peerInfo.encrypt = false;
    esp_now_add_peer(&peerInfo);

    esp_now_register_recv_cb(on_data_recv);
    Serial.println("[+] S3 LAPTOP WIRELESS TRANSMITTER ARMED & READY (115200)");
}

void loop() {
    uint32_t now = millis();

    // 1. Read command character from Laptop Python script
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'w' || c == 'W' || c == 'a' || c == 'A' ||
            c == 'd' || c == 'D' || c == 's' || c == 'S' ||
            c == 'x' || c == 'X' || c == ' ') {
            s_active_cmd = tolower(c);
        }
    }

    // 2. High-speed 30 Hz (every 33ms) wireless transmission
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

    delay(2);
}
