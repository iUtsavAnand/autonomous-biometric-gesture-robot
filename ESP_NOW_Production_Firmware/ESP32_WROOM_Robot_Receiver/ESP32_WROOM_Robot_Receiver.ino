#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_idf_version.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

/* Disable Brownout Detector */
void __attribute__((constructor)) disable_brownout_early(void) {
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
}

/* Common Control Packet */
typedef struct __attribute__((packed)) {
    uint32_t seq;
    char cmd;           // 'w', 'a', 'd', 's', 'x'
    int16_t x_err;
    uint8_t flags;
} control_packet_t;

/* Telemetry Packet sent back to Laptop */
typedef struct __attribute__((packed)) {
    char tlm_line[96];
} telemetry_packet_t;

static uint8_t s_broadcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static HardwareSerial SerialSTM(2); // TX=GPIO 17 -> STM32 D9, RX=GPIO 16 <- STM32 D1
static uint32_t s_last_cmd_tick = 0;
static bool s_has_received_first_cmd = false;
static uint32_t s_total_rx_count = 0;

volatile char s_pending_cmd = 0;
volatile uint32_t s_pending_seq = 0;
volatile bool s_has_new_cmd = false;

/* ESP-NOW Receive Callback */
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void on_data_recv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
#else
void on_data_recv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
    if (len < (int)sizeof(control_packet_t)) {
        return;
    }

    control_packet_t pkt;
    memcpy(&pkt, data, sizeof(control_packet_t));
    s_total_rx_count++;
    s_last_cmd_tick = millis();
    s_has_received_first_cmd = true;

    s_pending_cmd = pkt.cmd;
    s_pending_seq = pkt.seq;
    s_has_new_cmd = true;
}

void setup() {
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
    pinMode(2, OUTPUT);     // Onboard LED
    digitalWrite(2, LOW);

    Serial.begin(115200);   // USB Monitor
    
    // Hardware Serial2 to STM32 Nucleo: Baud 9600 (matches STM32 protocol.c)
    // ESP32 GPIO 17 (TX2) -> STM32 PC7 (Arduino D9)
    // ESP32 GPIO 16 (RX2) <- STM32 PA2 (Arduino D1 / TX)
    SerialSTM.begin(9600, SERIAL_8N1, 16, 17);
    SerialSTM.setTimeout(10);

    delay(300);
    Serial.println("\n========================================================");
    Serial.println("🏆 [ROBOT RECEIVER] ESP32-WROOM -> STM32 BRIDGE");
    Serial.println("   UART2 to STM32: TX=GPIO17 -> D9 (PC7), RX=GPIO16 <- D1 (PA2) (9600)");
    Serial.println("========================================================");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERROR] ESP-NOW initialization failed!");
        return;
    }

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, s_broadcast_mac, 6);
    peerInfo.channel = 1;
    peerInfo.encrypt = false;
    esp_now_add_peer(&peerInfo);

    esp_now_register_recv_cb(on_data_recv);
    Serial.println("[+] Armed and listening for wireless packets from Laptop...");
}

void loop() {
    uint32_t now = millis();

    // 1. Forward newly received wireless command to STM32 D9
    if (s_has_new_cmd) {
        s_has_new_cmd = false;
        char c = s_pending_cmd;
        uint32_t seq = s_pending_seq;

        SerialSTM.write((uint8_t)c);
        SerialSTM.write('\r');
        SerialSTM.write('\n');
        SerialSTM.flush();

        digitalWrite(2, (c != 'x') ? HIGH : LOW);
        Serial.printf("[ROBOT RX] Seq: %lu | CMD: '%c' | Sent to STM32 D9\n", seq, c);
    }

    // 2. Safety Dead-Man Watchdog:
    // If no wireless packet arrives for > 250ms, auto-brake the robot!
    if (s_has_received_first_cmd && (now - s_last_cmd_tick > 250)) {
        SerialSTM.write('x'); // Command emergency stop to STM32
        SerialSTM.write('\r');
        SerialSTM.write('\n');
        SerialSTM.flush();
        digitalWrite(2, LOW);
        Serial.println("[SAFETY] Link timeout (>250ms) -> AUTO BRAKE 'x' sent to STM32");
        s_last_cmd_tick = now; // Prevent spamming
    }

    // Direct USB command ingestion (permits direct test from COM5)
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'w' || c == 'W' || c == 'a' || c == 'A' ||
            c == 'd' || c == 'D' || c == 's' || c == 'S' ||
            c == 'x' || c == 'X') {
            SerialSTM.write((uint8_t)c);
            SerialSTM.write('\r');
            SerialSTM.write('\n');
            SerialSTM.flush();
            Serial.printf("[USB -> D9] Sent '%c' to STM32\n", c);
        }
    }

    // 3. Read Telemetry from STM32 and forward back to Laptop via ESP-NOW & print to USB
    if (SerialSTM.available()) {
        String tlm = SerialSTM.readStringUntil('\n');
        tlm.trim();
        if (tlm.startsWith("#TLM")) {
            Serial.printf("[STM32 TLM] %s\n", tlm.c_str());
            telemetry_packet_t tlm_pkt;
            memset(&tlm_pkt, 0, sizeof(tlm_pkt));
            strncpy(tlm_pkt.tlm_line, tlm.c_str(), sizeof(tlm_pkt.tlm_line) - 1);
            esp_now_send(s_broadcast_mac, (uint8_t *)&tlm_pkt, sizeof(tlm_pkt));
        }
    }

    delay(2);
}
