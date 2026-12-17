// Nordic UART Service bridge for the Seeed XIAO nRF52840 (non-mbed core).
#include <bluefruit.h>
#include <Adafruit_TinyUSB.h>

BLEUart uart(1024);
static uint8_t buffer[2048];
static size_t head, tail;
static uint16_t active = BLE_CONN_HANDLE_INVALID;

void setup() {
    Serial1.begin(MOTION_BAUD);
    Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
    Bluefruit.begin(1, 0);
    Bluefruit.setName("MotionLab");
    Bluefruit.Periph.setConnInterval(6, 12);
    uart.begin();
    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.addService(uart);
    Bluefruit.ScanResponse.addName();
    Bluefruit.Advertising.restartOnDisconnect(true);
    Bluefruit.Advertising.start(0);
}

void loop() {
    auto handle = Bluefruit.connHandle();
    if (!Bluefruit.connected() || handle != active) {
        active = handle;
        head = tail = 0;
        while (Serial1.available()) Serial1.read();
        while (uart.available()) uart.read();
        delay(1);
        return;
    }
    // One solicited packet at a time. Never consume a rejected notification.
    while (uart.available()) Serial1.write(uint8_t(uart.read()));
    while (Serial1.available() && head - tail < sizeof buffer)
        buffer[head++ % sizeof buffer] = Serial1.read();
    auto link = Bluefruit.Connection(handle);
    if (head == tail || !link || !uart.notifyEnabled()) {
        delay(1);
        return;
    }
    size_t n = link->getMtu() - 3;
    if (n > 244) n = 244;
    if (n > head - tail) n = head - tail;
    if (n > sizeof buffer - tail % sizeof buffer) n = sizeof buffer - tail % sizeof buffer;
    tail += uart.write(buffer + tail % sizeof buffer, n);
}
