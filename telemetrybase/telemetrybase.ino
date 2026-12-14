#include <SPI.h>
#include <RF24.h>

RF24 radio(10, 11);

// -------------------------------------------------------
// RC packet — sent TO drone
// -------------------------------------------------------
// Unified 28-byte packet, matching the STM32-side dataPacket and
// TelemetryPacket sizes. Static RX_PW_P0 on both radios is set once
// and never touched again.
struct __attribute__((packed)) dataPacket {
    int16_t pitch;
    int16_t roll;
    int16_t yaw;
    int16_t throttle;
    uint8_t sync;   // 0xAA
    uint8_t type;   // 0x01
    uint8_t kill;
    uint8_t seq;
    uint8_t spare[16];  // pad 12 -> 28 bytes total
};

// -------------------------------------------------------
// Telemetry packet — received FROM drone
// -------------------------------------------------------
#pragma pack(push, 1)
struct TelemetryPacket {
    uint8_t  sync;       // 0xAA
    uint8_t  type;       // 0x04
    int16_t  pitch;
    int16_t  roll;
    int16_t  pitch_rate;
    int16_t  roll_rate;
    int16_t  yaw_rate;
    int16_t pitch_pid;
    int16_t roll_pid;
    int16_t yaw_pid;
    uint16_t FL_PWM;
    uint16_t FR_PWM;
    uint16_t BL_PWM;
    uint16_t BR_PWM;
    uint16_t dt_us;  // saturates at 65535 us; struct is exactly 28 bytes
};
#pragma pack(pop)

static uint8_t tx_seq = 0;

// -------------------------------------------------------
// ADC readers — centered at 0, range -1000 to +1000
// Throttle is 0 to 1000 (no negative)
// -------------------------------------------------------
int16_t readThrottle() { return analogRead(5); }
int16_t readYaw()      { return analogRead(4); }
int16_t readPitch()    { return analogRead(1); }
int16_t readRoll()     { return analogRead(0); }

int16_t mapJoystick(
    int raw,
    int raw_min,
    int raw_mid,
    int raw_max,
    int out_max
)
{
    raw = constrain(raw, raw_min, raw_max);

    if (raw >= raw_mid)
    {
        return (int16_t)(
            ((long)(raw - raw_mid) * out_max) /
            (raw_max - raw_mid)
        );
    }
    else
    {
        return (int16_t)(
            -((long)(raw_mid - raw) * out_max) /
            (raw_mid - raw_min)
        );
    }
}
int16_t mapThrottle(
    int raw,
    int raw_min,
    int raw_max,
    int out_max
)
{
    raw = constrain(raw, raw_min, raw_max);

    return (int16_t)(
        ((long)(raw - raw_min) * out_max) /
        (raw_max - raw_min)
    );
}


int16_t deadband(int16_t val, int16_t db) {
    if (abs(val) < db) return 0;
    return val;
}

dataPacket buildPacket() {
    dataPacket pkt;
    memset(&pkt, 0, sizeof(pkt));  // zero spare bytes explicitly (not left as garbage)
    pkt.pitch    = deadband(mapJoystick(readPitch(), 0, 1530, 3229, 1000), 40);
    pkt.roll     = deadband(mapJoystick(readRoll(), 0, 1564, 3218, 1000), 40);
    pkt.yaw      = deadband(mapJoystick(readYaw(), 0, 1642, 3228, 1000), 40);
    pkt.throttle = mapThrottle(readThrottle(), 0, 3226, 1000);
    pkt.sync     = 0xAA;
    pkt.type     = 0x01;
    pkt.kill     = 0;
    pkt.seq      = tx_seq++;
    return pkt;
}

// -------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(100);

    Serial.println("ESP32 is working");

    SPI.begin(6, 2, 7, 11);

    if (!radio.begin(&SPI)) {
        Serial.println("NRF24 not responding!");
        while (1) {}
    }

    radio.setChannel(100);
    radio.setDataRate(RF24_2MBPS);
    radio.setPALevel(RF24_PA_MAX);
    radio.setAutoAck(false);
    radio.setRetries(0, 0);
    radio.setCRCLength(RF24_CRC_16);
    radio.setPayloadSize(28);
    radio.openWritingPipe(0xE7E7E7E7E7LL);
    radio.openReadingPipe(0, 0xE7E7E7E7E7LL);
    radio.stopListening();  // start in TX
}

// -------------------------------------------------------
void loop() {
    // 1. Build and send RC packet
    dataPacket pkt = buildPacket();
    radio.write(&pkt, sizeof(pkt));


    // 2. Switch to RX and check for telemetry
    radio.startListening();

    uint32_t rx_start = millis();
    while (millis() - rx_start < 10)
    {
        if (radio.available())
        {
            TelemetryPacket telem;
            radio.read(&telem, sizeof(telem));

            if (telem.sync == 0xAA && telem.type == 0x04)
            {
                Serial.printf(
                    "P=%.2f R=%.2f PR=%.2f RR=%.2f YR=%.2f PP=%.2f RP=%.2f YP=%.2f FL=%u FR=%u BL=%u BR=%u DT=%u\n",
                    telem.pitch       / 100.0f,
                    telem.roll        / 100.0f,
                    telem.pitch_rate  / 100.0f,
                    telem.roll_rate   / 100.0f,
                    telem.yaw_rate    / 100.0f,
                    telem.pitch_pid   / 100.0f,
                    telem.roll_pid    / 100.0f,
                    telem.yaw_pid     / 100.0f,
                    telem.FL_PWM,
                    telem.FR_PWM,
                    telem.BL_PWM,
                    telem.BR_PWM,
                    telem.dt_us
                );
            }
            break;
        }
    }

    radio.stopListening();
}