#include <Arduino.h>
#include <SPI.h>
#include <cstdio>

#pragma region APP CONFIG SECTION
// Hardware pins and app-level timing knobs used by both operating modes.
static constexpr uint8_t PIN_LED = 13;  // Using single led from DM41A08
static constexpr uint8_t PIN_SWITCH = 12;
static int i_LED_delay = 2; // LED delay in ms
static bool b_DebugTextMode = false;
#pragma endregion APP CONFIG SECTION

#pragma region BINARY PACKET SECTION
// Serial frame schema shared by LED mode and (Inertial Measurement Unit) IMU mode.
// Keeping all packet helpers together makes host-protocol changes safer.
enum class PacketMode : uint8_t {
    Led = 0x01,
    Imu6Axis = 0x02,
};

struct Imu6Axis {
    int16_t accX;
    int16_t accY;
    int16_t accZ;
    int16_t gyroX;
    int16_t gyroY;
    int16_t gyroZ;
};

// Calculates CRC-16-CCITT-FALSE for the given data buffer.
uint16_t crc16CcittFalse(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

void putU16LE(uint8_t *dst, uint16_t value) {
    dst[0] = static_cast<uint8_t>(value & 0xFFU);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

void putU32LE(uint8_t *dst, uint32_t value) {
    dst[0] = static_cast<uint8_t>(value & 0xFFU);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
    dst[2] = static_cast<uint8_t>((value >> 16) & 0xFFU);
    dst[3] = static_cast<uint8_t>((value >> 24) & 0xFFU);
}

size_t buildModePacket(
    PacketMode mode,
    uint16_t seq,
    uint32_t timestampUs,
    uint16_t ledDelayMs,
    const Imu6Axis *imu,
    uint8_t accelConfig,
    uint8_t gyroConfig,
    uint8_t *out,
    size_t outCapacity) {
    if (out == nullptr) {
        return 0;
    }

    // Version 2 uses a 32-bit microsecond timestamp (wraps about every 71.6 minutes).
    const uint8_t version = 0x02;
    uint8_t payloadLen = 0;
    if (mode == PacketMode::Led) {
        payloadLen = 2;
    } else if (mode == PacketMode::Imu6Axis) {
        payloadLen = 14;
        if (imu == nullptr) {
            return 0;
        }
    } else {
        return 0;
    }

    const size_t totalLen = 2 + 1 + 1 + 2 + 4 + 1 + payloadLen + 2;
    if (outCapacity < totalLen) {
        return 0;
    }

    size_t idx = 0;
    out[idx++] = 0xA5;
    out[idx++] = 0x5A;
    out[idx++] = version;
    out[idx++] = static_cast<uint8_t>(mode);
    putU16LE(&out[idx], seq);
    idx += 2;
    putU32LE(&out[idx], timestampUs);
    idx += 4;
    out[idx++] = payloadLen;

    if (mode == PacketMode::Led) {
        const uint16_t blinkPeriodMs = static_cast<uint16_t>(ledDelayMs * 2U);
        putU16LE(&out[idx], blinkPeriodMs);
        idx += 2;
    } else {
        putU16LE(&out[idx], static_cast<uint16_t>(imu->accX));
        idx += 2;
        putU16LE(&out[idx], static_cast<uint16_t>(imu->accY));
        idx += 2;
        putU16LE(&out[idx], static_cast<uint16_t>(imu->accZ));
        idx += 2;
        putU16LE(&out[idx], static_cast<uint16_t>(imu->gyroX));
        idx += 2;
        putU16LE(&out[idx], static_cast<uint16_t>(imu->gyroY));
        idx += 2;
        putU16LE(&out[idx], static_cast<uint16_t>(imu->gyroZ));
        idx += 2;
        out[idx++] = accelConfig;
        out[idx++] = gyroConfig;
    }

    const uint16_t crc = crc16CcittFalse(&out[2], 1 + 1 + 2 + 4 + 1 + payloadLen);
    putU16LE(&out[idx], crc);
    idx += 2;
    return idx;
}
#pragma endregion BINARY PACKET SECTION

#pragma region SPI SECTION
// Low-level ICM-20602 SPI transport and register access.
// This section only handles reading/writing sensor registers.
// ICM-20602 SPI pin mapping (ESP32 GPIO numbers)
static constexpr uint8_t PIN_SCL_SPC = 18; // SCK (Serial Clock)
static constexpr uint8_t PIN_SDA_SDI = 23; // MOSI (Serial Data In)
static constexpr uint8_t PIN_SAO_SDO = 19; // MISO (Serial Data Out)
static constexpr uint8_t PIN_CS      = 5;  // Chip Select
static constexpr uint32_t SPI_CLOCK_HZ = 1000000; // 1 MHz safe for init

// ICM-20602 registers
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
static constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
static constexpr uint8_t REG_WHO_AM_I = 0x75;

// Full-scale range selection values for the ICM-20602.
// Bits are placed in the AFS_SEL/FS_SEL field so the raw register value
// can be written directly to ACCEL_CONFIG / GYRO_CONFIG.
static constexpr uint8_t ACCEL_FS_2G = 0x00;
static constexpr uint8_t ACCEL_FS_4G = 0x08;
static constexpr uint8_t ACCEL_FS_8G = 0x10;
static constexpr uint8_t ACCEL_FS_16G = 0x18;

static constexpr uint8_t GYRO_FS_250DPS = 0x00;
static constexpr uint8_t GYRO_FS_500DPS = 0x08;
static constexpr uint8_t GYRO_FS_1000DPS = 0x10;
static constexpr uint8_t GYRO_FS_2000DPS = 0x18;

// Register values included in each IMU packet so the host can apply the correct scale.
static uint8_t accelConfig = ACCEL_FS_2G;
static uint8_t gyroConfig = GYRO_FS_250DPS;

// SPI does not use I2C address, but CS must be LOW for access
// SPI helpers for ICM-20602
void icmSpiSelect()   { digitalWrite(PIN_CS, LOW); }
void icmSpiDeselect() { digitalWrite(PIN_CS, HIGH); }

uint8_t spiReadReg(uint8_t reg) {
    icmSpiSelect();
    SPI.transfer(reg | 0x80); // MSB=1 for read
    uint8_t v = SPI.transfer(0x00);
    icmSpiDeselect();
    return v;
}

bool spiReadRegs(uint8_t startReg, uint8_t *data, size_t len) {
    icmSpiSelect();
    SPI.transfer(startReg | 0x80);
    for (size_t i = 0; i < len; ++i) {
        data[i] = SPI.transfer(0x00);
    }
    icmSpiDeselect();
    return true;
}

bool spiWriteReg(uint8_t reg, uint8_t value) {
    icmSpiSelect();
    SPI.transfer(reg & 0x7F); // MSB=0 for write
    SPI.transfer(value);
    icmSpiDeselect();
    return true;
}

int16_t bytesToInt16(uint8_t msb, uint8_t lsb) {
    return static_cast<int16_t>((static_cast<int16_t>(msb) << 8) | lsb);
}

#pragma endregion SPI SECTION

void setup() {
    Serial.begin(115200);
    delay(400);

    // Prepare switch pin for later use in mode switching
    pinMode(PIN_SWITCH, INPUT_PULLUP);
    
    // preparing the LED pin for later use in measuring shutter readout time (toggling on each unique read)
    pinMode(PIN_LED, OUTPUT); 
    digitalWrite(PIN_LED, LOW);     // LED off

    Serial.println();
    Serial.println("Light Emitting Diode (LED) / Inertial Measurement Unit (IMU) controller");
    Serial.println("Use the switch to toggle between LED mode and IMU mode.");
    Serial.println("IMU : ICM-20602 SPI proof-of-concept");
    Serial.println("Expected wiring: SCL/SPC=GPIO18 SDA/SDI=GPIO23 SAO/SDO=GPIO19 CS=GPIO5");
    Serial.println("Note: for SPI, CS pin on module should be connected to GPIO5 (or your chosen CS pin).");
    Serial.println("SDO/SDI must be wired correctly, and CS must be LOW for access.");

    pinMode(PIN_CS, OUTPUT);
    icmSpiDeselect();
    SPI.begin(PIN_SCL_SPC, PIN_SAO_SDO, PIN_SDA_SDI, PIN_CS);
    SPI.beginTransaction(SPISettings(SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));
    delay(50);

    uint8_t whoAmI = spiReadReg(REG_WHO_AM_I);
    Serial.print("WHO_AM_I: 0x");
    if (whoAmI < 0x10) {
        Serial.print('0');
    }
    Serial.println(whoAmI, HEX);

    // Wake up the chip.
    if (!spiWriteReg(REG_PWR_MGMT_1, 0x01)) {
        Serial.println("Failed to write PWR_MGMT_1.");
    }
    delay(50);

    uint8_t pwr = spiReadReg(REG_PWR_MGMT_1);
    Serial.print("PWR_MGMT_1: 0x");
    if (pwr < 0x10) {
        Serial.print('0');
    }
    Serial.println(pwr, HEX);

    // Configure full-scale ranges explicitly so the raw readings have a known conversion.
    if (!spiWriteReg(REG_ACCEL_CONFIG, ACCEL_FS_2G)) {
        Serial.println("Failed to write ACCEL_CONFIG.");
    }
    if (!spiWriteReg(REG_GYRO_CONFIG, GYRO_FS_250DPS)) {
        Serial.println("Failed to write GYRO_CONFIG.");
    }
    delay(20);

    accelConfig = spiReadReg(REG_ACCEL_CONFIG);
    gyroConfig = spiReadReg(REG_GYRO_CONFIG);
    Serial.print("ACCEL_CONFIG: 0x");
    if (accelConfig < 0x10) {
        Serial.print('0');
    }
    Serial.print(accelConfig, HEX);
    if (accelConfig == ACCEL_FS_2G) {
        Serial.println("  (+/-2g)");
    } else if (accelConfig == ACCEL_FS_4G) {
        Serial.println("  (+/-4g)");
    } else if (accelConfig == ACCEL_FS_8G) {
        Serial.println("  (+/-8g)");
    } else if (accelConfig == ACCEL_FS_16G) {
        Serial.println("  (+/-16g)");
    } else {
        Serial.println("  (custom)");
    }

    Serial.print("GYRO_CONFIG: 0x");
    if (gyroConfig < 0x10) {
        Serial.print('0');
    }
    Serial.print(gyroConfig, HEX);
    if (gyroConfig == GYRO_FS_250DPS) {
        Serial.println("  (+/-250dps)");
    } else if (gyroConfig == GYRO_FS_500DPS) {
        Serial.println("  (+/-500dps)");
    } else if (gyroConfig == GYRO_FS_1000DPS) {
        Serial.println("  (+/-1000dps)");
    } else if (gyroConfig == GYRO_FS_2000DPS) {
        Serial.println("  (+/-2000dps)");
    } else {
        Serial.println("  (custom)");
    }

    Serial.println("ICM-20602 SPI init done.");
    // Uncomment for debugging
    // delay(2000);
}

void loop() {
    // Mode-control state: LOW means IMU stream mode, HIGH means LED blink mode.
    static int i_PreviousOperationState = HIGH; // INPUT_PULLUP default (switch open)
    static uint16_t packetSeq = 0;
    uint8_t packetBuffer[32] = {0};

    int i_OperationState = digitalRead(PIN_SWITCH);
    bool b_ModeChanged = (i_OperationState != i_PreviousOperationState);

    if (b_ModeChanged) {
        // Only force LED off when entering sensor mode.
        if (i_OperationState == LOW) {
            digitalWrite(PIN_LED, LOW);
        }
        i_PreviousOperationState = i_OperationState;
    }

    // IMU mode: read 6-axis values and emit one binary IMU packet per loop.
    if (i_OperationState == LOW) {
        static uint32_t loopCount = 0;
        static uint32_t uniqueCount = 0;
        static uint32_t lastReport = 0;
        static uint8_t prevRaw[14] = {0};
        loopCount++;

        uint8_t raw[14] = {0};

        bool unique = false;
        uint32_t readStartUs = micros();
        bool readOk = spiReadRegs(REG_ACCEL_XOUT_H, raw, sizeof(raw));
        uint32_t readEndUs = micros();
        uint32_t readTimeUs = readStartUs + (readEndUs - readStartUs) / 2U;
        if (!readOk) {
            Serial.println("SPI read error");
            delay(1);
            return;
        }
        // Check if any value changed
        for (size_t i = 0; i < sizeof(raw); ++i) {
            if (raw[i] != prevRaw[i]) {
                unique = true;
                break;
            }
        }
        if (unique) {
            uniqueCount++;
        }
        memcpy(prevRaw, raw, sizeof(raw));

        int16_t accX = bytesToInt16(raw[0], raw[1]);
        int16_t accY = bytesToInt16(raw[2], raw[3]);
        int16_t accZ = bytesToInt16(raw[4], raw[5]);
        (void)bytesToInt16(raw[6], raw[7]);
        int16_t gyroX = bytesToInt16(raw[8], raw[9]);
        int16_t gyroY = bytesToInt16(raw[10], raw[11]);
        int16_t gyroZ = bytesToInt16(raw[12], raw[13]);

        if (b_DebugTextMode) {
            // Every 1 second[s], print average loop rate
            uint32_t now = millis();
            if (now - lastReport >= 1000) {
                float avgRate = loopCount / 1.0f;
                float respRate = uniqueCount / 1.0f;
                Serial.print("\nAverage loop rate: ");
                Serial.print(avgRate, 1);
                Serial.print(" Hz (last 1s), Responsivity: ");
                Serial.print(respRate, 1);
                Serial.println(" Hz (unique reads)\n");
                loopCount = 0;
                uniqueCount = 0;
                lastReport = now;
            }
        } else {
            Imu6Axis imuPayload = {accX, accY, accZ, gyroX, gyroY, gyroZ};
            size_t packetLen = buildModePacket(
                PacketMode::Imu6Axis,
                packetSeq++,
                readTimeUs,
                static_cast<uint16_t>(i_LED_delay),
                &imuPayload,
                accelConfig,
                gyroConfig,
                packetBuffer,
                sizeof(packetBuffer));
            if (packetLen > 0) {
                Serial.write(packetBuffer, packetLen);
            }
        }
        delay(1);
    }
    // LED mode: blink LED and emit LED timing packet.
    else {
        // Toggle LED
        int state = digitalRead(PIN_LED);
        bool b_LedIsOn = false;
        if (state == HIGH) {
            digitalWrite(PIN_LED, LOW);     //LED off
            b_LedIsOn = false;
        } 
        else {
            digitalWrite(PIN_LED, HIGH);    //LED on
            b_LedIsOn = true;
        }
        uint32_t ledTimeUs = micros();

        if (b_DebugTextMode) {
            Serial.println(b_LedIsOn ? "LED ON" : "LED OFF");
        } else {
            size_t packetLen = buildModePacket(
                PacketMode::Led,
                packetSeq++,
                ledTimeUs,
                static_cast<uint16_t>(i_LED_delay),
                nullptr,
                accelConfig,
                gyroConfig,
                packetBuffer,
                sizeof(packetBuffer));
            if (packetLen > 0) {
                Serial.write(packetBuffer, packetLen);
            }
        }

        delay(i_LED_delay);
    }
}
