#ifndef MPU6050_DRIVER_H
#define MPU6050_DRIVER_H

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ============================================================================
//  Self-Contained MPU6050 I2C Driver (No external MPU6050 library required)
//  - Auto-detects I2C address 0x68 or 0x69
//  - Supports genuine InvenSense MPU6050 and common compatible clones
//  - Configures 44 Hz DLPF for UAV vibration suppression
//  - Complementary filter for Roll/Pitch + gyro-integrated relative Yaw
// ============================================================================

class Mpu6050Driver {
public:
    // Latest calibrated measurements
    float ax, ay, az;           // Acceleration in g
    float gx, gy, gz;           // Angular rate in deg/s
    float tempC;                // Die temperature in deg C
    float roll, pitch, yaw;     // Attitude in degrees
    float totalG;               // Magnitude of acceleration vector in g

    Mpu6050Driver()
        : ax(0), ay(0), az(1.0f),
          gx(0), gy(0), gz(0),
          tempC(0),
          roll(0), pitch(0), yaw(0),
          totalG(1.0f),
          _wire(nullptr),
          _addr(0x68),
          _healthy(false),
          _filterSeeded(false),
          _errorCount(0),
          _lastUpdateUs(0),
          _gxBias(0), _gyBias(0), _gzBias(0),
          _axBias(0), _ayBias(0) {}

    bool begin(TwoWire &wire = Wire) {
        _wire = &wire;
        _healthy = false;
        _filterSeeded = false;
        _errorCount = 0;

        if (probeAddress(0x68)) {
            _addr = 0x68;
        } else if (probeAddress(0x69)) {
            _addr = 0x69;
        } else {
            return false;
        }

        if (!configureRegisters()) {
            return false;
        }

        _healthy = true;
        _lastUpdateUs = micros();
        return true;
    }

    bool isHealthy() const { return _healthy; }
    uint8_t address() const { return _addr; }

    // Calibrate gyro zero-rate bias and level-attitude accel X/Y offset.
    // Keep the UAV stationary and level during calibration (~0.5 s).
    bool calibrate(int samples = 250) {
        if (!_wire || !_healthy) return false;

        double sumAx = 0.0, sumAy = 0.0;
        double sumGx = 0.0, sumGy = 0.0, sumGz = 0.0;
        int valid = 0;

        for (int i = 0; i < samples; i++) {
            int16_t rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz;
            if (readRaw(rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz)) {
                sumAx += rawAx / ACCEL_SCALE;
                sumAy += rawAy / ACCEL_SCALE;
                sumGx += rawGx / GYRO_SCALE;
                sumGy += rawGy / GYRO_SCALE;
                sumGz += rawGz / GYRO_SCALE;
                valid++;
            }
            delay(2);
        }

        if (valid < samples / 2) {
            return false;
        }

        _axBias = (float)(sumAx / valid);
        _ayBias = (float)(sumAy / valid);
        _gxBias = (float)(sumGx / valid);
        _gyBias = (float)(sumGy / valid);
        _gzBias = (float)(sumGz / valid);

        roll = 0.0f;
        pitch = 0.0f;
        yaw = 0.0f;
        _filterSeeded = false;
        _lastUpdateUs = micros();
        return true;
    }

    // Call at ~50 Hz for smooth complementary filtering
    bool update(float alpha = 0.96f) {
        if (!_wire) return false;

        int16_t rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz;
        if (!readRaw(rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz)) {
            _errorCount++;
            if (_errorCount >= 5) {
                _healthy = false;
            }
            return false;
        }

        _errorCount = 0;
        _healthy = true;

        unsigned long nowUs = micros();
        float dt = (nowUs - _lastUpdateUs) * 1.0e-6f;
        _lastUpdateUs = nowUs;
        if (dt <= 0.0f || dt > 0.5f) {
            dt = 0.02f;
        }

        ax = (rawAx / ACCEL_SCALE) - _axBias;
        ay = (rawAy / ACCEL_SCALE) - _ayBias;
        az = (rawAz / ACCEL_SCALE);

        gx = (rawGx / GYRO_SCALE) - _gxBias;
        gy = (rawGy / GYRO_SCALE) - _gyBias;
        gz = (rawGz / GYRO_SCALE) - _gzBias;

        tempC = (rawTemp / 340.0f) + 36.53f;
        totalG = sqrtf(ax * ax + ay * ay + az * az);

        // Compute tilt angles from accelerometer (degrees)
        float accelRoll  = atan2f(ay, az) * 57.2957795f;
        float accelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2957795f;

        if (!_filterSeeded) {
            roll = accelRoll;
            pitch = accelPitch;
            yaw = 0.0f;
            _filterSeeded = true;
        } else {
            // Only blend accelerometer strongly when close to 1g (reduces linear acceleration distortion)
            float blendAlpha = (totalG > 0.65f && totalG < 1.35f) ? alpha : 0.995f;
            roll  = blendAlpha * (roll  + gx * dt) + (1.0f - blendAlpha) * accelRoll;
            pitch = blendAlpha * (pitch + gy * dt) + (1.0f - blendAlpha) * accelPitch;

            // Relative yaw from Z-axis gyro with small deadband to reduce stationary drift
            float gzFiltered = (fabsf(gz) < 0.15f) ? 0.0f : gz;
            yaw += gzFiltered * dt;
            if (yaw > 180.0f)  yaw -= 360.0f;
            if (yaw < -180.0f) yaw += 360.0f;
        }

        return true;
    }

private:
    static constexpr float ACCEL_SCALE = 4096.0f;   // +/- 8g range (AFS_SEL = 2)
    static constexpr float GYRO_SCALE  = 65.5f;     // +/- 500 deg/s range (FS_SEL = 1)

    static constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
    static constexpr uint8_t REG_CONFIG       = 0x1A;
    static constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
    static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
    static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
    static constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
    static constexpr uint8_t REG_WHO_AM_I     = 0x75;

    TwoWire *_wire;
    uint8_t _addr;
    bool _healthy;
    bool _filterSeeded;
    uint8_t _errorCount;
    unsigned long _lastUpdateUs;

    float _gxBias, _gyBias, _gzBias;
    float _axBias, _ayBias;

    bool writeReg(uint8_t reg, uint8_t val) {
        _wire->beginTransmission(_addr);
        _wire->write(reg);
        _wire->write(val);
        return (_wire->endTransmission(true) == 0);
    }

    bool probeAddress(uint8_t addr) {
        _wire->beginTransmission(addr);
        _wire->write(REG_WHO_AM_I);
        if (_wire->endTransmission(false) != 0) {
            return false;
        }
        if (_wire->requestFrom((uint8_t)addr, (uint8_t)1) != 1) {
            return false;
        }
        uint8_t who = _wire->read();
        // 0x68/0x69: genuine MPU6050, 0x70/0x71/0x72/0x98: common compatible variants/clones
        return (who == 0x68 || who == 0x69 || who == 0x70 || who == 0x71 || who == 0x72 || who == 0x98);
    }

    bool configureRegisters() {
        // Wake up device and select PLL with X-axis gyro clock reference
        if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;
        delay(20);
        // Sample Rate = 1 kHz / (1 + 4) = 200 Hz
        if (!writeReg(REG_SMPLRT_DIV, 0x04)) return false;
        // DLPF_CFG = 3 (~44 Hz accel / 42 Hz gyro bandwidth for UAV vibration filtering)
        if (!writeReg(REG_CONFIG, 0x03)) return false;
        // Gyro full scale +/- 500 deg/s
        if (!writeReg(REG_GYRO_CONFIG, 0x08)) return false;
        // Accel full scale +/- 8g
        if (!writeReg(REG_ACCEL_CONFIG, 0x10)) return false;
        delay(10);
        return true;
    }

    bool readRaw(int16_t &axOut, int16_t &ayOut, int16_t &azOut,
                 int16_t &tempOut,
                 int16_t &gxOut, int16_t &gyOut, int16_t &gzOut) {
        _wire->beginTransmission(_addr);
        _wire->write(REG_ACCEL_XOUT_H);
        if (_wire->endTransmission(false) != 0) {
            return false;
        }
        if (_wire->requestFrom((uint8_t)_addr, (uint8_t)14) != 14) {
            return false;
        }
        axOut   = (int16_t)((_wire->read() << 8) | _wire->read());
        ayOut   = (int16_t)((_wire->read() << 8) | _wire->read());
        azOut   = (int16_t)((_wire->read() << 8) | _wire->read());
        tempOut = (int16_t)((_wire->read() << 8) | _wire->read());
        gxOut   = (int16_t)((_wire->read() << 8) | _wire->read());
        gyOut   = (int16_t)((_wire->read() << 8) | _wire->read());
        gzOut   = (int16_t)((_wire->read() << 8) | _wire->read());
        return true;
    }
};

#endif // MPU6050_DRIVER_H
