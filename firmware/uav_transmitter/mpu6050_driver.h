#ifndef MPU6050_DRIVER_H
#define MPU6050_DRIVER_H

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ============================================================================
//  Self-Contained MPU6050 I2C Driver (No external MPU6050 library required)
//  - Auto-detects I2C address 0x68 or 0x69
//  - Supports genuine InvenSense MPU6050 and common compatible clones
//  - 44 Hz DLPF for UAV vibration suppression
//  - Full 3D Arbitrary-Orientation Alignment:
//      R_mount = R_z(yawOffsetDeg) * R_level
//    1) Startup/Cal IMU locks ANY gravity orientation (flat, tilted, vertical,
//       upside-down) to Body (0, 0, +1g), Roll=0, Pitch=0, Yaw=0.
//    2) Set Nose (alignNoseFromPitchUp) OR Rot 90 deg rotates horizontal X/Y
//       axes so placing the gyro SIDE, BACK, or ANY 360-deg angle forward
//       aligns pitch & roll axes cleanly (both accel and gyro rotated together).
// ============================================================================

class Mpu6050Driver {
public:
    float ax, ay, az;           // Body-frame acceleration in g (0, 0, +1 at zero pose)
    float gx, gy, gz;           // Body-frame angular rate in deg/s
    float tempC;                // Die temperature in deg C
    float roll, pitch, yaw;     // Attitude in degrees (0, 0, 0 at zero pose)
    float totalG;               // Magnitude of acceleration vector in g

    float calRawGx, calRawGy, calRawGz;

    Mpu6050Driver()
        : ax(0), ay(0), az(1.0f),
          gx(0), gy(0), gz(0),
          tempC(0),
          roll(0), pitch(0), yaw(0),
          totalG(1.0f),
          calRawGx(0), calRawGy(0), calRawGz(1.0f),
          _wire(nullptr),
          _addr(0x68),
          _healthy(false),
          _calibrated(false),
          _filterSeeded(false),
          _errorCount(0),
          _lastUpdateUs(0),
          _gxBias(0), _gyBias(0), _gzBias(0),
          _yawOffsetDeg(0.0f) {
        setIdentityLevelRotation();
        rebuildCombinedRotation();
    }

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
    bool isCalibrated() const { return _calibrated; }
    uint8_t address() const { return _addr; }
    float yawOffsetDeg() const { return _yawOffsetDeg; }

    // Set horizontal mounting rotation around body Z axis (degrees, e.g. 0, 90, 180, 270).
    // Preserves the gravity-leveling matrix _rLevel and immediately updates accel + gyro mapping.
    void setYawOffsetDeg(float deg) {
        while (deg < 0.0f)    deg += 360.0f;
        while (deg >= 360.0f) deg -= 360.0f;
        _yawOffsetDeg = deg;
        rebuildCombinedRotation();
        _filterSeeded = false; // Re-seed Roll/Pitch immediately from rotated frame
    }

    // Step horizontal mounting rotation by +90 deg (snapped cleanly to 0, 90, 180, 270).
    float rotateYaw90() {
        int quad = ((int)lroundf(_yawOffsetDeg / 90.0f) + 1) % 4;
        if (quad < 0) quad += 4;
        setYawOffsetDeg(quad * 90.0f);
        return _yawOffsetDeg;
    }

    // Captures gyro zero-rate bias AND computes 3x3 gravity-leveling matrix _rLevel
    // so the current arbitrary 3D orientation becomes (0, 0, +1g), Roll=0, Pitch=0, Yaw=0.
    // Preserves the configured horizontal _yawOffsetDeg!
    bool calibrate(int samples = 250) {
        if (!_wire || !_healthy) return false;

        double sumAx = 0.0, sumAy = 0.0, sumAz = 0.0;
        double sumGx = 0.0, sumGy = 0.0, sumGz = 0.0;
        int valid = 0;

        for (int i = 0; i < samples; i++) {
            int16_t rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz;
            if (readRaw(rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz)) {
                sumAx += rawAx / ACCEL_SCALE;
                sumAy += rawAy / ACCEL_SCALE;
                sumAz += rawAz / ACCEL_SCALE;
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

        _gxBias = (float)(sumGx / valid);
        _gyBias = (float)(sumGy / valid);
        _gzBias = (float)(sumGz / valid);

        float avgAx = (float)(sumAx / valid);
        float avgAy = (float)(sumAy / valid);
        float avgAz = (float)(sumAz / valid);
        calRawGx = avgAx;
        calRawGy = avgAy;
        calRawGz = avgAz;

        float norm = sqrtf(avgAx * avgAx + avgAy * avgAy + avgAz * avgAz);
        if (norm > 0.2f) {
            buildLevelRotation(avgAx / norm, avgAy / norm, avgAz / norm);
        } else {
            setIdentityLevelRotation();
        }
        rebuildCombinedRotation();

        ax = 0.0f;
        ay = 0.0f;
        az = 1.0f;
        totalG = 1.0f;
        roll = 0.0f;
        pitch = 0.0f;
        yaw = 0.0f;
        _calibrated = true;
        _filterSeeded = true;
        _lastUpdateUs = micros();
        return true;
    }

    // Auto-detects the forward NOSE axis for ANY 360-deg horizontal mounting angle!
    // Usage: After level startup/Cal IMU, tilt the UAV's NOSE UP ~25-35 deg and call this.
    // The leveled horizontal gravity projection points straight along the true nose axis,
    // so yawOffset = -atan2(aLy, aLx) aligns nose -> +X (pitch up = +pitch, roll = 0).
    bool alignNoseFromPitchUp(int samples = 60) {
        if (!_wire || !_healthy) return false;

        double sumAx = 0.0, sumAy = 0.0, sumAz = 0.0;
        int valid = 0;

        for (int i = 0; i < samples; i++) {
            int16_t rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz;
            if (readRaw(rawAx, rawAy, rawAz, rawTemp, rawGx, rawGy, rawGz)) {
                sumAx += rawAx / ACCEL_SCALE;
                sumAy += rawAy / ACCEL_SCALE;
                sumAz += rawAz / ACCEL_SCALE;
                valid++;
            }
            delay(3);
        }
        if (valid < samples / 2) return false;

        float sax = (float)(sumAx / valid);
        float say = (float)(sumAy / valid);
        float saz = (float)(sumAz / valid);

        // Apply only the gravity-leveling matrix _rLevel (pre-yaw)
        float aLx = _rLevel[0][0] * sax + _rLevel[0][1] * say + _rLevel[0][2] * saz;
        float aLy = _rLevel[1][0] * sax + _rLevel[1][1] * say + _rLevel[1][2] * saz;

        // Require at least ~12 deg nose-up tilt (horiz >= 0.20g) so flat noise can't corrupt it
        float horiz = sqrtf(aLx * aLx + aLy * aLy);
        if (horiz < 0.20f) {
            return false;
        }

        // Rotate horizontal vector (aLx, aLy) onto (+horiz, 0) => psi = -atan2(aLy, aLx)
        float psiDeg = -atan2f(aLy, aLx) * 57.2957795f;
        setYawOffsetDeg(psiDeg);
        return true;
    }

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

        float sax = rawAx / ACCEL_SCALE;
        float say = rawAy / ACCEL_SCALE;
        float saz = rawAz / ACCEL_SCALE;

        float sgx = (rawGx / GYRO_SCALE) - _gxBias;
        float sgy = (rawGy / GYRO_SCALE) - _gyBias;
        float sgz = (rawGz / GYRO_SCALE) - _gzBias;

        // Rotate both accel and gyro into the aligned UAV body frame via R_mount = R_z * R_level
        ax = _r[0][0] * sax + _r[0][1] * say + _r[0][2] * saz;
        ay = _r[1][0] * sax + _r[1][1] * say + _r[1][2] * saz;
        az = _r[2][0] * sax + _r[2][1] * say + _r[2][2] * saz;

        gx = _r[0][0] * sgx + _r[0][1] * sgy + _r[0][2] * sgz;
        gy = _r[1][0] * sgx + _r[1][1] * sgy + _r[1][2] * sgz;
        gz = _r[2][0] * sgx + _r[2][1] * sgy + _r[2][2] * sgz;

        tempC = (rawTemp / 340.0f) + 36.53f;
        totalG = sqrtf(ax * ax + ay * ay + az * az);

        // Aviation sign convention (+X forward, +Y left wing, +Z up):
        //   Pitch nose UP   -> ax > 0, gy < 0 -> +pitch (aircraft symbol into SKY)
        //   Pitch nose DOWN -> ax < 0, gy > 0 -> -pitch (aircraft symbol into GROUND)
        float accelRoll  = atan2f(ay, az) * 57.2957795f;
        float accelPitch = atan2f(ax, sqrtf(ay * ay + az * az)) * 57.2957795f;

        if (!_filterSeeded) {
            roll = accelRoll;
            pitch = accelPitch;
            yaw = 0.0f;
            _filterSeeded = true;
        } else {
            float blendAlpha = (totalG > 0.65f && totalG < 1.35f) ? alpha : 0.995f;

            float predRoll = roll + gx * dt;
            float rollErr = accelRoll - predRoll;
            if (rollErr > 180.0f)  rollErr -= 360.0f;
            if (rollErr < -180.0f) rollErr += 360.0f;
            roll = predRoll + (1.0f - blendAlpha) * rollErr;
            if (roll > 180.0f)  roll -= 360.0f;
            if (roll < -180.0f) roll += 360.0f;

            pitch = blendAlpha * (pitch - gy * dt) + (1.0f - blendAlpha) * accelPitch;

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
    bool _calibrated;
    bool _filterSeeded;
    uint8_t _errorCount;
    unsigned long _lastUpdateUs;

    float _gxBias, _gyBias, _gzBias;
    float _yawOffsetDeg;
    float _rLevel[3][3]; // Gravity-leveling rotation (sensor -> leveled Z-up)
    float _r[3][3];      // Combined rotation R = R_z(_yawOffsetDeg) * _rLevel

    void setIdentityLevelRotation() {
        _rLevel[0][0] = 1.0f; _rLevel[0][1] = 0.0f; _rLevel[0][2] = 0.0f;
        _rLevel[1][0] = 0.0f; _rLevel[1][1] = 1.0f; _rLevel[1][2] = 0.0f;
        _rLevel[2][0] = 0.0f; _rLevel[2][1] = 0.0f; _rLevel[2][2] = 1.0f;
    }

    void buildLevelRotation(float ux, float uy, float uz) {
        if (uz < -0.9995f) {
            _rLevel[0][0] =  1.0f; _rLevel[0][1] =  0.0f; _rLevel[0][2] =  0.0f;
            _rLevel[1][0] =  0.0f; _rLevel[1][1] = -1.0f; _rLevel[1][2] =  0.0f;
            _rLevel[2][0] =  0.0f; _rLevel[2][1] =  0.0f; _rLevel[2][2] = -1.0f;
            return;
        }

        float f = 1.0f / (1.0f + uz);
        _rLevel[0][0] = 1.0f - f * ux * ux;
        _rLevel[0][1] = -f * ux * uy;
        _rLevel[0][2] = -ux;

        _rLevel[1][0] = -f * ux * uy;
        _rLevel[1][1] = 1.0f - f * uy * uy;
        _rLevel[1][2] = -uy;

        _rLevel[2][0] = ux;
        _rLevel[2][1] = uy;
        _rLevel[2][2] = uz;
    }

    void rebuildCombinedRotation() {
        float rad = _yawOffsetDeg * 0.0174532925f;
        float c = cosf(rad);
        float s = sinf(rad);

        // R = R_z(rad) * R_level
        for (int col = 0; col < 3; col++) {
            float l0 = _rLevel[0][col];
            float l1 = _rLevel[1][col];
            _r[0][col] = c * l0 - s * l1;
            _r[1][col] = s * l0 + c * l1;
            _r[2][col] = _rLevel[2][col];
        }
    }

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
        return (who == 0x68 || who == 0x69 || who == 0x70 || who == 0x71 || who == 0x72 || who == 0x98);
    }

    bool configureRegisters() {
        if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;
        delay(20);
        if (!writeReg(REG_SMPLRT_DIV, 0x04)) return false;
        if (!writeReg(REG_CONFIG, 0x03)) return false;
        if (!writeReg(REG_GYRO_CONFIG, 0x08)) return false;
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
