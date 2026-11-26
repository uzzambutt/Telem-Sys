#ifndef GY271_DRIVER_H
#define GY271_DRIVER_H

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ============================================================================
//  Self-Contained Dual-Chip GY-271 Magnetometer Driver
//  - Auto-detects QMC5883L (I2C 0x0D, most common on modern GY-271 boards)
//  - Falls back to HMC5883L (I2C 0x1E, classic Honeywell GY-271 boards)
//  - Computes tilt-compensated magnetic heading (0..360 deg) using MPU6050 R/P
//  - Built-in non-blocking 10-second figure-8 hard-iron calibration
// ============================================================================

class Gy271Driver {
public:
    enum ChipType {
        CHIP_NONE = 0,
        CHIP_QMC5883L = 1,
        CHIP_HMC5883L = 2
    };

    float mx, my, mz;          // Calibrated magnetic flux density in microtesla (uT)
    float fieldUt;             // Total magnetic field magnitude |B| in uT
    float headingDeg;          // Tilt-compensated magnetic heading (0..359.99 deg)

    Gy271Driver()
        : mx(0), my(0), mz(0),
          fieldUt(0), headingDeg(0),
          _wire(nullptr),
          _chip(CHIP_NONE),
          _addr(0),
          _healthy(false),
          _errorCount(0),
          _offX(0), _offY(0), _offZ(0),
          _scaleX(1.0f), _scaleY(1.0f), _scaleZ(1.0f),
          _calibrating(false),
          _calEndMs(0),
          _minX(1e6f), _maxX(-1e6f),
          _minY(1e6f), _maxY(-1e6f),
          _minZ(1e6f), _maxZ(-1e6f) {}

    bool begin(TwoWire &wire = Wire) {
        _wire = &wire;
        _healthy = false;
        _chip = CHIP_NONE;
        _errorCount = 0;

        if (initQmc5883l()) {
            _chip = CHIP_QMC5883L;
            _addr = 0x0D;
            _healthy = true;
            return true;
        }
        if (initHmc5883l()) {
            _chip = CHIP_HMC5883L;
            _addr = 0x1E;
            _healthy = true;
            return true;
        }
        return false;
    }

    bool isHealthy() const { return _healthy; }
    bool isQmc5883l() const { return _chip == CHIP_QMC5883L; }
    bool isCalibrating() const { return _calibrating; }
    uint8_t address() const { return _addr; }

    const char *chipName() const {
        if (_chip == CHIP_QMC5883L) return "QMC5883L";
        if (_chip == CHIP_HMC5883L) return "HMC5883L";
        return "NONE";
    }

    // Start non-blocking hard-iron/soft-iron calibration.
    // Rotate the UAV smoothly through all axes (figure-8) during durationMs.
    void startCalibration(unsigned long durationMs = 10000) {
        if (!_healthy) return;
        _calibrating = true;
        _calEndMs = millis() + durationMs;
        _minX = _minY = _minZ =  1e6f;
        _maxX = _maxY = _maxZ = -1e6f;
    }

    // Call periodically (~40 Hz) with latest MPU6050 roll & pitch in degrees
    bool update(float rollDeg, float pitchDeg, float declinationDeg = 0.0f) {
        if (!_wire || _chip == CHIP_NONE) return false;

        float rawX = 0.0f, rawY = 0.0f, rawZ = 0.0f;
        bool ok = (_chip == CHIP_QMC5883L)
                    ? readQmc5883l(rawX, rawY, rawZ)
                    : readHmc5883l(rawX, rawY, rawZ);

        if (!ok) {
            _errorCount++;
            if (_errorCount >= 6) {
                _healthy = false;
            }
            return false;
        }

        _errorCount = 0;
        _healthy = true;

        // Track min/max during active figure-8 calibration window
        if (_calibrating) {
            if (rawX < _minX) _minX = rawX;
            if (rawX > _maxX) _maxX = rawX;
            if (rawY < _minY) _minY = rawY;
            if (rawY > _maxY) _maxY = rawY;
            if (rawZ < _minZ) _minZ = rawZ;
            if (rawZ > _maxZ) _maxZ = rawZ;

            if ((long)(millis() - _calEndMs) >= 0) {
                finishCalibration();
            }
        }

        mx = (rawX - _offX) * _scaleX;
        my = (rawY - _offY) * _scaleY;
        mz = (rawZ - _offZ) * _scaleZ;
        fieldUt = sqrtf(mx * mx + my * my + mz * mz);

        // Tilt-compensated compass heading using MPU6050 roll & pitch
        float r = rollDeg * 0.0174532925f;
        float p = pitchDeg * 0.0174532925f;
        float cosR = cosf(r), sinR = sinf(r);
        float cosP = cosf(p), sinP = sinf(p);

        float xh = mx * cosP + mz * sinP;
        float yh = mx * sinR * sinP + my * cosR - mz * sinR * cosP;

        float hdg = atan2f(-yh, xh) * 57.2957795f + declinationDeg;
        while (hdg < 0.0f)    hdg += 360.0f;
        while (hdg >= 360.0f) hdg -= 360.0f;
        headingDeg = hdg;
        return true;
    }

private:
    TwoWire *_wire;
    ChipType _chip;
    uint8_t _addr;
    bool _healthy;
    uint8_t _errorCount;

    float _offX, _offY, _offZ;
    float _scaleX, _scaleY, _scaleZ;

    bool _calibrating;
    unsigned long _calEndMs;
    float _minX, _maxX, _minY, _maxY, _minZ, _maxZ;

    bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
        _wire->beginTransmission(addr);
        _wire->write(reg);
        _wire->write(val);
        return (_wire->endTransmission(true) == 0);
    }

    bool initQmc5883l() {
        const uint8_t addr = 0x0D;
        _wire->beginTransmission(addr);
        if (_wire->endTransmission(true) != 0) return false;

        // Soft reset + SET/RESET period register
        writeReg(addr, 0x0A, 0x80);
        delay(10);
        if (!writeReg(addr, 0x0B, 0x01)) return false;
        // CTRL1: Continuous (01), ODR=200Hz (11), RNG=8G (01), OSR=512 (00) => 0x1D
        if (!writeReg(addr, 0x09, 0x1D)) return false;
        delay(10);
        return true;
    }

    bool initHmc5883l() {
        const uint8_t addr = 0x1E;
        // Verify identification registers 0x0A..0x0C == 'H','4','3'
        _wire->beginTransmission(addr);
        _wire->write((uint8_t)0x0A);
        if (_wire->endTransmission(false) != 0) return false;
        if (_wire->requestFrom(addr, (uint8_t)3) != 3) return false;
        uint8_t idA = _wire->read();
        uint8_t idB = _wire->read();
        uint8_t idC = _wire->read();
        if (idA != 'H' || idB != '4' || idC != '3') return false;

        // CRA: 8-sample average, 30 Hz output rate (0x74)
        if (!writeReg(addr, 0x00, 0x74)) return false;
        // CRB: Gain +/- 1.3 Ga (1090 LSB/Ga = 10.9 LSB/uT) -> 0x20
        if (!writeReg(addr, 0x01, 0x20)) return false;
        // MODE: Continuous measurement -> 0x00
        if (!writeReg(addr, 0x02, 0x00)) return false;
        delay(10);
        return true;
    }

    bool readQmc5883l(float &ux, float &uy, float &uz) {
        _wire->beginTransmission((uint8_t)0x0D);
        _wire->write((uint8_t)0x00);
        if (_wire->endTransmission(false) != 0) return false;
        if (_wire->requestFrom((uint8_t)0x0D, (uint8_t)6) != 6) return false;

        // QMC5883L is little-endian: X_L, X_H, Y_L, Y_H, Z_L, Z_H
        uint8_t xl = _wire->read(), xh = _wire->read();
        uint8_t yl = _wire->read(), yh = _wire->read();
        uint8_t zl = _wire->read(), zh = _wire->read();

        int16_t rx = (int16_t)((xh << 8) | xl);
        int16_t ry = (int16_t)((yh << 8) | yl);
        int16_t rz = (int16_t)((zh << 8) | zl);

        // At +/-8 Gauss range: 3000 LSB/Gauss = 30.0 LSB/uT
        ux = rx / 30.0f;
        uy = ry / 30.0f;
        uz = rz / 30.0f;
        return true;
    }

    bool readHmc5883l(float &ux, float &uy, float &uz) {
        _wire->beginTransmission((uint8_t)0x1E);
        _wire->write((uint8_t)0x03);
        if (_wire->endTransmission(false) != 0) return false;
        if (_wire->requestFrom((uint8_t)0x1E, (uint8_t)6) != 6) return false;

        // HMC5883L is big-endian in X, Z, Y register order!
        int16_t rx = (int16_t)((_wire->read() << 8) | _wire->read());
        int16_t rz = (int16_t)((_wire->read() << 8) | _wire->read());
        int16_t ry = (int16_t)((_wire->read() << 8) | _wire->read());

        // At +/-1.3 Gauss range: 1090 LSB/Gauss = 10.9 LSB/uT
        ux = rx / 10.9f;
        uy = ry / 10.9f;
        uz = rz / 10.9f;
        return true;
    }

    void finishCalibration() {
        _calibrating = false;
        float spanX = (_maxX - _minX) * 0.5f;
        float spanY = (_maxY - _minY) * 0.5f;
        float spanZ = (_maxZ - _minZ) * 0.5f;

        if (spanX > 5.0f && spanY > 5.0f && spanZ > 5.0f) {
            _offX = (_maxX + _minX) * 0.5f;
            _offY = (_maxY + _minY) * 0.5f;
            _offZ = (_maxZ + _minZ) * 0.5f;

            float avgSpan = (spanX + spanY + spanZ) / 3.0f;
            _scaleX = avgSpan / spanX;
            _scaleY = avgSpan / spanY;
            _scaleZ = avgSpan / spanZ;
        }
    }
};

#endif // GY271_DRIVER_H
