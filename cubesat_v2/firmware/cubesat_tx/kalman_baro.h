#ifndef KALMAN_BARO_H
#define KALMAN_BARO_H

#include <math.h>

// ============================================================================
//  Lightweight 2-State Constant-Velocity 1D Kalman Filter for BMP280 Altimetry
//  State x = [ altitude (m), vertical_speed (m/s) ]^T
//  Smooths barometric quantization & wind/propwash noise while tracking true
//  CubeSat climb/apogee/descent with minimal lag.
// ============================================================================

class KalmanBaro {
public:
    float altM;
    float vspeedMs;

    KalmanBaro() : altM(0.0f), vspeedMs(0.0f), _seeded(false) {
        reset(0.0f);
    }

    void reset(float initialAltM) {
        altM = initialAltM;
        vspeedMs = 0.0f;
        _p00 = 1.0f; _p01 = 0.0f;
        _p10 = 0.0f; _p11 = 1.0f;
        _seeded = true;
    }

    void update(float measuredAltM, float dt) {
        if (isnan(measuredAltM) || isinf(measuredAltM)) return;
        if (!_seeded || dt <= 0.001f || dt > 2.0f) {
            reset(measuredAltM);
            return;
        }

        // Process noise (acceleration variance) & BMP280 measurement variance
        const float qAccel = 1.6f;     // (m/s^2)^2 responsiveness to climb/descent
        const float rMeas  = 0.12f;    // m^2 barometric noise floor

        // 1. Predict state
        float altPred = altM + vspeedMs * dt;
        float vsPred  = vspeedMs;

        // Predict covariance P = F P F^T + Q
        float dt2 = dt * dt;
        float dt3 = dt2 * dt;
        float dt4 = dt2 * dt2;

        float p00 = _p00 + dt * (_p10 + _p01) + dt2 * _p11 + 0.25f * dt4 * qAccel;
        float p01 = _p01 + dt * _p11 + 0.5f * dt3 * qAccel;
        float p10 = _p10 + dt * _p11 + 0.5f * dt3 * qAccel;
        float p11 = _p11 + dt2 * qAccel;

        // 2. Innovation & Kalman gain
        float y = measuredAltM - altPred;
        float s = p00 + rMeas;
        float k0 = p00 / s;
        float k1 = p10 / s;

        // 3. Update state & covariance
        altM     = altPred + k0 * y;
        vspeedMs = vsPred  + k1 * y;

        _p00 = (1.0f - k0) * p00;
        _p01 = (1.0f - k0) * p01;
        _p10 = p10 - k1 * p00;
        _p11 = p11 - k1 * p01;
    }

private:
    bool _seeded;
    float _p00, _p01, _p10, _p11;
};

#endif // KALMAN_BARO_H
