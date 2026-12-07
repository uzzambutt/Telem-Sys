using System;
using System.Globalization;
using System.Threading;

namespace CubeSatGroundStation
{
    // Simulates a complete CubeSat flight profile (Pad -> Launch Climb -> Apogee -> Parachute Descent)
    // including occasional simulated RF fades seamlessly healed by 3x FEC with 0% sample loss!
    public sealed class MissionSimulator : IDisposable
    {
        public event Action<TelemetryPacket> PacketGenerated;
        public event Action<string> AckGenerated;

        private volatile bool _running;
        private Thread _thread;
        private readonly Random _rng = new Random();

        private uint _seq;
        private uint _fecTotal;
        private double _simTimeS;
        private double _baseAltAsl = 120.0;
        private double _tareOffsetM = 0.0;
        private double _qnhHpa = 1013.25;
        private int _rateHz = 15;
        private int _paLevel = 3;
        private double _prevAgl = 0.0;
        private double _smoothVs = 0.0;
        private double _lastDhtUpdateS = -10.0;
        private double _dhtTemp = 24.0;
        private double _dhtHum = 52.0;
        private double _yawDeg = 0.0;

        public bool IsRunning { get { return _running; } }

        public void Start(int rateHz)
        {
            Stop();
            _rateHz = Math.Max(2, Math.Min(20, rateHz));
            _seq = 0;
            _fecTotal = 0;
            _simTimeS = 4.0; // Start directly at launch liftoff for immediate dynamic Demo telemetry
            _tareOffsetM = 0.0;
            _prevAgl = 0.0;
            _smoothVs = 0.0;
            _yawDeg = 0.0;
            _lastDhtUpdateS = -10.0;
            _running = true;

            _thread = new Thread(SimLoop);
            _thread.IsBackground = true;
            _thread.Name = "CubeSatMissionSim";
            _thread.Start();
        }

        public void Stop()
        {
            _running = false;
            if (_thread != null && _thread.IsAlive)
            {
                try { _thread.Join(500); } catch { }
            }
            _thread = null;
        }

        public void HandleCommand(string cmd)
        {
            if (string.IsNullOrWhiteSpace(cmd)) return;
            string c = cmd.Trim();

            if (c.Equals("TARE", StringComparison.OrdinalIgnoreCase))
            {
                _tareOffsetM += _prevAgl;
                RaiseAck("{\"ack\":\"TARE\",\"sim\":true,\"sent\":true}");
            }
            else if (c.Equals("CALIB", StringComparison.OrdinalIgnoreCase))
            {
                _yawDeg = 0.0;
                RaiseAck("{\"ack\":\"CALIB\",\"sim\":true,\"sent\":true}");
            }
            else if (c.Equals("ALIGN_NOSE", StringComparison.OrdinalIgnoreCase))
            {
                RaiseAck("{\"ack\":\"ALIGN_NOSE\",\"sim\":true,\"sent\":true}");
            }
            else if (c.Equals("ROT90", StringComparison.OrdinalIgnoreCase))
            {
                RaiseAck("{\"ack\":\"ROT90\",\"sim\":true,\"sent\":true}");
            }
            else if (c.StartsWith("RATE:", StringComparison.OrdinalIgnoreCase))
            {
                int r;
                if (int.TryParse(c.Substring(5), NumberStyles.Integer, CultureInfo.InvariantCulture, out r))
                {
                    _rateHz = Math.Max(2, Math.Min(20, r));
                    RaiseAck(string.Format(CultureInfo.InvariantCulture, "{{\"ack\":\"RATE\",\"rate\":{0},\"sim\":true}}", _rateHz));
                }
            }
            else if (c.StartsWith("QNH:", StringComparison.OrdinalIgnoreCase))
            {
                double q;
                if (double.TryParse(c.Substring(4), NumberStyles.Float, CultureInfo.InvariantCulture, out q))
                {
                    if (q >= 850.0 && q <= 1100.0) _qnhHpa = q;
                    RaiseAck(string.Format(CultureInfo.InvariantCulture, "{{\"ack\":\"QNH\",\"qnh\":{0:F2},\"sim\":true}}", _qnhHpa));
                }
            }
            else if (c.StartsWith("PA:", StringComparison.OrdinalIgnoreCase))
            {
                string arg = c.Substring(3).Trim().ToUpperInvariant();
                if (arg == "MIN" || arg == "0") _paLevel = 0;
                else if (arg == "LOW" || arg == "1") _paLevel = 1;
                else if (arg == "HIGH" || arg == "2") _paLevel = 2;
                else if (arg == "MAX" || arg == "3") _paLevel = 3;
                RaiseAck(string.Format(CultureInfo.InvariantCulture, "{{\"ack\":\"PA\",\"pa\":{0},\"sim\":true}}", _paLevel));
            }
        }

        private void SimLoop()
        {
            while (_running)
            {
                double dt = 1.0 / _rateHz;
                _simTimeS += dt;
                _seq++;

                // 60-second repeating CubeSat flight mission:
                // 0-4s pad, 4-18s ascent to 165m apogee, 18-24s apogee coast, 24-56s parachute descent, 56-60s landed
                double phase = _simTimeS % 60.0;
                double targetAgl, rollDeg, pitchDeg, yawRateDps, vibG;

                if (phase < 4.0)
                {
                    targetAgl = 0.0;
                    rollDeg = 0.2 * Math.Sin(phase * 1.4);
                    pitchDeg = 0.2 * Math.Cos(phase * 1.2);
                    yawRateDps = 0.0;
                    vibG = 0.008;
                }
                else if (phase < 18.0)
                {
                    double u = (phase - 4.0) / 14.0;
                    targetAgl = 165.0 * (0.5 - 0.5 * Math.Cos(Math.PI * u));
                    rollDeg = 9.0 * Math.Sin(phase * 1.1);
                    pitchDeg = 22.0 * Math.Sin(Math.PI * u);
                    yawRateDps = 12.0 * Math.Sin(phase * 0.7);
                    vibG = 0.14 * Math.Sin(Math.PI * u) + 0.03;
                }
                else if (phase < 24.0)
                {
                    double u = phase - 18.0;
                    targetAgl = 165.0 - 1.2 * u;
                    rollDeg = 16.0 * Math.Sin(u * 0.9);
                    pitchDeg = 6.0 * Math.Cos(u * 0.8);
                    yawRateDps = 18.0;
                    vibG = 0.025;
                }
                else if (phase < 56.0)
                {
                    double u = (phase - 24.0) / 32.0;
                    targetAgl = 157.8 * (1.0 - u);
                    rollDeg = 14.0 * Math.Sin(phase * 0.85);
                    pitchDeg = -7.0 + 6.0 * Math.Cos(phase * 0.7);
                    yawRateDps = 10.0 * Math.Sin(phase * 0.35);
                    vibG = 0.035;
                }
                else
                {
                    targetAgl = 0.0;
                    rollDeg = 0.3;
                    pitchDeg = -0.2;
                    yawRateDps = 0.0;
                    vibG = 0.006;
                }

                double agl = Math.Max(-0.1, targetAgl - _tareOffsetM + NextNoise(0.018));
                double rawVs = (agl - _prevAgl) / dt;
                _smoothVs = 0.82 * _smoothVs + 0.18 * rawVs;
                double vspeed = _smoothVs;
                _prevAgl = agl;

                double asl = _baseAltAsl + agl + _tareOffsetM;
                double presHpa = _qnhHpa * Math.Pow(1.0 - (asl / 44330.0), 1.0 / 0.1903) + NextNoise(0.015);
                double bmpTemp = 24.8 - 0.0065 * agl + NextNoise(0.02);

                if (_simTimeS - _lastDhtUpdateS >= 2.0)
                {
                    _lastDhtUpdateS = _simTimeS;
                    _dhtTemp = Math.Round(24.0 - 0.0065 * agl + NextNoise(0.2));
                    _dhtHum = Math.Round(Math.Max(20.0, Math.Min(95.0, 52.0 + 0.04 * agl + NextNoise(0.6))));
                }

                _yawDeg += yawRateDps * dt;
                if (_yawDeg > 180.0) _yawDeg -= 360.0;
                if (_yawDeg < -180.0) _yawDeg += 360.0;

                double rollRad = rollDeg * Math.PI / 180.0;
                double pitchRad = pitchDeg * Math.PI / 180.0;
                double thrustFactor = (phase >= 4.0 && phase < 10.0) ? 1.45 : 1.0;

                // Matches verified aviation pitch sign (+ax = nose UP -> +pitch)
                double ax = Math.Sin(pitchRad) * thrustFactor + NextNoise(vibG * 0.25);
                double ay = Math.Sin(rollRad) * Math.Cos(pitchRad) * thrustFactor + NextNoise(vibG * 0.25);
                double az = Math.Cos(rollRad) * Math.Cos(pitchRad) * thrustFactor + NextNoise(vibG * 0.25);

                double gx = 10.0 * Math.Cos(_simTimeS * 0.85) + NextNoise(0.3);
                double gy = -8.0 * Math.Sin(_simTimeS * 0.7) + NextNoise(0.3);
                double gz = yawRateDps + NextNoise(0.25);

                double totalG = Math.Sqrt(ax * ax + ay * ay + az * az);
                double imuTemp = 30.4 + 0.4 * Math.Sin(_simTimeS * 0.05) + NextNoise(0.03);

                // Long-range ESP-NOW LR-250K RSSI + periodic FEC recovery demonstration (zero lost seqs!)
                double rssiWave = -46.0 - 0.16 * Math.Abs(agl) - 7.5 * Math.Sin(_simTimeS * 0.9) + (_paLevel - 3) * 3.5 + NextNoise(1.4);
                int rssi = (int)Math.Round(rssiWave);
                int fecHealed = (_seq == 12 || _seq == 26 || (_seq > 30 && (_seq % 22 == 0))) ? 1 : 0;
                if (fecHealed > 0) _fecTotal++;
                int rawLqi = Math.Max(82, Math.Min(100, (int)Math.Round(99.0 - 0.05 * Math.Abs(agl) - (fecHealed * 3))));

                TelemetryPacket pkt = new TelemetryPacket();
                pkt.LocalTime = DateTime.Now;
                pkt.Seq = _seq;
                pkt.EspUptimeMs = (ulong)(_simTimeS * 1000.0);
                pkt.BmpTempC = bmpTemp;
                pkt.PressureHpa = presHpa;
                pkt.AltitudeAslM = asl;
                pkt.AltitudeAglM = agl;
                pkt.VerticalSpeedMs = vspeed;
                pkt.DhtTempC = _dhtTemp;
                pkt.HumidityPct = _dhtHum;
                pkt.AxG = ax;
                pkt.AyG = ay;
                pkt.AzG = az;
                pkt.GxDps = gx;
                pkt.GyDps = gy;
                pkt.GzDps = gz;
                pkt.RollDeg = rollDeg;
                pkt.PitchDeg = pitchDeg;
                pkt.YawDeg = _yawDeg;
                pkt.TotalG = totalG;
                pkt.VibRmsG = Math.Max(0.002, vibG + NextNoise(0.005));
                pkt.ImuTempC = imuTemp;
                pkt.RfLqiPct = rawLqi;
                pkt.RssiDbm = rssi;
                pkt.FecHealed = fecHealed;
                pkt.FecTotal = _fecTotal;
                pkt.RfPaLevel = _paLevel;
                pkt.SensorHealthMask = 0x07;
                pkt.RateHz = _rateHz;
                pkt.SourceEndpoint = "CubeSat Mission Simulator (LR-250K + 3x FEC)";
                pkt.ComputeDerivedFields();

                Action<TelemetryPacket> handler = PacketGenerated;
                if (handler != null) handler(pkt);

                int sleepMs = Math.Max(40, (int)Math.Round(1000.0 / _rateHz));
                Thread.Sleep(sleepMs);
            }
        }

        private double NextNoise(double amplitude)
        {
            return (_rng.NextDouble() * 2.0 - 1.0) * amplitude;
        }

        private void RaiseAck(string json)
        {
            Action<string> h = AckGenerated;
            if (h != null) h(json);
        }

        public void Dispose()
        {
            Stop();
        }
    }
}
