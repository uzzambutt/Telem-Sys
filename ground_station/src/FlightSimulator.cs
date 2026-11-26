using System;
using System.Globalization;
using System.Threading;

namespace UavGroundStation
{
    public sealed class FlightSimulator : IDisposable
    {
        public event Action<TelemetryPacket> PacketGenerated;
        public event Action<string> AckGenerated;

        private volatile bool _running;
        private Thread _thread;
        private readonly Random _rng = new Random();

        private uint _seq;
        private double _simTimeS;
        private double _baseAltAsl = 120.0;
        private double _tareOffsetM = 0.0;
        private double _qnhHpa = 1013.25;
        private int _rateHz = 10;
        private double _prevAgl = 0.0;
        private double _lastDhtUpdateS = -10.0;
        private double _dhtTemp = 26.0;
        private double _dhtHum = 54.0;
        private double _yawDeg = 0.0;

        public bool IsRunning { get { return _running; } }

        public void Start(int rateHz)
        {
            Stop();
            _rateHz = Math.Max(1, Math.Min(25, rateHz));
            _seq = 0;
            _simTimeS = 0.0;
            _tareOffsetM = 0.0;
            _prevAgl = 0.0;
            _yawDeg = 0.0;
            _lastDhtUpdateS = -10.0;
            _running = true;

            _thread = new Thread(SimLoop);
            _thread.IsBackground = true;
            _thread.Name = "UavFlightSim";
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
                RaiseAck("{\"ack\":\"TARE\",\"sim\":true,\"ok\":true}");
            }
            else if (c.Equals("CALIB", StringComparison.OrdinalIgnoreCase))
            {
                _yawDeg = 0.0;
                RaiseAck("{\"ack\":\"CALIB\",\"sim\":true,\"ok\":true}");
            }
            else if (c.StartsWith("RATE:", StringComparison.OrdinalIgnoreCase))
            {
                int r;
                if (int.TryParse(c.Substring(5), NumberStyles.Integer, CultureInfo.InvariantCulture, out r))
                {
                    _rateHz = Math.Max(1, Math.Min(25, r));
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
        }

        private void SimLoop()
        {
            while (_running)
            {
                double dt = 1.0 / _rateHz;
                _simTimeS += dt;
                _seq++;

                // Realistic 60-second repeating flight profile:
                // 0-5s: pad idle, 5-20s: climb to 48m, 20-45s: banked cruise turns, 45-58s: descent, 58-60s: settle
                double phase = _simTimeS % 60.0;
                double targetAgl;
                double rollDeg;
                double pitchDeg;
                double yawRateDps;

                if (phase < 5.0)
                {
                    targetAgl = 0.0;
                    rollDeg = 0.4 * Math.Sin(phase * 1.3);
                    pitchDeg = 0.3 * Math.Cos(phase * 1.1);
                    yawRateDps = 0.0;
                }
                else if (phase < 20.0)
                {
                    double u = (phase - 5.0) / 15.0;
                    targetAgl = 48.0 * (0.5 - 0.5 * Math.Cos(Math.PI * u));
                    rollDeg = 6.0 * Math.Sin(phase * 0.7);
                    pitchDeg = 12.0 * Math.Sin(Math.PI * u);
                    yawRateDps = 4.0 * Math.Sin(phase * 0.5);
                }
                else if (phase < 45.0)
                {
                    double u = phase - 20.0;
                    targetAgl = 48.0 + 4.5 * Math.Sin(u * 0.45);
                    rollDeg = 24.0 * Math.Sin(u * 0.50);
                    pitchDeg = 5.5 * Math.Cos(u * 0.45);
                    yawRateDps = 14.0 * Math.Sin(u * 0.50);
                }
                else if (phase < 58.0)
                {
                    double u = (phase - 45.0) / 13.0;
                    targetAgl = 48.0 * (0.5 + 0.5 * Math.Cos(Math.PI * u));
                    rollDeg = 4.0 * Math.Sin(phase * 0.9);
                    pitchDeg = -8.0 * Math.Sin(Math.PI * u);
                    yawRateDps = -3.0;
                }
                else
                {
                    targetAgl = 0.0;
                    rollDeg = 0.2;
                    pitchDeg = -0.2;
                    yawRateDps = 0.0;
                }

                double agl = Math.Max(-0.3, targetAgl - _tareOffsetM + NextNoise(0.08));
                double vspeed = (agl - _prevAgl) / dt;
                _prevAgl = agl;

                double asl = _baseAltAsl + agl + _tareOffsetM;
                double presHpa = _qnhHpa * Math.Pow(1.0 - (asl / 44330.0), 1.0 / 0.1903) + NextNoise(0.03);
                double bmpTemp = 26.4 - 0.0065 * agl + NextNoise(0.04);

                // DHT11 updates every 2.0 seconds (matching real hardware quantization)
                if (_simTimeS - _lastDhtUpdateS >= 2.0)
                {
                    _lastDhtUpdateS = _simTimeS;
                    _dhtTemp = Math.Round(26.0 - 0.0065 * agl + NextNoise(0.3));
                    _dhtHum = Math.Round(Math.Max(20.0, Math.Min(95.0, 54.0 + 0.08 * agl + NextNoise(0.8))));
                }

                _yawDeg += yawRateDps * dt;
                if (_yawDeg > 180.0) _yawDeg -= 360.0;
                if (_yawDeg < -180.0) _yawDeg += 360.0;

                double rollRad = rollDeg * Math.PI / 180.0;
                double pitchRad = pitchDeg * Math.PI / 180.0;
                double liftFactor = 1.0 + 0.12 * Math.Abs(Math.Sin(rollRad)) + 0.025 * Math.Max(-3.0, Math.Min(3.0, vspeed));

                double ax = -Math.Sin(pitchRad) * liftFactor + NextNoise(0.015);
                double ay = Math.Sin(rollRad) * Math.Cos(pitchRad) * liftFactor + NextNoise(0.015);
                double az = Math.Cos(rollRad) * Math.Cos(pitchRad) * liftFactor + NextNoise(0.02);

                double gx = 12.0 * Math.Cos(_simTimeS * 0.5) + NextNoise(0.4);
                double gy = -5.0 * Math.Sin(_simTimeS * 0.45) + NextNoise(0.4);
                double gz = yawRateDps + NextNoise(0.3);

                double totalG = Math.Sqrt(ax * ax + ay * ay + az * az);
                double imuTemp = 31.2 + 0.6 * Math.Sin(_simTimeS * 0.05) + NextNoise(0.05);
                int rssi = (int)Math.Round(-44.0 - 0.35 * Math.Abs(agl) + NextNoise(1.5));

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
                pkt.ImuTempC = imuTemp;
                pkt.RssiDbm = rssi;
                pkt.SensorHealthMask = 7;
                pkt.RateHz = _rateHz;
                pkt.SourceEndpoint = "Built-in Flight Simulator";
                pkt.ComputeDerivedFields();

                CultureInfo inv = CultureInfo.InvariantCulture;
                pkt.RawPayload = string.Format(
                    inv,
                    "{{\"seq\":{0},\"ms\":{1},\"bmp_t\":{2:F2},\"pres\":{3:F2},\"alt\":{4:F2},\"agl\":{5:F2},\"vs\":{6:F2},\"dht_t\":{7:F1},\"hum\":{8:F1},\"ax\":{9:F3},\"ay\":{10:F3},\"az\":{11:F3},\"gx\":{12:F2},\"gy\":{13:F2},\"gz\":{14:F2},\"roll\":{15:F2},\"pitch\":{16:F2},\"yaw\":{17:F2},\"g\":{18:F2},\"imu_t\":{19:F2},\"rssi\":{20},\"ok\":7,\"rate\":{21}}}",
                    pkt.Seq, pkt.EspUptimeMs, pkt.BmpTempC, pkt.PressureHpa, pkt.AltitudeAslM, pkt.AltitudeAglM, pkt.VerticalSpeedMs,
                    pkt.DhtTempC, pkt.HumidityPct, pkt.AxG, pkt.AyG, pkt.AzG, pkt.GxDps, pkt.GyDps, pkt.GzDps,
                    pkt.RollDeg, pkt.PitchDeg, pkt.YawDeg, pkt.TotalG, pkt.ImuTempC, pkt.RssiDbm, pkt.RateHz);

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
