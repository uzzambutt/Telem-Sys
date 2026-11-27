using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace UavGroundStation
{
    public sealed class TelemetryPacket
    {
        public DateTime LocalTime { get; set; }
        public uint Seq { get; set; }
        public ulong EspUptimeMs { get; set; }

        // BMP280
        public double BmpTempC { get; set; }
        public double PressureHpa { get; set; }
        public double AltitudeAslM { get; set; }
        public double AltitudeAglM { get; set; }
        public double VerticalSpeedMs { get; set; }

        // DHT11
        public double DhtTempC { get; set; }
        public double HumidityPct { get; set; }
        public double DewPointC { get; set; }

        // MPU6050
        public double AxG { get; set; }
        public double AyG { get; set; }
        public double AzG { get; set; }
        public double GxDps { get; set; }
        public double GyDps { get; set; }
        public double GzDps { get; set; }
        public double RollDeg { get; set; }
        public double PitchDeg { get; set; }
        public double YawDeg { get; set; }
        public double TotalG { get; set; }
        public double ImuTempC { get; set; }

        // GY-271 Magnetometer (QMC5883L / HMC5883L)
        public double MagXUt { get; set; }
        public double MagYUt { get; set; }
        public double MagZUt { get; set; }
        public double MagFieldUt { get; set; }
        public double HeadingDeg { get; set; }

        // ESP-NOW Long Range Link Metrics & Sensor Health
        public int RfLqiPct { get; set; }      // 0..100 % rolling packet link quality
        public int RssiDbm { get; set; }       // True per-packet RSSI in dBm (e.g. -48)
        public int RfPaLevel { get; set; }     // 0=MIN(8dBm), 1=LOW(14dBm), 2=HIGH(17dBm), 3=MAX(20dBm)
        public int SensorHealthMask { get; set; }
        public int RateHz { get; set; }

        public string SourceEndpoint { get; set; }
        public string RawPayload { get; set; }

        public bool BmpOk        { get { return (SensorHealthMask & 0x01) != 0; } }
        public bool DhtOk        { get { return (SensorHealthMask & 0x02) != 0; } }
        public bool MpuOk        { get { return (SensorHealthMask & 0x04) != 0; } }
        public bool MagOk        { get { return (SensorHealthMask & 0x08) != 0; } }
        public bool MagIsQmc     { get { return (SensorHealthMask & 0x10) != 0; } }
        public bool MagCalActive { get { return (SensorHealthMask & 0x20) != 0; } }

        public string RfPaName
        {
            get
            {
                switch (RfPaLevel)
                {
                    case 0: return "MIN";
                    case 1: return "LOW";
                    case 2: return "HIGH";
                    case 3: return "MAX";
                    default: return "LOW";
                }
            }
        }

        public string HeadingCardinal
        {
            get { return DegreesToCardinal(HeadingDeg); }
        }

        public TelemetryPacket()
        {
            LocalTime = DateTime.Now;
            SourceEndpoint = "";
            RawPayload = "";
            AzG = 1.0;
            TotalG = 1.0;
            PressureHpa = 1013.25;
            RfLqiPct = 100;
            RssiDbm = -50;
            RfPaLevel = 3;
            RateHz = 10;
        }

        public static string CsvHeader
        {
            get
            {
                return "LocalTime,Seq,EspUptime_ms,BMP_Temp_C,Pressure_hPa,Alt_ASL_m,Alt_AGL_m,VSpeed_ms," +
                       "DHT_Temp_C,Humidity_pct,DewPoint_C,Ax_g,Ay_g,Az_g,Gx_dps,Gy_dps,Gz_dps," +
                       "Roll_deg,Pitch_deg,Yaw_deg,Total_G,IMU_Temp_C," +
                       "MagX_uT,MagY_uT,MagZ_uT,MagField_uT,Heading_deg," +
                       "RF_LQI_pct,RF_RSSI_dBm,RF_TX_PWR,BMP_OK,DHT_OK,MPU_OK,MAG_OK,Rate_Hz";
            }
        }

        public static string TxtColumnsHeader
        {
            get
            {
                return string.Format(
                    CultureInfo.InvariantCulture,
                    "{0,-23} {1,5} {2,9} | {3,5} {4,7} {5,6} {6,6} {7,5} | {8,4} {9,4} | {10,6} {11,6} {12,6} | {13,5} {14,5} {15,5} {16,4} | {17,5} {18,5} {19,5} {20,5} {21,5} | {22,3} {23,4} {24,-4}",
                    "LocalTime", "Seq", "Uptime_ms",
                    "BmpT", "Pres", "AltASL", "AltAGL", "VSpd",
                    "DhtT", "Hum%",
                    "Ax_g", "Ay_g", "Az_g",
                    "Roll", "Ptch", "Yaw", "TotG",
                    "Hdg", "MagX", "MagY", "MagZ", "|B|",
                    "LQI", "RSSI", "Hlth");
            }
        }

        public string ToCsvRow()
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            return string.Format(
                inv,
                "{0},{1},{2},{3:F2},{4:F2},{5:F2},{6:F2},{7:F2},{8:F1},{9:F1},{10:F2}," +
                "{11:F3},{12:F3},{13:F3},{14:F2},{15:F2},{16:F2},{17:F2},{18:F2},{19:F2},{20:F2},{21:F2}," +
                "{22:F1},{23:F1},{24:F1},{25:F1},{26:F2}," +
                "{27},{28},{29},{30},{31},{32},{33},{34}",
                LocalTime.ToString("yyyy-MM-dd HH:mm:ss.fff", inv),
                Seq,
                EspUptimeMs,
                BmpTempC,
                PressureHpa,
                AltitudeAslM,
                AltitudeAglM,
                VerticalSpeedMs,
                DhtTempC,
                HumidityPct,
                DewPointC,
                AxG, AyG, AzG,
                GxDps, GyDps, GzDps,
                RollDeg, PitchDeg, YawDeg,
                TotalG,
                ImuTempC,
                MagXUt, MagYUt, MagZUt, MagFieldUt, HeadingDeg,
                RfLqiPct,
                RssiDbm,
                RfPaName,
                BmpOk ? 1 : 0,
                DhtOk ? 1 : 0,
                MpuOk ? 1 : 0,
                MagOk ? 1 : 0,
                RateHz
            );
        }

        public string ToTxtRow()
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            string health = (BmpOk ? "B" : "-") + (DhtOk ? "D" : "-") + (MpuOk ? "M" : "-") + (MagOk ? "G" : "-");
            return string.Format(
                inv,
                "{0,-23} {1,5} {2,9} | {3,5:F1} {4,7:F2} {5,6:F1} {6,6:F2} {7,5:F1} | {8,4:F1} {9,4:F0} | {10,6:F3} {11,6:F3} {12,6:F3} | {13,5:F1} {14,5:F1} {15,5:F1} {16,4:F2} | {17,5:F1} {18,5:F1} {19,5:F1} {20,5:F1} {21,5:F1} | {22,3} {23,4} {24,-4}",
                LocalTime.ToString("yyyy-MM-dd HH:mm:ss.fff", inv),
                Seq,
                EspUptimeMs,
                BmpTempC,
                PressureHpa,
                AltitudeAslM,
                AltitudeAglM,
                VerticalSpeedMs,
                DhtTempC,
                HumidityPct,
                AxG, AyG, AzG,
                RollDeg, PitchDeg, YawDeg,
                TotalG,
                HeadingDeg, MagXUt, MagYUt, MagZUt, MagFieldUt,
                RfLqiPct,
                RssiDbm,
                health);
        }

        public void ComputeDerivedFields()
        {
            if (TotalG <= 0.0001)
            {
                TotalG = Math.Sqrt(AxG * AxG + AyG * AyG + AzG * AzG);
            }
            if (MagFieldUt <= 0.0001 && (Math.Abs(MagXUt) > 0.001 || Math.Abs(MagYUt) > 0.001 || Math.Abs(MagZUt) > 0.001))
            {
                MagFieldUt = Math.Sqrt(MagXUt * MagXUt + MagYUt * MagYUt + MagZUt * MagZUt);
            }
            while (HeadingDeg < 0.0) HeadingDeg += 360.0;
            while (HeadingDeg >= 360.0) HeadingDeg -= 360.0;
            DewPointC = ComputeDewPoint(DhtTempC, HumidityPct);
        }

        public static string DegreesToCardinal(double deg)
        {
            string[] dirs = new string[] { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
            double norm = ((deg % 360.0) + 360.0) % 360.0;
            int idx = (int)Math.Floor((norm + 22.5) / 45.0) % 8;
            return dirs[idx];
        }

        public static double ComputeDewPoint(double tempC, double humidityPct)
        {
            if (humidityPct <= 1.0 || humidityPct > 100.0)
            {
                return tempC;
            }
            const double a = 17.625;
            const double b = 243.04;
            double gamma = Math.Log(humidityPct / 100.0) + (a * tempC) / (b + tempC);
            return (b * gamma) / (a - gamma);
        }

        public static bool TryParse(string rawLine, string source, out TelemetryPacket packet, out string ackMessage)
        {
            packet = null;
            ackMessage = null;

            if (string.IsNullOrWhiteSpace(rawLine))
            {
                return false;
            }

            string trimmed = rawLine.Trim();

            if (trimmed.StartsWith("{") && trimmed.EndsWith("}"))
            {
                Dictionary<string, string> fields = ParseFlatJson(trimmed);
                if (fields.Count == 0)
                {
                    return false;
                }

                string ackVal;
                if (fields.TryGetValue("ack", out ackVal))
                {
                    ackMessage = trimmed;
                    return false;
                }

                if (!fields.ContainsKey("seq") && !fields.ContainsKey("pres") && !fields.ContainsKey("ax"))
                {
                    return false;
                }

                TelemetryPacket p = new TelemetryPacket();
                p.LocalTime = DateTime.Now;
                p.SourceEndpoint = source ?? "";
                p.RawPayload = trimmed;

                p.Seq = GetUInt(fields, "seq", 0);
                p.EspUptimeMs = GetULong(fields, "ms", 0);

                p.BmpTempC = GetDouble(fields, "bmp_t", 0.0);
                p.PressureHpa = GetDouble(fields, "pres", 1013.25);
                p.AltitudeAslM = GetDouble(fields, "alt", 0.0);
                p.AltitudeAglM = GetDouble(fields, "agl", 0.0);
                p.VerticalSpeedMs = GetDouble(fields, "vs", 0.0);

                p.DhtTempC = GetDouble(fields, "dht_t", 0.0);
                p.HumidityPct = GetDouble(fields, "hum", 0.0);

                p.AxG = GetDouble(fields, "ax", 0.0);
                p.AyG = GetDouble(fields, "ay", 0.0);
                p.AzG = GetDouble(fields, "az", 1.0);
                p.GxDps = GetDouble(fields, "gx", 0.0);
                p.GyDps = GetDouble(fields, "gy", 0.0);
                p.GzDps = GetDouble(fields, "gz", 0.0);
                p.RollDeg = GetDouble(fields, "roll", 0.0);
                p.PitchDeg = GetDouble(fields, "pitch", 0.0);
                p.YawDeg = GetDouble(fields, "yaw", 0.0);
                p.TotalG = GetDouble(fields, "g", 0.0);
                p.ImuTempC = GetDouble(fields, "imu_t", 0.0);

                // GY-271 Magnetometer fields
                p.MagXUt = GetDouble(fields, "mx", 0.0);
                p.MagYUt = GetDouble(fields, "my", 0.0);
                p.MagZUt = GetDouble(fields, "mz", 0.0);
                p.MagFieldUt = GetDouble(fields, "mag_b", 0.0);
                p.HeadingDeg = GetDouble(fields, "hdg", 0.0);

                // ESP-NOW Long Range RF fields
                p.RfLqiPct = GetInt(fields, "lqi", 100);
                p.RssiDbm = GetInt(fields, "rssi", -50);
                p.RfPaLevel = GetInt(fields, "pa", 3);
                p.SensorHealthMask = GetInt(fields, "ok", 0x0F);
                p.RateHz = GetInt(fields, "rate", 10);

                p.ComputeDerivedFields();
                packet = p;
                return true;
            }

            return false;
        }

        private static Dictionary<string, string> ParseFlatJson(string json)
        {
            Dictionary<string, string> dict = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
            int i = 0;
            int n = json.Length;

            while (i < n && json[i] != '{') i++;
            if (i >= n) return dict;
            i++;

            while (i < n)
            {
                while (i < n && (char.IsWhiteSpace(json[i]) || json[i] == ',')) i++;
                if (i >= n || json[i] == '}') break;

                string key = ReadJsonToken(json, ref i);
                while (i < n && char.IsWhiteSpace(json[i])) i++;
                if (i >= n || json[i] != ':') break;
                i++;
                while (i < n && char.IsWhiteSpace(json[i])) i++;

                string val = ReadJsonToken(json, ref i);
                if (!string.IsNullOrEmpty(key))
                {
                    dict[key] = val;
                }
            }

            return dict;
        }

        private static string ReadJsonToken(string s, ref int idx)
        {
            int n = s.Length;
            if (idx >= n) return "";

            if (s[idx] == '"')
            {
                idx++;
                StringBuilder sb = new StringBuilder();
                while (idx < n)
                {
                    char c = s[idx++];
                    if (c == '\\' && idx < n)
                    {
                        sb.Append(s[idx++]);
                    }
                    else if (c == '"')
                    {
                        break;
                    }
                    else
                    {
                        sb.Append(c);
                    }
                }
                return sb.ToString();
            }

            int start = idx;
            while (idx < n && s[idx] != ',' && s[idx] != '}' && s[idx] != ':' && !char.IsWhiteSpace(s[idx]))
            {
                idx++;
            }
            return s.Substring(start, idx - start);
        }

        private static double GetDouble(Dictionary<string, string> d, string key, double def)
        {
            string s;
            double v;
            if (d.TryGetValue(key, out s) &&
                double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v) &&
                !double.IsNaN(v) && !double.IsInfinity(v))
            {
                return v;
            }
            return def;
        }

        private static int GetInt(Dictionary<string, string> d, string key, int def)
        {
            string s;
            int v;
            if (d.TryGetValue(key, out s) &&
                int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v))
            {
                return v;
            }
            return def;
        }

        private static uint GetUInt(Dictionary<string, string> d, string key, uint def)
        {
            string s;
            uint v;
            if (d.TryGetValue(key, out s) &&
                uint.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v))
            {
                return v;
            }
            return def;
        }

        private static ulong GetULong(Dictionary<string, string> d, string key, ulong def)
        {
            string s;
            ulong v;
            if (d.TryGetValue(key, out s) &&
                ulong.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v))
            {
                return v;
            }
            return def;
        }
    }
}
