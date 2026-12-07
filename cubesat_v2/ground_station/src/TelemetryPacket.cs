using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace CubeSatGroundStation
{
    public sealed class TelemetryPacket
    {
        public DateTime LocalTime { get; set; }
        public uint Seq { get; set; }
        public ulong EspUptimeMs { get; set; }

        // BMP280 (Kalman-filtered Altitude & VSpeed)
        public double BmpTempC { get; set; }
        public double PressureHpa { get; set; }
        public double AltitudeAslM { get; set; }
        public double AltitudeAglM { get; set; }
        public double VerticalSpeedMs { get; set; }

        // DHT11
        public double DhtTempC { get; set; }
        public double HumidityPct { get; set; }
        public double DewPointC { get; set; }

        // MPU6050 (100 Hz 3D Aligned IMU + RMS Vibration)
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
        public double VibRmsG { get; set; }
        public double ImuTempC { get; set; }

        // ESP-NOW LR-250K + 3x FEC Link Metrics (No Magnetometer)
        public int RfLqiPct { get; set; }
        public int RssiDbm { get; set; }
        public int FecHealed { get; set; }       // 1 if this sample was recovered via 3x FEC window
        public uint FecTotal { get; set; }       // Cumulative FEC-recovered packets
        public int RfPaLevel { get; set; }       // 0=MIN, 1=LOW, 2=HIGH, 3=MAX
        public int SensorHealthMask { get; set; }
        public int RateHz { get; set; }

        public string SourceEndpoint { get; set; }
        public string RawPayload { get; set; }

        public bool BmpOk { get { return (SensorHealthMask & 0x01) != 0; } }
        public bool DhtOk { get { return (SensorHealthMask & 0x02) != 0; } }
        public bool MpuOk { get { return (SensorHealthMask & 0x04) != 0; } }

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
                    default: return "MAX";
                }
            }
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
            RateHz = 15;
            SensorHealthMask = 0x07;
        }

        public static string CsvHeader
        {
            get
            {
                return "LocalTime,Seq,EspUptime_ms,BMP_Temp_C,Pressure_hPa,Alt_ASL_m,Alt_AGL_m,VSpeed_ms," +
                       "DHT_Temp_C,Humidity_pct,DewPoint_C,Ax_g,Ay_g,Az_g,Gx_dps,Gy_dps,Gz_dps," +
                       "Roll_deg,Pitch_deg,Yaw_deg,Total_G,Vib_RMS_g,IMU_Temp_C," +
                       "RF_LQI_pct,RF_RSSI_dBm,FEC_Healed,FEC_Total,RF_TX_PWR,BMP_OK,DHT_OK,MPU_OK,Rate_Hz";
            }
        }

        public static string TxtColumnsHeader
        {
            get
            {
                return string.Format(
                    CultureInfo.InvariantCulture,
                    "{0,-23} {1,6} {2,9} | {3,5} {4,7} {5,6} {6,6} {7,6} | {8,4} {9,4} | {10,6} {11,6} {12,6} | {13,5} {14,5} {15,5} {16,4} {17,5} | {18,3} {19,4} {20,3} {21,-3}",
                    "LocalTime", "Seq", "Uptime_ms",
                    "BmpT", "Pres", "AltASL", "AltAGL", "VSpd",
                    "DhtT", "Hum%",
                    "Ax_g", "Ay_g", "Az_g",
                    "Roll", "Ptch", "Yaw", "TotG", "VibG",
                    "LQI", "RSSI", "FEC", "Hlt");
            }
        }

        public string ToCsvRow()
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            return string.Format(
                inv,
                "{0},{1},{2},{3:F2},{4:F2},{5:F2},{6:F2},{7:F2},{8:F1},{9:F1},{10:F2}," +
                "{11:F3},{12:F3},{13:F3},{14:F2},{15:F2},{16:F2},{17:F2},{18:F2},{19:F2},{20:F2},{21:F3},{22:F2}," +
                "{23},{24},{25},{26},{27},{28},{29},{30},{31}",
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
                VibRmsG,
                ImuTempC,
                RfLqiPct,
                RssiDbm,
                FecHealed,
                FecTotal,
                RfPaName,
                BmpOk ? 1 : 0,
                DhtOk ? 1 : 0,
                MpuOk ? 1 : 0,
                RateHz
            );
        }

        public string ToTxtRow()
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            string health = (BmpOk ? "B" : "-") + (DhtOk ? "D" : "-") + (MpuOk ? "M" : "-");
            return string.Format(
                inv,
                "{0,-23} {1,6} {2,9} | {3,5:F1} {4,7:F2} {5,6:F1} {6,6:F2} {7,6:+0.0;-0.0;0.0} | {8,4:F1} {9,4:F0} | {10,6:F3} {11,6:F3} {12,6:F3} | {13,5:F1} {14,5:F1} {15,5:F1} {16,4:F2} {17,5:F3} | {18,3} {19,4} {20,3} {21,-3}",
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
                VibRmsG,
                RfLqiPct,
                RssiDbm,
                FecHealed > 0 ? "FIX" : "OK",
                health);
        }

        public void ComputeDerivedFields()
        {
            if (TotalG <= 0.0001)
            {
                TotalG = Math.Sqrt(AxG * AxG + AyG * AyG + AzG * AzG);
            }
            DewPointC = ComputeDewPoint(DhtTempC, HumidityPct);
        }

        public static double ComputeDewPoint(double tempC, double humidityPct)
        {
            if (humidityPct <= 1.0 || humidityPct > 100.0) return tempC;
            const double a = 17.625;
            const double b = 243.04;
            double gamma = Math.Log(humidityPct / 100.0) + (a * tempC) / (b + tempC);
            return (b * gamma) / (a - gamma);
        }

        public static bool TryParse(string rawLine, string source, out TelemetryPacket packet, out string ackMessage)
        {
            packet = null;
            ackMessage = null;

            if (string.IsNullOrWhiteSpace(rawLine)) return false;

            string trimmed = rawLine.Trim();
            if (!trimmed.StartsWith("{") || !trimmed.EndsWith("}")) return false;

            Dictionary<string, string> fields = ParseFlatJson(trimmed);
            if (fields.Count == 0) return false;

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
            p.VibRmsG = GetDouble(fields, "vib", 0.0);
            p.ImuTempC = GetDouble(fields, "imu_t", 0.0);

            p.RfLqiPct = GetInt(fields, "lqi", 100);
            p.RssiDbm = GetInt(fields, "rssi", -50);
            p.FecHealed = GetInt(fields, "fec", 0);
            p.FecTotal = GetUInt(fields, "fec_tot", 0);
            p.RfPaLevel = GetInt(fields, "pa", 3);
            p.SensorHealthMask = GetInt(fields, "ok", 0x07);
            p.RateHz = GetInt(fields, "rate", 15);

            p.ComputeDerivedFields();
            packet = p;
            return true;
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
                if (!string.IsNullOrEmpty(key)) dict[key] = val;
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
                    if (c == '\\' && idx < n) sb.Append(s[idx++]);
                    else if (c == '"') break;
                    else sb.Append(c);
                }
                return sb.ToString();
            }
            int start = idx;
            while (idx < n && s[idx] != ',' && s[idx] != '}' && s[idx] != ':' && !char.IsWhiteSpace(s[idx])) idx++;
            return s.Substring(start, idx - start);
        }

        private static double GetDouble(Dictionary<string, string> d, string key, double def)
        {
            string s;
            double v;
            if (d.TryGetValue(key, out s) &&
                double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v) &&
                !double.IsNaN(v) && !double.IsInfinity(v))
                return v;
            return def;
        }

        private static int GetInt(Dictionary<string, string> d, string key, int def)
        {
            string s;
            int v;
            if (d.TryGetValue(key, out s) && int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v))
                return v;
            return def;
        }

        private static uint GetUInt(Dictionary<string, string> d, string key, uint def)
        {
            string s;
            uint v;
            if (d.TryGetValue(key, out s) && uint.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v))
                return v;
            return def;
        }

        private static ulong GetULong(Dictionary<string, string> d, string key, ulong def)
        {
            string s;
            ulong v;
            if (d.TryGetValue(key, out s) && ulong.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out v))
                return v;
            return def;
        }
    }
}
