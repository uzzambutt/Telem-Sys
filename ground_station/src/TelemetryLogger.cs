using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace UavGroundStation
{
    public enum LogFileFormat
    {
        Both = 0,
        CsvOnly = 1,
        TxtOnly = 2
    }

    public sealed class TelemetryLogger : IDisposable
    {
        private readonly object _sync = new object();
        private StreamWriter _csvWriter;
        private StreamWriter _txtWriter;

        private bool _isRecording;
        private DateTime _sessionStart;
        private long _packetsWritten;

        private double _minAgl;
        private double _maxAgl;
        private double _maxG;
        private double _sumBmpTemp;
        private double _sumHumidity;
        private double _sumMagB;
        private double _sumLqi;
        private double _sumRssi;

        public bool IsRecording
        {
            get { lock (_sync) { return _isRecording; } }
        }

        public long PacketsWritten
        {
            get { lock (_sync) { return _packetsWritten; } }
        }

        public string CurrentCsvPath { get; private set; }
        public string CurrentTxtPath { get; private set; }

        public TelemetryLogger()
        {
            CurrentCsvPath = "";
            CurrentTxtPath = "";
        }

        public void StartRecording(string outputDirectory, LogFileFormat format, string sourceDescription)
        {
            lock (_sync)
            {
                StopRecordingInternal();

                if (string.IsNullOrWhiteSpace(outputDirectory))
                {
                    outputDirectory = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "telemetry_logs");
                }
                Directory.CreateDirectory(outputDirectory);

                _sessionStart = DateTime.Now;
                string stamp = _sessionStart.ToString("yyyy-MM-dd_HH-mm-ss", CultureInfo.InvariantCulture);
                string basePath = Path.Combine(outputDirectory, "uav_telemetry_" + stamp);

                Encoding utf8NoBom = new UTF8Encoding(false);

                if (format == LogFileFormat.Both || format == LogFileFormat.CsvOnly)
                {
                    CurrentCsvPath = basePath + ".csv";
                    _csvWriter = new StreamWriter(CurrentCsvPath, false, utf8NoBom);
                    _csvWriter.WriteLine(TelemetryPacket.CsvHeader);
                    _csvWriter.Flush();
                }
                else
                {
                    CurrentCsvPath = "";
                }

                if (format == LogFileFormat.Both || format == LogFileFormat.TxtOnly)
                {
                    CurrentTxtPath = basePath + ".txt";
                    _txtWriter = new StreamWriter(CurrentTxtPath, false, utf8NoBom);
                    WriteTxtBanner(_txtWriter, _sessionStart, sourceDescription);
                    _txtWriter.Flush();
                }
                else
                {
                    CurrentTxtPath = "";
                }

                _packetsWritten = 0;
                _minAgl = double.MaxValue;
                _maxAgl = double.MinValue;
                _maxG = 0.0;
                _sumBmpTemp = 0.0;
                _sumHumidity = 0.0;
                _sumMagB = 0.0;
                _sumLqi = 0.0;
                _sumRssi = 0.0;
                _isRecording = true;
            }
        }

        public void WritePacket(TelemetryPacket pkt)
        {
            if (pkt == null) return;

            lock (_sync)
            {
                if (!_isRecording) return;

                if (_csvWriter != null)
                {
                    _csvWriter.WriteLine(pkt.ToCsvRow());
                    _csvWriter.Flush();
                }

                if (_txtWriter != null)
                {
                    _txtWriter.WriteLine(pkt.ToTxtRow());
                    _txtWriter.Flush();
                }

                _packetsWritten++;
                if (pkt.AltitudeAglM < _minAgl) _minAgl = pkt.AltitudeAglM;
                if (pkt.AltitudeAglM > _maxAgl) _maxAgl = pkt.AltitudeAglM;
                if (pkt.TotalG > _maxG) _maxG = pkt.TotalG;
                _sumBmpTemp += pkt.BmpTempC;
                _sumHumidity += pkt.HumidityPct;
                _sumMagB += pkt.MagFieldUt;
                _sumLqi += pkt.RfLqiPct;
                _sumRssi += pkt.RssiDbm;
            }
        }

        public void StopRecording()
        {
            lock (_sync)
            {
                StopRecordingInternal();
            }
        }

        private void StopRecordingInternal()
        {
            if (!_isRecording) return;

            if (_txtWriter != null)
            {
                try
                {
                    WriteTxtFooter(_txtWriter, _sessionStart, DateTime.Now, _packetsWritten,
                                   _minAgl, _maxAgl, _maxG, _sumBmpTemp, _sumHumidity, _sumMagB, _sumLqi, _sumRssi);
                    _txtWriter.Flush();
                }
                catch { }
                try { _txtWriter.Dispose(); } catch { }
                _txtWriter = null;
            }

            if (_csvWriter != null)
            {
                try { _csvWriter.Flush(); } catch { }
                try { _csvWriter.Dispose(); } catch { }
                _csvWriter = null;
            }

            _isRecording = false;
        }

        public static void ExportSession(IList<TelemetryPacket> packets, string filePath, bool asTxt, string sourceDescription)
        {
            if (packets == null) throw new ArgumentNullException("packets");
            if (string.IsNullOrWhiteSpace(filePath)) throw new ArgumentNullException("filePath");

            string dir = Path.GetDirectoryName(filePath);
            if (!string.IsNullOrEmpty(dir))
            {
                Directory.CreateDirectory(dir);
            }

            Encoding utf8NoBom = new UTF8Encoding(false);
            using (StreamWriter sw = new StreamWriter(filePath, false, utf8NoBom))
            {
                if (!asTxt)
                {
                    sw.WriteLine(TelemetryPacket.CsvHeader);
                    for (int i = 0; i < packets.Count; i++)
                    {
                        sw.WriteLine(packets[i].ToCsvRow());
                    }
                }
                else
                {
                    DateTime start = packets.Count > 0 ? packets[0].LocalTime : DateTime.Now;
                    DateTime end = packets.Count > 0 ? packets[packets.Count - 1].LocalTime : DateTime.Now;
                    WriteTxtBanner(sw, start, sourceDescription);

                    double minAgl = double.MaxValue;
                    double maxAgl = double.MinValue;
                    double maxG = 0.0;
                    double sumBmpT = 0.0;
                    double sumHum = 0.0;
                    double sumMagB = 0.0;
                    double sumLqi = 0.0;
                    double sumRssi = 0.0;

                    for (int i = 0; i < packets.Count; i++)
                    {
                        TelemetryPacket p = packets[i];
                        sw.WriteLine(p.ToTxtRow());
                        if (p.AltitudeAglM < minAgl) minAgl = p.AltitudeAglM;
                        if (p.AltitudeAglM > maxAgl) maxAgl = p.AltitudeAglM;
                        if (p.TotalG > maxG) maxG = p.TotalG;
                        sumBmpT += p.BmpTempC;
                        sumHum += p.HumidityPct;
                        sumMagB += p.MagFieldUt;
                        sumLqi += p.RfLqiPct;
                        sumRssi += p.RssiDbm;
                    }

                    WriteTxtFooter(sw, start, end, packets.Count, minAgl, maxAgl, maxG, sumBmpT, sumHum, sumMagB, sumLqi, sumRssi);
                }
                sw.Flush();
            }
        }

        private static void WriteTxtBanner(StreamWriter sw, DateTime startTime, string sourceDescription)
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            string line = new string('=', 179);
            string dash = new string('-', 179);
            sw.WriteLine(line);
            sw.WriteLine("  ESP32 UAV TELEMETRY GROUND STATION - FLIGHT LOG (BMP280 + DHT11 + MPU6050 + GY-271 | ESP-NOW LONG RANGE)");
            sw.WriteLine("  Session Start : " + startTime.ToString("yyyy-MM-dd HH:mm:ss", inv));
            sw.WriteLine("  Link Source   : " + (string.IsNullOrEmpty(sourceDescription) ? "ESP32 ESP-NOW USB Bridge" : sourceDescription));
            sw.WriteLine("  Health Legend : B=BMP280, D=DHT11, M=MPU6050, G=GY-271 ('-' = sensor fault/stale) | RSSI in dBm");
            sw.WriteLine(line);
            sw.WriteLine(TelemetryPacket.TxtColumnsHeader);
            sw.WriteLine(dash);
        }

        private static void WriteTxtFooter(StreamWriter sw, DateTime start, DateTime end, long count,
                                           double minAgl, double maxAgl, double maxG,
                                           double sumBmpT, double sumHum, double sumMagB, double sumLqi, double sumRssi)
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            string line = new string('=', 179);
            TimeSpan dur = end - start;
            if (dur.TotalSeconds < 0) dur = TimeSpan.Zero;

            sw.WriteLine(line);
            sw.WriteLine("  FLIGHT LOG SUMMARY");
            sw.WriteLine(string.Format(inv, "  Session End   : {0}  (Duration: {1:00}:{2:00}:{3:00})",
                         end.ToString("yyyy-MM-dd HH:mm:ss", inv), (int)dur.TotalHours, dur.Minutes, dur.Seconds));
            sw.WriteLine(string.Format(inv, "  Total Packets : {0}", count));
            if (count > 0)
            {
                sw.WriteLine(string.Format(inv, "  Altitude AGL  : Min = {0:F2} m | Max = {1:F2} m | Peak G-Force = {2:F2} g", minAgl, maxAgl, maxG));
                sw.WriteLine(string.Format(inv, "  Environment   : Avg BMP Temp = {0:F2} C | Avg Humidity = {1:F1} %",
                             sumBmpT / count, sumHum / count));
                sw.WriteLine(string.Format(inv, "  Mag & RF Link : Avg |B| = {0:F1} uT | Avg LQI = {1:F1} % | Avg RSSI = {2:F1} dBm",
                             sumMagB / count, sumLqi / count, sumRssi / count));
            }
            sw.WriteLine(line);
        }

        public void Dispose()
        {
            StopRecording();
        }
    }
}
