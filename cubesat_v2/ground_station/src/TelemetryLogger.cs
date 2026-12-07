using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace CubeSatGroundStation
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
        private double _maxVib;
        private double _sumBmpTemp;
        private double _sumHumidity;
        private double _sumLqi;
        private double _sumRssi;
        private long _fecRecoveredInSession;

        public bool IsRecording { get { lock (_sync) { return _isRecording; } } }
        public long PacketsWritten { get { lock (_sync) { return _packetsWritten; } } }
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
                    outputDirectory = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "cubesat_logs");
                }
                Directory.CreateDirectory(outputDirectory);

                _sessionStart = DateTime.Now;
                string stamp = _sessionStart.ToString("yyyy-MM-dd_HH-mm-ss", CultureInfo.InvariantCulture);
                string basePath = Path.Combine(outputDirectory, "cubesat_telemetry_" + stamp);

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
                _maxVib = 0.0;
                _sumBmpTemp = 0.0;
                _sumHumidity = 0.0;
                _sumLqi = 0.0;
                _sumRssi = 0.0;
                _fecRecoveredInSession = 0;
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
                if (pkt.VibRmsG > _maxVib) _maxVib = pkt.VibRmsG;
                _sumBmpTemp += pkt.BmpTempC;
                _sumHumidity += pkt.HumidityPct;
                _sumLqi += pkt.RfLqiPct;
                _sumRssi += pkt.RssiDbm;
                if (pkt.FecHealed > 0) _fecRecoveredInSession++;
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
                                   _minAgl, _maxAgl, _maxG, _maxVib, _sumBmpTemp, _sumHumidity,
                                   _sumLqi, _sumRssi, _fecRecoveredInSession);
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
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);

            Encoding utf8NoBom = new UTF8Encoding(false);
            using (StreamWriter sw = new StreamWriter(filePath, false, utf8NoBom))
            {
                if (!asTxt)
                {
                    sw.WriteLine(TelemetryPacket.CsvHeader);
                    for (int i = 0; i < packets.Count; i++) sw.WriteLine(packets[i].ToCsvRow());
                }
                else
                {
                    DateTime start = packets.Count > 0 ? packets[0].LocalTime : DateTime.Now;
                    DateTime end = packets.Count > 0 ? packets[packets.Count - 1].LocalTime : DateTime.Now;
                    WriteTxtBanner(sw, start, sourceDescription);

                    double minAgl = double.MaxValue, maxAgl = double.MinValue;
                    double maxG = 0.0, maxVib = 0.0;
                    double sumBmpT = 0.0, sumHum = 0.0, sumLqi = 0.0, sumRssi = 0.0;
                    long fecCount = 0;

                    for (int i = 0; i < packets.Count; i++)
                    {
                        TelemetryPacket p = packets[i];
                        sw.WriteLine(p.ToTxtRow());
                        if (p.AltitudeAglM < minAgl) minAgl = p.AltitudeAglM;
                        if (p.AltitudeAglM > maxAgl) maxAgl = p.AltitudeAglM;
                        if (p.TotalG > maxG) maxG = p.TotalG;
                        if (p.VibRmsG > maxVib) maxVib = p.VibRmsG;
                        sumBmpT += p.BmpTempC;
                        sumHum += p.HumidityPct;
                        sumLqi += p.RfLqiPct;
                        sumRssi += p.RssiDbm;
                        if (p.FecHealed > 0) fecCount++;
                    }

                    WriteTxtFooter(sw, start, end, packets.Count, minAgl, maxAgl, maxG, maxVib,
                                   sumBmpT, sumHum, sumLqi, sumRssi, fecCount);
                }
                sw.Flush();
            }
        }

        private static void WriteTxtBanner(StreamWriter sw, DateTime startTime, string sourceDescription)
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            string line = new string('=', 156);
            string dash = new string('-', 156);
            sw.WriteLine(line);
            sw.WriteLine("  CUBESAT v2 MISSION CONTROL - FLIGHT LOG (BMP280 Kalman + DHT11 + MPU6050 100Hz | ESP-NOW LR-250K + 3x FEC)");
            sw.WriteLine("  Session Start : " + startTime.ToString("yyyy-MM-dd HH:mm:ss", inv));
            sw.WriteLine("  Link Source   : " + (string.IsNullOrEmpty(sourceDescription) ? "CubeSat ESP-NOW LR-250K USB Bridge" : sourceDescription));
            sw.WriteLine("  Legend        : Hlt: B=BMP280, D=DHT11, M=MPU6050 | FEC: OK=Direct RF, FIX=Auto-Healed via 3x FEC | RSSI in dBm");
            sw.WriteLine(line);
            sw.WriteLine(TelemetryPacket.TxtColumnsHeader);
            sw.WriteLine(dash);
        }

        private static void WriteTxtFooter(StreamWriter sw, DateTime start, DateTime end, long count,
                                           double minAgl, double maxAgl, double maxG, double maxVib,
                                           double sumBmpT, double sumHum, double sumLqi, double sumRssi, long fecHealed)
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            string line = new string('=', 156);
            TimeSpan dur = end - start;
            if (dur.TotalSeconds < 0) dur = TimeSpan.Zero;

            sw.WriteLine(line);
            sw.WriteLine("  FLIGHT LOG SUMMARY");
            sw.WriteLine(string.Format(inv, "  Session End   : {0}  (Duration: {1:00}:{2:00}:{3:00})",
                         end.ToString("yyyy-MM-dd HH:mm:ss", inv), (int)dur.TotalHours, dur.Minutes, dur.Seconds));
            sw.WriteLine(string.Format(inv, "  Total Samples : {0}  (FEC Auto-Healed: {1})", count, fecHealed));
            if (count > 0)
            {
                sw.WriteLine(string.Format(inv, "  Altitude AGL  : Min = {0:F2} m | Apogee = {1:F2} m | Peak G = {2:F2} g | Peak Vib = {3:F3} g",
                             minAgl, maxAgl, maxG, maxVib));
                sw.WriteLine(string.Format(inv, "  Environment   : Avg BMP Temp = {0:F2} C | Avg Humidity = {1:F1} %",
                             sumBmpT / count, sumHum / count));
                sw.WriteLine(string.Format(inv, "  RF Link       : Avg Raw LQI = {0:F1} % | Avg RSSI = {1:F1} dBm",
                             sumLqi / count, sumRssi / count));
            }
            sw.WriteLine(line);
        }

        public void Dispose()
        {
            StopRecording();
        }
    }
}
