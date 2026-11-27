using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using System.Windows.Forms;

namespace UavGroundStation
{
    internal static class Program
    {
        [DllImport("user32.dll")]
        private static extern bool SetProcessDPIAware();

        [STAThread]
        private static int Main(string[] args)
        {
            // Headless protocol & CSV/TXT logger self-test:
            // UAV_GroundStation.exe --selftest <outDir>
            if (args != null && args.Length >= 2 &&
                args[0].Equals("--selftest", StringComparison.OrdinalIgnoreCase))
            {
                return RunSelfTest(args[1]);
            }

            if (args != null && args.Length >= 1 &&
                args[0].Equals("--smoke-gui", StringComparison.OrdinalIgnoreCase))
            {
                string shotPath = args.Length >= 2 ? args[1] : null;
                try { SetProcessDPIAware(); } catch { }
                Application.SetUnhandledExceptionMode(UnhandledExceptionMode.ThrowException);
                Application.EnableVisualStyles();
                Application.SetCompatibleTextRenderingDefault(false);
                using (MainForm form = new MainForm())
                {
                    form.EnableGuiSmokeMode(shotPath);
                    Application.Run(form);
                    return form.SmokePacketsRendered >= 5 ? 0 : 3;
                }
            }

            try { SetProcessDPIAware(); } catch { }
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm());
            return 0;
        }

        private static int RunSelfTest(string outDir)
        {
            Directory.CreateDirectory(outDir);
            string reportPath = Path.Combine(outDir, "selftest_report.txt");

            // 1. Verify exact ground_receiver.ino ESP-NOW JSON line parsing (BMP280 + DHT11 + MPU6050 + GY-271 + ESP-NOW)
            string sampleBridgeJson =
                "{\"seq\":42,\"ms\":4200,\"bmp_t\":25.41,\"pres\":1011.84,\"alt\":142.15,\"agl\":18.25,\"vs\":1.12," +
                "\"dht_t\":25.0,\"hum\":52.0,\"ax\":0.015,\"ay\":-0.022,\"az\":0.998,\"gx\":1.20,\"gy\":-0.45,\"gz\":2.10," +
                "\"roll\":6.40,\"pitch\":-2.15,\"yaw\":14.20,\"g\":1.00,\"imu_t\":29.80," +
                "\"mx\":24.6,\"my\":-18.3,\"mz\":36.2,\"mag_b\":47.4,\"hdg\":143.25," +
                "\"lqi\":98,\"rssi\":-48,\"pa\":3,\"ok\":31,\"rate\":10}";
            string sampleAckJson = "{\"ack\":\"MAGCAL\",\"cmd_id\":7,\"sent\":true}";

            TelemetryPacket parsed;
            string ackOut;
            bool parseOk = TelemetryPacket.TryParse(sampleBridgeJson, "COM4@115200", out parsed, out ackOut);
            TelemetryPacket ackPkt;
            string parsedAck;
            bool ackIsNotPkt = !TelemetryPacket.TryParse(sampleAckJson, "COM4@115200", out ackPkt, out parsedAck);

            bool fieldsOk = parseOk && parsed != null &&
                            parsed.Seq == 42 &&
                            Math.Abs(parsed.HeadingDeg - 143.25) < 0.01 &&
                            parsed.HeadingCardinal == "SE" &&
                            Math.Abs(parsed.MagXUt - 24.6) < 0.01 &&
                            Math.Abs(parsed.MagFieldUt - 47.4) < 0.01 &&
                            parsed.RfLqiPct == 98 &&
                            parsed.RssiDbm == -48 &&
                            parsed.RfPaName == "MAX" &&
                            parsed.BmpOk && parsed.DhtOk && parsed.MpuOk && parsed.MagOk && parsed.MagIsQmc &&
                            ackIsNotPkt && parsedAck == sampleAckJson;

            // 2. Verify live FlightSimulator + TelemetryLogger CSV (35 cols) + TXT (summary) + commands
            List<string> acks = new List<string>();
            int rxCount = 0;
            ManualResetEvent doneEvt = new ManualResetEvent(false);

            using (TelemetryLogger logger = new TelemetryLogger())
            using (FlightSimulator sim = new FlightSimulator())
            {
                logger.StartRecording(outDir, LogFileFormat.Both, "SelfTest ESPNOW+GY271");
                if (parsed != null) logger.WritePacket(parsed);

                sim.PacketGenerated += delegate(TelemetryPacket pkt)
                {
                    logger.WritePacket(pkt);
                    int c = Interlocked.Increment(ref rxCount);
                    if (c == 3)
                    {
                        sim.HandleCommand("TARE");
                        sim.HandleCommand("CALIB");
                        sim.HandleCommand("MAGCAL");
                        sim.HandleCommand("PA:MAX");
                        sim.HandleCommand("RATE:20");
                    }
                    if (c >= 15) doneEvt.Set();
                };
                sim.AckGenerated += delegate(string a)
                {
                    lock (acks) { acks.Add(a); }
                };

                sim.Start(20);
                bool completed = doneEvt.WaitOne(8000);
                Thread.Sleep(100);
                sim.Stop();

                string csvPath = logger.CurrentCsvPath;
                string txtPath = logger.CurrentTxtPath;
                long written = logger.PacketsWritten;
                logger.StopRecording();

                string[] csvLines = File.Exists(csvPath) ? File.ReadAllLines(csvPath) : new string[0];
                string[] txtLines = File.Exists(txtPath) ? File.ReadAllLines(txtPath) : new string[0];
                int csvCols = csvLines.Length > 0 ? csvLines[0].Split(',').Length : 0;
                int rowCols = csvLines.Length > 1 ? csvLines[1].Split(',').Length : 0;

                bool passed = fieldsOk && completed && rxCount >= 15 && written >= 16 &&
                              acks.Count == 5 && csvCols == 35 && rowCols == 35 &&
                              csvLines.Length >= 17 && txtLines.Length >= 26;

                using (StreamWriter sw = new StreamWriter(reportPath, false))
                {
                    sw.WriteLine("PASSED=" + passed);
                    sw.WriteLine("FIELDS_OK=" + fieldsOk);
                    sw.WriteLine("CSV_COLS=" + csvCols + " ROW_COLS=" + rowCols);
                    sw.WriteLine("RECEIVED=" + rxCount + " WRITTEN=" + written);
                    sw.WriteLine("ACKS=" + acks.Count);
                    for (int i = 0; i < acks.Count; i++) sw.WriteLine("  ACK: " + acks[i]);
                    sw.WriteLine("CSV_PATH=" + csvPath);
                    sw.WriteLine("TXT_PATH=" + txtPath);
                }

                return passed ? 0 : 1;
            }
        }
    }
}
