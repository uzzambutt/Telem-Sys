using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using System.Windows.Forms;

namespace CubeSatGroundStation
{
    internal static class Program
    {
        [DllImport("user32.dll")]
        private static extern bool SetProcessDPIAware();

        [STAThread]
        private static int Main(string[] args)
        {
            // Headless automated self-test mode
            if (args != null && args.Length > 0 && args[0].Equals("--selftest", StringComparison.OrdinalIgnoreCase))
            {
                string outDir = args.Length > 1 ? args[1] : Path.Combine(Path.GetTempPath(), "cubesat_v2_selftest");
                return RunSelfTest(outDir);
            }

            try { SetProcessDPIAware(); } catch { }
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);

            // Real GUI HiDPI smoke test + screenshot capture mode
            if (args != null && args.Length > 0 && args[0].Equals("--smoke-gui", StringComparison.OrdinalIgnoreCase))
            {
                string pngPath = args.Length > 1 ? args[1] : Path.Combine(Path.GetTempPath(), "cubesat_v2_gui_smoke.png");
                using (MainForm form = new MainForm())
                {
                    form.EnableGuiSmokeMode(pngPath);
                    Application.Run(form);
                    return (form.SmokePacketsRendered >= 18 && File.Exists(pngPath)) ? 0 : 1;
                }
            }

            Application.Run(new MainForm());
            return 0;
        }

        private static int RunSelfTest(string outDir)
        {
            try
            {
                Directory.CreateDirectory(outDir);

                // 1) Verify exact ground_rx.ino JSON schema parsing (LR-250K + 3x FEC, no magnetometer)
                string sampleJson =
                    "{\"seq\":42,\"ms\":12500,\"bmp_t\":24.65,\"pres\":1008.42,\"alt\":142.30,\"agl\":22.30,\"vs\":2.45," +
                    "\"dht_t\":24.0,\"hum\":51.0,\"ax\":0.215,\"ay\":-0.084,\"az\":0.973,\"gx\":1.20,\"gy\":-2.50,\"gz\":8.40," +
                    "\"roll\":-4.90,\"pitch\":12.40,\"yaw\":38.50,\"g\":1.00,\"vib\":0.018,\"imu_t\":30.2," +
                    "\"lqi\":96,\"rssi\":-64,\"fec\":1,\"fec_tot\":3,\"pa\":3,\"ok\":7,\"rate\":15}";

                TelemetryPacket parsed;
                string ack;
                if (!TelemetryPacket.TryParse(sampleJson, "selftest", out parsed, out ack) || parsed == null)
                {
                    Console.Error.WriteLine("FAIL: TelemetryPacket.TryParse failed on ground_rx JSON.");
                    return 2;
                }

                if (parsed.Seq != 42 || Math.Abs(parsed.AltitudeAglM - 22.30) > 0.01 ||
                    Math.Abs(parsed.VibRmsG - 0.018) > 0.001 || parsed.FecHealed != 1 || parsed.FecTotal != 3 ||
                    parsed.RssiDbm != -64 || parsed.RfLqiPct != 96 || !parsed.BmpOk || !parsed.DhtOk || !parsed.MpuOk)
                {
                    Console.Error.WriteLine("FAIL: Parsed packet field mismatch.");
                    return 3;
                }

                // 2) Verify ACK JSON parsing
                TelemetryPacket ackPkt;
                string ackStr;
                if (TelemetryPacket.TryParse("{\"ack\":\"ALIGN_NOSE\",\"sent\":true}", "selftest", out ackPkt, out ackStr) ||
                    string.IsNullOrEmpty(ackStr))
                {
                    Console.Error.WriteLine("FAIL: ACK parsing failed.");
                    return 4;
                }

                // 3) Verify 32-column CSV header & row formatting (no FormatException)
                string[] headerCols = TelemetryPacket.CsvHeader.Split(',');
                string[] rowCols = parsed.ToCsvRow().Split(',');
                if (headerCols.Length != 32 || rowCols.Length != 32)
                {
                    Console.Error.WriteLine("FAIL: CSV column count mismatch: header=" + headerCols.Length + " row=" + rowCols.Length);
                    return 5;
                }
                string txtRow = parsed.ToTxtRow();
                if (!txtRow.Contains("FIX") || !txtRow.Contains("BDM"))
                {
                    Console.Error.WriteLine("FAIL: TXT row missing expected FIX/BDM tags: " + txtRow);
                    return 6;
                }

                // 4) Run MissionSimulator + TelemetryLogger + all uplink commands
                List<TelemetryPacket> received = new List<TelemetryPacket>();
                List<string> acks = new List<string>();

                using (MissionSimulator sim = new MissionSimulator())
                using (TelemetryLogger logger = new TelemetryLogger())
                {
                    logger.StartRecording(outDir, LogFileFormat.Both, "CubeSat v2 SelfTest");
                    sim.PacketGenerated += delegate(TelemetryPacket p)
                    {
                        lock (received) { received.Add(p); }
                        logger.WritePacket(p);
                    };
                    sim.AckGenerated += delegate(string a)
                    {
                        lock (acks) { acks.Add(a); }
                    };

                    sim.Start(15);
                    Thread.Sleep(500);

                    string[] cmds = new string[] { "TARE", "CALIB", "ALIGN_NOSE", "ROT90", "PA:MAX", "RATE:20", "QNH:1015.2" };
                    for (int i = 0; i < cmds.Length; i++)
                        sim.HandleCommand(cmds[i]);

                    Thread.Sleep(1600);
                    sim.Stop();
                    logger.StopRecording();

                    string csvPath = logger.CurrentCsvPath;
                    string txtPath = logger.CurrentTxtPath;

                    if (received.Count < 20)
                    {
                        Console.Error.WriteLine("FAIL: Expected >=20 simulated packets, got " + received.Count);
                        return 7;
                    }
                    if (acks.Count != cmds.Length)
                    {
                        Console.Error.WriteLine("FAIL: Expected " + cmds.Length + " ACKs, got " + acks.Count);
                        return 8;
                    }
                    if (!File.Exists(csvPath) || !File.Exists(txtPath))
                    {
                        Console.Error.WriteLine("FAIL: Log files were not created.");
                        return 9;
                    }

                    // Verify contiguous sequence numbers (0% telemetry loss)
                    for (int i = 1; i < received.Count; i++)
                    {
                        if (received[i].Seq != received[i - 1].Seq + 1)
                        {
                            Console.Error.WriteLine("FAIL: Non-contiguous sequence number detected!");
                            return 10;
                        }
                    }

                    // Verify TXT flight summary footer exists
                    string txtAll = File.ReadAllText(txtPath);
                    if (!txtAll.Contains("FLIGHT LOG SUMMARY") || !txtAll.Contains("FEC Auto-Healed"))
                    {
                        Console.Error.WriteLine("FAIL: TXT log missing FLIGHT LOG SUMMARY footer.");
                        return 11;
                    }

                    Console.WriteLine(string.Format(
                        CultureInfo.InvariantCulture,
                        "SELFTEST PASS: {0} packets (0 lost), {1} ACKs, 32-col CSV ({2}) + TXT ({3})",
                        received.Count, acks.Count, Path.GetFileName(csvPath), Path.GetFileName(txtPath)));
                }

                return 0;
            }
            catch (Exception ex)
            {
                Console.Error.WriteLine("SELFTEST EXCEPTION: " + ex);
                return 99;
            }
        }
    }
}
