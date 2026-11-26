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
            // Headless automated verification mode for CI / end-to-end socket & CSV/TXT testing:
            // UAV_GroundStation.exe --selftest <udp|tcp> <host> <port> <targetPackets> <outDir>
            if (args != null && args.Length >= 6 &&
                args[0].Equals("--selftest", StringComparison.OrdinalIgnoreCase))
            {
                return RunSelfTest(args[1], args[2], args[3], args[4], args[5]);
            }

            if (args != null && args.Length >= 1 &&
                args[0].Equals("--smoke-gui", StringComparison.OrdinalIgnoreCase))
            {
                try { SetProcessDPIAware(); } catch { }
                Application.SetUnhandledExceptionMode(UnhandledExceptionMode.ThrowException);
                Application.EnableVisualStyles();
                Application.SetCompatibleTextRenderingDefault(false);
                using (MainForm form = new MainForm())
                {
                    form.EnableGuiSmokeMode();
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

        private static int RunSelfTest(string proto, string host, string portStr, string countStr, string outDir)
        {
            int port;
            int targetCount;
            if (!int.TryParse(portStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out port) ||
                !int.TryParse(countStr, NumberStyles.Integer, CultureInfo.InvariantCulture, out targetCount))
            {
                return 2;
            }

            Directory.CreateDirectory(outDir);
            string reportPath = Path.Combine(outDir, "selftest_" + proto.ToLowerInvariant() + "_report.txt");

            ConnectionMode mode = proto.Equals("tcp", StringComparison.OrdinalIgnoreCase)
                ? ConnectionMode.Tcp
                : ConnectionMode.Udp;

            List<string> acks = new List<string>();
            List<string> errors = new List<string>();
            int rxCount = 0;
            ManualResetEvent doneEvt = new ManualResetEvent(false);

            using (TelemetryLogger logger = new TelemetryLogger())
            using (NetworkReceiver rx = new NetworkReceiver())
            {
                logger.StartRecording(outDir, LogFileFormat.Both, "SelfTest " + proto.ToUpperInvariant());

                rx.PacketReceived += delegate(TelemetryPacket pkt)
                {
                    logger.WritePacket(pkt);
                    int c = Interlocked.Increment(ref rxCount);
                    if (c == 3)
                    {
                        rx.SendCommand("TARE");
                        rx.SendCommand("RATE:20");
                    }
                    if (c >= targetCount)
                    {
                        doneEvt.Set();
                    }
                };
                rx.AckReceived += delegate(string ack)
                {
                    lock (acks) { acks.Add(ack); }
                };
                rx.ErrorOccurred += delegate(string err)
                {
                    lock (errors) { errors.Add(err); }
                };

                rx.Start(mode, host, port);
                bool completed = doneEvt.WaitOne(12000);
                Thread.Sleep(250);
                rx.Stop();

                string csvPath = logger.CurrentCsvPath;
                string txtPath = logger.CurrentTxtPath;
                long written = logger.PacketsWritten;
                logger.StopRecording();

                bool csvOk = !string.IsNullOrEmpty(csvPath) && File.Exists(csvPath);
                bool txtOk = !string.IsNullOrEmpty(txtPath) && File.Exists(txtPath);
                int csvLines = csvOk ? File.ReadAllLines(csvPath).Length : 0;
                int txtLines = txtOk ? File.ReadAllLines(txtPath).Length : 0;

                bool passed = completed && rxCount >= targetCount && written >= targetCount &&
                              csvOk && txtOk && csvLines >= targetCount + 1 && txtLines >= targetCount + 10;

                using (StreamWriter sw = new StreamWriter(reportPath, false))
                {
                    sw.WriteLine("PASSED=" + passed);
                    sw.WriteLine("MODE=" + mode);
                    sw.WriteLine("RECEIVED=" + rxCount);
                    sw.WriteLine("WRITTEN=" + written);
                    sw.WriteLine("CSV_PATH=" + csvPath);
                    sw.WriteLine("CSV_LINES=" + csvLines);
                    sw.WriteLine("TXT_PATH=" + txtPath);
                    sw.WriteLine("TXT_LINES=" + txtLines);
                    sw.WriteLine("ACKS=" + acks.Count);
                    for (int i = 0; i < acks.Count; i++) sw.WriteLine("  ACK: " + acks[i]);
                    sw.WriteLine("ERRORS=" + errors.Count);
                    for (int i = 0; i < errors.Count; i++) sw.WriteLine("  ERR: " + errors[i]);
                }

                return passed ? 0 : 1;
            }
        }
    }
}
