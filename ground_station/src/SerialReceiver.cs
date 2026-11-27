using System;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Threading;

namespace UavGroundStation
{
    public sealed class SerialReceiver : IDisposable
    {
        public event Action<TelemetryPacket> PacketReceived;
        public event Action<string> AckReceived;
        public event Action<string, bool> StatusChanged;
        public event Action<string> ErrorOccurred;

        private readonly object _sync = new object();
        private volatile bool _running;
        private SerialPort _port;
        private Thread _readThread;
        private string _portName;
        private int _baudRate;

        public bool IsRunning { get { return _running; } }

        public string SourceSummary
        {
            get
            {
                return string.Format("ESP-NOW USB Bridge ({0} @ {1})", _portName ?? "", _baudRate);
            }
        }

        public static string[] GetAvailablePorts()
        {
            try
            {
                string[] ports = SerialPort.GetPortNames();
                Array.Sort(ports, StringComparer.OrdinalIgnoreCase);
                return ports;
            }
            catch
            {
                return new string[0];
            }
        }

        public void Start(string portName, int baudRate)
        {
            Stop();

            _portName = (portName ?? "").Trim();
            _baudRate = baudRate > 0 ? baudRate : 115200;

            if (string.IsNullOrEmpty(_portName))
            {
                RaiseError("No COM port selected. Plug in the Ground Station ESP32 and click Refresh.");
                return;
            }

            try
            {
                SerialPort sp = new SerialPort(_portName, _baudRate, Parity.None, 8, StopBits.One);
                sp.Encoding = Encoding.UTF8;
                sp.NewLine = "\n";
                sp.ReadTimeout = 400;
                sp.WriteTimeout = 500;
                // Keep DTR/RTS low so connecting does not reset ESP32 into bootloader mode
                sp.DtrEnable = false;
                sp.RtsEnable = false;
                sp.Open();

                lock (_sync)
                {
                    _port = sp;
                    _running = true;
                }

                RaiseStatus(string.Format("USB Open ({0} @ {1})", _portName, _baudRate), true);

                _readThread = new Thread(ReadLoop);
                _readThread.IsBackground = true;
                _readThread.Name = "SerialTelemetryRx";
                _readThread.Start();

                // Ping Ground Station ESP32 bridge to report RF channel & status
                SendCommand("HELLO");
            }
            catch (Exception ex)
            {
                RaiseError("Failed to open " + _portName + ": " + ex.Message);
                RaiseStatus("Disconnected", false);
            }
        }

        public void Stop()
        {
            _running = false;

            lock (_sync)
            {
                if (_port != null)
                {
                    try { if (_port.IsOpen) _port.Close(); } catch { }
                    try { _port.Dispose(); } catch { }
                    _port = null;
                }
            }

            if (_readThread != null && _readThread.IsAlive)
            {
                try { _readThread.Join(500); } catch { }
            }
            _readThread = null;
            RaiseStatus("Disconnected", false);
        }

        public bool SendCommand(string command)
        {
            if (!_running || string.IsNullOrWhiteSpace(command)) return false;

            lock (_sync)
            {
                if (_port == null || !_port.IsOpen) return false;
                try
                {
                    _port.Write(command.Trim() + "\n");
                    return true;
                }
                catch (Exception ex)
                {
                    RaiseError("Serial write failed: " + ex.Message);
                    return false;
                }
            }
        }

        private void ReadLoop()
        {
            string sourceTag = _portName + "@" + _baudRate;
            while (_running)
            {
                SerialPort sp;
                lock (_sync) { sp = _port; }
                if (sp == null || !sp.IsOpen) break;

                try
                {
                    string line = sp.ReadLine();
                    if (!string.IsNullOrWhiteSpace(line))
                    {
                        TelemetryPacket pkt;
                        string ack;
                        if (TelemetryPacket.TryParse(line, sourceTag, out pkt, out ack))
                        {
                            Action<TelemetryPacket> ph = PacketReceived;
                            if (ph != null) ph(pkt);
                        }
                        else if (!string.IsNullOrEmpty(ack))
                        {
                            Action<string> ah = AckReceived;
                            if (ah != null) ah(ack);
                        }
                    }
                }
                catch (TimeoutException)
                {
                    continue;
                }
                catch (IOException ioEx)
                {
                    if (_running)
                    {
                        RaiseError("USB Serial link lost (" + _portName + "): " + ioEx.Message);
                        RaiseStatus("USB Disconnected", false);
                        _running = false;
                    }
                    break;
                }
                catch (InvalidOperationException)
                {
                    break;
                }
                catch (Exception ex)
                {
                    if (_running)
                    {
                        RaiseError("Serial RX error: " + ex.Message);
                    }
                }
            }
        }

        private void RaiseStatus(string msg, bool connected)
        {
            Action<string, bool> h = StatusChanged;
            if (h != null) h(msg, connected);
        }

        private void RaiseError(string msg)
        {
            Action<string> h = ErrorOccurred;
            if (h != null) h(msg);
        }

        public void Dispose()
        {
            Stop();
        }
    }
}
