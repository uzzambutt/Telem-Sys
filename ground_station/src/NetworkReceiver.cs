using System;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;

namespace UavGroundStation
{
    public enum ConnectionMode
    {
        Udp = 0,
        Tcp = 1
    }

    public sealed class NetworkReceiver : IDisposable
    {
        public event Action<TelemetryPacket> PacketReceived;
        public event Action<string> AckReceived;
        public event Action<string, bool> StatusChanged;
        public event Action<string> ErrorOccurred;

        private readonly object _sync = new object();
        private volatile bool _running;
        private Thread _workerThread;
        private Thread _heartbeatThread;

        private ConnectionMode _mode;
        private string _targetHost;
        private int _targetPort;

        private UdpClient _udpClient;
        private IPEndPoint _udpTargetEndPoint;

        private TcpClient _tcpClient;
        private StreamWriter _tcpWriter;

        private int _localBoundPort;

        public bool IsRunning { get { return _running; } }
        public ConnectionMode Mode { get { return _mode; } }
        public int LocalBoundPort { get { return _localBoundPort; } }

        public string SourceSummary
        {
            get
            {
                return string.Format("{0} {1}:{2}",
                    _mode == ConnectionMode.Udp ? "Wi-Fi UDP" : "Wi-Fi TCP",
                    _targetHost ?? "", _targetPort);
            }
        }

        public void Start(ConnectionMode mode, string host, int port)
        {
            Stop();

            _mode = mode;
            _targetHost = string.IsNullOrWhiteSpace(host) ? "192.168.4.1" : host.Trim();
            _targetPort = port;
            _running = true;

            if (mode == ConnectionMode.Udp)
            {
                _workerThread = new Thread(UdpLoop);
                _workerThread.IsBackground = true;
                _workerThread.Name = "TelemetryUdpRx";
                _workerThread.Start();
            }
            else
            {
                _workerThread = new Thread(TcpLoop);
                _workerThread.IsBackground = true;
                _workerThread.Name = "TelemetryTcpRx";
                _workerThread.Start();
            }
        }

        public void Stop()
        {
            _running = false;

            lock (_sync)
            {
                if (_udpClient != null)
                {
                    try { _udpClient.Close(); } catch { }
                    _udpClient = null;
                }
                if (_tcpWriter != null)
                {
                    try { _tcpWriter.Dispose(); } catch { }
                    _tcpWriter = null;
                }
                if (_tcpClient != null)
                {
                    try { _tcpClient.Close(); } catch { }
                    _tcpClient = null;
                }
            }

            if (_workerThread != null && _workerThread.IsAlive)
            {
                try { _workerThread.Join(500); } catch { }
            }
            if (_heartbeatThread != null && _heartbeatThread.IsAlive)
            {
                try { _heartbeatThread.Join(500); } catch { }
            }
            _workerThread = null;
            _heartbeatThread = null;
            _localBoundPort = 0;

            RaiseStatus("Disconnected", false);
        }

        public bool SendCommand(string command)
        {
            if (!_running || string.IsNullOrWhiteSpace(command))
            {
                return false;
            }

            string payload = command.Trim() + "\n";
            byte[] bytes = Encoding.ASCII.GetBytes(payload);

            lock (_sync)
            {
                try
                {
                    if (_mode == ConnectionMode.Udp && _udpClient != null && _udpTargetEndPoint != null)
                    {
                        _udpClient.Send(bytes, bytes.Length, _udpTargetEndPoint);
                        return true;
                    }
                    if (_mode == ConnectionMode.Tcp && _tcpWriter != null && _tcpClient != null && _tcpClient.Connected)
                    {
                        _tcpWriter.Write(payload);
                        _tcpWriter.Flush();
                        return true;
                    }
                }
                catch (Exception ex)
                {
                    RaiseError("Command send failed: " + ex.Message);
                }
            }
            return false;
        }

        private void UdpLoop()
        {
            try
            {
                IPAddress targetIp;
                if (!IPAddress.TryParse(_targetHost, out targetIp))
                {
                    IPAddress[] resolved = Dns.GetHostAddresses(_targetHost);
                    targetIp = resolved.Length > 0 ? resolved[0] : IPAddress.Broadcast;
                }

                UdpClient client = CreateUdpClient(_targetPort, targetIp);
                client.EnableBroadcast = true;
                client.Client.ReceiveTimeout = 500;

                IPEndPoint localEp = client.Client.LocalEndPoint as IPEndPoint;
                _localBoundPort = localEp != null ? localEp.Port : _targetPort;

                lock (_sync)
                {
                    _udpClient = client;
                    _udpTargetEndPoint = new IPEndPoint(targetIp, _targetPort);
                }

                RaiseStatus(string.Format("UDP Listening (local :{0} -> {1}:{2})",
                    _localBoundPort, targetIp, _targetPort), true);

                // Background HELLO heartbeat so ESP32 locks onto our exact IP & port
                _heartbeatThread = new Thread(UdpHeartbeatLoop);
                _heartbeatThread.IsBackground = true;
                _heartbeatThread.Start();

                IPEndPoint remoteEp = new IPEndPoint(IPAddress.Any, 0);
                while (_running)
                {
                    try
                    {
                        byte[] data = client.Receive(ref remoteEp);
                        if (data != null && data.Length > 0)
                        {
                            string text = Encoding.UTF8.GetString(data);
                            ProcessIncomingText(text, remoteEp.ToString());
                        }
                    }
                    catch (SocketException sex)
                    {
                        if (sex.SocketErrorCode == SocketError.TimedOut)
                        {
                            continue;
                        }
                        if (!_running) break;
                    }
                    catch (ObjectDisposedException)
                    {
                        break;
                    }
                }
            }
            catch (Exception ex)
            {
                if (_running)
                {
                    RaiseError("UDP error: " + ex.Message);
                    RaiseStatus("UDP Failed", false);
                }
            }
        }

        private UdpClient CreateUdpClient(int preferredPort, IPAddress targetIp)
        {
            // On loopback (local ESP32 emulator running on the same PC), always use an
            // ephemeral local port so we never collide with the emulator's bound UDP port.
            if (IPAddress.IsLoopback(targetIp))
            {
                return new UdpClient(0);
            }

            // On real Wi-Fi networks, bind preferredPort exclusively (no SO_REUSEADDR hijacking)
            // so we catch both passive ESP32 subnet broadcasts and unicast replies.
            // If another local app owns preferredPort, fall back to an ephemeral port and
            // let the HELLO handshake register our exact local port with the ESP32.
            try
            {
                UdpClient c = new UdpClient();
                c.ExclusiveAddressUse = true;
                c.Client.Bind(new IPEndPoint(IPAddress.Any, preferredPort));
                return c;
            }
            catch (SocketException)
            {
                return new UdpClient(0);
            }
        }

        private void UdpHeartbeatLoop()
        {
            while (_running)
            {
                SendCommand("HELLO");
                for (int i = 0; i < 20 && _running; i++)
                {
                    Thread.Sleep(100);
                }
            }
        }

        private void TcpLoop()
        {
            while (_running)
            {
                TcpClient client = null;
                try
                {
                    RaiseStatus(string.Format("TCP Connecting to {0}:{1}...", _targetHost, _targetPort), false);
                    client = new TcpClient();
                    client.NoDelay = true;

                    IAsyncResult ar = client.BeginConnect(_targetHost, _targetPort, null, null);
                    bool connected = ar.AsyncWaitHandle.WaitOne(3000, false);
                    if (!connected || !client.Connected)
                    {
                        try { client.Close(); } catch { }
                        if (_running)
                        {
                            RaiseStatus(string.Format("TCP Retry ({0}:{1})...", _targetHost, _targetPort), false);
                            SleepInterruptible(1500);
                        }
                        continue;
                    }
                    client.EndConnect(ar);

                    NetworkStream stream = client.GetStream();
                    stream.ReadTimeout = 5000;
                    StreamReader reader = new StreamReader(stream, Encoding.UTF8);
                    StreamWriter writer = new StreamWriter(stream, Encoding.ASCII);

                    lock (_sync)
                    {
                        _tcpClient = client;
                        _tcpWriter = writer;
                    }

                    RaiseStatus(string.Format("TCP Connected ({0}:{1})", _targetHost, _targetPort), true);
                    SendCommand("HELLO");

                    string remoteDesc = _targetHost + ":" + _targetPort;
                    while (_running && client.Connected)
                    {
                        try
                        {
                            string line = reader.ReadLine();
                            if (line == null)
                            {
                                break; // Remote closed connection
                            }
                            ProcessIncomingText(line, remoteDesc);
                        }
                        catch (IOException ioEx)
                        {
                            SocketException sockEx = ioEx.InnerException as SocketException;
                            if (sockEx != null && sockEx.SocketErrorCode == SocketError.TimedOut)
                            {
                                continue;
                            }
                            break;
                        }
                    }
                }
                catch (Exception ex)
                {
                    if (_running)
                    {
                        RaiseError("TCP error: " + ex.Message);
                    }
                }
                finally
                {
                    lock (_sync)
                    {
                        if (_tcpWriter != null)
                        {
                            try { _tcpWriter.Dispose(); } catch { }
                            _tcpWriter = null;
                        }
                        if (_tcpClient != null)
                        {
                            try { _tcpClient.Close(); } catch { }
                            _tcpClient = null;
                        }
                    }
                    if (client != null)
                    {
                        try { client.Close(); } catch { }
                    }
                }

                if (_running)
                {
                    RaiseStatus("TCP Reconnecting...", false);
                    SleepInterruptible(1500);
                }
            }
        }

        private void SleepInterruptible(int totalMs)
        {
            int steps = totalMs / 100;
            for (int i = 0; i < steps && _running; i++)
            {
                Thread.Sleep(100);
            }
        }

        private void ProcessIncomingText(string text, string source)
        {
            string[] lines = text.Split(new char[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
            for (int i = 0; i < lines.Length; i++)
            {
                TelemetryPacket pkt;
                string ack;
                if (TelemetryPacket.TryParse(lines[i], source, out pkt, out ack))
                {
                    Action<TelemetryPacket> handler = PacketReceived;
                    if (handler != null) handler(pkt);
                }
                else if (!string.IsNullOrEmpty(ack))
                {
                    Action<string> ackHandler = AckReceived;
                    if (ackHandler != null) ackHandler(ack);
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
