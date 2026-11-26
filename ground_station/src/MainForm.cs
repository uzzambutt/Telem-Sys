using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Windows.Forms;

namespace UavGroundStation
{
    public sealed class MainForm : Form
    {
        // Aerospace Dark Theme Palette
        private static readonly Color BgWindow = Color.FromArgb(13, 17, 23);
        private static readonly Color BgPanel = Color.FromArgb(22, 27, 34);
        private static readonly Color BgInput = Color.FromArgb(30, 38, 48);
        private static readonly Color BorderCol = Color.FromArgb(48, 58, 72);
        private static readonly Color TextPrimary = Color.FromArgb(236, 242, 248);
        private static readonly Color TextMuted = Color.FromArgb(139, 152, 169);
        private static readonly Color AccentCyan = Color.FromArgb(56, 189, 248);
        private static readonly Color AccentGreen = Color.FromArgb(34, 197, 94);
        private static readonly Color AccentRed = Color.FromArgb(239, 68, 68);
        private static readonly Color AccentAmber = Color.FromArgb(245, 158, 11);
        private static readonly Color AccentPurple = Color.FromArgb(192, 132, 252);

        // Backend subsystems
        private readonly NetworkReceiver _receiver = new NetworkReceiver();
        private readonly FlightSimulator _simulator = new FlightSimulator();
        private readonly TelemetryLogger _logger = new TelemetryLogger();

        private readonly object _dataLock = new object();
        private readonly List<TelemetryPacket> _sessionBuffer = new List<TelemetryPacket>();
        private readonly Queue<TelemetryPacket> _uiQueue = new Queue<TelemetryPacket>();
        private readonly Queue<DateTime> _rateWindow = new Queue<DateTime>();
        private const int MaxSessionBuffer = 200000;

        // Link metrics
        private long _totalPackets;
        private long _droppedPackets;
        private uint _lastSeq;
        private bool _hasLastSeq;
        private DateTime _lastPacketUtc = DateTime.MinValue;
        private TelemetryPacket _latestPacket;

        // Top Connection Bar Controls
        private ComboBox _cmbProtocol;
        private TextBox _txtIp;
        private TextBox _txtPort;
        private Button _btnConnect;
        private Button _btnSim;
        private Label _lblLinkBadge;
        private Label _lblStats;
        private Label _lblHealthBmp;
        private Label _lblHealthDht;
        private Label _lblHealthMpu;

        // Recording & Command Bar Controls
        private ComboBox _cmbLogFormat;
        private Button _btnRecord;
        private Button _btnExport;
        private CheckBox _chkAutoRecord;
        private TextBox _txtLogFolder;
        private Button _btnBrowseFolder;
        private Button _btnOpenFolder;
        private Label _lblRecStatus;

        private Button _btnTare;
        private Button _btnCalib;
        private ComboBox _cmbRate;
        private Button _btnSetRate;
        private Button _btnClear;

        // Left Column Telemetry Displays
        private AttitudeIndicator _attitude;
        private Label _valAltAgl;
        private Label _valAltAsl;
        private Label _valPressure;
        private Label _valVspeed;
        private Label _valBmpTemp;
        private Label _valDhtTemp;
        private Label _valHumidity;
        private Label _valDewPoint;
        private Label _valRollPitchYaw;
        private Label _valAccel;
        private Label _valGyro;
        private Label _valTotalG;
        private Label _valImuTemp;

        // Right Column Charts & Console
        private TelemetryChart _chartAlt;
        private TelemetryChart _chartAttitude;
        private TelemetryChart _chartAccel;
        private TelemetryChart _chartEnv;
        private RichTextBox _txtConsole;
        private CheckBox _chkPauseConsole;

        private System.Windows.Forms.Timer _uiTimer;
        private bool _smokeMode;
        private DateTime _smokeStartUtc;
        public long SmokePacketsRendered { get { lock (_dataLock) { return _totalPackets; } } }

        internal void EnableGuiSmokeMode()
        {
            _smokeMode = true;
            Shown += delegate
            {
                _smokeStartUtc = DateTime.UtcNow;
                OnSimClick(this, EventArgs.Empty);
            };
        }

        public MainForm()
        {
            Text = "ESP32 UAV Telemetry Ground Station  |  BMP280 + DHT11 + MPU6050";
            Size = new Size(1380, 860);
            MinimumSize = new Size(1160, 720);
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = BgWindow;
            ForeColor = TextPrimary;
            Font = new Font("Segoe UI", 9.0f);

            BuildLayout();
            WireEvents();

            _uiTimer = new System.Windows.Forms.Timer();
            _uiTimer.Interval = 60; // ~16 FPS smooth UI refresh
            _uiTimer.Tick += OnUiTick;
            _uiTimer.Start();

            AppendConsole("Ground Station ready. Connect your PC to ESP32 Wi-Fi ('UAV_Telemetry_AP') and click Connect, or click 'Demo Flight' to test immediately.", AccentCyan);
        }

        private void BuildLayout()
        {
            // Root vertical layout: Top Connection Bar | Recording & Cmd Bar | Main Split Area
            TableLayoutPanel root = new TableLayoutPanel();
            root.Dock = DockStyle.Fill;
            root.ColumnCount = 1;
            root.RowCount = 3;
            root.BackColor = BgWindow;
            root.Padding = new Padding(8);
            root.RowStyles.Add(new RowStyle(SizeType.Absolute, 52));
            root.RowStyles.Add(new RowStyle(SizeType.Absolute, 52));
            root.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            Controls.Add(root);

            // --- ROW 0: Connection & Health Toolbar ---
            Panel connBar = CreateBarPanel();
            root.Controls.Add(connBar, 0, 0);

            int x = 10;
            connBar.Controls.Add(MakeBarLabel("Protocol:", x, 14)); x += 58;
            _cmbProtocol = MakeDarkCombo(x, 10, 96, new string[] { "Wi-Fi UDP", "Wi-Fi TCP" }, 0);
            connBar.Controls.Add(_cmbProtocol); x += 104;

            connBar.Controls.Add(MakeBarLabel("ESP32 IP:", x, 14)); x += 62;
            _txtIp = MakeDarkTextBox(x, 10, 114, "192.168.4.1");
            connBar.Controls.Add(_txtIp); x += 122;

            connBar.Controls.Add(MakeBarLabel("Port:", x, 14)); x += 36;
            _txtPort = MakeDarkTextBox(x, 10, 56, "4210");
            connBar.Controls.Add(_txtPort); x += 64;

            _btnConnect = MakeActionButton("Connect Wi-Fi", x, 8, 114, 30, Color.FromArgb(14, 116, 144));
            connBar.Controls.Add(_btnConnect); x += 122;

            _btnSim = MakeActionButton("Demo Flight", x, 8, 102, 30, Color.FromArgb(67, 56, 202));
            connBar.Controls.Add(_btnSim); x += 114;

            _lblLinkBadge = new Label();
            _lblLinkBadge.Text = "● DISCONNECTED";
            _lblLinkBadge.Font = new Font("Segoe UI", 8.5f, FontStyle.Bold);
            _lblLinkBadge.ForeColor = TextMuted;
            _lblLinkBadge.BackColor = Color.FromArgb(30, 38, 48);
            _lblLinkBadge.TextAlign = ContentAlignment.MiddleCenter;
            _lblLinkBadge.SetBounds(x, 10, 132, 26);
            connBar.Controls.Add(_lblLinkBadge); x += 140;

            _lblStats = new Label();
            _lblStats.Text = "PKTS: 0  |  LOSS: 0  |  0.0 Hz  |  RSSI: -- dBm";
            _lblStats.Font = new Font("Consolas", 8.5f, FontStyle.Bold);
            _lblStats.ForeColor = TextMuted;
            _lblStats.AutoSize = true;
            _lblStats.Location = new Point(x, 15);
            connBar.Controls.Add(_lblStats);

            // Right-aligned sensor health pills
            FlowLayoutPanel healthFlow = new FlowLayoutPanel();
            healthFlow.Dock = DockStyle.Right;
            healthFlow.Width = 225;
            healthFlow.Padding = new Padding(0, 10, 8, 0);
            healthFlow.FlowDirection = FlowDirection.RightToLeft;
            healthFlow.BackColor = Color.Transparent;
            connBar.Controls.Add(healthFlow);

            _lblHealthMpu = MakeHealthPill("MPU6050");
            _lblHealthDht = MakeHealthPill("DHT11");
            _lblHealthBmp = MakeHealthPill("BMP280");
            healthFlow.Controls.Add(_lblHealthMpu);
            healthFlow.Controls.Add(_lblHealthDht);
            healthFlow.Controls.Add(_lblHealthBmp);

            // --- ROW 1: CSV / TXT Logging & Remote Command Bar ---
            Panel logBar = CreateBarPanel();
            root.Controls.Add(logBar, 0, 1);

            x = 10;
            logBar.Controls.Add(MakeBarLabel("Save Format:", x, 14)); x += 80;
            _cmbLogFormat = MakeDarkCombo(x, 10, 128, new string[] { "CSV + TXT (Both)", "CSV Only (.csv)", "TXT Only (.txt)" }, 0);
            logBar.Controls.Add(_cmbLogFormat); x += 136;

            _btnRecord = MakeActionButton("● Start Recording", x, 8, 134, 30, Color.FromArgb(21, 128, 61));
            logBar.Controls.Add(_btnRecord); x += 140;

            _btnExport = MakeActionButton("Export CSV/TXT...", x, 8, 126, 30, Color.FromArgb(51, 65, 85));
            logBar.Controls.Add(_btnExport); x += 134;

            _chkAutoRecord = new CheckBox();
            _chkAutoRecord.Text = "Auto-Log";
            _chkAutoRecord.ForeColor = TextMuted;
            _chkAutoRecord.AutoSize = true;
            _chkAutoRecord.Location = new Point(x, 14);
            logBar.Controls.Add(_chkAutoRecord); x += 82;

            string defaultLogs = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "telemetry_logs");
            _txtLogFolder = MakeDarkTextBox(x, 10, 185, defaultLogs);
            logBar.Controls.Add(_txtLogFolder); x += 190;

            _btnBrowseFolder = MakeActionButton("...", x, 9, 30, 28, Color.FromArgb(51, 65, 85));
            logBar.Controls.Add(_btnBrowseFolder); x += 35;

            _btnOpenFolder = MakeActionButton("Open Folder", x, 9, 90, 28, Color.FromArgb(51, 65, 85));
            logBar.Controls.Add(_btnOpenFolder); x += 98;

            _lblRecStatus = new Label();
            _lblRecStatus.Text = "Idle";
            _lblRecStatus.Font = new Font("Consolas", 8.2f, FontStyle.Bold);
            _lblRecStatus.ForeColor = TextMuted;
            _lblRecStatus.AutoSize = true;
            _lblRecStatus.Location = new Point(x, 15);
            logBar.Controls.Add(_lblRecStatus);

            // Right-aligned ESP32 UAV Commands
            FlowLayoutPanel cmdFlow = new FlowLayoutPanel();
            cmdFlow.Dock = DockStyle.Right;
            cmdFlow.Width = 370;
            cmdFlow.Padding = new Padding(0, 8, 8, 0);
            cmdFlow.FlowDirection = FlowDirection.RightToLeft;
            cmdFlow.BackColor = Color.Transparent;
            logBar.Controls.Add(cmdFlow);

            _btnClear = MakeActionButton("Clear", 0, 0, 56, 28, Color.FromArgb(71, 85, 105));
            _btnSetRate = MakeActionButton("Set Hz", 0, 0, 58, 28, Color.FromArgb(51, 65, 85));
            _cmbRate = MakeDarkCombo(0, 0, 62, new string[] { "2", "5", "10", "20" }, 2);
            _cmbRate.Margin = new Padding(3, 2, 3, 0);
            _btnCalib = MakeActionButton("Calib IMU", 0, 0, 76, 28, Color.FromArgb(146, 64, 14));
            _btnTare = MakeActionButton("Tare Alt", 0, 0, 70, 28, Color.FromArgb(30, 64, 175));

            cmdFlow.Controls.Add(_btnClear);
            cmdFlow.Controls.Add(_btnSetRate);
            cmdFlow.Controls.Add(_cmbRate);
            cmdFlow.Controls.Add(_btnCalib);
            cmdFlow.Controls.Add(_btnTare);

            // --- ROW 2: Main Telemetry Body (Left Instruments + Right Charts/Console) ---
            TableLayoutPanel body = new TableLayoutPanel();
            body.Dock = DockStyle.Fill;
            body.ColumnCount = 2;
            body.RowCount = 1;
            body.Margin = new Padding(0, 6, 0, 0);
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 368));
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            root.Controls.Add(body, 0, 2);

            // Left Column: Attitude Indicator + 3 Sensor Cards
            TableLayoutPanel leftCol = new TableLayoutPanel();
            leftCol.Dock = DockStyle.Fill;
            leftCol.ColumnCount = 1;
            leftCol.RowCount = 4;
            leftCol.Margin = new Padding(0, 0, 8, 0);
            leftCol.RowStyles.Add(new RowStyle(SizeType.Absolute, 232));
            leftCol.RowStyles.Add(new RowStyle(SizeType.Percent, 35));
            leftCol.RowStyles.Add(new RowStyle(SizeType.Percent, 25));
            leftCol.RowStyles.Add(new RowStyle(SizeType.Percent, 40));
            body.Controls.Add(leftCol, 0, 0);

            _attitude = new AttitudeIndicator();
            _attitude.Dock = DockStyle.Fill;
            _attitude.Margin = new Padding(0, 0, 0, 6);
            leftCol.Controls.Add(_attitude, 0, 0);

            // Card 1: BMP280 Barometer & Altimeter
            Panel bmpCard = CreateSensorCard("BMP280  —  BAROMETER & ALTIMETER", AccentCyan);
            bmpCard.Margin = new Padding(0, 0, 0, 6);
            leftCol.Controls.Add(bmpCard, 0, 1);
            TableLayoutPanel bmpGrid = CreateReadoutGrid(5);
            bmpCard.Controls.Add(bmpGrid);
            _valAltAgl = AddMetricRow(bmpGrid, 0, "Altitude (AGL)", "0.00 m", AccentCyan, true);
            _valAltAsl = AddMetricRow(bmpGrid, 1, "Altitude (ASL)", "0.00 m", TextPrimary, false);
            _valPressure = AddMetricRow(bmpGrid, 2, "Pressure", "1013.25 hPa", TextPrimary, false);
            _valVspeed = AddMetricRow(bmpGrid, 3, "Vertical Speed", "+0.00 m/s", AccentGreen, false);
            _valBmpTemp = AddMetricRow(bmpGrid, 4, "BMP280 Temp", "0.00 \u00B0C", AccentAmber, false);

            // Card 2: DHT11 Climate Sensor
            Panel dhtCard = CreateSensorCard("DHT11  —  AMBIENT ENVIRONMENT", Color.FromArgb(45, 212, 191));
            dhtCard.Margin = new Padding(0, 0, 0, 6);
            leftCol.Controls.Add(dhtCard, 0, 2);
            TableLayoutPanel dhtGrid = CreateReadoutGrid(3);
            dhtCard.Controls.Add(dhtGrid);
            _valDhtTemp = AddMetricRow(dhtGrid, 0, "Ambient Temp", "0.0 \u00B0C", Color.FromArgb(251, 146, 60), true);
            _valHumidity = AddMetricRow(dhtGrid, 1, "Rel. Humidity", "0.0 %", Color.FromArgb(45, 212, 191), true);
            _valDewPoint = AddMetricRow(dhtGrid, 2, "Dew Point", "0.0 \u00B0C", TextMuted, false);

            // Card 3: MPU6050 6-Axis IMU
            Panel mpuCard = CreateSensorCard("MPU6050  —  6-AXIS INERTIAL UNIT", AccentPurple);
            mpuCard.Margin = new Padding(0);
            leftCol.Controls.Add(mpuCard, 0, 3);
            TableLayoutPanel mpuGrid = CreateReadoutGrid(5);
            mpuCard.Controls.Add(mpuGrid);
            _valRollPitchYaw = AddMetricRow(mpuGrid, 0, "R / P / Y (\u00B0)", "0.0 / 0.0 / 0.0", AccentGreen, false);
            _valAccel = AddMetricRow(mpuGrid, 1, "Accel XYZ (g)", "0.00 / 0.00 / 1.00", TextPrimary, false);
            _valGyro = AddMetricRow(mpuGrid, 2, "Gyro XYZ (\u00B0/s)", "0.0 / 0.0 / 0.0", TextPrimary, false);
            _valTotalG = AddMetricRow(mpuGrid, 3, "Total G-Load", "1.00 g", AccentCyan, true);
            _valImuTemp = AddMetricRow(mpuGrid, 4, "IMU Die Temp", "0.0 \u00B0C", TextMuted, false);

            // Right Column: 2x2 Charts (Top 72%) + Raw Telemetry Console (Bottom 28%)
            TableLayoutPanel rightCol = new TableLayoutPanel();
            rightCol.Dock = DockStyle.Fill;
            rightCol.ColumnCount = 1;
            rightCol.RowCount = 2;
            rightCol.Margin = new Padding(0);
            rightCol.RowStyles.Add(new RowStyle(SizeType.Percent, 73));
            rightCol.RowStyles.Add(new RowStyle(SizeType.Percent, 27));
            body.Controls.Add(rightCol, 1, 0);

            TableLayoutPanel chartGrid = new TableLayoutPanel();
            chartGrid.Dock = DockStyle.Fill;
            chartGrid.ColumnCount = 2;
            chartGrid.RowCount = 2;
            chartGrid.Margin = new Padding(0, 0, 0, 6);
            chartGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
            chartGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50));
            chartGrid.RowStyles.Add(new RowStyle(SizeType.Percent, 50));
            chartGrid.RowStyles.Add(new RowStyle(SizeType.Percent, 50));
            rightCol.Controls.Add(chartGrid, 0, 0);

            _chartAlt = new TelemetryChart("ALTITUDE AGL (BMP280)", 150, 5.0);
            _chartAlt.AddSeries("AGL", "m", AccentCyan);
            _chartAlt.Dock = DockStyle.Fill;
            _chartAlt.Margin = new Padding(0, 0, 6, 6);
            chartGrid.Controls.Add(_chartAlt, 0, 0);

            _chartAttitude = new TelemetryChart("ATTITUDE — ROLL & PITCH (MPU6050)", 150, 20.0);
            _chartAttitude.AddSeries("Roll", "\u00B0", Color.FromArgb(52, 211, 153));
            _chartAttitude.AddSeries("Pitch", "\u00B0", AccentAmber);
            _chartAttitude.Dock = DockStyle.Fill;
            _chartAttitude.Margin = new Padding(0, 0, 0, 6);
            chartGrid.Controls.Add(_chartAttitude, 1, 0);

            _chartAccel = new TelemetryChart("ACCELERATION XYZ (MPU6050)", 150, 1.5);
            _chartAccel.AddSeries("Ax", "g", Color.FromArgb(248, 113, 113));
            _chartAccel.AddSeries("Ay", "g", Color.FromArgb(96, 165, 250));
            _chartAccel.AddSeries("Az", "g", AccentPurple);
            _chartAccel.Dock = DockStyle.Fill;
            _chartAccel.Margin = new Padding(0, 0, 6, 0);
            chartGrid.Controls.Add(_chartAccel, 0, 1);

            _chartEnv = new TelemetryChart("TEMP & HUMIDITY (BMP280 + DHT11)", 150, 10.0);
            _chartEnv.AddSeries("BmpT", "\u00B0C", Color.FromArgb(251, 146, 60));
            _chartEnv.AddSeries("DhtT", "\u00B0C", Color.FromArgb(244, 114, 182));
            _chartEnv.AddSeries("Hum", "%", Color.FromArgb(45, 212, 191));
            _chartEnv.Dock = DockStyle.Fill;
            _chartEnv.Margin = new Padding(0);
            chartGrid.Controls.Add(_chartEnv, 1, 1);

            // Bottom Console Card
            Panel consoleCard = new Panel();
            consoleCard.Dock = DockStyle.Fill;
            consoleCard.BackColor = BgPanel;
            consoleCard.Padding = new Padding(1);
            consoleCard.Paint += DrawCardBorder;
            rightCol.Controls.Add(consoleCard, 0, 1);

            Panel consoleHeader = new Panel();
            consoleHeader.Dock = DockStyle.Top;
            consoleHeader.Height = 24;
            consoleHeader.BackColor = Color.FromArgb(26, 33, 44);
            consoleCard.Controls.Add(consoleHeader);

            Label conTitle = new Label();
            conTitle.Text = "LIVE TELEMETRY STREAM & SYSTEM LOG";
            conTitle.Font = new Font("Segoe UI", 8.2f, FontStyle.Bold);
            conTitle.ForeColor = TextMuted;
            conTitle.AutoSize = true;
            conTitle.Location = new Point(8, 5);
            consoleHeader.Controls.Add(conTitle);

            _chkPauseConsole = new CheckBox();
            _chkPauseConsole.Text = "Pause Console";
            _chkPauseConsole.ForeColor = TextMuted;
            _chkPauseConsole.Font = new Font("Segoe UI", 8.0f);
            _chkPauseConsole.AutoSize = true;
            _chkPauseConsole.Dock = DockStyle.Right;
            _chkPauseConsole.Padding = new Padding(0, 3, 8, 0);
            consoleHeader.Controls.Add(_chkPauseConsole);

            _txtConsole = new RichTextBox();
            _txtConsole.Dock = DockStyle.Fill;
            _txtConsole.BackColor = Color.FromArgb(11, 15, 20);
            _txtConsole.ForeColor = Color.FromArgb(196, 210, 226);
            _txtConsole.Font = new Font("Consolas", 8.4f);
            _txtConsole.BorderStyle = BorderStyle.None;
            _txtConsole.ReadOnly = true;
            _txtConsole.WordWrap = false;
            consoleCard.Controls.Add(_txtConsole);
            _txtConsole.BringToFront();
        }

        private void WireEvents()
        {
            _cmbProtocol.SelectedIndexChanged += delegate
            {
                if (!_receiver.IsRunning)
                {
                    _txtPort.Text = (_cmbProtocol.SelectedIndex == 0) ? "4210" : "4211";
                }
            };

            _btnConnect.Click += OnConnectClick;
            _btnSim.Click += OnSimClick;
            _btnRecord.Click += OnRecordClick;
            _btnExport.Click += OnExportClick;
            _btnBrowseFolder.Click += OnBrowseFolderClick;
            _btnOpenFolder.Click += OnOpenFolderClick;

            _btnTare.Click += delegate { SendUavCommand("TARE"); };
            _btnCalib.Click += delegate { SendUavCommand("CALIB"); };
            _btnSetRate.Click += delegate
            {
                string r = _cmbRate.SelectedItem != null ? _cmbRate.SelectedItem.ToString() : "10";
                SendUavCommand("RATE:" + r);
            };
            _btnClear.Click += OnClearClick;

            _receiver.PacketReceived += OnIncomingPacket;
            _receiver.AckReceived += OnIncomingAck;
            _receiver.StatusChanged += OnNetworkStatusChanged;
            _receiver.ErrorOccurred += OnNetworkError;

            _simulator.PacketGenerated += OnIncomingPacket;
            _simulator.AckGenerated += OnIncomingAck;
        }

        private void OnConnectClick(object sender, EventArgs e)
        {
            if (_receiver.IsRunning)
            {
                _receiver.Stop();
                UpdateConnectionButtons();
                AppendConsole("Wi-Fi link disconnected by user.", AccentAmber);
                return;
            }

            if (_simulator.IsRunning)
            {
                _simulator.Stop();
            }

            int port;
            if (!int.TryParse(_txtPort.Text.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out port) || port < 1 || port > 65535)
            {
                MessageBox.Show(this, "Please enter a valid port number (1 - 65535).", "Invalid Port", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }

            ConnectionMode mode = (_cmbProtocol.SelectedIndex == 0) ? ConnectionMode.Udp : ConnectionMode.Tcp;
            string host = _txtIp.Text.Trim();
            ResetSequenceTracking();
            _receiver.Start(mode, host, port);
            UpdateConnectionButtons();

            AppendConsole(string.Format("Starting {0} link to {1}:{2}...", mode, host, port), AccentCyan);

            if (_chkAutoRecord.Checked && !_logger.IsRecording)
            {
                StartRecordingSafe();
            }
        }

        private void OnSimClick(object sender, EventArgs e)
        {
            if (_simulator.IsRunning)
            {
                _simulator.Stop();
                UpdateConnectionButtons();
                SetBadge("● DISCONNECTED", TextMuted, Color.FromArgb(30, 38, 48));
                AppendConsole("Flight simulator stopped.", AccentAmber);
                return;
            }

            if (_receiver.IsRunning)
            {
                _receiver.Stop();
            }

            ResetSequenceTracking();
            int hz = 10;
            if (_cmbRate.SelectedItem != null)
            {
                int.TryParse(_cmbRate.SelectedItem.ToString(), out hz);
            }
            _simulator.Start(hz);
            UpdateConnectionButtons();
            SetBadge("● SIMULATOR", Color.White, Color.FromArgb(67, 56, 202));
            AppendConsole("Built-in UAV Flight Simulator active (BMP280 + DHT11 + MPU6050 @ " + hz + " Hz).", AccentPurple);

            if (_chkAutoRecord.Checked && !_logger.IsRecording)
            {
                StartRecordingSafe();
            }
        }

        private void OnRecordClick(object sender, EventArgs e)
        {
            if (_logger.IsRecording)
            {
                string csv = _logger.CurrentCsvPath;
                string txt = _logger.CurrentTxtPath;
                long count = _logger.PacketsWritten;
                _logger.StopRecording();
                UpdateRecordButton();
                AppendConsole(string.Format("Recording stopped ({0} packets saved).", count), AccentGreen);
                if (!string.IsNullOrEmpty(csv)) AppendConsole("  CSV saved: " + csv, AccentGreen);
                if (!string.IsNullOrEmpty(txt)) AppendConsole("  TXT saved: " + txt, AccentGreen);
            }
            else
            {
                StartRecordingSafe();
            }
        }

        private void StartRecordingSafe()
        {
            try
            {
                LogFileFormat fmt = (LogFileFormat)_cmbLogFormat.SelectedIndex;
                string dir = _txtLogFolder.Text.Trim();
                string src = _simulator.IsRunning ? "Built-in Flight Simulator"
                           : (_receiver.IsRunning ? _receiver.SourceSummary : "Wi-Fi Standby");
                _logger.StartRecording(dir, fmt, src);
                UpdateRecordButton();
                AppendConsole("Recording started -> " + dir, AccentRed);
                if (!string.IsNullOrEmpty(_logger.CurrentCsvPath))
                    AppendConsole("  CSV: " + Path.GetFileName(_logger.CurrentCsvPath), TextMuted);
                if (!string.IsNullOrEmpty(_logger.CurrentTxtPath))
                    AppendConsole("  TXT: " + Path.GetFileName(_logger.CurrentTxtPath), TextMuted);
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, "Could not start telemetry recording:\n" + ex.Message, "Logging Error", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private void OnExportClick(object sender, EventArgs e)
        {
            List<TelemetryPacket> snapshot;
            lock (_dataLock)
            {
                snapshot = new List<TelemetryPacket>(_sessionBuffer);
            }

            if (snapshot.Count == 0)
            {
                MessageBox.Show(this, "No telemetry packets have been received in this session yet.\nConnect to the ESP32 or start Demo Flight first.", "Nothing to Export", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }

            using (SaveFileDialog dlg = new SaveFileDialog())
            {
                dlg.Title = "Export UAV Telemetry Session";
                dlg.InitialDirectory = EnsureLogFolder();
                dlg.Filter = "CSV Telemetry File (*.csv)|*.csv|Formatted Text Log (*.txt)|*.txt";
                dlg.FileName = "uav_export_" + DateTime.Now.ToString("yyyy-MM-dd_HH-mm-ss", CultureInfo.InvariantCulture);

                if (dlg.ShowDialog(this) == DialogResult.OK)
                {
                    try
                    {
                        bool asTxt = dlg.FilterIndex == 2 || dlg.FileName.EndsWith(".txt", StringComparison.OrdinalIgnoreCase);
                        string src = _simulator.IsRunning ? "Built-in Flight Simulator" : _receiver.SourceSummary;
                        TelemetryLogger.ExportSession(snapshot, dlg.FileName, asTxt, src);
                        AppendConsole(string.Format("Exported {0} packets to {1}", snapshot.Count, dlg.FileName), AccentGreen);
                        MessageBox.Show(this, string.Format("Exported {0} telemetry packets to:\n{1}", snapshot.Count, dlg.FileName), "Export Complete", MessageBoxButtons.OK, MessageBoxIcon.Information);
                    }
                    catch (Exception ex)
                    {
                        MessageBox.Show(this, "Export failed:\n" + ex.Message, "Export Error", MessageBoxButtons.OK, MessageBoxIcon.Error);
                    }
                }
            }
        }

        private void OnBrowseFolderClick(object sender, EventArgs e)
        {
            using (FolderBrowserDialog dlg = new FolderBrowserDialog())
            {
                dlg.Description = "Choose folder for saved CSV / TXT telemetry logs";
                dlg.SelectedPath = EnsureLogFolder();
                if (dlg.ShowDialog(this) == DialogResult.OK)
                {
                    _txtLogFolder.Text = dlg.SelectedPath;
                }
            }
        }

        private void OnOpenFolderClick(object sender, EventArgs e)
        {
            try
            {
                string dir = EnsureLogFolder();
                Process.Start("explorer.exe", dir);
            }
            catch (Exception ex)
            {
                AppendConsole("Could not open folder: " + ex.Message, AccentRed);
            }
        }

        private string EnsureLogFolder()
        {
            string dir = _txtLogFolder.Text.Trim();
            if (string.IsNullOrWhiteSpace(dir))
            {
                dir = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "telemetry_logs");
                _txtLogFolder.Text = dir;
            }
            Directory.CreateDirectory(dir);
            return dir;
        }

        private void SendUavCommand(string cmd)
        {
            if (_simulator.IsRunning)
            {
                _simulator.HandleCommand(cmd);
                AppendConsole("[CMD -> SIM] " + cmd, AccentAmber);
            }
            else if (_receiver.IsRunning)
            {
                bool ok = _receiver.SendCommand(cmd);
                AppendConsole(ok ? ("[CMD -> ESP32] " + cmd) : ("[CMD FAILED] " + cmd), ok ? AccentAmber : AccentRed);
            }
            else
            {
                AppendConsole("Connect Wi-Fi or start Demo Flight before sending commands.", TextMuted);
            }
        }

        private void OnClearClick(object sender, EventArgs e)
        {
            lock (_dataLock)
            {
                _sessionBuffer.Clear();
                _uiQueue.Clear();
                _rateWindow.Clear();
                _totalPackets = 0;
                _droppedPackets = 0;
                _hasLastSeq = false;
            }
            _chartAlt.Clear();
            _chartAttitude.Clear();
            _chartAccel.Clear();
            _chartEnv.Clear();
            _txtConsole.Clear();
            AppendConsole("Session charts and buffer cleared.", AccentCyan);
        }

        private void ResetSequenceTracking()
        {
            lock (_dataLock)
            {
                _hasLastSeq = false;
                _lastSeq = 0;
                _rateWindow.Clear();
            }
        }

        // Background thread handler -> thread-safe logging + UI queueing
        private void OnIncomingPacket(TelemetryPacket pkt)
        {
            // Log to disk immediately on receiver thread so CSV/TXT never stalls on UI
            _logger.WritePacket(pkt);

            lock (_dataLock)
            {
                _totalPackets++;
                if (_hasLastSeq && pkt.Seq > _lastSeq + 1)
                {
                    uint gap = pkt.Seq - _lastSeq - 1;
                    if (gap < 10000) _droppedPackets += gap;
                }
                _lastSeq = pkt.Seq;
                _hasLastSeq = true;
                _lastPacketUtc = DateTime.UtcNow;
                _latestPacket = pkt;

                _rateWindow.Enqueue(_lastPacketUtc);
                DateTime cutoff = _lastPacketUtc.AddSeconds(-2.0);
                while (_rateWindow.Count > 0 && _rateWindow.Peek() < cutoff)
                {
                    _rateWindow.Dequeue();
                }

                if (_sessionBuffer.Count >= MaxSessionBuffer)
                {
                    _sessionBuffer.RemoveAt(0);
                }
                _sessionBuffer.Add(pkt);
                _uiQueue.Enqueue(pkt);
            }
        }

        private void OnIncomingAck(string ackJson)
        {
            if (IsDisposed) return;
            try
            {
                BeginInvoke(new Action(delegate
                {
                    AppendConsole("[ACK] " + ackJson, AccentGreen);
                }));
            }
            catch { }
        }

        private void OnNetworkStatusChanged(string status, bool connected)
        {
            if (IsDisposed) return;
            try
            {
                BeginInvoke(new Action(delegate
                {
                    if (!_simulator.IsRunning)
                    {
                        if (!_receiver.IsRunning)
                        {
                            SetBadge("● DISCONNECTED", TextMuted, Color.FromArgb(30, 38, 48));
                        }
                        else if (connected)
                        {
                            SetBadge("● WAITING DATA", AccentAmber, Color.FromArgb(66, 46, 12));
                        }
                        else
                        {
                            SetBadge("● CONNECTING", AccentAmber, Color.FromArgb(66, 46, 12));
                        }
                    }
                    AppendConsole("[NET] " + status, connected ? AccentCyan : AccentAmber);
                }));
            }
            catch { }
        }

        private void OnNetworkError(string err)
        {
            if (IsDisposed) return;
            try
            {
                BeginInvoke(new Action(delegate
                {
                    AppendConsole("[ERR] " + err, AccentRed);
                }));
            }
            catch { }
        }

        private void OnUiTick(object sender, EventArgs e)
        {
            List<TelemetryPacket> batch = new List<TelemetryPacket>();
            long totalPkts;
            long droppedPkts;
            double rateHz;
            DateTime lastUtc;
            TelemetryPacket latest;

            lock (_dataLock)
            {
                while (_uiQueue.Count > 0)
                {
                    batch.Add(_uiQueue.Dequeue());
                }
                DateTime nowUtc = DateTime.UtcNow;
                DateTime cutoff = nowUtc.AddSeconds(-2.0);
                while (_rateWindow.Count > 0 && _rateWindow.Peek() < cutoff)
                {
                    _rateWindow.Dequeue();
                }
                totalPkts = _totalPackets;
                droppedPkts = _droppedPackets;
                rateHz = _rateWindow.Count / 2.0;
                lastUtc = _lastPacketUtc;
                latest = _latestPacket;
            }

            if (batch.Count > 0)
            {
                for (int i = 0; i < batch.Count; i++)
                {
                    TelemetryPacket p = batch[i];
                    _chartAlt.AppendValues(p.AltitudeAglM);
                    _chartAttitude.AppendValues(p.RollDeg, p.PitchDeg);
                    _chartAccel.AppendValues(p.AxG, p.AyG, p.AzG);
                    _chartEnv.AppendValues(p.BmpTempC, p.DhtTempC, p.HumidityPct);
                }

                // Append latest packet in batch to console (throttled neatly to UI tick)
                if (!_chkPauseConsole.Checked)
                {
                    TelemetryPacket tail = batch[batch.Count - 1];
                    AppendConsole(string.Format(
                        CultureInfo.InvariantCulture,
                        "#{0,-5} AGL={1,6:F2}m P={2,7:F2}hPa BmpT={3,5:F1}C | DhtT={4,4:F1}C Hum={5,4:F1}% | R={6,6:+0.0;-0.0;0.0} P={7,6:+0.0;-0.0;0.0} Y={8,6:+0.0;-0.0;0.0} G={9:F2} | RSSI={10}dBm",
                        tail.Seq, tail.AltitudeAglM, tail.PressureHpa, tail.BmpTempC,
                        tail.DhtTempC, tail.HumidityPct,
                        tail.RollDeg, tail.PitchDeg, tail.YawDeg, tail.TotalG, tail.RssiDbm),
                        Color.FromArgb(186, 204, 224));
                }

                UpdateSensorCards(latest);
            }

            // Update link badge & stats
            bool linkAlive = (lastUtc != DateTime.MinValue) && ((DateTime.UtcNow - lastUtc).TotalSeconds < 3.0);
            if (_simulator.IsRunning)
            {
                SetBadge("● SIMULATOR", Color.White, Color.FromArgb(67, 56, 202));
            }
            else if (_receiver.IsRunning)
            {
                if (linkAlive)
                {
                    SetBadge("● LINK ACTIVE", Color.White, Color.FromArgb(21, 128, 61));
                }
                else if (lastUtc != DateTime.MinValue)
                {
                    SetBadge("● LINK LOST", Color.White, Color.FromArgb(185, 28, 28));
                }
            }

            string rssiStr = (latest != null && linkAlive) ? latest.RssiDbm.ToString(CultureInfo.InvariantCulture) : "--";
            _lblStats.Text = string.Format(
                CultureInfo.InvariantCulture,
                "PKTS: {0}  |  LOSS: {1}  |  {2:F1} Hz  |  RSSI: {3} dBm",
                totalPkts, droppedPkts, rateHz, rssiStr);

            if (_logger.IsRecording)
            {
                _lblRecStatus.Text = string.Format(CultureInfo.InvariantCulture, "REC: {0} rows", _logger.PacketsWritten);
                _lblRecStatus.ForeColor = AccentRed;
            }
            else
            {
                _lblRecStatus.Text = string.Format(CultureInfo.InvariantCulture, "Buf: {0}", totalPkts);
                _lblRecStatus.ForeColor = TextMuted;
            }

            if (_smokeMode && _smokeStartUtc != DateTime.MinValue &&
                (DateTime.UtcNow - _smokeStartUtc).TotalSeconds >= 1.5 && totalPkts >= 5)
            {
                _smokeMode = false;
                Close();
            }
        }

        private void UpdateSensorCards(TelemetryPacket p)
        {
            if (p == null) return;
            CultureInfo inv = CultureInfo.InvariantCulture;

            _attitude.UpdateAttitude(p.RollDeg, p.PitchDeg, p.YawDeg, p.TotalG, p.MpuOk);

            _valAltAgl.Text = string.Format(inv, "{0:F2} m", p.AltitudeAglM);
            _valAltAsl.Text = string.Format(inv, "{0:F2} m", p.AltitudeAslM);
            _valPressure.Text = string.Format(inv, "{0:F2} hPa", p.PressureHpa);
            _valVspeed.Text = string.Format(inv, "{0:+0.00;-0.00;0.00} m/s", p.VerticalSpeedMs);
            _valVspeed.ForeColor = p.VerticalSpeedMs >= -0.05 ? AccentGreen : AccentAmber;
            _valBmpTemp.Text = string.Format(inv, "{0:F2} \u00B0C", p.BmpTempC);

            _valDhtTemp.Text = string.Format(inv, "{0:F1} \u00B0C", p.DhtTempC);
            _valHumidity.Text = string.Format(inv, "{0:F1} %", p.HumidityPct);
            _valDewPoint.Text = string.Format(inv, "{0:F1} \u00B0C", p.DewPointC);

            _valRollPitchYaw.Text = string.Format(inv, "{0:+0.0;-0.0;0.0} / {1:+0.0;-0.0;0.0} / {2:+0.0;-0.0;0.0}", p.RollDeg, p.PitchDeg, p.YawDeg);
            _valAccel.Text = string.Format(inv, "{0:+0.00;-0.00;0.00} / {1:+0.00;-0.00;0.00} / {2:+0.00;-0.00;0.00}", p.AxG, p.AyG, p.AzG);
            _valGyro.Text = string.Format(inv, "{0:+0.0;-0.0;0.0} / {1:+0.0;-0.0;0.0} / {2:+0.0;-0.0;0.0}", p.GxDps, p.GyDps, p.GzDps);
            _valTotalG.Text = string.Format(inv, "{0:F2} g", p.TotalG);
            _valTotalG.ForeColor = p.TotalG > 3.0 ? AccentRed : (p.TotalG > 1.8 ? AccentAmber : AccentCyan);
            _valImuTemp.Text = string.Format(inv, "{0:F1} \u00B0C", p.ImuTempC);

            SetHealthPill(_lblHealthBmp, "BMP280", p.BmpOk);
            SetHealthPill(_lblHealthDht, "DHT11", p.DhtOk);
            SetHealthPill(_lblHealthMpu, "MPU6050", p.MpuOk);
        }

        private void UpdateConnectionButtons()
        {
            bool netOn = _receiver.IsRunning;
            bool simOn = _simulator.IsRunning;

            _btnConnect.Text = netOn ? "Disconnect" : "Connect Wi-Fi";
            _btnConnect.BackColor = netOn ? Color.FromArgb(185, 28, 28) : Color.FromArgb(14, 116, 144);
            _cmbProtocol.Enabled = !netOn;
            _txtIp.Enabled = !netOn;
            _txtPort.Enabled = !netOn;

            _btnSim.Text = simOn ? "Stop Demo" : "Demo Flight";
            _btnSim.BackColor = simOn ? Color.FromArgb(185, 28, 28) : Color.FromArgb(67, 56, 202);
        }

        private void UpdateRecordButton()
        {
            bool rec = _logger.IsRecording;
            _btnRecord.Text = rec ? "■ Stop Recording" : "● Start Recording";
            _btnRecord.BackColor = rec ? Color.FromArgb(220, 38, 38) : Color.FromArgb(21, 128, 61);
            _cmbLogFormat.Enabled = !rec;
            _txtLogFolder.Enabled = !rec;
            _btnBrowseFolder.Enabled = !rec;
        }

        private void SetBadge(string text, Color fg, Color bg)
        {
            _lblLinkBadge.Text = text;
            _lblLinkBadge.ForeColor = fg;
            _lblLinkBadge.BackColor = bg;
        }

        private static void SetHealthPill(Label lbl, string name, bool ok)
        {
            lbl.Text = (ok ? "✓ " : "✕ ") + name;
            lbl.BackColor = ok ? Color.FromArgb(20, 83, 45) : Color.FromArgb(127, 29, 29);
            lbl.ForeColor = ok ? Color.FromArgb(134, 239, 172) : Color.FromArgb(252, 165, 165);
        }

        private void AppendConsole(string text, Color color)
        {
            if (_txtConsole.IsDisposed) return;
            if (_txtConsole.Lines.Length > 250)
            {
                _txtConsole.Select(0, _txtConsole.GetFirstCharIndexFromLine(80));
                _txtConsole.ReadOnly = false;
                _txtConsole.SelectedText = "";
                _txtConsole.ReadOnly = true;
            }
            string stamp = DateTime.Now.ToString("HH:mm:ss.ff ", CultureInfo.InvariantCulture);
            _txtConsole.SelectionStart = _txtConsole.TextLength;
            _txtConsole.SelectionColor = Color.FromArgb(100, 116, 139);
            _txtConsole.AppendText(stamp);
            _txtConsole.SelectionColor = color;
            _txtConsole.AppendText(text + Environment.NewLine);
            _txtConsole.ScrollToCaret();
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            if (_uiTimer != null)
            {
                _uiTimer.Stop();
                _uiTimer.Dispose();
            }
            _simulator.Dispose();
            _receiver.Dispose();
            _logger.Dispose();
            base.OnFormClosing(e);
        }

        // --- UI Factory Helpers ---
        private Panel CreateBarPanel()
        {
            Panel p = new Panel();
            p.Dock = DockStyle.Fill;
            p.BackColor = BgPanel;
            p.Margin = new Padding(0, 0, 0, 5);
            p.Paint += DrawCardBorder;
            return p;
        }

        private Panel CreateSensorCard(string title, Color accent)
        {
            Panel card = new Panel();
            card.Dock = DockStyle.Fill;
            card.BackColor = BgPanel;
            card.Padding = new Padding(8, 28, 8, 6);
            card.Paint += delegate(object s, PaintEventArgs pe)
            {
                DrawCardBorder(s, pe);
                using (SolidBrush stripe = new SolidBrush(accent))
                {
                    pe.Graphics.FillRectangle(stripe, 1, 1, 3, card.Height - 2);
                }
                using (Font f = new Font("Segoe UI", 8.2f, FontStyle.Bold))
                using (SolidBrush tb = new SolidBrush(accent))
                {
                    pe.Graphics.DrawString(title, f, tb, 10, 6);
                }
                using (Pen div = new Pen(Color.FromArgb(36, 45, 58), 1f))
                {
                    pe.Graphics.DrawLine(div, 10, 24, card.Width - 10, 24);
                }
            };
            return card;
        }

        private static TableLayoutPanel CreateReadoutGrid(int rows)
        {
            TableLayoutPanel tbl = new TableLayoutPanel();
            tbl.Dock = DockStyle.Fill;
            tbl.ColumnCount = 2;
            tbl.RowCount = rows;
            tbl.BackColor = Color.Transparent;
            tbl.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 44));
            tbl.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 56));
            for (int i = 0; i < rows; i++)
            {
                tbl.RowStyles.Add(new RowStyle(SizeType.Percent, 100f / rows));
            }
            return tbl;
        }

        private static Label AddMetricRow(TableLayoutPanel grid, int row, string labelText, string initVal, Color valColor, bool big)
        {
            Label name = new Label();
            name.Text = labelText;
            name.ForeColor = TextMuted;
            name.Font = new Font("Segoe UI", 8.5f);
            name.Dock = DockStyle.Fill;
            name.TextAlign = ContentAlignment.MiddleLeft;
            grid.Controls.Add(name, 0, row);

            Label val = new Label();
            val.Text = initVal;
            val.ForeColor = valColor;
            val.Font = new Font("Consolas", big ? 10.5f : 9.2f, FontStyle.Bold);
            val.Dock = DockStyle.Fill;
            val.TextAlign = ContentAlignment.MiddleRight;
            grid.Controls.Add(val, 1, row);
            return val;
        }

        private static void DrawCardBorder(object sender, PaintEventArgs e)
        {
            Control c = sender as Control;
            if (c == null) return;
            using (Pen pen = new Pen(BorderCol, 1f))
            {
                e.Graphics.DrawRectangle(pen, 0, 0, c.Width - 1, c.Height - 1);
            }
        }

        private static Label MakeBarLabel(string text, int x, int y)
        {
            Label l = new Label();
            l.Text = text;
            l.ForeColor = TextMuted;
            l.AutoSize = true;
            l.Location = new Point(x, y);
            return l;
        }

        private static TextBox MakeDarkTextBox(int x, int y, int width, string text)
        {
            TextBox tb = new TextBox();
            tb.BackColor = BgInput;
            tb.ForeColor = TextPrimary;
            tb.BorderStyle = BorderStyle.FixedSingle;
            tb.Font = new Font("Consolas", 9.0f);
            tb.Text = text;
            tb.SetBounds(x, y, width, 25);
            return tb;
        }

        private static ComboBox MakeDarkCombo(int x, int y, int width, string[] items, int defaultIdx)
        {
            ComboBox cb = new ComboBox();
            cb.DropDownStyle = ComboBoxStyle.DropDownList;
            cb.FlatStyle = FlatStyle.Flat;
            cb.BackColor = BgInput;
            cb.ForeColor = TextPrimary;
            cb.Font = new Font("Segoe UI", 8.8f);
            cb.Items.AddRange(items);
            cb.SelectedIndex = defaultIdx;
            cb.SetBounds(x, y, width, 25);
            return cb;
        }

        private static Button MakeActionButton(string text, int x, int y, int w, int h, Color bg)
        {
            Button b = new Button();
            b.Text = text;
            b.BackColor = bg;
            b.ForeColor = Color.White;
            b.FlatStyle = FlatStyle.Flat;
            b.FlatAppearance.BorderSize = 0;
            b.Font = new Font("Segoe UI", 8.5f, FontStyle.Bold);
            b.Cursor = Cursors.Hand;
            b.SetBounds(x, y, w, h);
            return b;
        }

        private static Label MakeHealthPill(string sensorName)
        {
            Label l = new Label();
            l.Text = "• " + sensorName;
            l.Font = new Font("Consolas", 7.8f, FontStyle.Bold);
            l.BackColor = Color.FromArgb(30, 38, 48);
            l.ForeColor = TextMuted;
            l.TextAlign = ContentAlignment.MiddleCenter;
            l.Size = new Size(68, 24);
            l.Margin = new Padding(4, 0, 0, 0);
            return l;
        }
    }
}
