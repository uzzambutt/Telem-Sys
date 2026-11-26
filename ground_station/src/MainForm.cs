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
        private static readonly Color AccentTeal = Color.FromArgb(45, 212, 191);
        private static readonly Color AccentGreen = Color.FromArgb(34, 197, 94);
        private static readonly Color AccentRed = Color.FromArgb(239, 68, 68);
        private static readonly Color AccentAmber = Color.FromArgb(245, 158, 11);
        private static readonly Color AccentPurple = Color.FromArgb(192, 132, 252);

        // Backend subsystems
        private readonly SerialReceiver _serial = new SerialReceiver();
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

        // Top Connection Bar Controls (ESP32 NRF24L01+ USB Bridge)
        private ComboBox _cmbComPort;
        private Button _btnRefreshPorts;
        private ComboBox _cmbBaud;
        private Button _btnConnect;
        private Button _btnSim;
        private Label _lblLinkBadge;
        private Label _lblStats;
        private Label _lblHealthBmp;
        private Label _lblHealthDht;
        private Label _lblHealthMpu;
        private Label _lblHealthMag;

        // Recording & NRF24 Command Bar Controls
        private ComboBox _cmbLogFormat;
        private Button _btnRecord;
        private Button _btnExport;
        private CheckBox _chkAutoRecord;
        private TextBox _txtLogFolder;
        private Button _btnBrowseFolder;
        private Button _btnOpenFolder;
        private Label _lblRecStatus;

        private Button _btnTare;
        private Button _btnCalibImu;
        private Button _btnCalibMag;
        private ComboBox _cmbPaLevel;
        private Button _btnSetPa;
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
        private Label _valTotalGImuT;

        private Label _valHeading;
        private Label _valMagXyz;
        private Label _valMagField;

        // Right Column Charts & Console
        private TelemetryChart _chartAlt;
        private TelemetryChart _chartAttitude;
        private TelemetryChart _chartMag;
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
            Text = "ESP32 UAV Telemetry Ground Station  |  NRF24L01+ PA+LNA  |  BMP280 + DHT11 + MPU6050 + GY-271";
            Size = new Size(1420, 880);
            MinimumSize = new Size(1220, 740);
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = BgWindow;
            ForeColor = TextPrimary;
            Font = new Font("Segoe UI", 9.0f);

            BuildLayout();
            WireEvents();
            RefreshComPorts();

            _uiTimer = new System.Windows.Forms.Timer();
            _uiTimer.Interval = 60;
            _uiTimer.Tick += OnUiTick;
            _uiTimer.Start();

            AppendConsole("Ground Station ready. Plug in your Ground Station ESP32 (NRF24L01+ RX), select its COM port, and click 'Connect USB' — or click 'Demo Flight' to test immediately.", AccentCyan);
        }

        private void BuildLayout()
        {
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

            // --- ROW 0: USB Serial (ESP32 NRF24 Receiver) Connection & Sensor Health ---
            Panel connBar = CreateBarPanel();
            root.Controls.Add(connBar, 0, 0);

            int x = 10;
            connBar.Controls.Add(MakeBarLabel("RX COM Port:", x, 14)); x += 78;
            _cmbComPort = new ComboBox();
            _cmbComPort.DropDownStyle = ComboBoxStyle.DropDown;
            _cmbComPort.FlatStyle = FlatStyle.Flat;
            _cmbComPort.BackColor = BgInput;
            _cmbComPort.ForeColor = TextPrimary;
            _cmbComPort.Font = new Font("Consolas", 9.0f);
            _cmbComPort.SetBounds(x, 10, 86, 25);
            connBar.Controls.Add(_cmbComPort); x += 90;

            _btnRefreshPorts = MakeActionButton("\u21BB", x, 9, 30, 27, Color.FromArgb(51, 65, 85));
            connBar.Controls.Add(_btnRefreshPorts); x += 36;

            connBar.Controls.Add(MakeBarLabel("Baud:", x, 14)); x += 38;
            _cmbBaud = MakeDarkCombo(x, 10, 82, new string[] { "115200", "230400", "500000", "921600" }, 0);
            connBar.Controls.Add(_cmbBaud); x += 88;

            _btnConnect = MakeActionButton("Connect USB", x, 8, 106, 30, Color.FromArgb(14, 116, 144));
            connBar.Controls.Add(_btnConnect); x += 112;

            _btnSim = MakeActionButton("Demo Flight", x, 8, 96, 30, Color.FromArgb(67, 56, 202));
            connBar.Controls.Add(_btnSim); x += 104;

            _lblLinkBadge = new Label();
            _lblLinkBadge.Text = "\u25CF DISCONNECTED";
            _lblLinkBadge.Font = new Font("Segoe UI", 8.2f, FontStyle.Bold);
            _lblLinkBadge.ForeColor = TextMuted;
            _lblLinkBadge.BackColor = Color.FromArgb(30, 38, 48);
            _lblLinkBadge.TextAlign = ContentAlignment.MiddleCenter;
            _lblLinkBadge.SetBounds(x, 10, 126, 26);
            connBar.Controls.Add(_lblLinkBadge); x += 132;

            _lblStats = new Label();
            _lblStats.Text = "PKTS: 0 | LOSS: 0 | 0.0Hz | LQI: --% | RF: --";
            _lblStats.Font = new Font("Consolas", 8.2f, FontStyle.Bold);
            _lblStats.ForeColor = TextMuted;
            _lblStats.AutoSize = true;
            _lblStats.Location = new Point(x, 15);
            connBar.Controls.Add(_lblStats);

            // Right-aligned 4 sensor health pills (BMP280, DHT11, MPU6050, GY-271)
            FlowLayoutPanel healthFlow = new FlowLayoutPanel();
            healthFlow.Dock = DockStyle.Right;
            healthFlow.Width = 276;
            healthFlow.Padding = new Padding(0, 10, 6, 0);
            healthFlow.FlowDirection = FlowDirection.RightToLeft;
            healthFlow.BackColor = Color.Transparent;
            connBar.Controls.Add(healthFlow);

            _lblHealthMag = MakeHealthPill("GY-271");
            _lblHealthMpu = MakeHealthPill("MPU6050");
            _lblHealthDht = MakeHealthPill("DHT11");
            _lblHealthBmp = MakeHealthPill("BMP280");
            healthFlow.Controls.Add(_lblHealthMag);
            healthFlow.Controls.Add(_lblHealthMpu);
            healthFlow.Controls.Add(_lblHealthDht);
            healthFlow.Controls.Add(_lblHealthBmp);

            // --- ROW 1: CSV / TXT Logging & Remote NRF24 ACK Commands ---
            Panel logBar = CreateBarPanel();
            root.Controls.Add(logBar, 0, 1);

            x = 10;
            _cmbLogFormat = MakeDarkCombo(x, 10, 122, new string[] { "CSV + TXT (Both)", "CSV Only (.csv)", "TXT Only (.txt)" }, 0);
            logBar.Controls.Add(_cmbLogFormat); x += 128;

            _btnRecord = MakeActionButton("\u25CF Record", x, 8, 92, 30, Color.FromArgb(21, 128, 61));
            logBar.Controls.Add(_btnRecord); x += 98;

            _btnExport = MakeActionButton("Export...", x, 8, 76, 30, Color.FromArgb(51, 65, 85));
            logBar.Controls.Add(_btnExport); x += 82;

            _chkAutoRecord = new CheckBox();
            _chkAutoRecord.Text = "Auto";
            _chkAutoRecord.ForeColor = TextMuted;
            _chkAutoRecord.AutoSize = true;
            _chkAutoRecord.Location = new Point(x, 14);
            logBar.Controls.Add(_chkAutoRecord); x += 56;

            string defaultLogs = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "telemetry_logs");
            _txtLogFolder = MakeDarkTextBox(x, 10, 152, defaultLogs);
            logBar.Controls.Add(_txtLogFolder); x += 156;

            _btnBrowseFolder = MakeActionButton("...", x, 9, 28, 28, Color.FromArgb(51, 65, 85));
            logBar.Controls.Add(_btnBrowseFolder); x += 32;

            _btnOpenFolder = MakeActionButton("Open", x, 9, 52, 28, Color.FromArgb(51, 65, 85));
            logBar.Controls.Add(_btnOpenFolder); x += 58;

            _lblRecStatus = new Label();
            _lblRecStatus.Text = "Idle";
            _lblRecStatus.Font = new Font("Consolas", 8.0f, FontStyle.Bold);
            _lblRecStatus.ForeColor = TextMuted;
            _lblRecStatus.AutoSize = true;
            _lblRecStatus.Location = new Point(x, 15);
            logBar.Controls.Add(_lblRecStatus);

            // Right-aligned NRF24L01+ Remote Commands (via Ground ESP32 ACK Payloads)
            FlowLayoutPanel cmdFlow = new FlowLayoutPanel();
            cmdFlow.Dock = DockStyle.Right;
            cmdFlow.Width = 576;
            cmdFlow.Padding = new Padding(0, 8, 6, 0);
            cmdFlow.FlowDirection = FlowDirection.RightToLeft;
            cmdFlow.BackColor = Color.Transparent;
            logBar.Controls.Add(cmdFlow);

            _btnClear = MakeActionButton("Clear", 0, 0, 50, 28, Color.FromArgb(71, 85, 105));
            _btnSetRate = MakeActionButton("Set Hz", 0, 0, 52, 28, Color.FromArgb(51, 65, 85));
            _cmbRate = MakeDarkCombo(0, 0, 50, new string[] { "2", "5", "10", "20" }, 2);
            _cmbRate.Margin = new Padding(2, 2, 2, 0);

            _btnSetPa = MakeActionButton("Set PA", 0, 0, 52, 28, Color.FromArgb(15, 118, 110));
            _cmbPaLevel = MakeDarkCombo(0, 0, 62, new string[] { "LOW", "HIGH", "MAX", "MIN" }, 0);
            _cmbPaLevel.Margin = new Padding(2, 2, 2, 0);

            _btnCalibMag = MakeActionButton("Calib Mag", 0, 0, 74, 28, Color.FromArgb(13, 148, 136));
            _btnCalibImu = MakeActionButton("Calib IMU", 0, 0, 72, 28, Color.FromArgb(146, 64, 14));
            _btnTare = MakeActionButton("Tare Alt", 0, 0, 66, 28, Color.FromArgb(30, 64, 175));

            cmdFlow.Controls.Add(_btnClear);
            cmdFlow.Controls.Add(_btnSetRate);
            cmdFlow.Controls.Add(_cmbRate);
            cmdFlow.Controls.Add(_btnSetPa);
            cmdFlow.Controls.Add(_cmbPaLevel);
            cmdFlow.Controls.Add(_btnCalibMag);
            cmdFlow.Controls.Add(_btnCalibImu);
            cmdFlow.Controls.Add(_btnTare);

            // --- ROW 2: Main Dashboard Body ---
            TableLayoutPanel body = new TableLayoutPanel();
            body.Dock = DockStyle.Fill;
            body.ColumnCount = 2;
            body.RowCount = 1;
            body.Margin = new Padding(0, 6, 0, 0);
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 378));
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            root.Controls.Add(body, 0, 2);

            // Left Column: Primary Flight Display + 4 Sensor Cards
            TableLayoutPanel leftCol = new TableLayoutPanel();
            leftCol.Dock = DockStyle.Fill;
            leftCol.ColumnCount = 1;
            leftCol.RowCount = 5;
            leftCol.Margin = new Padding(0, 0, 8, 0);
            leftCol.RowStyles.Add(new RowStyle(SizeType.Absolute, 232));
            leftCol.RowStyles.Add(new RowStyle(SizeType.Percent, 29));
            leftCol.RowStyles.Add(new RowStyle(SizeType.Percent, 19));
            leftCol.RowStyles.Add(new RowStyle(SizeType.Percent, 28));
            leftCol.RowStyles.Add(new RowStyle(SizeType.Percent, 24));
            body.Controls.Add(leftCol, 0, 0);

            _attitude = new AttitudeIndicator();
            _attitude.Dock = DockStyle.Fill;
            _attitude.Margin = new Padding(0, 0, 0, 6);
            leftCol.Controls.Add(_attitude, 0, 0);

            // Card 1: BMP280
            Panel bmpCard = CreateSensorCard("BMP280  \u2014  BAROMETER & ALTIMETER", AccentCyan);
            bmpCard.Margin = new Padding(0, 0, 0, 5);
            leftCol.Controls.Add(bmpCard, 0, 1);
            TableLayoutPanel bmpGrid = CreateReadoutGrid(5);
            bmpCard.Controls.Add(bmpGrid);
            _valAltAgl = AddMetricRow(bmpGrid, 0, "Altitude (AGL)", "0.00 m", AccentCyan, true);
            _valAltAsl = AddMetricRow(bmpGrid, 1, "Altitude (ASL)", "0.00 m", TextPrimary, false);
            _valPressure = AddMetricRow(bmpGrid, 2, "Pressure", "1013.25 hPa", TextPrimary, false);
            _valVspeed = AddMetricRow(bmpGrid, 3, "Vertical Speed", "+0.00 m/s", AccentGreen, false);
            _valBmpTemp = AddMetricRow(bmpGrid, 4, "BMP280 Temp", "0.00 \u00B0C", AccentAmber, false);

            // Card 2: DHT11
            Panel dhtCard = CreateSensorCard("DHT11  \u2014  AMBIENT ENVIRONMENT", Color.FromArgb(251, 146, 60));
            dhtCard.Margin = new Padding(0, 0, 0, 5);
            leftCol.Controls.Add(dhtCard, 0, 2);
            TableLayoutPanel dhtGrid = CreateReadoutGrid(3);
            dhtCard.Controls.Add(dhtGrid);
            _valDhtTemp = AddMetricRow(dhtGrid, 0, "Ambient Temp", "0.0 \u00B0C", Color.FromArgb(251, 146, 60), true);
            _valHumidity = AddMetricRow(dhtGrid, 1, "Rel. Humidity", "0.0 %", AccentTeal, true);
            _valDewPoint = AddMetricRow(dhtGrid, 2, "Dew Point", "0.0 \u00B0C", TextMuted, false);

            // Card 3: MPU6050
            Panel mpuCard = CreateSensorCard("MPU6050  \u2014  6-AXIS IMU", AccentPurple);
            mpuCard.Margin = new Padding(0, 0, 0, 5);
            leftCol.Controls.Add(mpuCard, 0, 3);
            TableLayoutPanel mpuGrid = CreateReadoutGrid(4);
            mpuCard.Controls.Add(mpuGrid);
            _valRollPitchYaw = AddMetricRow(mpuGrid, 0, "R / P / Y (\u00B0)", "0.0 / 0.0 / 0.0", AccentGreen, false);
            _valAccel = AddMetricRow(mpuGrid, 1, "Accel XYZ (g)", "0.00 / 0.00 / 1.00", TextPrimary, false);
            _valGyro = AddMetricRow(mpuGrid, 2, "Gyro XYZ (\u00B0/s)", "0.0 / 0.0 / 0.0", TextPrimary, false);
            _valTotalGImuT = AddMetricRow(mpuGrid, 3, "G-Load / Temp", "1.00 g  |  0.0 \u00B0C", AccentCyan, false);

            // Card 4: GY-271 Magnetometer
            Panel magCard = CreateSensorCard("GY-271  \u2014  MAGNETOMETER / COMPASS", AccentTeal);
            magCard.Margin = new Padding(0);
            leftCol.Controls.Add(magCard, 0, 4);
            TableLayoutPanel magGrid = CreateReadoutGrid(3);
            magCard.Controls.Add(magGrid);
            _valHeading = AddMetricRow(magGrid, 0, "Mag Heading", "000.0\u00B0 (N)", AccentTeal, true);
            _valMagXyz = AddMetricRow(magGrid, 1, "Mag XYZ (\u00B5T)", "0.0 / 0.0 / 0.0", TextPrimary, false);
            _valMagField = AddMetricRow(magGrid, 2, "Field |B| / IC", "0.0 \u00B5T  (QMC)", TextMuted, false);

            // Right Column: 2x2 Charts + Console
            TableLayoutPanel rightCol = new TableLayoutPanel();
            rightCol.Dock = DockStyle.Fill;
            rightCol.ColumnCount = 1;
            rightCol.RowCount = 2;
            rightCol.Margin = new Padding(0);
            rightCol.RowStyles.Add(new RowStyle(SizeType.Percent, 74));
            rightCol.RowStyles.Add(new RowStyle(SizeType.Percent, 26));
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

            _chartAttitude = new TelemetryChart("ATTITUDE \u2014 ROLL & PITCH (MPU6050)", 150, 20.0);
            _chartAttitude.AddSeries("Roll", "\u00B0", Color.FromArgb(52, 211, 153));
            _chartAttitude.AddSeries("Pitch", "\u00B0", AccentAmber);
            _chartAttitude.Dock = DockStyle.Fill;
            _chartAttitude.Margin = new Padding(0, 0, 0, 6);
            chartGrid.Controls.Add(_chartAttitude, 1, 0);

            _chartMag = new TelemetryChart("MAGNETOMETER XYZ (GY-271)", 150, 20.0);
            _chartMag.AddSeries("Mx", "\u00B5T", Color.FromArgb(248, 113, 113));
            _chartMag.AddSeries("My", "\u00B5T", Color.FromArgb(96, 165, 250));
            _chartMag.AddSeries("Mz", "\u00B5T", AccentTeal);
            _chartMag.Dock = DockStyle.Fill;
            _chartMag.Margin = new Padding(0, 0, 6, 0);
            chartGrid.Controls.Add(_chartMag, 0, 1);

            _chartEnv = new TelemetryChart("TEMP & HUMIDITY (BMP280 + DHT11)", 150, 10.0);
            _chartEnv.AddSeries("BmpT", "\u00B0C", Color.FromArgb(251, 146, 60));
            _chartEnv.AddSeries("DhtT", "\u00B0C", Color.FromArgb(244, 114, 182));
            _chartEnv.AddSeries("Hum", "%", AccentTeal);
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
            conTitle.Text = "LIVE NRF24L01+ TELEMETRY STREAM & SYSTEM LOG";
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
            _txtConsole.Font = new Font("Consolas", 8.3f);
            _txtConsole.BorderStyle = BorderStyle.None;
            _txtConsole.ReadOnly = true;
            _txtConsole.WordWrap = false;
            consoleCard.Controls.Add(_txtConsole);
            _txtConsole.BringToFront();
        }

        private void WireEvents()
        {
            _btnRefreshPorts.Click += delegate { RefreshComPorts(); };
            _btnConnect.Click += OnConnectClick;
            _btnSim.Click += OnSimClick;
            _btnRecord.Click += OnRecordClick;
            _btnExport.Click += OnExportClick;
            _btnBrowseFolder.Click += OnBrowseFolderClick;
            _btnOpenFolder.Click += OnOpenFolderClick;

            _btnTare.Click += delegate { SendUavCommand("TARE"); };
            _btnCalibImu.Click += delegate { SendUavCommand("CALIB"); };
            _btnCalibMag.Click += delegate
            {
                SendUavCommand("MAGCAL");
                AppendConsole("GY-271 calibration requested: rotate UAV slowly in a figure-8 through all axes for 10 seconds.", AccentTeal);
            };
            _btnSetPa.Click += delegate
            {
                string pa = _cmbPaLevel.SelectedItem != null ? _cmbPaLevel.SelectedItem.ToString() : "LOW";
                SendUavCommand("PA:" + pa);
            };
            _btnSetRate.Click += delegate
            {
                string r = _cmbRate.SelectedItem != null ? _cmbRate.SelectedItem.ToString() : "10";
                SendUavCommand("RATE:" + r);
            };
            _btnClear.Click += OnClearClick;

            _serial.PacketReceived += OnIncomingPacket;
            _serial.AckReceived += OnIncomingAck;
            _serial.StatusChanged += OnSerialStatusChanged;
            _serial.ErrorOccurred += OnSerialError;

            _simulator.PacketGenerated += OnIncomingPacket;
            _simulator.AckGenerated += OnIncomingAck;
        }

        private void RefreshComPorts()
        {
            string prev = _cmbComPort.Text;
            string[] ports = SerialReceiver.GetAvailablePorts();
            _cmbComPort.Items.Clear();
            for (int i = 0; i < ports.Length; i++)
            {
                _cmbComPort.Items.Add(ports[i]);
            }
            if (!string.IsNullOrEmpty(prev) && _cmbComPort.Items.Contains(prev))
            {
                _cmbComPort.SelectedItem = prev;
            }
            else if (ports.Length > 0)
            {
                _cmbComPort.SelectedIndex = 0;
            }
            else
            {
                _cmbComPort.Text = "COM3";
            }
        }

        private void OnConnectClick(object sender, EventArgs e)
        {
            if (_serial.IsRunning)
            {
                _serial.Stop();
                UpdateConnectionButtons();
                AppendConsole("Ground Station USB bridge disconnected.", AccentAmber);
                return;
            }

            if (_simulator.IsRunning)
            {
                _simulator.Stop();
            }

            string portName = _cmbComPort.Text.Trim();
            int baud = 115200;
            if (_cmbBaud.SelectedItem != null)
            {
                int.TryParse(_cmbBaud.SelectedItem.ToString(), out baud);
            }

            ResetSequenceTracking();
            _serial.Start(portName, baud);
            UpdateConnectionButtons();

            if (_serial.IsRunning && _chkAutoRecord.Checked && !_logger.IsRecording)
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
                SetBadge("\u25CF DISCONNECTED", TextMuted, Color.FromArgb(30, 38, 48));
                AppendConsole("Flight simulator stopped.", AccentAmber);
                return;
            }

            if (_serial.IsRunning)
            {
                _serial.Stop();
            }

            ResetSequenceTracking();
            int hz = 10;
            if (_cmbRate.SelectedItem != null)
            {
                int.TryParse(_cmbRate.SelectedItem.ToString(), out hz);
            }
            _simulator.Start(hz);
            UpdateConnectionButtons();
            SetBadge("\u25CF SIMULATOR", Color.White, Color.FromArgb(67, 56, 202));
            AppendConsole("Built-in Flight Simulator active (BMP280 + DHT11 + MPU6050 + GY-271 over simulated NRF24L01+ @ " + hz + " Hz).", AccentPurple);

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
                string src = _simulator.IsRunning ? "Built-in Flight Simulator (NRF24 + GY-271)"
                           : (_serial.IsRunning ? _serial.SourceSummary : "NRF24 USB Standby");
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
                MessageBox.Show(this, "No telemetry packets received yet.\nConnect the Ground Station ESP32 via USB or start Demo Flight first.", "Nothing to Export", MessageBoxButtons.OK, MessageBoxIcon.Information);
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
                        string src = _simulator.IsRunning ? "Built-in Flight Simulator (NRF24 + GY-271)" : _serial.SourceSummary;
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
                Process.Start("explorer.exe", EnsureLogFolder());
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
            else if (_serial.IsRunning)
            {
                bool ok = _serial.SendCommand(cmd);
                AppendConsole(ok ? ("[CMD -> NRF24 ACK] " + cmd) : ("[CMD FAILED] " + cmd), ok ? AccentAmber : AccentRed);
            }
            else
            {
                AppendConsole("Connect USB Ground Station ESP32 or start Demo Flight before sending commands.", TextMuted);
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
            _chartMag.Clear();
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

        private void OnIncomingPacket(TelemetryPacket pkt)
        {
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

        private void OnSerialStatusChanged(string status, bool connected)
        {
            if (IsDisposed) return;
            try
            {
                BeginInvoke(new Action(delegate
                {
                    if (!_simulator.IsRunning)
                    {
                        if (!_serial.IsRunning)
                        {
                            SetBadge("\u25CF DISCONNECTED", TextMuted, Color.FromArgb(30, 38, 48));
                            UpdateConnectionButtons();
                        }
                        else if (connected)
                        {
                            SetBadge("\u25CF WAIT RF LINK", AccentAmber, Color.FromArgb(66, 46, 12));
                        }
                    }
                    AppendConsole("[USB] " + status, connected ? AccentCyan : AccentAmber);
                }));
            }
            catch { }
        }

        private void OnSerialError(string err)
        {
            if (IsDisposed) return;
            try
            {
                BeginInvoke(new Action(delegate
                {
                    AppendConsole("[ERR] " + err, AccentRed);
                    UpdateConnectionButtons();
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
                    _chartMag.AppendValues(p.MagXUt, p.MagYUt, p.MagZUt);
                    _chartEnv.AppendValues(p.BmpTempC, p.DhtTempC, p.HumidityPct);
                }

                if (!_chkPauseConsole.Checked)
                {
                    TelemetryPacket tail = batch[batch.Count - 1];
                    AppendConsole(string.Format(
                        CultureInfo.InvariantCulture,
                        "#{0,-5} AGL={1,6:F2}m P={2,7:F2}hPa | T={3,4:F1}C H={4,4:F0}% | R={5,6:+0.0;-0.0;0.0} P={6,6:+0.0;-0.0;0.0} G={7:F2} | HDG={8,5:F1}\u00B0 ({9,-2}) |B|={10,4:F1}uT | LQI={11}% {12}",
                        tail.Seq, tail.AltitudeAglM, tail.PressureHpa,
                        tail.DhtTempC, tail.HumidityPct,
                        tail.RollDeg, tail.PitchDeg, tail.TotalG,
                        tail.HeadingDeg, tail.HeadingCardinal, tail.MagFieldUt,
                        tail.RfLqiPct, tail.RfRpd > 0 ? "RF:HI" : "RF:LO"),
                        Color.FromArgb(186, 204, 224));
                }

                UpdateSensorCards(latest);
            }

            bool linkAlive = (lastUtc != DateTime.MinValue) && ((DateTime.UtcNow - lastUtc).TotalSeconds < 3.0);
            if (_simulator.IsRunning)
            {
                SetBadge("\u25CF SIMULATOR", Color.White, Color.FromArgb(67, 56, 202));
            }
            else if (_serial.IsRunning)
            {
                if (linkAlive)
                {
                    SetBadge("\u25CF RF LINK ACTIVE", Color.White, Color.FromArgb(21, 128, 61));
                }
                else if (lastUtc != DateTime.MinValue)
                {
                    SetBadge("\u25CF RF LINK LOST", Color.White, Color.FromArgb(185, 28, 28));
                }
            }

            string lqiStr = (latest != null && linkAlive) ? (latest.RfLqiPct.ToString(CultureInfo.InvariantCulture) + "%") : "--%";
            string rfStr = (latest != null && linkAlive)
                ? string.Format(CultureInfo.InvariantCulture, "{0} ({1})", latest.RfRpd > 0 ? ">-64dBm" : "<-64dBm", latest.RfPaName)
                : "--";
            _lblStats.Text = string.Format(
                CultureInfo.InvariantCulture,
                "PKTS:{0} | LOSS:{1} | {2:F1}Hz | LQI:{3} | RF:{4}",
                totalPkts, droppedPkts, rateHz, lqiStr, rfStr);

            if (_logger.IsRecording)
            {
                _lblRecStatus.Text = string.Format(CultureInfo.InvariantCulture, "REC:{0}", _logger.PacketsWritten);
                _lblRecStatus.ForeColor = AccentRed;
            }
            else
            {
                _lblRecStatus.Text = string.Format(CultureInfo.InvariantCulture, "Buf:{0}", totalPkts);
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

            _attitude.UpdateAttitude(p.RollDeg, p.PitchDeg, p.HeadingDeg, p.TotalG, p.MpuOk, p.MagOk);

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
            _valTotalGImuT.Text = string.Format(inv, "{0:F2} g  |  {1:F1} \u00B0C", p.TotalG, p.ImuTempC);
            _valTotalGImuT.ForeColor = p.TotalG > 3.0 ? AccentRed : (p.TotalG > 1.8 ? AccentAmber : AccentCyan);

            _valHeading.Text = string.Format(inv, "{0:000.0}\u00B0 ({1}){2}",
                p.HeadingDeg, p.HeadingCardinal, p.MagCalActive ? " [CAL]" : "");
            _valHeading.ForeColor = p.MagCalActive ? AccentAmber : AccentTeal;
            _valMagXyz.Text = string.Format(inv, "{0:+0.0;-0.0;0.0} / {1:+0.0;-0.0;0.0} / {2:+0.0;-0.0;0.0}", p.MagXUt, p.MagYUt, p.MagZUt);
            _valMagField.Text = string.Format(inv, "{0:F1} \u00B5T  ({1})", p.MagFieldUt, p.MagIsQmc ? "QMC5883L" : "HMC5883L");

            SetHealthPill(_lblHealthBmp, "BMP280", p.BmpOk);
            SetHealthPill(_lblHealthDht, "DHT11", p.DhtOk);
            SetHealthPill(_lblHealthMpu, "MPU6050", p.MpuOk);
            SetHealthPill(_lblHealthMag, "GY-271", p.MagOk);
        }

        private void UpdateConnectionButtons()
        {
            bool usbOn = _serial.IsRunning;
            bool simOn = _simulator.IsRunning;

            _btnConnect.Text = usbOn ? "Disconnect" : "Connect USB";
            _btnConnect.BackColor = usbOn ? Color.FromArgb(185, 28, 28) : Color.FromArgb(14, 116, 144);
            _cmbComPort.Enabled = !usbOn;
            _btnRefreshPorts.Enabled = !usbOn;
            _cmbBaud.Enabled = !usbOn;

            _btnSim.Text = simOn ? "Stop Demo" : "Demo Flight";
            _btnSim.BackColor = simOn ? Color.FromArgb(185, 28, 28) : Color.FromArgb(67, 56, 202);
        }

        private void UpdateRecordButton()
        {
            bool rec = _logger.IsRecording;
            _btnRecord.Text = rec ? "\u25A0 Stop" : "\u25CF Record";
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
            lbl.Text = (ok ? "\u2713 " : "\u2715 ") + name;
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
            _serial.Dispose();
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
            card.Padding = new Padding(8, 25, 8, 4);
            card.Paint += delegate(object s, PaintEventArgs pe)
            {
                DrawCardBorder(s, pe);
                using (SolidBrush stripe = new SolidBrush(accent))
                {
                    pe.Graphics.FillRectangle(stripe, 1, 1, 3, card.Height - 2);
                }
                using (Font f = new Font("Segoe UI", 8.0f, FontStyle.Bold))
                using (SolidBrush tb = new SolidBrush(accent))
                {
                    pe.Graphics.DrawString(title, f, tb, 10, 5);
                }
                using (Pen div = new Pen(Color.FromArgb(36, 45, 58), 1f))
                {
                    pe.Graphics.DrawLine(div, 10, 22, card.Width - 10, 22);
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
            tbl.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 42));
            tbl.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 58));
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
            name.Font = new Font("Segoe UI", 8.2f);
            name.Dock = DockStyle.Fill;
            name.TextAlign = ContentAlignment.MiddleLeft;
            grid.Controls.Add(name, 0, row);

            Label val = new Label();
            val.Text = initVal;
            val.ForeColor = valColor;
            val.Font = new Font("Consolas", big ? 10.0f : 8.8f, FontStyle.Bold);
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
            tb.Font = new Font("Consolas", 8.6f);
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
            cb.Font = new Font("Segoe UI", 8.5f);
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
            b.Font = new Font("Segoe UI", 8.3f, FontStyle.Bold);
            b.Cursor = Cursors.Hand;
            b.SetBounds(x, y, w, h);
            return b;
        }

        private static Label MakeHealthPill(string sensorName)
        {
            Label l = new Label();
            l.Text = "\u2022 " + sensorName;
            l.Font = new Font("Consolas", 7.4f, FontStyle.Bold);
            l.BackColor = Color.FromArgb(30, 38, 48);
            l.ForeColor = TextMuted;
            l.TextAlign = ContentAlignment.MiddleCenter;
            l.Size = new Size(64, 24);
            l.Margin = new Padding(3, 0, 0, 0);
            return l;
        }
    }
}
