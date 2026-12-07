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
        private Button _btnAlignNose;
        private Button _btnRot90;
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
        private string _smokeShotPath;
        private DateTime _smokeStartUtc;
        public long SmokePacketsRendered { get { lock (_dataLock) { return _totalPackets; } } }

        internal void EnableGuiSmokeMode(string screenshotPath)
        {
            _smokeMode = true;
            _smokeShotPath = screenshotPath;
            Shown += delegate
            {
                _smokeStartUtc = DateTime.UtcNow;
                OnSimClick(this, EventArgs.Empty);
            };
        }

        public MainForm()
        {
            Text = "ESP32 UAV Telemetry Ground Station  |  ESP-NOW Long Range  |  BMP280 + DHT11 + MPU6050 + GY-271";
            AutoScaleMode = AutoScaleMode.None;
            Size = new Size(1400, 810);
            MinimumSize = new Size(1220, 720);
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = BgWindow;
            ForeColor = TextPrimary;
            Font = new Font("Segoe UI", 8.5f);

            BuildLayout();
            WireEvents();
            RefreshComPorts();

            _uiTimer = new System.Windows.Forms.Timer();
            _uiTimer.Interval = 60;
            _uiTimer.Tick += OnUiTick;
            _uiTimer.Start();

            AppendConsole("Ground Station ready. Plug in your Ground Station ESP32 (ESP-NOW RX), select its COM port, and click 'Connect USB' — or click 'Demo Flight' to test immediately.", AccentCyan);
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

            // --- ROW 0: USB Serial (ESP32 ESP-NOW Receiver) Connection & Sensor Health ---
            Panel connBar = CreateBarPanel();
            root.Controls.Add(connBar, 0, 0);

            FlowLayoutPanel connLeft = new FlowLayoutPanel();
            connLeft.Dock = DockStyle.Fill;
            connLeft.FlowDirection = FlowDirection.LeftToRight;
            connLeft.WrapContents = false;
            connLeft.Padding = new Padding(8, 8, 4, 0);
            connLeft.BackColor = Color.Transparent;
            connBar.Controls.Add(connLeft);

            // Right-aligned 4 sensor health pills (BMP, DHT, MPU, MAG)
            FlowLayoutPanel healthFlow = new FlowLayoutPanel();
            healthFlow.Dock = DockStyle.Right;
            healthFlow.AutoSize = true;
            healthFlow.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            healthFlow.WrapContents = false;
            healthFlow.Padding = new Padding(4, 10, 8, 0);
            healthFlow.FlowDirection = FlowDirection.RightToLeft;
            healthFlow.BackColor = Color.Transparent;
            connBar.Controls.Add(healthFlow);

            _lblHealthMag = MakeHealthPill("MAG");
            _lblHealthMpu = MakeHealthPill("MPU");
            _lblHealthDht = MakeHealthPill("DHT");
            _lblHealthBmp = MakeHealthPill("BMP");
            healthFlow.Controls.Add(_lblHealthMag);
            healthFlow.Controls.Add(_lblHealthMpu);
            healthFlow.Controls.Add(_lblHealthDht);
            healthFlow.Controls.Add(_lblHealthBmp);

            connLeft.Controls.Add(MakeFlowLabel("COM:"));
            _cmbComPort = new ComboBox();
            _cmbComPort.DropDownStyle = ComboBoxStyle.DropDown;
            _cmbComPort.FlatStyle = FlatStyle.Flat;
            _cmbComPort.BackColor = BgInput;
            _cmbComPort.ForeColor = TextPrimary;
            _cmbComPort.Font = new Font("Consolas", 8.2f);
            _cmbComPort.Size = new Size(78, 25);
            _cmbComPort.Margin = new Padding(2, 2, 3, 0);
            connLeft.Controls.Add(_cmbComPort);

            _btnRefreshPorts = MakeFlowButton("\u21BB", 30, 27, Color.FromArgb(51, 65, 85));
            connLeft.Controls.Add(_btnRefreshPorts);

            connLeft.Controls.Add(MakeFlowLabel("Baud:"));
            _cmbBaud = MakeDarkCombo(0, 0, 88, new string[] { "115200", "230400", "500000", "921600" }, 0);
            _cmbBaud.Margin = new Padding(2, 2, 6, 0);
            connLeft.Controls.Add(_cmbBaud);

            _btnConnect = MakeFlowButton("Connect USB", 0, 28, Color.FromArgb(14, 116, 144));
            connLeft.Controls.Add(_btnConnect);

            _btnSim = MakeFlowButton("Demo", 0, 28, Color.FromArgb(67, 56, 202));
            connLeft.Controls.Add(_btnSim);

            _lblLinkBadge = new Label();
            _lblLinkBadge.Text = "\u25CF DISCONNECTED";
            _lblLinkBadge.Font = new Font("Segoe UI", 7.4f, FontStyle.Bold);
            _lblLinkBadge.ForeColor = TextMuted;
            _lblLinkBadge.BackColor = Color.FromArgb(30, 38, 48);
            _lblLinkBadge.TextAlign = ContentAlignment.MiddleCenter;
            _lblLinkBadge.AutoSize = true;
            _lblLinkBadge.Padding = new Padding(6, 4, 6, 4);
            _lblLinkBadge.Margin = new Padding(4, 2, 6, 0);
            connLeft.Controls.Add(_lblLinkBadge);

            _lblStats = new Label();
            _lblStats.Text = "PKTS:0 | LOSS:0 | 0.0Hz | LQI:--% | RSSI:--";
            _lblStats.Font = new Font("Consolas", 7.8f, FontStyle.Bold);
            _lblStats.ForeColor = TextMuted;
            _lblStats.AutoSize = true;
            _lblStats.Margin = new Padding(0, 6, 0, 0);
            connLeft.Controls.Add(_lblStats);

            // --- ROW 1: CSV / TXT Logging & Remote ESP-NOW Commands ---
            Panel logBar = CreateBarPanel();
            root.Controls.Add(logBar, 0, 1);

            FlowLayoutPanel logLeft = new FlowLayoutPanel();
            logLeft.Dock = DockStyle.Fill;
            logLeft.FlowDirection = FlowDirection.LeftToRight;
            logLeft.WrapContents = false;
            logLeft.Padding = new Padding(8, 8, 4, 0);
            logLeft.BackColor = Color.Transparent;
            logBar.Controls.Add(logLeft);

            // Right-aligned Remote Commands
            FlowLayoutPanel cmdFlow = new FlowLayoutPanel();
            cmdFlow.Dock = DockStyle.Right;
            cmdFlow.AutoSize = true;
            cmdFlow.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            cmdFlow.WrapContents = false;
            cmdFlow.Padding = new Padding(4, 8, 8, 0);
            cmdFlow.FlowDirection = FlowDirection.RightToLeft;
            cmdFlow.BackColor = Color.Transparent;
            logBar.Controls.Add(cmdFlow);

            _cmbLogFormat = MakeDarkCombo(0, 0, 118, new string[] { "CSV + TXT", "CSV Only", "TXT Only" }, 0);
            _cmbLogFormat.Margin = new Padding(0, 2, 5, 0);
            logLeft.Controls.Add(_cmbLogFormat);

            _btnRecord = MakeFlowButton("\u25CF Record", 0, 28, Color.FromArgb(21, 128, 61));
            logLeft.Controls.Add(_btnRecord);

            _btnExport = MakeFlowButton("Export", 0, 28, Color.FromArgb(51, 65, 85));
            logLeft.Controls.Add(_btnExport);

            _chkAutoRecord = new CheckBox();
            _chkAutoRecord.Text = "Auto";
            _chkAutoRecord.ForeColor = TextMuted;
            _chkAutoRecord.Font = new Font("Segoe UI", 7.6f);
            _chkAutoRecord.AutoSize = true;
            _chkAutoRecord.Margin = new Padding(3, 5, 5, 0);
            logLeft.Controls.Add(_chkAutoRecord);

            string defaultLogs = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "telemetry_logs");
            _txtLogFolder = MakeDarkTextBox(0, 0, 124, defaultLogs);
            _txtLogFolder.Margin = new Padding(0, 2, 3, 0);
            logLeft.Controls.Add(_txtLogFolder);

            _btnBrowseFolder = MakeFlowButton("...", 0, 27, Color.FromArgb(51, 65, 85));
            logLeft.Controls.Add(_btnBrowseFolder);

            _btnOpenFolder = MakeFlowButton("Open", 0, 27, Color.FromArgb(51, 65, 85));
            logLeft.Controls.Add(_btnOpenFolder);

            _lblRecStatus = new Label();
            _lblRecStatus.Text = "Idle";
            _lblRecStatus.Font = new Font("Consolas", 7.4f, FontStyle.Bold);
            _lblRecStatus.ForeColor = TextMuted;
            _lblRecStatus.AutoSize = true;
            _lblRecStatus.Margin = new Padding(4, 6, 0, 0);
            logLeft.Controls.Add(_lblRecStatus);

            _btnClear = MakeFlowButton("Clear", 0, 27, Color.FromArgb(71, 85, 105));
            _btnSetRate = MakeFlowButton("Hz", 0, 27, Color.FromArgb(51, 65, 85));
            _cmbRate = MakeDarkCombo(0, 0, 52, new string[] { "2", "5", "10", "20" }, 2);
            _cmbRate.Margin = new Padding(2, 2, 2, 0);

            _btnSetPa = MakeFlowButton("Pwr", 0, 27, Color.FromArgb(15, 118, 110));
            _cmbPaLevel = MakeDarkCombo(0, 0, 68, new string[] { "MAX", "HIGH", "LOW", "MIN" }, 0);
            _cmbPaLevel.Margin = new Padding(2, 2, 2, 0);

            _btnCalibMag = MakeFlowButton("Cal Mag", 0, 27, Color.FromArgb(13, 148, 136));
            _btnRot90 = MakeFlowButton("Rot 90\u00B0", 0, 27, Color.FromArgb(124, 58, 237));
            _btnAlignNose = MakeFlowButton("Set Nose", 0, 27, Color.FromArgb(180, 83, 9));
            _btnCalibImu = MakeFlowButton("Cal IMU", 0, 27, Color.FromArgb(146, 64, 14));
            _btnTare = MakeFlowButton("Tare", 0, 27, Color.FromArgb(30, 64, 175));

            cmdFlow.Controls.Add(_btnClear);
            cmdFlow.Controls.Add(_btnSetRate);
            cmdFlow.Controls.Add(_cmbRate);
            cmdFlow.Controls.Add(_btnSetPa);
            cmdFlow.Controls.Add(_cmbPaLevel);
            cmdFlow.Controls.Add(_btnCalibMag);
            cmdFlow.Controls.Add(_btnRot90);
            cmdFlow.Controls.Add(_btnAlignNose);
            cmdFlow.Controls.Add(_btnCalibImu);
            cmdFlow.Controls.Add(_btnTare);

            // --- ROW 2: 3-Column Mission-Control Body ---
            // Left: Stacked Live Graphs | Center: Large Square Horizon + Console | Right: Misc Sensor Data Cards
            TableLayoutPanel body = new TableLayoutPanel();
            body.Dock = DockStyle.Fill;
            body.ColumnCount = 3;
            body.RowCount = 1;
            body.Margin = new Padding(0, 6, 0, 0);
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 39));
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 61));
            body.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 344));
            root.Controls.Add(body, 0, 2);

            // --- LEFT COLUMN: All 4 Live Telemetry Graphs Stacked Vertically ---
            TableLayoutPanel graphsCol = new TableLayoutPanel();
            graphsCol.Dock = DockStyle.Fill;
            graphsCol.ColumnCount = 1;
            graphsCol.RowCount = 4;
            graphsCol.Margin = new Padding(0, 0, 8, 0);
            graphsCol.RowStyles.Add(new RowStyle(SizeType.Percent, 25));
            graphsCol.RowStyles.Add(new RowStyle(SizeType.Percent, 25));
            graphsCol.RowStyles.Add(new RowStyle(SizeType.Percent, 25));
            graphsCol.RowStyles.Add(new RowStyle(SizeType.Percent, 25));
            body.Controls.Add(graphsCol, 0, 0);

            _chartAlt = new TelemetryChart("ALTITUDE AGL (BMP280)", 150, 5.0);
            _chartAlt.AddSeries("AGL", "m", AccentCyan);
            _chartAlt.Dock = DockStyle.Fill;
            _chartAlt.Margin = new Padding(0, 0, 0, 6);
            graphsCol.Controls.Add(_chartAlt, 0, 0);

            _chartAttitude = new TelemetryChart("ATTITUDE \u2014 ROLL & PITCH (MPU6050)", 150, 20.0);
            _chartAttitude.AddSeries("Roll", "\u00B0", Color.FromArgb(52, 211, 153));
            _chartAttitude.AddSeries("Pitch", "\u00B0", AccentAmber);
            _chartAttitude.Dock = DockStyle.Fill;
            _chartAttitude.Margin = new Padding(0, 0, 0, 6);
            graphsCol.Controls.Add(_chartAttitude, 0, 1);

            _chartMag = new TelemetryChart("MAGNETOMETER XYZ (GY-271)", 150, 20.0);
            _chartMag.AddSeries("Mx", "\u00B5T", Color.FromArgb(248, 113, 113));
            _chartMag.AddSeries("My", "\u00B5T", Color.FromArgb(96, 165, 250));
            _chartMag.AddSeries("Mz", "\u00B5T", AccentTeal);
            _chartMag.Dock = DockStyle.Fill;
            _chartMag.Margin = new Padding(0, 0, 0, 6);
            graphsCol.Controls.Add(_chartMag, 0, 2);

            _chartEnv = new TelemetryChart("TEMP & HUMIDITY (BMP280 + DHT11)", 150, 10.0);
            _chartEnv.AddSeries("BmpT", "\u00B0C", Color.FromArgb(251, 146, 60));
            _chartEnv.AddSeries("DhtT", "\u00B0C", Color.FromArgb(244, 114, 182));
            _chartEnv.AddSeries("Hum", "%", AccentTeal);
            _chartEnv.Dock = DockStyle.Fill;
            _chartEnv.Margin = new Padding(0);
            graphsCol.Controls.Add(_chartEnv, 0, 3);

            // --- CENTER COLUMN: Large Square Horizon & Ground Indicator (Top 77%) + Console (Bottom 23%) ---
            TableLayoutPanel centerCol = new TableLayoutPanel();
            centerCol.Dock = DockStyle.Fill;
            centerCol.ColumnCount = 1;
            centerCol.RowCount = 2;
            centerCol.Margin = new Padding(0, 0, 8, 0);
            centerCol.RowStyles.Add(new RowStyle(SizeType.Percent, 77));
            centerCol.RowStyles.Add(new RowStyle(SizeType.Percent, 23));
            body.Controls.Add(centerCol, 1, 0);

            _attitude = new AttitudeIndicator();
            _attitude.Dock = DockStyle.Fill;
            _attitude.Margin = new Padding(0, 0, 0, 6);
            centerCol.Controls.Add(_attitude, 0, 0);

            // Bottom Console Card
            Panel consoleCard = new Panel();
            consoleCard.Dock = DockStyle.Fill;
            consoleCard.BackColor = BgPanel;
            consoleCard.Padding = new Padding(1);
            consoleCard.Paint += DrawCardBorder;
            centerCol.Controls.Add(consoleCard, 0, 1);

            Panel consoleHeader = new Panel();
            consoleHeader.Dock = DockStyle.Top;
            consoleHeader.Height = 24;
            consoleHeader.BackColor = Color.FromArgb(26, 33, 44);
            consoleCard.Controls.Add(consoleHeader);

            Label conTitle = new Label();
            conTitle.Text = "LIVE ESP-NOW TELEMETRY STREAM  |  SYSTEM LOG";
            conTitle.UseMnemonic = false;
            conTitle.Font = new Font("Segoe UI", 7.8f, FontStyle.Bold);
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
            _txtConsole.Font = new Font("Consolas", 8.2f);
            _txtConsole.BorderStyle = BorderStyle.None;
            _txtConsole.ReadOnly = true;
            _txtConsole.WordWrap = false;
            consoleCard.Controls.Add(_txtConsole);
            _txtConsole.BringToFront();

            // --- RIGHT COLUMN: Misc Sensor Telemetry Cards (BMP280, DHT11, MPU6050, GY-271) ---
            TableLayoutPanel miscCol = new TableLayoutPanel();
            miscCol.Dock = DockStyle.Fill;
            miscCol.ColumnCount = 1;
            miscCol.RowCount = 4;
            miscCol.Margin = new Padding(0);
            miscCol.RowStyles.Add(new RowStyle(SizeType.Percent, 29));
            miscCol.RowStyles.Add(new RowStyle(SizeType.Percent, 20));
            miscCol.RowStyles.Add(new RowStyle(SizeType.Percent, 27));
            miscCol.RowStyles.Add(new RowStyle(SizeType.Percent, 24));
            body.Controls.Add(miscCol, 2, 0);

            // Card 1: BMP280
            Panel bmpCard = CreateSensorCard("BMP280  \u2014  BAROMETER & ALTIMETER", AccentCyan);
            bmpCard.Margin = new Padding(0, 0, 0, 6);
            miscCol.Controls.Add(bmpCard, 0, 0);
            TableLayoutPanel bmpGrid = CreateReadoutGrid(5);
            bmpCard.Controls.Add(bmpGrid);
            _valAltAgl = AddMetricRow(bmpGrid, 0, "Altitude (AGL)", "0.00 m", AccentCyan, true);
            _valAltAsl = AddMetricRow(bmpGrid, 1, "Altitude (ASL)", "0.00 m", TextPrimary, false);
            _valPressure = AddMetricRow(bmpGrid, 2, "Pressure", "1013.25 hPa", TextPrimary, false);
            _valVspeed = AddMetricRow(bmpGrid, 3, "Vertical Speed", "+0.00 m/s", AccentGreen, false);
            _valBmpTemp = AddMetricRow(bmpGrid, 4, "BMP280 Temp", "0.00 \u00B0C", AccentAmber, false);

            // Card 2: DHT11
            Panel dhtCard = CreateSensorCard("DHT11  \u2014  AMBIENT ENVIRONMENT", Color.FromArgb(251, 146, 60));
            dhtCard.Margin = new Padding(0, 0, 0, 6);
            miscCol.Controls.Add(dhtCard, 0, 1);
            TableLayoutPanel dhtGrid = CreateReadoutGrid(3);
            dhtCard.Controls.Add(dhtGrid);
            _valDhtTemp = AddMetricRow(dhtGrid, 0, "Ambient Temp", "0.0 \u00B0C", Color.FromArgb(251, 146, 60), true);
            _valHumidity = AddMetricRow(dhtGrid, 1, "Rel. Humidity", "0.0 %", AccentTeal, true);
            _valDewPoint = AddMetricRow(dhtGrid, 2, "Dew Point", "0.0 \u00B0C", TextMuted, false);

            // Card 3: MPU6050
            Panel mpuCard = CreateSensorCard("MPU6050  \u2014  6-AXIS IMU", AccentPurple);
            mpuCard.Margin = new Padding(0, 0, 0, 6);
            miscCol.Controls.Add(mpuCard, 0, 2);
            TableLayoutPanel mpuGrid = CreateReadoutGrid(4);
            mpuCard.Controls.Add(mpuGrid);
            _valRollPitchYaw = AddMetricRow(mpuGrid, 0, "R/P/Y (\u00B0)", "0.0/0.0/0.0", AccentGreen, false);
            _valAccel = AddMetricRow(mpuGrid, 1, "Accel (g)", "0.00/0.00/1.00", TextPrimary, false);
            _valGyro = AddMetricRow(mpuGrid, 2, "Gyro (\u00B0/s)", "0.0/0.0/0.0", TextPrimary, false);
            _valTotalGImuT = AddMetricRow(mpuGrid, 3, "G / Temp", "1.00g | 0.0\u00B0C", AccentCyan, false);

            // Card 4: GY-271 Magnetometer
            Panel magCard = CreateSensorCard("GY-271  \u2014  MAGNETOMETER", AccentTeal);
            magCard.Margin = new Padding(0);
            miscCol.Controls.Add(magCard, 0, 3);
            TableLayoutPanel magGrid = CreateReadoutGrid(3);
            magCard.Controls.Add(magGrid);
            _valHeading = AddMetricRow(magGrid, 0, "Heading", "000.0\u00B0 (N)", AccentTeal, true);
            _valMagXyz = AddMetricRow(magGrid, 1, "Mag (\u00B5T)", "0.0/0.0/0.0", TextPrimary, false);
            _valMagField = AddMetricRow(magGrid, 2, "|B| / IC", "0.0 \u00B5T (QMC)", TextMuted, false);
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
            _btnAlignNose.Click += delegate
            {
                SendUavCommand("ALIGN_NOSE");
                AppendConsole("Set Nose sent: hold the UAV's nose pitched UP ~25-35 deg while clicking Set Nose to auto-align ANY side/horizontal mounting angle (saved to ESP32 flash).", AccentAmber);
            };
            _btnRot90.Click += delegate
            {
                SendUavCommand("ROT90");
                AppendConsole("Rot 90\u00B0 sent: rotating IMU horizontal axes by +90\u00B0 and saving to ESP32 flash.", AccentPurple);
            };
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
            AppendConsole("Built-in Flight Simulator active (BMP280 + DHT11 + MPU6050 + GY-271 over simulated ESP-NOW LR @ " + hz + " Hz).", AccentPurple);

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
                string src = _simulator.IsRunning ? "Built-in Flight Simulator (ESP-NOW + GY-271)"
                           : (_serial.IsRunning ? _serial.SourceSummary : "ESP-NOW USB Standby");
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
                        string src = _simulator.IsRunning ? "Built-in Flight Simulator (ESP-NOW + GY-271)" : _serial.SourceSummary;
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
                AppendConsole(ok ? ("[CMD -> ESP-NOW] " + cmd) : ("[CMD FAILED] " + cmd), ok ? AccentAmber : AccentRed);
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
                        "#{0,-5} AGL={1,6:F2}m P={2,7:F2}hPa | T={3,4:F1}C H={4,4:F0}% | R={5,6:+0.0;-0.0;0.0} P={6,6:+0.0;-0.0;0.0} G={7:F2} | HDG={8,5:F1}\u00B0 ({9,-2}) |B|={10,4:F1}uT | LQI={11}% RSSI={12}dBm",
                        tail.Seq, tail.AltitudeAglM, tail.PressureHpa,
                        tail.DhtTempC, tail.HumidityPct,
                        tail.RollDeg, tail.PitchDeg, tail.TotalG,
                        tail.HeadingDeg, tail.HeadingCardinal, tail.MagFieldUt,
                        tail.RfLqiPct, tail.RssiDbm),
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
                    SetBadge("\u25CF ESP-NOW ACTIVE", Color.White, Color.FromArgb(21, 128, 61));
                }
                else if (lastUtc != DateTime.MinValue)
                {
                    SetBadge("\u25CF LINK LOST", Color.White, Color.FromArgb(185, 28, 28));
                }
            }

            string lqiStr = (latest != null && linkAlive) ? (latest.RfLqiPct.ToString(CultureInfo.InvariantCulture) + "%") : "--%";
            string rssiStr = (latest != null && linkAlive)
                ? string.Format(CultureInfo.InvariantCulture, "{0}dBm", latest.RssiDbm)
                : "--dBm";
            _lblStats.Text = string.Format(
                CultureInfo.InvariantCulture,
                "P:{0} | L:{1} | {2:F1}Hz | LQI:{3} | {4}",
                totalPkts, droppedPkts, rateHz, lqiStr, rssiStr);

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
                (DateTime.UtcNow - _smokeStartUtc).TotalSeconds >= 2.0 && totalPkts >= 10)
            {
                _smokeMode = false;
                if (!string.IsNullOrEmpty(_smokeShotPath))
                {
                    try
                    {
                        using (Bitmap bmp = new Bitmap(ClientSize.Width, ClientSize.Height))
                        {
                            DrawToBitmap(bmp, new Rectangle(0, 0, ClientSize.Width, ClientSize.Height));
                            bmp.Save(_smokeShotPath, System.Drawing.Imaging.ImageFormat.Png);
                        }
                    }
                    catch { }
                }
                Close();
            }
        }

        private void UpdateSensorCards(TelemetryPacket p)
        {
            if (p == null) return;
            CultureInfo inv = CultureInfo.InvariantCulture;

            _attitude.UpdateFlightData(p.RollDeg, p.PitchDeg, p.YawDeg, p.HeadingDeg, p.TotalG, p.AltitudeAglM, p.VerticalSpeedMs, p.MpuOk, p.MagOk);

            _valAltAgl.Text = string.Format(inv, "{0:F2} m", p.AltitudeAglM);
            _valAltAsl.Text = string.Format(inv, "{0:F2} m", p.AltitudeAslM);
            _valPressure.Text = string.Format(inv, "{0:F2} hPa", p.PressureHpa);
            _valVspeed.Text = string.Format(inv, "{0:+0.00;-0.00;0.00} m/s", p.VerticalSpeedMs);
            _valVspeed.ForeColor = p.VerticalSpeedMs >= -0.05 ? AccentGreen : AccentAmber;
            _valBmpTemp.Text = string.Format(inv, "{0:F2} \u00B0C", p.BmpTempC);

            _valDhtTemp.Text = string.Format(inv, "{0:F1} \u00B0C", p.DhtTempC);
            _valHumidity.Text = string.Format(inv, "{0:F1} %", p.HumidityPct);
            _valDewPoint.Text = string.Format(inv, "{0:F1} \u00B0C", p.DewPointC);

            _valRollPitchYaw.Text = string.Format(inv, "{0:+0.0;-0.0;0.0}/{1:+0.0;-0.0;0.0}/{2:+0.0;-0.0;0.0}", p.RollDeg, p.PitchDeg, p.YawDeg);
            _valAccel.Text = string.Format(inv, "{0:+0.00;-0.00;0.00}/{1:+0.00;-0.00;0.00}/{2:+0.00;-0.00;0.00}", p.AxG, p.AyG, p.AzG);
            _valGyro.Text = string.Format(inv, "{0:+0.0;-0.0;0.0}/{1:+0.0;-0.0;0.0}/{2:+0.0;-0.0;0.0}", p.GxDps, p.GyDps, p.GzDps);
            _valTotalGImuT.Text = string.Format(inv, "{0:F2}g | {1:F1}\u00B0C", p.TotalG, p.ImuTempC);
            _valTotalGImuT.ForeColor = p.TotalG > 3.0 ? AccentRed : (p.TotalG > 1.8 ? AccentAmber : AccentCyan);

            _valHeading.Text = string.Format(inv, "{0:000.0}\u00B0 ({1}){2}",
                p.HeadingDeg, p.HeadingCardinal, p.MagCalActive ? " [CAL]" : "");
            _valHeading.ForeColor = p.MagCalActive ? AccentAmber : AccentTeal;
            _valMagXyz.Text = string.Format(inv, "{0:+0.0;-0.0;0.0}/{1:+0.0;-0.0;0.0}/{2:+0.0;-0.0;0.0}", p.MagXUt, p.MagYUt, p.MagZUt);
            _valMagField.Text = string.Format(inv, "{0:F1} \u00B5T ({1})", p.MagFieldUt, p.MagIsQmc ? "QMC5883L" : "HMC5883L");

            SetHealthPill(_lblHealthBmp, "BMP", p.BmpOk);
            SetHealthPill(_lblHealthDht, "DHT", p.DhtOk);
            SetHealthPill(_lblHealthMpu, "MPU", p.MpuOk);
            SetHealthPill(_lblHealthMag, "MAG", p.MagOk);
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

            _btnSim.Text = simOn ? "Stop Demo" : "Demo";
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
            card.Padding = new Padding(8, 22, 8, 3);
            card.Paint += delegate(object s, PaintEventArgs pe)
            {
                DrawCardBorder(s, pe);
                using (SolidBrush stripe = new SolidBrush(accent))
                {
                    pe.Graphics.FillRectangle(stripe, 1, 1, 3, card.Height - 2);
                }
                using (Font f = new Font("Segoe UI", 7.6f, FontStyle.Bold))
                using (SolidBrush tb = new SolidBrush(accent))
                {
                    pe.Graphics.DrawString(title, f, tb, 10, 4);
                }
                using (Pen div = new Pen(Color.FromArgb(36, 45, 58), 1f))
                {
                    pe.Graphics.DrawLine(div, 10, 20, card.Width - 10, 20);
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
            tbl.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 36));
            tbl.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 64));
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
            name.Font = new Font("Segoe UI", 7.8f);
            name.Dock = DockStyle.Fill;
            name.TextAlign = ContentAlignment.MiddleLeft;
            grid.Controls.Add(name, 0, row);

            Label val = new Label();
            val.Text = initVal;
            val.ForeColor = valColor;
            val.Font = new Font("Consolas", big ? 9.5f : 8.2f, FontStyle.Bold);
            val.Dock = DockStyle.Fill;
            val.TextAlign = ContentAlignment.MiddleRight;
            grid.Controls.Add(val, 1, row);
            return val;
        }

        private static Label MakeFlowLabel(string text)
        {
            Label l = new Label();
            l.Text = text;
            l.ForeColor = TextMuted;
            l.Font = new Font("Segoe UI", 8.0f);
            l.AutoSize = true;
            l.Margin = new Padding(4, 6, 2, 0);
            return l;
        }

        private static Button MakeFlowButton(string text, int w, int h, Color bg)
        {
            Button b = new Button();
            b.Text = text;
            b.BackColor = bg;
            b.ForeColor = Color.White;
            b.FlatStyle = FlatStyle.Flat;
            b.FlatAppearance.BorderSize = 0;
            b.Font = new Font("Segoe UI", 7.4f, FontStyle.Bold);
            b.Cursor = Cursors.Hand;
            if (w <= 0)
            {
                b.AutoSize = true;
                b.AutoSizeMode = AutoSizeMode.GrowAndShrink;
                b.Padding = new Padding(5, 0, 5, 0);
                b.MinimumSize = new Size(28, h);
                b.Height = h;
            }
            else
            {
                b.Size = new Size(w, h);
            }
            b.Margin = new Padding(0, 1, 4, 0);
            return b;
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
            l.Font = new Font("Consolas", 7.2f, FontStyle.Bold);
            l.BackColor = Color.FromArgb(30, 38, 48);
            l.ForeColor = TextMuted;
            l.TextAlign = ContentAlignment.MiddleCenter;
            l.AutoSize = true;
            l.Padding = new Padding(5, 3, 5, 3);
            l.Margin = new Padding(3, 0, 0, 0);
            return l;
        }
    }
}
