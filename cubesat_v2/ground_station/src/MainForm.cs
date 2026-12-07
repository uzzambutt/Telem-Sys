using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Text;
using System.Windows.Forms;

namespace CubeSatGroundStation
{
    // CubeSat v2 Mission Operations Center (Wireframe v3):
    // Austere black-and-white 1px hairline instrumentation chrome paired with purposeful aerospace
    // instrument color strictly on the RF waterfall, R/G/B 3D CubeSat axes, hardware state, and plots.
    public sealed class MainForm : Form
    {
        // Austere B&W Chrome Palette
        private static readonly Color ColBg = Color.FromArgb(7, 7, 9);
        private static readonly Color ColSurface = Color.FromArgb(12, 12, 14);
        private static readonly Color ColHdr = Color.FromArgb(19, 19, 22);
        private static readonly Color ColLine = Color.FromArgb(44, 44, 48);
        private static readonly Color ColHair = Color.FromArgb(26, 26, 30);
        private static readonly Color ColWhite = Color.FromArgb(240, 240, 242);
        private static readonly Color ColLight = Color.FromArgb(182, 184, 190);
        private static readonly Color ColMid = Color.FromArgb(122, 124, 132);
        private static readonly Color ColDim = Color.FromArgb(74, 76, 84);

        // Purposeful Aerospace Signal Colors
        private static readonly Color ColOk = Color.FromArgb(34, 197, 94);
        private static readonly Color ColOkBg = Color.FromArgb(14, 34, 22);
        private static readonly Color ColWarn = Color.FromArgb(234, 179, 8);
        private static readonly Color ColErr = Color.FromArgb(220, 38, 38);
        private static readonly Color ColErrBg = Color.FromArgb(42, 14, 14);
        private static readonly Color ColBlue = Color.FromArgb(96, 165, 250);
        private static readonly Color ColOrange = Color.FromArgb(249, 115, 22);

        // Services
        private readonly SerialReceiver _serial = new SerialReceiver();
        private readonly MissionSimulator _sim = new MissionSimulator();
        private readonly TelemetryLogger _logger = new TelemetryLogger();
        private readonly ConcurrentQueue<TelemetryPacket> _rxQueue = new ConcurrentQueue<TelemetryPacket>();
        private readonly ConcurrentQueue<string> _logQueue = new ConcurrentQueue<string>();
        private readonly List<TelemetryPacket> _sessionBuffer = new List<TelemetryPacket>(4096);

        // 60 FPS UI Loop
        private readonly Timer _uiTimer = new Timer();
        private readonly Stopwatch _frameClock = Stopwatch.StartNew();
        private double _lastFrameSec = 0.0;
        private double _lastLosWaterfallSec = 0.0;
        private double _lastClockUpdateSec = -1.0;

        // Mission & Link State
        private long _rxCount = 0;
        private long _lostSeqs = 0;
        private bool _hasLastSeq = false;
        private uint _lastSeq = 0;
        private uint _fecTotal = 0;
        private double _apogeeM = 0.0;
        private DateTime _lastPacketTime = DateTime.MinValue;
        private DateTime _missionStartUtc = DateTime.UtcNow;
        private readonly Queue<DateTime> _rateWindow = new Queue<DateTime>();
        private bool _usbConnected = false;
        private bool _consolePaused = false;
        private bool _wasLos = false;

        // Smoke-test mode
        private bool _smokeMode = false;
        private string _smokePngPath = null;
        private DateTime _smokeStartUtc;
        public int SmokePacketsRendered { get; private set; }

        // Top Bar Controls
        private Label _lblAos;
        private Label _lblMet;
        private Label _lblUtc;
        private Label _lblRxSummary;
        private ComboBox _cboPort;
        private Button _btnRefresh;
        private Button _btnConnect;
        private Button _btnSim;
        private Label _dotBmp;
        private Label _dotDht;
        private Label _dotMpu;

        // Left Column Telemetry Readouts
        private Label _valRssi;
        private Label _valMargin;
        private Label _valLqi;
        private Label _valContinuity;
        private Label _valFecHealed;
        private Label _valTxRate;

        private Label _valAdcsMode;
        private Label _valRollPitch;
        private Label _valRelYaw;
        private Label _valRatesXyz;
        private Label _valAccelXyz;
        private Label _valGVib;
        private Label _valImuTemp;

        private Label _valAltAgl;
        private Label _valAslApogee;
        private Label _valVspeed;
        private Label _valPressure;
        private Label _valBmpTemp;
        private Label _valDhtTrh;
        private Label _valDewPoint;

        // Left Column Recorder Controls
        private ComboBox _cboLogFmt;
        private Button _btnRecord;
        private Button _btnExport;
        private Button _btnOpenDir;
        private CheckBox _chkAutoRec;
        private Label _lblRecFile;
        private Label _lblRecCount;
        private string _logDirectory;

        // Center Hero Instruments
        private RfWaterfallControl _waterfall;
        private CubeSat3DControl _cubeSat3d;

        // Right Column Scientific Plots + Telecommand Deck
        private TelemetryChart _chartAlt;
        private TelemetryChart _chartRates;
        private TelemetryChart _chartLinkEnv;

        private Button _btnTare;
        private Button _btnCalAdcs;
        private Button _btnSetNose;
        private Button _btnRot90;
        private Button _btnClear;
        private Button _btnPause;
        private ComboBox _cboPa;
        private Button _btnSetPa;
        private ComboBox _cboRate;
        private Button _btnSetRate;
        private Label _lblUplinkState;
        private TextBox _consoleBox;

        public MainForm()
        {
            Text = "CSAT-02 // 1U CubeSat Mission Operations Ground Station (ESP-NOW LR-250K + 3x FEC)";
            BackColor = ColBg;
            ForeColor = ColWhite;
            Font = new Font("Consolas", 8.5f, FontStyle.Regular);
            AutoScaleMode = AutoScaleMode.None;
            StartPosition = FormStartPosition.CenterScreen;
            Size = new Size(1400, 810);
            MinimumSize = new Size(1240, 720);

            _logDirectory = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "cubesat_logs");

            BuildLayout();
            WireEvents();
            RefreshComPorts();

            // 16 ms (~60 FPS) render loop for smooth 3D CubeSat interpolation & clocks
            _uiTimer.Interval = 16;
            _uiTimer.Tick += OnUiTick;
            _uiTimer.Start();

            AppendEvent("SYS", "CSAT-02 MOC initialized | ESP-NOW LR-250K + 3x FEC | No Magnetometer");
        }

        public void EnableGuiSmokeMode(string screenshotPath)
        {
            _smokeMode = true;
            _smokePngPath = screenshotPath;
            _smokeStartUtc = DateTime.UtcNow;
            SmokePacketsRendered = 0;

            Shown += delegate
            {
                StartSimPass();
            };
        }

        private void BuildLayout()
        {
            // Outer 1px hairline frame
            Panel frame = new Panel();
            frame.Dock = DockStyle.Fill;
            frame.BackColor = ColLine;
            frame.Padding = new Padding(1);
            Controls.Add(frame);

            TableLayoutPanel root = new TableLayoutPanel();
            root.Dock = DockStyle.Fill;
            root.BackColor = ColLine;
            root.ColumnCount = 1;
            root.RowCount = 2;
            root.Margin = new Padding(0);
            root.Padding = new Padding(0);
            root.RowStyles.Add(new RowStyle(SizeType.Absolute, 40f));
            root.RowStyles.Add(new RowStyle(SizeType.Percent, 100f));
            frame.Controls.Add(root);

            root.Controls.Add(BuildTopBar(), 0, 0);
            root.Controls.Add(BuildMainGrid(), 0, 1);
        }

        private Control BuildTopBar()
        {
            TableLayoutPanel bar = new TableLayoutPanel();
            bar.Dock = DockStyle.Fill;
            bar.BackColor = ColBg;
            bar.Margin = new Padding(0, 0, 0, 1); // 1px bottom hairline
            bar.Padding = new Padding(8, 0, 8, 0);
            bar.ColumnCount = 3;
            bar.RowCount = 1;
            bar.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            bar.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f));
            bar.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));

            // Left: Mission Callsign
            FlowLayoutPanel left = MakeRowFlow();
            Label callsign = new Label();
            callsign.AutoSize = true;
            callsign.UseMnemonic = false;
            callsign.Font = new Font("Consolas", 10.5f, FontStyle.Bold);
            callsign.ForeColor = ColWhite;
            callsign.Margin = new Padding(0, 10, 8, 0);
            callsign.Text = "CSAT-02";

            Label sub = new Label();
            sub.AutoSize = true;
            sub.UseMnemonic = false;
            sub.Font = new Font("Consolas", 7.6f, FontStyle.Regular);
            sub.ForeColor = ColMid;
            sub.Margin = new Padding(0, 13, 12, 0);
            sub.Text = "1U CUBESAT | LR-250K 3X-FEC";

            left.Controls.Add(callsign);
            left.Controls.Add(sub);

            // Center: AOS/LOS + MET + UTC + Live RF Counters
            FlowLayoutPanel mid = MakeRowFlow();
            mid.Dock = DockStyle.Fill;

            _lblAos = new Label();
            _lblAos.AutoSize = true;
            _lblAos.UseMnemonic = false;
            _lblAos.Font = new Font("Consolas", 8.0f, FontStyle.Bold);
            _lblAos.ForeColor = ColMid;
            _lblAos.BackColor = ColSurface;
            _lblAos.BorderStyle = BorderStyle.FixedSingle;
            _lblAos.Padding = new Padding(6, 2, 6, 2);
            _lblAos.Margin = new Padding(4, 9, 10, 0);
            _lblAos.Text = "● IDLE";

            _lblMet = new Label();
            _lblMet.AutoSize = true;
            _lblMet.UseMnemonic = false;
            _lblMet.Font = new Font("Consolas", 8.6f, FontStyle.Bold);
            _lblMet.ForeColor = ColWhite;
            _lblMet.Margin = new Padding(0, 12, 12, 0);
            _lblMet.Text = "MET 00:00:00.0";

            _lblUtc = new Label();
            _lblUtc.AutoSize = true;
            _lblUtc.UseMnemonic = false;
            _lblUtc.Font = new Font("Consolas", 8.4f, FontStyle.Regular);
            _lblUtc.ForeColor = ColLight;
            _lblUtc.Margin = new Padding(0, 12, 14, 0);
            _lblUtc.Text = "UTC " + DateTime.UtcNow.ToString("HH:mm:ss", CultureInfo.InvariantCulture);

            _lblRxSummary = new Label();
            _lblRxSummary.AutoSize = true;
            _lblRxSummary.UseMnemonic = false;
            _lblRxSummary.Font = new Font("Consolas", 8.2f, FontStyle.Regular);
            _lblRxSummary.ForeColor = ColMid;
            _lblRxSummary.Margin = new Padding(0, 12, 4, 0);
            _lblRxSummary.Text = "RX 0  FEC 0  LOST 0  0.0HZ  --dBm";

            mid.Controls.Add(_lblAos);
            mid.Controls.Add(_lblMet);
            mid.Controls.Add(_lblUtc);
            mid.Controls.Add(_lblRxSummary);

            // Right: COM + Refresh + Connect + Sim + 3 Hardware Health Dots
            FlowLayoutPanel right = MakeRowFlow();
            right.Margin = new Padding(4, 7, 0, 0);

            _cboPort = MakeFlatCombo(74);
            _btnRefresh = MakeFlatBtn("R", ColSurface, ColLight, ColLine);
            _btnConnect = MakeFlatBtn("CONNECT", ColSurface, ColWhite, ColLine);
            _btnSim = MakeFlatBtn("SIM", ColSurface, ColWhite, ColLine);

            _dotBmp = MakeSensorDot("BMP");
            _dotDht = MakeSensorDot("DHT");
            _dotMpu = MakeSensorDot("MPU");

            right.Controls.Add(_cboPort);
            right.Controls.Add(_btnRefresh);
            right.Controls.Add(_btnConnect);
            right.Controls.Add(_btnSim);
            right.Controls.Add(_dotBmp);
            right.Controls.Add(_dotDht);
            right.Controls.Add(_dotMpu);

            bar.Controls.Add(left, 0, 0);
            bar.Controls.Add(mid, 1, 0);
            bar.Controls.Add(right, 2, 0);
            return bar;
        }

        private Control BuildMainGrid()
        {
            TableLayoutPanel grid = new TableLayoutPanel();
            grid.Dock = DockStyle.Fill;
            grid.BackColor = ColLine;
            grid.Margin = new Padding(0);
            grid.Padding = new Padding(0);
            grid.ColumnCount = 3;
            grid.RowCount = 1;
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 338f));
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 51f));
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 49f));

            grid.Controls.Add(BuildLeftTelemetryColumn(), 0, 0);
            grid.Controls.Add(BuildCenterInstrumentsColumn(), 1, 0);
            grid.Controls.Add(BuildRightPlotsAndTcColumn(), 2, 0);

            return grid;
        }

        private Control BuildLeftTelemetryColumn()
        {
            TableLayoutPanel col = new TableLayoutPanel();
            col.Dock = DockStyle.Fill;
            col.BackColor = ColLine;
            col.Margin = new Padding(0, 0, 1, 0); // 1px right hairline
            col.Padding = new Padding(0);
            col.ColumnCount = 1;
            col.RowCount = 4;
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 24.5f));
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 28.0f));
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 28.0f));
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 19.5f));

            // 1) RF LINK / ESP-NOW LR-250K
            col.Controls.Add(BuildTabularSection(
                "RF LINK  /  ESP-NOW LR-250K",
                new string[] { "RSSI", "LINK MARGIN", "RAW RF LQI", "CONTINUITY", "FEC HEALED", "TX / RATE" },
                new Action<Label>[]
                {
                    delegate(Label l) { _valRssi = l; l.ForeColor = ColOk; },
                    delegate(Label l) { _valMargin = l; l.ForeColor = ColWhite; },
                    delegate(Label l) { _valLqi = l; },
                    delegate(Label l) { _valContinuity = l; l.ForeColor = ColWhite; },
                    delegate(Label l) { _valFecHealed = l; },
                    delegate(Label l) { _valTxRate = l; }
                }), 0, 0);

            // 2) ADCS / MPU6050 100HZ
            col.Controls.Add(BuildTabularSection(
                "ADCS  /  MPU6050 100HZ",
                new string[] { "MODE", "ROLL / PITCH", "REL YAW", "RATES XYZ", "ACCEL XYZ", "G / VIB RMS", "DIE TEMP" },
                new Action<Label>[]
                {
                    delegate(Label l) { _valAdcsMode = l; l.ForeColor = ColOk; },
                    delegate(Label l) { _valRollPitch = l; l.ForeColor = ColWhite; },
                    delegate(Label l) { _valRelYaw = l; },
                    delegate(Label l) { _valRatesXyz = l; },
                    delegate(Label l) { _valAccelXyz = l; },
                    delegate(Label l) { _valGVib = l; l.ForeColor = ColWhite; },
                    delegate(Label l) { _valImuTemp = l; }
                }), 0, 1);

            // 3) BARO & ENV / BMP280 + DHT11
            col.Controls.Add(BuildTabularSection(
                "BARO & ENV  /  BMP280 + DHT11",
                new string[] { "ALT AGL", "ASL / APOGEE", "V-SPEED", "PRESSURE", "BMP TEMP", "DHT T / RH", "DEW POINT" },
                new Action<Label>[]
                {
                    delegate(Label l) { _valAltAgl = l; l.ForeColor = ColWhite; },
                    delegate(Label l) { _valAslApogee = l; },
                    delegate(Label l) { _valVspeed = l; l.ForeColor = ColBlue; },
                    delegate(Label l) { _valPressure = l; },
                    delegate(Label l) { _valBmpTemp = l; },
                    delegate(Label l) { _valDhtTrh = l; },
                    delegate(Label l) { _valDewPoint = l; }
                }), 0, 2);

            // 4) RECORDER / CSV + TXT
            col.Controls.Add(BuildRecorderSection(), 0, 3);
            return col;
        }

        private Panel BuildTabularSection(string title, string[] keys, Action<Label>[] bindValue)
        {
            Panel host = new Panel();
            host.Dock = DockStyle.Fill;
            host.BackColor = ColBg;
            host.Margin = new Padding(0, 0, 0, 1); // 1px bottom hairline

            Panel hdr = MakeSectionHeader(title);

            TableLayoutPanel tbl = new TableLayoutPanel();
            tbl.Dock = DockStyle.Fill;
            tbl.BackColor = ColBg;
            tbl.Padding = new Padding(10, 3, 10, 4);
            tbl.ColumnCount = 2;
            tbl.RowCount = keys.Length;
            tbl.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 37f));
            tbl.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 63f));

            for (int i = 0; i < keys.Length; i++)
            {
                tbl.RowStyles.Add(new RowStyle(SizeType.Percent, 100f / keys.Length));

                Label k = new Label();
                k.Dock = DockStyle.Fill;
                k.UseMnemonic = false;
                k.AutoEllipsis = true;
                k.TextAlign = ContentAlignment.MiddleLeft;
                k.Font = new Font("Consolas", 7.6f, FontStyle.Regular);
                k.ForeColor = ColMid;
                k.Text = keys[i];

                Label v = new Label();
                v.Dock = DockStyle.Fill;
                v.UseMnemonic = false;
                v.AutoEllipsis = true;
                v.TextAlign = ContentAlignment.MiddleRight;
                v.Font = new Font("Consolas", 8.5f, FontStyle.Bold);
                v.ForeColor = ColLight;
                v.Text = "--";

                if (bindValue != null && i < bindValue.Length && bindValue[i] != null)
                    bindValue[i](v);

                tbl.Controls.Add(k, 0, i);
                tbl.Controls.Add(v, 1, i);
            }

            host.Controls.Add(tbl);
            host.Controls.Add(hdr);
            return host;
        }

        private Panel BuildRecorderSection()
        {
            Panel host = new Panel();
            host.Dock = DockStyle.Fill;
            host.BackColor = ColBg;
            host.Margin = new Padding(0);

            Panel hdr = MakeSectionHeader("RECORDER  /  CSV + TXT");

            Panel body = new Panel();
            body.Dock = DockStyle.Fill;
            body.BackColor = ColBg;
            body.Padding = new Padding(10, 8, 10, 6);

            FlowLayoutPanel btnRow = MakeRowFlow();
            btnRow.Dock = DockStyle.Top;
            btnRow.Height = 28;

            _cboLogFmt = MakeFlatCombo(96);
            _cboLogFmt.Items.AddRange(new object[] { "CSV + TXT", "CSV Only", "TXT Only" });
            _cboLogFmt.SelectedIndex = 0;

            _btnRecord = MakeFlatBtn("● REC", ColErrBg, ColErr, ColErr);
            _btnExport = MakeFlatBtn("EXP", ColSurface, ColLight, ColLine);
            _btnOpenDir = MakeFlatBtn("DIR", ColSurface, ColLight, ColLine);

            btnRow.Controls.Add(_cboLogFmt);
            btnRow.Controls.Add(_btnRecord);
            btnRow.Controls.Add(_btnExport);
            btnRow.Controls.Add(_btnOpenDir);

            TableLayoutPanel metaRow = new TableLayoutPanel();
            metaRow.Dock = DockStyle.Top;
            metaRow.Height = 22;
            metaRow.ColumnCount = 2;
            metaRow.RowCount = 1;
            metaRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f));
            metaRow.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));

            _lblRecFile = new Label();
            _lblRecFile.Dock = DockStyle.Fill;
            _lblRecFile.UseMnemonic = false;
            _lblRecFile.AutoEllipsis = true;
            _lblRecFile.Font = new Font("Consolas", 7.6f, FontStyle.Regular);
            _lblRecFile.ForeColor = ColMid;
            _lblRecFile.TextAlign = ContentAlignment.MiddleLeft;
            _lblRecFile.Text = "cubesat_logs\\(idle)";

            _chkAutoRec = new CheckBox();
            _chkAutoRec.AutoSize = true;
            _chkAutoRec.UseMnemonic = false;
            _chkAutoRec.Text = "AUTO AOS";
            _chkAutoRec.ForeColor = ColLight;
            _chkAutoRec.Font = new Font("Consolas", 7.4f, FontStyle.Regular);
            _chkAutoRec.Margin = new Padding(4, 2, 0, 0);

            metaRow.Controls.Add(_lblRecFile, 0, 0);
            metaRow.Controls.Add(_chkAutoRec, 1, 0);

            _lblRecCount = new Label();
            _lblRecCount.Dock = DockStyle.Top;
            _lblRecCount.Height = 18;
            _lblRecCount.UseMnemonic = false;
            _lblRecCount.Font = new Font("Consolas", 7.5f, FontStyle.Regular);
            _lblRecCount.ForeColor = ColDim;
            _lblRecCount.TextAlign = ContentAlignment.MiddleLeft;
            _lblRecCount.Text = "WRITTEN: 0  |  BUF: 0  |  FLUSH: REALTIME";

            body.Controls.Add(_lblRecCount);
            body.Controls.Add(metaRow);
            body.Controls.Add(btnRow);

            host.Controls.Add(body);
            host.Controls.Add(hdr);
            return host;
        }

        private Control BuildCenterInstrumentsColumn()
        {
            TableLayoutPanel col = new TableLayoutPanel();
            col.Dock = DockStyle.Fill;
            col.BackColor = ColLine;
            col.Margin = new Padding(0, 0, 1, 0); // 1px right hairline
            col.Padding = new Padding(0);
            col.ColumnCount = 1;
            col.RowCount = 2;
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 50f));
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 50f));

            _waterfall = new RfWaterfallControl();
            _waterfall.Dock = DockStyle.Fill;
            _waterfall.Margin = new Padding(0, 0, 0, 1);

            _cubeSat3d = new CubeSat3DControl();
            _cubeSat3d.Dock = DockStyle.Fill;
            _cubeSat3d.Margin = new Padding(0);

            col.Controls.Add(_waterfall, 0, 0);
            col.Controls.Add(_cubeSat3d, 0, 1);
            return col;
        }

        private Control BuildRightPlotsAndTcColumn()
        {
            TableLayoutPanel col = new TableLayoutPanel();
            col.Dock = DockStyle.Fill;
            col.BackColor = ColLine;
            col.Margin = new Padding(0);
            col.Padding = new Padding(0);
            col.ColumnCount = 1;
            col.RowCount = 4;
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 20.5f));
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 20.5f));
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 20.5f));
            col.RowStyles.Add(new RowStyle(SizeType.Percent, 38.5f));

            _chartAlt = new TelemetryChart();
            _chartAlt.Dock = DockStyle.Fill;
            _chartAlt.Margin = new Padding(0, 0, 0, 1);
            _chartAlt.ChartTitle = "ALTITUDE  /  KALMAN BMP280";
            _chartAlt.MinSpan = 2.0;
            _chartAlt.AddSeries("AGL", ColWhite);
            _chartAlt.AddSeries("VS", ColBlue);

            _chartRates = new TelemetryChart();
            _chartRates.Dock = DockStyle.Fill;
            _chartRates.Margin = new Padding(0, 0, 0, 1);
            _chartRates.ChartTitle = "ANGULAR RATES  /  MPU6050";
            _chartRates.MinSpan = 10.0;
            _chartRates.AddSeries("wx", ColWhite);
            _chartRates.AddSeries("wy", ColWarn);
            _chartRates.AddSeries("wz", ColBlue);

            _chartLinkEnv = new TelemetryChart();
            _chartLinkEnv.Dock = DockStyle.Fill;
            _chartLinkEnv.Margin = new Padding(0, 0, 0, 1);
            _chartLinkEnv.ChartTitle = "RSSI & THERMAL  /  LR+ENV";
            _chartLinkEnv.MinSpan = 15.0;
            _chartLinkEnv.ShowFecMarkers = true;
            _chartLinkEnv.AddSeries("RSSI", ColOk);
            _chartLinkEnv.AddSeries("T", ColOrange);

            col.Controls.Add(_chartAlt, 0, 0);
            col.Controls.Add(_chartRates, 0, 1);
            col.Controls.Add(_chartLinkEnv, 0, 2);
            col.Controls.Add(BuildTelecommandAndLogPanel(), 0, 3);
            return col;
        }

        private Panel BuildTelecommandAndLogPanel()
        {
            Panel host = new Panel();
            host.Dock = DockStyle.Fill;
            host.BackColor = ColBg;
            host.Margin = new Padding(0);

            Panel hdr = MakeSectionHeader("TELECOMMAND UPLINK (4X BURST)  /  EVENT STREAM");

            // Telecommand rows
            Panel tcDeck = new Panel();
            tcDeck.Dock = DockStyle.Top;
            tcDeck.Height = 64;
            tcDeck.BackColor = ColBg;
            tcDeck.Padding = new Padding(8, 5, 8, 4);

            FlowLayoutPanel rowA = MakeRowFlow();
            rowA.Dock = DockStyle.Top;
            rowA.Height = 28;

            _btnTare = MakeFlatBtn("TARE", ColSurface, ColWhite, ColLine);
            _btnCalAdcs = MakeFlatBtn("CAL ADCS", ColSurface, ColWhite, ColLine);
            _btnSetNose = MakeFlatBtn("SET NOSE", ColSurface, ColWhite, ColLine);
            _btnRot90 = MakeFlatBtn("ROT 90°", ColSurface, ColWhite, ColLine);
            _btnClear = MakeFlatBtn("CLEAR", ColSurface, ColLight, ColLine);
            _btnPause = MakeFlatBtn("PAUSE", ColSurface, ColLight, ColLine);

            rowA.Controls.Add(_btnTare);
            rowA.Controls.Add(_btnCalAdcs);
            rowA.Controls.Add(_btnSetNose);
            rowA.Controls.Add(_btnRot90);
            rowA.Controls.Add(_btnClear);
            rowA.Controls.Add(_btnPause);

            TableLayoutPanel rowB = new TableLayoutPanel();
            rowB.Dock = DockStyle.Top;
            rowB.Height = 26;
            rowB.ColumnCount = 2;
            rowB.RowCount = 1;
            rowB.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f));
            rowB.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));

            FlowLayoutPanel rowBLeft = MakeRowFlow();
            rowBLeft.Dock = DockStyle.Fill;

            rowBLeft.Controls.Add(MakeMicroLabel("TX PWR"));
            _cboPa = MakeFlatCombo(64);
            _cboPa.Items.AddRange(new object[] { "MAX", "HIGH", "LOW", "MIN" });
            _cboPa.SelectedIndex = 0;
            _btnSetPa = MakeFlatBtn("SET", ColSurface, ColWhite, ColLine);

            rowBLeft.Controls.Add(_cboPa);
            rowBLeft.Controls.Add(_btnSetPa);

            Label rateLbl = MakeMicroLabel("RATE");
            rateLbl.Margin = new Padding(8, 6, 3, 0);
            rowBLeft.Controls.Add(rateLbl);

            _cboRate = MakeFlatCombo(52);
            _cboRate.Items.AddRange(new object[] { "5", "10", "15", "20" });
            _cboRate.SelectedIndex = 2; // 15 Hz default
            _btnSetRate = MakeFlatBtn("SET", ColSurface, ColWhite, ColLine);

            rowBLeft.Controls.Add(_cboRate);
            rowBLeft.Controls.Add(_btnSetRate);

            _lblUplinkState = new Label();
            _lblUplinkState.AutoSize = true;
            _lblUplinkState.UseMnemonic = false;
            _lblUplinkState.Font = new Font("Consolas", 7.6f, FontStyle.Regular);
            _lblUplinkState.ForeColor = ColDim;
            _lblUplinkState.Margin = new Padding(4, 6, 2, 0);
            _lblUplinkState.Text = "UPLINK: IDLE";

            rowB.Controls.Add(rowBLeft, 0, 0);
            rowB.Controls.Add(_lblUplinkState, 1, 0);

            tcDeck.Controls.Add(rowB);
            tcDeck.Controls.Add(rowA);

            Panel sep = new Panel();
            sep.Dock = DockStyle.Top;
            sep.Height = 1;
            sep.BackColor = ColLine;

            Panel logWrap = new Panel();
            logWrap.Dock = DockStyle.Fill;
            logWrap.BackColor = ColBg;
            logWrap.Padding = new Padding(8, 5, 6, 6);

            _consoleBox = new TextBox();
            _consoleBox.Dock = DockStyle.Fill;
            _consoleBox.Multiline = true;
            _consoleBox.ReadOnly = true;
            _consoleBox.BorderStyle = BorderStyle.None;
            _consoleBox.BackColor = ColBg;
            _consoleBox.ForeColor = ColLight;
            _consoleBox.Font = new Font("Consolas", 7.8f, FontStyle.Regular);
            _consoleBox.WordWrap = false;
            _consoleBox.ScrollBars = ScrollBars.Vertical;
            logWrap.Controls.Add(_consoleBox);

            host.Controls.Add(logWrap);
            host.Controls.Add(sep);
            host.Controls.Add(tcDeck);
            host.Controls.Add(hdr);
            return host;
        }

        private void WireEvents()
        {
            _btnRefresh.Click += delegate { RefreshComPorts(); };
            _btnConnect.Click += OnConnectClicked;
            _btnSim.Click += OnSimClicked;
            _btnRecord.Click += OnRecordClicked;
            _btnExport.Click += OnExportClicked;
            _btnOpenDir.Click += OnOpenDirClicked;

            _btnTare.Click += delegate { SendTelecommand("TARE"); };
            _btnCalAdcs.Click += delegate { SendTelecommand("CALIB"); };
            _btnSetNose.Click += delegate { SendTelecommand("ALIGN_NOSE"); };
            _btnRot90.Click += delegate { SendTelecommand("ROT90"); };
            _btnSetPa.Click += delegate { SendTelecommand("PA:" + (_cboPa.SelectedItem ?? "MAX")); };
            _btnSetRate.Click += delegate { SendTelecommand("RATE:" + (_cboRate.SelectedItem ?? "15")); };
            _btnClear.Click += OnClearClicked;

            _btnPause.Click += delegate
            {
                _consolePaused = !_consolePaused;
                _btnPause.BackColor = _consolePaused ? ColWhite : ColSurface;
                _btnPause.ForeColor = _consolePaused ? ColBg : ColLight;
            };

            _serial.PacketReceived += OnIncomingPacket;
            _serial.AckReceived += delegate(string ack) { _logQueue.Enqueue("ACK   " + ack); };
            _serial.StatusChanged += OnSerialStatusChanged;
            _serial.ErrorOccurred += delegate(string err) { _logQueue.Enqueue("ERR   " + err); };

            _sim.PacketGenerated += OnIncomingPacket;
            _sim.AckGenerated += delegate(string ack) { _logQueue.Enqueue("ACK   " + ack); };

            FormClosing += delegate
            {
                _uiTimer.Stop();
                _sim.Dispose();
                _serial.Dispose();
                _logger.Dispose();
            };
        }

        private void RefreshComPorts()
        {
            string prev = _cboPort.SelectedItem as string;
            _cboPort.Items.Clear();
            string[] ports = SerialReceiver.GetAvailablePorts();
            for (int i = 0; i < ports.Length; i++)
                _cboPort.Items.Add(ports[i]);
            if (ports.Length > 0)
            {
                int idx = !string.IsNullOrEmpty(prev) ? _cboPort.Items.IndexOf(prev) : -1;
                _cboPort.SelectedIndex = idx >= 0 ? idx : 0;
            }
        }

        private void OnConnectClicked(object sender, EventArgs e)
        {
            if (_serial.IsRunning)
            {
                _serial.Stop();
                _usbConnected = false;
                _btnConnect.Text = "CONNECT";
                _btnConnect.BackColor = ColSurface;
                _btnConnect.ForeColor = ColWhite;
                SetAosState("● IDLE", ColSurface, ColMid);
                _lblUplinkState.Text = "UPLINK: IDLE";
                return;
            }

            if (_sim.IsRunning) StopSimPass();

            string port = _cboPort.SelectedItem as string;
            if (string.IsNullOrWhiteSpace(port))
            {
                AppendEvent("ERR", "No COM port found. Plug in Ground ESP32 and click R.");
                return;
            }

            ResetLinkCounters();
            _serial.Start(port, 115200);
            if (_serial.IsRunning)
            {
                _usbConnected = true;
                _btnConnect.Text = "DISCONN";
                _btnConnect.BackColor = ColWhite;
                _btnConnect.ForeColor = ColBg;
                SetAosState("● WAIT", ColSurface, ColWarn);
                _lblUplinkState.Text = "UPLINK: READY";
                AppendEvent("USB", "Bridge opened on " + port + " @ 115200 (awaiting LR-250K AOS)");

                if (_chkAutoRec.Checked && !_logger.IsRecording)
                    StartRecordingSession(_serial.SourceSummary);
            }
        }

        private void OnSimClicked(object sender, EventArgs e)
        {
            if (_sim.IsRunning) StopSimPass();
            else StartSimPass();
        }

        private void StartSimPass()
        {
            if (_serial.IsRunning)
            {
                _serial.Stop();
                _usbConnected = false;
                _btnConnect.Text = "CONNECT";
                _btnConnect.BackColor = ColSurface;
                _btnConnect.ForeColor = ColWhite;
            }

            ResetLinkCounters();
            int rate = 15;
            if (_cboRate.SelectedItem != null)
                int.TryParse(_cboRate.SelectedItem.ToString(), out rate);

            _sim.Start(rate);
            _btnSim.BackColor = ColWhite;
            _btnSim.ForeColor = ColBg;
            SetAosState("● AOS", ColOkBg, ColOk);
            _lblUplinkState.Text = "UPLINK: SIM";
            AppendEvent("AOS", "Simulated pass locked | CH1 LR-250K | " + rate + " Hz | FEC 3X");

            if (_chkAutoRec.Checked && !_logger.IsRecording)
                StartRecordingSession("CSAT-02 Simulated Pass (LR-250K + 3x FEC)");
        }

        private void StopSimPass()
        {
            _sim.Stop();
            _btnSim.BackColor = ColSurface;
            _btnSim.ForeColor = ColWhite;
            if (!_usbConnected)
            {
                SetAosState("● IDLE", ColSurface, ColMid);
                _lblUplinkState.Text = "UPLINK: IDLE";
            }
            AppendEvent("SYS", "Simulated pass stopped.");
        }

        private void OnRecordClicked(object sender, EventArgs e)
        {
            if (_logger.IsRecording)
            {
                string fName = !string.IsNullOrEmpty(_logger.CurrentCsvPath)
                    ? Path.GetFileName(_logger.CurrentCsvPath)
                    : Path.GetFileName(_logger.CurrentTxtPath);
                _logger.StopRecording();
                _btnRecord.Text = "● REC";
                _btnRecord.BackColor = ColErrBg;
                _btnRecord.ForeColor = ColErr;
                _lblRecFile.Text = "Saved: " + fName;
                AppendEvent("LOG", "Recording closed -> " + fName);
            }
            else
            {
                string src = _sim.IsRunning ? "CSAT-02 Simulated Pass" : _serial.SourceSummary;
                StartRecordingSession(src);
            }
        }

        private void StartRecordingSession(string src)
        {
            LogFileFormat fmt = (LogFileFormat)Math.Max(0, _cboLogFmt.SelectedIndex);
            try
            {
                _logger.StartRecording(_logDirectory, fmt, src);
                _btnRecord.Text = "■ STOP";
                _btnRecord.BackColor = ColErr;
                _btnRecord.ForeColor = ColWhite;
                string fn = !string.IsNullOrEmpty(_logger.CurrentCsvPath)
                    ? Path.GetFileName(_logger.CurrentCsvPath)
                    : Path.GetFileName(_logger.CurrentTxtPath);
                _lblRecFile.Text = "cubesat_logs\\" + fn;
                AppendEvent("LOG", "Recording -> " + fn);
            }
            catch (Exception ex)
            {
                AppendEvent("ERR", "Record start failed: " + ex.Message);
            }
        }

        private void OnExportClicked(object sender, EventArgs e)
        {
            if (_sessionBuffer.Count == 0)
            {
                AppendEvent("LOG", "No packets buffered to export.");
                return;
            }
            using (SaveFileDialog dlg = new SaveFileDialog())
            {
                dlg.InitialDirectory = Directory.Exists(_logDirectory) ? _logDirectory : AppDomain.CurrentDomain.BaseDirectory;
                dlg.FileName = "csat02_export_" + DateTime.Now.ToString("yyyy-MM-dd_HH-mm-ss", CultureInfo.InvariantCulture);
                dlg.Filter = "CSV Telemetry (*.csv)|*.csv|Aligned Text Flight Log (*.txt)|*.txt";
                if (dlg.ShowDialog(this) == DialogResult.OK)
                {
                    bool asTxt = dlg.FileName.EndsWith(".txt", StringComparison.OrdinalIgnoreCase);
                    try
                    {
                        string src = _sim.IsRunning ? "CSAT-02 Simulated Pass" : _serial.SourceSummary;
                        TelemetryLogger.ExportSession(_sessionBuffer, dlg.FileName, asTxt, src);
                        AppendEvent("LOG", "Exported " + _sessionBuffer.Count + " frames -> " + Path.GetFileName(dlg.FileName));
                    }
                    catch (Exception ex)
                    {
                        AppendEvent("ERR", "Export failed: " + ex.Message);
                    }
                }
            }
        }

        private void OnOpenDirClicked(object sender, EventArgs e)
        {
            try
            {
                Directory.CreateDirectory(_logDirectory);
                Process.Start("explorer.exe", _logDirectory);
            }
            catch (Exception ex)
            {
                AppendEvent("ERR", "Cannot open log dir: " + ex.Message);
            }
        }

        private void OnClearClicked(object sender, EventArgs e)
        {
            _sessionBuffer.Clear();
            _waterfall.ResetWaterfall();
            _cubeSat3d.ResetToZero();
            _chartAlt.ClearData();
            _chartRates.ClearData();
            _chartLinkEnv.ClearData();
            _consoleBox.Clear();
            ResetLinkCounters();
            AppendEvent("SYS", "Cleared waterfall, plots, and pass counters.");
        }

        private void ResetLinkCounters()
        {
            _rxCount = 0;
            _lostSeqs = 0;
            _hasLastSeq = false;
            _lastSeq = 0;
            _fecTotal = 0;
            _apogeeM = 0.0;
            _rateWindow.Clear();
            _missionStartUtc = DateTime.UtcNow;
            _wasLos = false;
        }

        private void SendTelecommand(string cmd)
        {
            if (_sim.IsRunning)
            {
                _sim.HandleCommand(cmd);
                AppendEvent("TC", cmd + " -> SIM");
                return;
            }
            if (_serial.IsRunning)
            {
                if (_serial.SendCommand(cmd))
                    AppendEvent("TC", cmd + " (4X BURST)");
            }
            else
            {
                AppendEvent("ERR", "Connect USB or start SIM before sending " + cmd);
            }
        }

        private void OnSerialStatusChanged(string msg, bool connected)
        {
            _logQueue.Enqueue("USB   " + msg);
            if (!connected && !IsDisposed)
            {
                try
                {
                    BeginInvoke((MethodInvoker)delegate
                    {
                        _usbConnected = false;
                        _btnConnect.Text = "CONNECT";
                        _btnConnect.BackColor = ColSurface;
                        _btnConnect.ForeColor = ColWhite;
                        if (!_sim.IsRunning) SetAosState("● IDLE", ColSurface, ColMid);
                    });
                }
                catch { }
            }
        }

        private void OnIncomingPacket(TelemetryPacket pkt)
        {
            if (pkt == null) return;
            if (_logger.IsRecording) _logger.WritePacket(pkt);
            _rxQueue.Enqueue(pkt);
        }

        private void OnUiTick(object sender, EventArgs e)
        {
            double nowSec = _frameClock.Elapsed.TotalSeconds;
            double dt = nowSec - _lastFrameSec;
            _lastFrameSec = nowSec;

            // 1) Update UTC & MET clocks at ~5 Hz
            if (nowSec - _lastClockUpdateSec >= 0.20)
            {
                _lastClockUpdateSec = nowSec;
                DateTime utcNow = DateTime.UtcNow;
                _lblUtc.Text = "UTC " + utcNow.ToString("HH:mm:ss", CultureInfo.InvariantCulture);
                if (_sim.IsRunning || _usbConnected)
                {
                    TimeSpan met = utcNow - _missionStartUtc;
                    if (met.TotalSeconds < 0) met = TimeSpan.Zero;
                    _lblMet.Text = string.Format(
                        CultureInfo.InvariantCulture,
                        "MET {0:00}:{1:00}:{2:00}.{3}",
                        (int)met.TotalHours, met.Minutes, met.Seconds, met.Milliseconds / 100);
                }
            }

            // 2) Drain received telemetry packets
            int processed = 0;
            TelemetryPacket lastPkt = null;
            TelemetryPacket pkt;
            while (_rxQueue.TryDequeue(out pkt))
            {
                processed++;
                lastPkt = pkt;
                ProcessPacketOnUiThread(pkt);
            }

            if (lastPkt != null)
            {
                UpdateTelemetryTables(lastPkt);
                _cubeSat3d.UpdateTarget(
                    lastPkt.RollDeg, lastPkt.PitchDeg, lastPkt.YawDeg,
                    lastPkt.GxDps, lastPkt.GyDps, lastPkt.GzDps,
                    lastPkt.TotalG, lastPkt.VibRmsG, lastPkt.MpuOk);
            }

            // 3) Smooth 60 FPS 3D CubeSat interpolation step
            _cubeSat3d.StepInterpolation(dt);

            // 4) Drain event messages
            string logMsg;
            int drained = 0;
            while (drained < 10 && _logQueue.TryDequeue(out logMsg))
            {
                AppendRawUtc(logMsg);
                drained++;
            }

            // 5) AOS -> LOS Link Watchdog + live waterfall noise scroll during dropouts
            if (_usbConnected && !_sim.IsRunning && _lastPacketTime != DateTime.MinValue)
            {
                double silenceSec = (DateTime.Now - _lastPacketTime).TotalSeconds;
                if (silenceSec > 1.5 && (nowSec - _lastLosWaterfallSec) >= 0.18)
                {
                    _lastLosWaterfallSec = nowSec;
                    _waterfall.PushNoiseRow();
                }
                if (silenceSec > 2.5 && !_wasLos)
                {
                    _wasLos = true;
                    SetAosState("● LOS", ColErrBg, ColErr);
                    AppendEvent("LOS", "Signal lost > 2.5s | Awaiting LR-250K re-acquisition");
                }
            }

            // 6) Automated HiDPI smoke test capture
            if (_smokeMode)
            {
                SmokePacketsRendered += processed;
                double elapsed = (DateTime.UtcNow - _smokeStartUtc).TotalSeconds;
                if (elapsed >= 2.6 && SmokePacketsRendered >= 24)
                {
                    CaptureSmokeScreenshotAndClose();
                }
            }
        }

        private void ProcessPacketOnUiThread(TelemetryPacket p)
        {
            _rxCount++;
            _lastPacketTime = DateTime.Now;
            if (_wasLos)
            {
                _wasLos = false;
                AppendEvent("AOS", "Signal re-acquired | " + p.RssiDbm + " dBm");
            }

            if (_hasLastSeq)
            {
                if (p.Seq > _lastSeq + 1 && (p.Seq - _lastSeq) < 500)
                    _lostSeqs += (long)(p.Seq - _lastSeq - 1);
            }
            _hasLastSeq = true;
            _lastSeq = p.Seq;
            if (p.FecTotal > _fecTotal) _fecTotal = p.FecTotal;
            if (p.AltitudeAglM > _apogeeM) _apogeeM = p.AltitudeAglM;

            DateTime now = DateTime.Now;
            _rateWindow.Enqueue(now);
            while (_rateWindow.Count > 0 && (now - _rateWindow.Peek()).TotalSeconds > 2.0)
                _rateWindow.Dequeue();

            _sessionBuffer.Add(p);
            if (_sessionBuffer.Count > 30000) _sessionBuffer.RemoveAt(0);

            bool fecHit = p.FecHealed > 0;

            // Update colored RF Waterfall & 3 Scientific Plots
            _waterfall.PushSignalSample(p.RssiDbm, fecHit);
            _chartAlt.PushValues(false, p.AltitudeAglM, p.VerticalSpeedMs);
            _chartRates.PushValues(false, p.GxDps, p.GyDps, p.GzDps);
            _chartLinkEnv.PushValues(fecHit, p.RssiDbm, p.BmpTempC);

            // Event stream logging
            if (!_consolePaused)
            {
                if (fecHit)
                {
                    AppendEvent("FEC", string.Format(CultureInfo.InvariantCulture,
                        "#{0:0000}  RECOVERED VIA 3X WINDOW (0 LOST)", p.Seq));
                }
                else if (_rxCount % 4 == 0)
                {
                    AppendEvent("TLM", string.Format(CultureInfo.InvariantCulture,
                        "#{0:0000}  AGL:{1,5:F1}  VS:{2,5:+0.0;-0.0;0.0}  {3} dBm",
                        p.Seq, p.AltitudeAglM, p.VerticalSpeedMs, p.RssiDbm));
                }
            }
        }

        private void UpdateTelemetryTables(TelemetryPacket p)
        {
            CultureInfo inv = CultureInfo.InvariantCulture;

            SetAosState("● AOS", ColOkBg, ColOk);

            double hz = _rateWindow.Count / 2.0;
            _lblRxSummary.Text = string.Format(
                inv,
                "RX {0}  FEC {1}  LOST {2}  {3:F1}HZ  {4}dBm",
                _rxCount, _fecTotal, _lostSeqs, hz, p.RssiDbm);

            SetSensorDot(_dotBmp, "BMP", p.BmpOk);
            SetSensorDot(_dotDht, "DHT", p.DhtOk);
            SetSensorDot(_dotMpu, "MPU", p.MpuOk);

            // 1) RF LINK / ESP-NOW LR-250K
            int marginDb = p.RssiDbm - (-101);
            _valRssi.Text = string.Format(inv, "{0} dBm", p.RssiDbm);
            _valRssi.ForeColor = p.RssiDbm >= -82 ? ColOk : (p.RssiDbm >= -93 ? ColWarn : ColErr);

            _valMargin.Text = string.Format(inv, "{0:+0;-0;0} dB  (FLR -101)", marginDb);
            _valLqi.Text = string.Format(inv, "{0} %", p.RfLqiPct);

            long totalExpected = _rxCount + _lostSeqs;
            double cont = totalExpected > 0 ? (100.0 * _rxCount / totalExpected) : 100.0;
            _valContinuity.Text = string.Format(inv, "{0:F1} %  ({1} LOST)", cont, _lostSeqs);
            _valContinuity.ForeColor = _lostSeqs == 0 ? ColWhite : ColWarn;

            _valFecHealed.Text = string.Format(inv, "{0} FRAMES  (3X WIN)", _fecTotal);
            _valFecHealed.ForeColor = _fecTotal > 0 ? ColWarn : ColLight;

            string dbmStr = p.RfPaLevel == 3 ? "+20 dBm" : (p.RfPaLevel == 2 ? "+17 dBm" : (p.RfPaLevel == 1 ? "+14 dBm" : "+8 dBm"));
            _valTxRate.Text = string.Format(inv, "{0}  /  {1} HZ", dbmStr, p.RateHz);

            // 2) ADCS / MPU6050 100HZ
            double wMag = Math.Sqrt(p.GxDps * p.GxDps + p.GyDps * p.GyDps + p.GzDps * p.GzDps);
            if (!p.MpuOk)
            {
                _valAdcsMode.Text = "MPU FAULT";
                _valAdcsMode.ForeColor = ColErr;
            }
            else if (wMag > 25.0)
            {
                _valAdcsMode.Text = string.Format(inv, "TUMBLING ({0:F0}°/s)", wMag);
                _valAdcsMode.ForeColor = ColWarn;
            }
            else
            {
                _valAdcsMode.Text = "STABILIZED";
                _valAdcsMode.ForeColor = ColOk;
            }

            _valRollPitch.Text = string.Format(inv, "{0:+0.0;-0.0;0.0}°  /  {1:+0.0;-0.0;0.0}°", p.RollDeg, p.PitchDeg);
            _valRelYaw.Text = string.Format(inv, "{0:+0.0;-0.0;0.0}°", p.YawDeg);
            _valRatesXyz.Text = string.Format(inv, "{0:+0.0;-0.0;0.0} {1:+0.0;-0.0;0.0} {2:+0.0;-0.0;0.0} °/s", p.GxDps, p.GyDps, p.GzDps);
            _valAccelXyz.Text = string.Format(inv, "{0:+0.00;-0.00;0.00} {1:+0.00;-0.00;0.00} {2:+0.00;-0.00;0.00} g", p.AxG, p.AyG, p.AzG);
            _valGVib.Text = string.Format(inv, "{0:F2} g  /  {1:F3} Grms", p.TotalG, p.VibRmsG);
            _valImuTemp.Text = string.Format(inv, "{0:F1} °C", p.ImuTempC);

            // 3) BARO & ENV / BMP280 + DHT11
            _valAltAgl.Text = string.Format(inv, "{0:F2} m  (KALMAN)", p.AltitudeAglM);
            _valAslApogee.Text = string.Format(inv, "{0:F1} m  /  {1:F1} m", p.AltitudeAslM, _apogeeM);

            string phase = p.VerticalSpeedMs > 0.6 ? "ASCENT" : (p.VerticalSpeedMs < -0.6 ? "DESCENT" : "HOLD");
            _valVspeed.Text = string.Format(inv, "{0:+0.00;-0.00;0.00} m/s  {1}", p.VerticalSpeedMs, phase);
            _valVspeed.ForeColor = p.VerticalSpeedMs > 0.6 ? ColBlue : (p.VerticalSpeedMs < -0.6 ? ColWarn : ColLight);

            _valPressure.Text = string.Format(inv, "{0:F2} hPa", p.PressureHpa);
            _valBmpTemp.Text = string.Format(inv, "{0:F2} °C", p.BmpTempC);
            _valDhtTrh.Text = string.Format(inv, "{0:F1} °C  /  {1:F1} %", p.DhtTempC, p.HumidityPct);
            _valDewPoint.Text = string.Format(inv, "{0:F1} °C", p.DewPointC);

            // 4) Recorder status
            _lblRecCount.Text = string.Format(
                inv,
                "WRITTEN: {0}  |  BUF: {1}  |  FLUSH: REALTIME",
                _logger.PacketsWritten, _sessionBuffer.Count);
        }

        private void CaptureSmokeScreenshotAndClose()
        {
            _smokeMode = false;
            try
            {
                if (!string.IsNullOrEmpty(_smokePngPath))
                {
                    string dir = Path.GetDirectoryName(_smokePngPath);
                    if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                    using (Bitmap bmp = new Bitmap(Width, Height))
                    {
                        DrawToBitmap(bmp, new Rectangle(0, 0, Width, Height));
                        bmp.Save(_smokePngPath, System.Drawing.Imaging.ImageFormat.Png);
                    }
                }
            }
            catch { }

            _sim.Stop();
            Close();
        }

        private void SetAosState(string text, Color bg, Color fg)
        {
            _lblAos.Text = text;
            _lblAos.BackColor = bg;
            _lblAos.ForeColor = fg;
        }

        private void AppendEvent(string tag, string msg)
        {
            string padded = tag.PadRight(5);
            AppendRawUtc(padded + " " + msg);
        }

        private void AppendRawUtc(string payload)
        {
            if (_consoleBox == null || _consoleBox.IsDisposed) return;
            string ts = DateTime.UtcNow.ToString("HH:mm:ss", CultureInfo.InvariantCulture);
            _consoleBox.AppendText(ts + "  " + payload + Environment.NewLine);

            if (_consoleBox.Lines.Length > 240)
            {
                string[] lines = _consoleBox.Lines;
                StringBuilder sb = new StringBuilder();
                for (int i = lines.Length - 150; i < lines.Length; i++)
                {
                    if (!string.IsNullOrEmpty(lines[i])) sb.AppendLine(lines[i]);
                }
                _consoleBox.Text = sb.ToString();
            }
            _consoleBox.SelectionStart = _consoleBox.TextLength;
            _consoleBox.ScrollToCaret();
        }

        private static Panel MakeSectionHeader(string title)
        {
            Panel p = new Panel();
            p.Dock = DockStyle.Top;
            p.Height = 24;
            p.BackColor = ColHdr;

            Label lbl = new Label();
            lbl.Dock = DockStyle.Fill;
            lbl.UseMnemonic = false;
            lbl.Padding = new Padding(10, 0, 6, 0);
            lbl.TextAlign = ContentAlignment.MiddleLeft;
            lbl.Font = new Font("Consolas", 8.3f, FontStyle.Bold);
            lbl.ForeColor = ColWhite;
            lbl.Text = title;

            Panel bottomLine = new Panel();
            bottomLine.Dock = DockStyle.Bottom;
            bottomLine.Height = 1;
            bottomLine.BackColor = ColLine;

            p.Controls.Add(lbl);
            p.Controls.Add(bottomLine);
            return p;
        }

        private static FlowLayoutPanel MakeRowFlow()
        {
            FlowLayoutPanel fl = new FlowLayoutPanel();
            fl.AutoSize = true;
            fl.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            fl.WrapContents = false;
            fl.FlowDirection = FlowDirection.LeftToRight;
            fl.Margin = new Padding(0);
            fl.Padding = new Padding(0);
            return fl;
        }

        private static Label MakeMicroLabel(string text)
        {
            Label l = new Label();
            l.AutoSize = true;
            l.UseMnemonic = false;
            l.Font = new Font("Consolas", 7.6f, FontStyle.Regular);
            l.ForeColor = ColMid;
            l.Margin = new Padding(0, 6, 4, 0);
            l.Text = text;
            return l;
        }

        private static ComboBox MakeFlatCombo(int width)
        {
            ComboBox cb = new ComboBox();
            cb.Width = width;
            cb.DropDownStyle = ComboBoxStyle.DropDownList;
            cb.FlatStyle = FlatStyle.Flat;
            cb.BackColor = ColSurface;
            cb.ForeColor = ColLight;
            cb.Font = new Font("Consolas", 8.0f, FontStyle.Regular);
            cb.Margin = new Padding(0, 1, 4, 0);
            return cb;
        }

        private static Button MakeFlatBtn(string text, Color bg, Color fg, Color border)
        {
            Button b = new Button();
            b.Text = text;
            b.UseMnemonic = false;
            b.AutoSize = true;
            b.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            b.FlatStyle = FlatStyle.Flat;
            b.FlatAppearance.BorderSize = 1;
            b.FlatAppearance.BorderColor = border;
            b.BackColor = bg;
            b.ForeColor = fg;
            b.Font = new Font("Consolas", 7.8f, FontStyle.Bold);
            b.Padding = new Padding(6, 2, 6, 2);
            b.Margin = new Padding(0, 0, 4, 0);
            b.Cursor = Cursors.Hand;
            return b;
        }

        private static Label MakeSensorDot(string name)
        {
            Label l = new Label();
            l.AutoSize = true;
            l.UseMnemonic = false;
            l.Font = new Font("Consolas", 7.8f, FontStyle.Bold);
            l.ForeColor = ColDim;
            l.Margin = new Padding(6, 5, 0, 0);
            l.Text = name + " ●";
            return l;
        }

        private static void SetSensorDot(Label lbl, string name, bool ok)
        {
            lbl.Text = name + (ok ? " ●" : " ○");
            lbl.ForeColor = ok ? ColOk : ColErr;
        }
    }
}
