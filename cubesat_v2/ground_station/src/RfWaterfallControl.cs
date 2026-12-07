using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Globalization;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace CubeSatGroundStation
{
    // Live ESP-NOW 2412 MHz CH1 (LR-250K) RF Power Spectrum Slice + Scrolling Colored Spectrogram Waterfall.
    // Driven by real per-packet RSSI (dBm), arrival cadence / LOS fades, and 3x FEC healing markers.
    public sealed class RfWaterfallControl : Control
    {
        private const int WfCols = 220;
        private const int WfRows = 140;
        private const double MinDbm = -105.0;
        private const double MaxDbm = -28.0;
        private const double LrFloorDbm = -101.0;

        private static readonly Color ColBg = Color.FromArgb(7, 7, 9);
        private static readonly Color ColHdr = Color.FromArgb(19, 19, 22);
        private static readonly Color ColLine = Color.FromArgb(44, 44, 48);
        private static readonly Color ColHair = Color.FromArgb(26, 26, 30);
        private static readonly Color ColWhite = Color.FromArgb(240, 240, 242);
        private static readonly Color ColMid = Color.FromArgb(122, 124, 132);
        private static readonly Color ColDim = Color.FromArgb(74, 76, 84);
        private static readonly Color ColOk = Color.FromArgb(34, 197, 94);
        private static readonly Color ColWarn = Color.FromArgb(234, 179, 8);
        private static readonly Color ColErr = Color.FromArgb(220, 38, 38);

        // Precomputed 256-entry SDR / Keysight thermal-spectral colormap (ARGB packed uint)
        private static readonly int[] ColorLut = BuildColorLut();

        private readonly Bitmap _wfBitmap;
        private readonly int[] _pixels;
        private readonly bool[] _fecRowMarkers;
        private readonly float[] _spectrumBins;
        private readonly Random _rng = new Random();

        private int _currentRssi = -105;
        private int _peakRssi = -105;
        private bool _hasSignal = false;
        private bool _isAos = false;
        private double _phase = 0.0;

        public RfWaterfallControl()
        {
            SetStyle(
                ControlStyles.AllPaintingInWmPaint |
                ControlStyles.OptimizedDoubleBuffer |
                ControlStyles.UserPaint |
                ControlStyles.ResizeRedraw,
                true);
            DoubleBuffered = true;
            BackColor = ColBg;
            MinimumSize = new Size(340, 240);

            _wfBitmap = new Bitmap(WfCols, WfRows, PixelFormat.Format32bppArgb);
            _pixels = new int[WfCols * WfRows];
            _fecRowMarkers = new bool[WfRows];
            _spectrumBins = new float[WfCols];

            ResetWaterfall();
        }

        public void ResetWaterfall()
        {
            _hasSignal = false;
            _isAos = false;
            _currentRssi = -105;
            _peakRssi = -105;
            _phase = 0.0;

            int bgPixel = ColorLut[6];
            for (int i = 0; i < _pixels.Length; i++) _pixels[i] = bgPixel;
            for (int r = 0; r < WfRows; r++) _fecRowMarkers[r] = false;
            for (int c = 0; c < WfCols; c++) _spectrumBins[c] = 0.05f;

            SyncBitmapFromBuffer();
            Invalidate();
        }

        // Push a newly received ESP-NOW LR-250K packet row into the scrolling waterfall
        public void PushSignalSample(int rssiDbm, bool fecHealed)
        {
            _isAos = true;
            _currentRssi = rssiDbm;
            if (!_hasSignal || rssiDbm > _peakRssi)
            {
                _peakRssi = rssiDbm;
                _hasSignal = true;
            }

            // If a frame was healed via 3x FEC, render a brief dark RF fade band immediately before the recovered carrier
            if (fecHealed)
            {
                AppendRow(0.11, true, false);
            }

            double norm = (rssiDbm - MinDbm) / (MaxDbm - MinDbm);
            if (norm < 0.06) norm = 0.06;
            if (norm > 0.98) norm = 0.98;

            AppendRow(norm, false, true);
            SyncBitmapFromBuffer();
            Invalidate();
        }

        // Push a pure noise-floor row when RF link is silent (LOS) so dropouts scroll down visibly
        public void PushNoiseRow()
        {
            _isAos = false;
            AppendRow(0.03, false, false);
            SyncBitmapFromBuffer();
            Invalidate();
        }

        private void AppendRow(double sigAmp, bool markFec, bool hasCarrier)
        {
            // Shift waterfall pixels down by 1 row (newest at top, scrolling down)
            Array.Copy(_pixels, 0, _pixels, WfCols, WfCols * (WfRows - 1));
            Array.Copy(_fecRowMarkers, 0, _fecRowMarkers, 1, WfRows - 1);
            _fecRowMarkers[0] = markFec;

            _phase += 0.14;
            double centerJitter = 0.011 * Math.Sin(_phase) + 0.005 * Math.Cos(_phase * 2.3);

            for (int x = 0; x < WfCols; x++)
            {
                double u = (x / (double)(WfCols - 1)) - 0.5 - centerJitter;
                double bgNoise = 0.035 + _rng.NextDouble() * 0.065;
                double val = bgNoise;

                if (hasCarrier)
                {
                    double carrier = Math.Exp(-(u * u) * 112.0) * sigAmp;
                    double skirt = Math.Exp(-(u * u) * 19.0) * (sigAmp * 0.27);
                    val += carrier + skirt + (_rng.NextDouble() - 0.5) * 0.04;
                }
                else if (markFec)
                {
                    // Dim residual carrier during brief fade
                    val += Math.Exp(-(u * u) * 90.0) * 0.12;
                }

                if (val < 0.0) val = 0.0;
                if (val > 1.0) val = 1.0;

                int idx = (int)(val * 255.0);
                if (idx < 0) idx = 0;
                if (idx > 255) idx = 255;
                _pixels[x] = ColorLut[idx];

                // Smooth instantaneous top spectrum curve
                _spectrumBins[x] = _spectrumBins[x] * 0.42f + (float)val * 0.58f;
            }
        }

        private void SyncBitmapFromBuffer()
        {
            Rectangle rect = new Rectangle(0, 0, WfCols, WfRows);
            BitmapData data = _wfBitmap.LockBits(rect, ImageLockMode.WriteOnly, PixelFormat.Format32bppArgb);
            try
            {
                Marshal.Copy(_pixels, 0, data.Scan0, _pixels.Length);
            }
            finally
            {
                _wfBitmap.UnlockBits(data);
            }
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;

            int w = ClientSize.Width;
            int h = ClientSize.Height;
            if (w < 120 || h < 120) return;

            g.Clear(ColBg);

            // 1) Austere B&W Header Strip (24px)
            int hdrH = 24;
            using (SolidBrush hb = new SolidBrush(ColHdr))
                g.FillRectangle(hb, 0, 0, w, hdrH);
            using (Pen hp = new Pen(ColLine, 1f))
                g.DrawLine(hp, 0, hdrH, w, hdrH);

            using (Font fSec = new Font("Consolas", 8.4f, FontStyle.Bold))
            using (Font fMicro = new Font("Consolas", 7.6f, FontStyle.Regular))
            using (SolidBrush bW = new SolidBrush(ColWhite))
            using (SolidBrush bM = new SolidBrush(ColMid))
            using (SolidBrush bD = new SolidBrush(ColDim))
            using (SolidBrush bWarn = new SolidBrush(ColWarn))
            {
                g.DrawString("ESP-NOW RF WATERFALL / 2412MHz CH1", fSec, bW, 10f, 5f);

                string rssiStr = _hasSignal
                    ? string.Format(CultureInfo.InvariantCulture, "PK {0}  NOW {1} dBm", _peakRssi, _isAos ? _currentRssi.ToString(CultureInfo.InvariantCulture) : "LOS")
                    : "PK --  NOW WAIT";
                Color statusCol = !_hasSignal ? ColMid : (_isAos ? ColOk : ColErr);
                using (SolidBrush bStat = new SolidBrush(statusCol))
                {
                    StringFormat sfR = new StringFormat();
                    sfR.Alignment = StringAlignment.Far;
                    sfR.LineAlignment = StringAlignment.Center;
                    g.DrawString(rssiStr, fMicro, bStat, new RectangleF(w - 200f, 0f, 190f, hdrH), sfR);
                }

                // Geometry
                int leftMargin = 42;
                int rightMargin = 46; // Room for FEC label + dBm colorbar
                int specTop = hdrH + 8;
                int specH = Math.Max(46, Math.Min(68, (h - hdrH - 36) / 4));
                int plotW = Math.Max(80, w - leftMargin - rightMargin);
                int wfTop = specTop + specH + 6;
                int freqFooterH = 20;
                int wfH = Math.Max(60, h - wfTop - freqFooterH);

                // 2) Live Power Spectrum Slice
                Rectangle specRect = new Rectangle(leftMargin, specTop, plotW, specH);
                using (Pen pHair = new Pen(ColHair, 1f))
                using (Pen pLine = new Pen(ColLine, 1f))
                using (Pen pFloor = new Pen(Color.FromArgb(110, 234, 179, 8), 1f))
                {
                    pFloor.DashStyle = DashStyle.Dash;
                    g.DrawLine(pHair, specRect.Left, specRect.Top + specRect.Height * 0.25f, specRect.Right, specRect.Top + specRect.Height * 0.25f);
                    g.DrawLine(pHair, specRect.Left, specRect.Top + specRect.Height * 0.55f, specRect.Right, specRect.Top + specRect.Height * 0.55f);

                    float floorNorm = (float)((LrFloorDbm - MinDbm) / (MaxDbm - MinDbm));
                    float floorY = specRect.Bottom - floorNorm * specRect.Height;
                    g.DrawLine(pFloor, specRect.Left, floorY, specRect.Right, floorY);

                    StringFormat sfR = new StringFormat();
                    sfR.Alignment = StringAlignment.Far;
                    g.DrawString("-30", fMicro, bD, new RectangleF(2, specRect.Top - 2, leftMargin - 6, 12), sfR);
                    g.DrawString("-65", fMicro, bD, new RectangleF(2, specRect.Top + specRect.Height * 0.45f - 4, leftMargin - 6, 12), sfR);
                    g.DrawString("-101", fMicro, bWarn, new RectangleF(2, floorY - 6, leftMargin - 6, 12), sfR);

                    PointF[] pts = new PointF[WfCols];
                    PointF[] fillPts = new PointF[WfCols + 2];
                    for (int i = 0; i < WfCols; i++)
                    {
                        float x = specRect.Left + (i / (float)(WfCols - 1)) * specRect.Width;
                        float y = specRect.Bottom - Math.Max(0.02f, Math.Min(0.96f, _spectrumBins[i])) * specRect.Height;
                        pts[i] = new PointF(x, y);
                        fillPts[i] = pts[i];
                    }
                    fillPts[WfCols] = new PointF(specRect.Right, specRect.Bottom);
                    fillPts[WfCols + 1] = new PointF(specRect.Left, specRect.Bottom);

                    GraphicsState st = g.Save();
                    g.SetClip(specRect);
                    using (SolidBrush bFill = new SolidBrush(Color.FromArgb(38, 96, 165, 250)))
                        g.FillPolygon(bFill, fillPts);
                    using (Pen pSpec = new Pen(ColWhite, 1.45f))
                        g.DrawLines(pSpec, pts);
                    g.Restore(st);

                    g.DrawRectangle(pLine, specRect);

                    // 3) Scrolling Colored Spectrogram Waterfall
                    Rectangle wfRect = new Rectangle(leftMargin, wfTop, plotW, wfH);
                    g.InterpolationMode = InterpolationMode.NearestNeighbor;
                    g.PixelOffsetMode = PixelOffsetMode.Half;
                    g.DrawImage(_wfBitmap, wfRect);
                    g.InterpolationMode = InterpolationMode.HighQualityBicubic;
                    g.PixelOffsetMode = PixelOffsetMode.Default;
                    g.DrawRectangle(pLine, wfRect);

                    // Time axis labels (0s .. -30s)
                    string[] tLbls = new string[] { "0s", "-10s", "-20s", "-30s" };
                    for (int t = 0; t < 4; t++)
                    {
                        float ty = wfRect.Top + (wfRect.Height * t / 3f) - 5f;
                        if (t == 0) ty = wfRect.Top;
                        if (t == 3) ty = wfRect.Bottom - 11f;
                        g.DrawString(tLbls[t], fMicro, bM, new RectangleF(2, ty, leftMargin - 6, 12), sfR);
                    }

                    // Amber FEC recovery ticks scrolling alongside healed fade bands
                    using (Pen pFec = new Pen(ColWarn, 1.5f))
                    {
                        int lastDrawnY = -20;
                        for (int r = 0; r < WfRows; r++)
                        {
                            if (!_fecRowMarkers[r]) continue;
                            float fy = wfRect.Top + ((r + 0.5f) / WfRows) * wfRect.Height;
                            if (Math.Abs(fy - lastDrawnY) < 13) continue;
                            lastDrawnY = (int)fy;
                            g.DrawLine(pFec, wfRect.Right - 7, fy, wfRect.Right + 4, fy);
                            g.DrawString("FEC", fMicro, bWarn, wfRect.Right + 5, fy - 6);
                        }
                    }

                    // Colored dBm Colorbar on far right
                    int cbX = w - 16;
                    int cbW = 8;
                    for (int cy = 0; cy < wfH; cy++)
                    {
                        int lutIdx = (int)(255.0 * (1.0 - (cy / (double)Math.Max(1, wfH - 1))));
                        if (lutIdx < 0) lutIdx = 0;
                        if (lutIdx > 255) lutIdx = 255;
                        using (Pen cp = new Pen(Color.FromArgb(ColorLut[lutIdx]), 1f))
                            g.DrawLine(cp, cbX, wfTop + cy, cbX + cbW - 1, wfTop + cy);
                    }
                    g.DrawRectangle(pLine, cbX, wfTop, cbW, wfH);

                    // 4) Frequency Axis Scale Footer
                    float fqY = wfRect.Bottom + 4f;
                    g.DrawString("2402", fMicro, bM, wfRect.Left, fqY);
                    g.DrawString("2407", fMicro, bM, wfRect.Left + wfRect.Width * 0.23f, fqY);

                    string ctr = "2412 MHz CH1";
                    SizeF csz = g.MeasureString(ctr, fMicro);
                    g.DrawString(ctr, fMicro, bW, wfRect.Left + wfRect.Width * 0.5f - csz.Width * 0.5f, fqY);

                    g.DrawString("2417", fMicro, bM, wfRect.Left + wfRect.Width * 0.72f, fqY);
                    g.DrawString("2422", fMicro, bM, new RectangleF(wfRect.Right - 36, fqY, 36, 12), sfR);
                }
            }
        }

        private static int[] BuildColorLut()
        {
            // Authentic SDR / Keysight / SatNOGS thermal-spectral ramp:
            // Black -> Deep Navy -> Cobalt -> Teal -> Warm Gold -> White-Hot Peak
            double[][] stops = new double[][]
            {
                new double[] { 0.00,   6,   8,  14 },
                new double[] { 0.20,  10,  24,  68 },
                new double[] { 0.42,  16,  84, 148 },
                new double[] { 0.64,  28, 168, 162 },
                new double[] { 0.82, 238, 182,  36 },
                new double[] { 0.94, 252, 238, 168 },
                new double[] { 1.00, 255, 255, 255 }
            };

            int[] lut = new int[256];
            for (int i = 0; i < 256; i++)
            {
                double t = i / 255.0;
                int r = 255, gr = 255, b = 255;
                for (int s = 0; s < stops.Length - 1; s++)
                {
                    if (t >= stops[s][0] && t <= stops[s + 1][0])
                    {
                        double f = (t - stops[s][0]) / (stops[s + 1][0] - stops[s][0]);
                        r = (int)(stops[s][1] + (stops[s + 1][1] - stops[s][1]) * f);
                        gr = (int)(stops[s][2] + (stops[s + 1][2] - stops[s][2]) * f);
                        b = (int)(stops[s][3] + (stops[s + 1][3] - stops[s][3]) * f);
                        break;
                    }
                }
                lut[i] = unchecked((int)0xFF000000) | (r << 16) | (gr << 8) | b;
            }
            return lut;
        }

        protected override void Dispose(bool disposing)
        {
            if (disposing && _wfBitmap != null)
            {
                _wfBitmap.Dispose();
            }
            base.Dispose(disposing);
        }
    }
}
