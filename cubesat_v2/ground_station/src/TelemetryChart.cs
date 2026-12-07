using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Windows.Forms;

namespace CubeSatGroundStation
{
    public sealed class ChartSeries
    {
        public string Name { get; private set; }
        public Color Color { get; private set; }
        public List<double> Values { get; private set; }

        public ChartSeries(string name, Color color)
        {
            Name = name;
            Color = color;
            Values = new List<double>(200);
        }
    }

    // Austere B&W hairline scientific plot with distinct instrument pen colors + optional amber FEC markers.
    public sealed class TelemetryChart : Control
    {
        private static readonly Color ColBg = Color.FromArgb(7, 7, 9);
        private static readonly Color ColHdr = Color.FromArgb(19, 19, 22);
        private static readonly Color ColLine = Color.FromArgb(44, 44, 48);
        private static readonly Color ColHair = Color.FromArgb(26, 26, 30);
        private static readonly Color ColWhite = Color.FromArgb(240, 240, 242);
        private static readonly Color ColDim = Color.FromArgb(90, 92, 100);
        private static readonly Color ColWarn = Color.FromArgb(234, 179, 8);

        private readonly List<ChartSeries> _series = new List<ChartSeries>();
        private readonly List<bool> _fecEvents = new List<bool>(200);
        private int _maxPoints = 180; // 12 s @ 15 Hz

        public string ChartTitle { get; set; }
        public double MinSpan { get; set; }
        public bool ShowFecMarkers { get; set; }

        public TelemetryChart()
        {
            SetStyle(
                ControlStyles.AllPaintingInWmPaint |
                ControlStyles.OptimizedDoubleBuffer |
                ControlStyles.UserPaint |
                ControlStyles.ResizeRedraw,
                true);
            DoubleBuffered = true;
            BackColor = ColBg;
            ForeColor = ColWhite;
            MinimumSize = new Size(200, 100);
            ChartTitle = "TELEMETRY";
            MinSpan = 1.0;
            ShowFecMarkers = false;
        }

        public void AddSeries(string name, Color color)
        {
            _series.Add(new ChartSeries(name, color));
        }

        public void PushValues(bool fecEvent, params double[] vals)
        {
            int count = Math.Min(vals.Length, _series.Count);
            for (int i = 0; i < count; i++)
            {
                List<double> list = _series[i].Values;
                list.Add(vals[i]);
                if (list.Count > _maxPoints) list.RemoveAt(0);
            }
            _fecEvents.Add(fecEvent);
            if (_fecEvents.Count > _maxPoints) _fecEvents.RemoveAt(0);
            Invalidate();
        }

        public void PushValues(params double[] vals)
        {
            PushValues(false, vals);
        }

        public void ClearData()
        {
            for (int i = 0; i < _series.Count; i++)
                _series[i].Values.Clear();
            _fecEvents.Clear();
            Invalidate();
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;

            int w = ClientSize.Width;
            int h = ClientSize.Height;
            if (w < 80 || h < 60) return;

            g.Clear(ColBg);

            // 1) Austere B&W Header Strip (22px)
            int hdrH = 22;
            using (SolidBrush hb = new SolidBrush(ColHdr))
                g.FillRectangle(hb, 0, 0, w, hdrH);
            using (Pen hp = new Pen(ColLine, 1f))
                g.DrawLine(hp, 0, hdrH, w, hdrH);

            using (Font fSec = new Font("Consolas", 8.2f, FontStyle.Bold))
            using (Font fMicro = new Font("Consolas", 7.4f, FontStyle.Regular))
            using (SolidBrush bW = new SolidBrush(ColWhite))
            using (SolidBrush bD = new SolidBrush(ColDim))
            {
                g.DrawString(ChartTitle, fSec, bW, 10f, 4f);

                // Right-aligned live colored series readouts in header strip (zero overlap with title)
                float rx = w - 8f;
                for (int i = _series.Count - 1; i >= 0; i--)
                {
                    ChartSeries s = _series[i];
                    string sTxt = s.Values.Count > 0
                        ? string.Format(CultureInfo.InvariantCulture, "{0} {1:F1}", s.Name, s.Values[s.Values.Count - 1])
                        : s.Name + " --";
                    SizeF sz = g.MeasureString(sTxt, fMicro);
                    rx -= sz.Width;
                    if (rx < 210f) break;
                    using (SolidBrush sb = new SolidBrush(s.Color))
                        g.DrawString(sTxt, fMicro, sb, rx, 4.5f);
                    rx -= 10f;
                }

                // 2) Plot Area (clean 1px hairline box)
                RectangleF plot = new RectangleF(42f, hdrH + 8f, Math.Max(20f, w - 54f), Math.Max(20f, h - hdrH - 16f));

                // Auto-range across series
                double minVal = double.MaxValue;
                double maxVal = double.MinValue;
                int maxLen = 0;

                for (int i = 0; i < _series.Count; i++)
                {
                    List<double> v = _series[i].Values;
                    if (v.Count > maxLen) maxLen = v.Count;
                    for (int j = 0; j < v.Count; j++)
                    {
                        double d = v[j];
                        if (double.IsNaN(d) || double.IsInfinity(d)) continue;
                        if (d < minVal) minVal = d;
                        if (d > maxVal) maxVal = d;
                    }
                }

                if (maxLen == 0 || minVal > maxVal)
                {
                    minVal = -MinSpan * 0.5;
                    maxVal = MinSpan * 0.5;
                }
                else
                {
                    double span = maxVal - minVal;
                    if (span < MinSpan)
                    {
                        double mid = (maxVal + minVal) * 0.5;
                        minVal = mid - MinSpan * 0.5;
                        maxVal = mid + MinSpan * 0.5;
                    }
                    else
                    {
                        double pad = span * 0.14;
                        minVal -= pad;
                        maxVal += pad;
                    }
                }

                // Hairline grid + Y-axis labels
                using (Pen pHair = new Pen(ColHair, 1f))
                using (Pen pBox = new Pen(ColLine, 1f))
                {
                    const int rows = 2;
                    for (int r = 0; r <= rows; r++)
                    {
                        float frac = (float)r / rows;
                        float y = plot.Top + frac * plot.Height;
                        g.DrawLine(pHair, plot.Left, y, plot.Right, y);

                        double tickVal = maxVal - frac * (maxVal - minVal);
                        string lbl = FormatAxis(tickVal);
                        SizeF sz = g.MeasureString(lbl, fMicro);
                        float ly = (r == 0) ? (plot.Top - 1f)
                                 : (r == rows ? (plot.Bottom - sz.Height + 1f) : (y - sz.Height * 0.5f));
                        g.DrawString(lbl, fMicro, bD, plot.Left - sz.Width - 3f, ly);
                    }
                    for (int c = 1; c <= 4; c++)
                    {
                        float gx = plot.Left + plot.Width * c / 5f;
                        g.DrawLine(pHair, gx, plot.Top, gx, plot.Bottom);
                    }

                    // Plot traces & optional FEC dashed vertical lines
                    if (maxLen >= 2)
                    {
                        GraphicsState st = g.Save();
                        g.SetClip(plot);

                        float stepX = plot.Width / Math.Max(1, _maxPoints - 1);
                        double range = Math.Max(1e-6, maxVal - minVal);

                        if (ShowFecMarkers && _fecEvents.Count >= 2)
                        {
                            float startFecX = plot.Right - (_fecEvents.Count - 1) * stepX;
                            using (Pen pFec = new Pen(ColWarn, 1.0f))
                            using (SolidBrush bFec = new SolidBrush(ColWarn))
                            {
                                pFec.DashStyle = DashStyle.Dash;
                                float lastLblRight = -1000f;
                                for (int j = 0; j < _fecEvents.Count; j++)
                                {
                                    if (!_fecEvents[j]) continue;
                                    float fx = startFecX + j * stepX;
                                    g.DrawLine(pFec, fx, plot.Top, fx, plot.Bottom);
                                    float lblX = (fx + 24f <= plot.Right) ? (fx + 2f) : (fx - 22f);
                                    if (lblX >= plot.Left + 2f && lblX > lastLblRight + 3f)
                                    {
                                        g.DrawString("FEC", fMicro, bFec, lblX, plot.Top + 1f);
                                        lastLblRight = lblX + 24f;
                                    }
                                }
                            }
                        }

                        for (int i = 0; i < _series.Count; i++)
                        {
                            ChartSeries s = _series[i];
                            int n = s.Values.Count;
                            if (n < 2) continue;

                            PointF[] pts = new PointF[n];
                            float startX = plot.Right - (n - 1) * stepX;

                            for (int j = 0; j < n; j++)
                            {
                                float x = startX + j * stepX;
                                float norm = (float)((s.Values[j] - minVal) / range);
                                float y = plot.Bottom - norm * plot.Height;
                                pts[j] = new PointF(x, y);
                            }

                            using (Pen linePen = new Pen(s.Color, i == 0 ? 1.55f : 1.25f))
                            {
                                linePen.LineJoin = LineJoin.Round;
                                g.DrawLines(linePen, pts);
                            }
                        }

                        g.Restore(st);
                    }

                    g.DrawRectangle(pBox, plot.X, plot.Y, plot.Width, plot.Height);
                }
            }
        }

        private static string FormatAxis(double v)
        {
            double abs = Math.Abs(v);
            if (abs >= 100.0) return v.ToString("F0", CultureInfo.InvariantCulture);
            if (abs >= 10.0) return v.ToString("F1", CultureInfo.InvariantCulture);
            return v.ToString("F2", CultureInfo.InvariantCulture);
        }
    }
}
