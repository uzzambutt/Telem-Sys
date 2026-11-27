using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Windows.Forms;

namespace UavGroundStation
{
    public sealed class ChartSeries
    {
        public string Name { get; private set; }
        public string Unit { get; private set; }
        public Color LineColor { get; private set; }
        public List<double> Values { get; private set; }

        public ChartSeries(string name, string unit, Color color)
        {
            Name = name;
            Unit = unit;
            LineColor = color;
            Values = new List<double>();
        }
    }

    public sealed class TelemetryChart : Control
    {
        private readonly List<ChartSeries> _series = new List<ChartSeries>();
        private readonly int _maxPoints;
        private string _title;
        private double _minSpan;

        public TelemetryChart(string title, int maxPoints, double minSpan)
        {
            _title = title;
            _maxPoints = Math.Max(30, maxPoints);
            _minSpan = Math.Max(0.1, minSpan);

            SetStyle(ControlStyles.AllPaintingInWmPaint |
                     ControlStyles.UserPaint |
                     ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.ResizeRedraw, true);
            BackColor = Color.FromArgb(22, 27, 34);
            MinimumSize = new Size(180, 95);
        }

        public void AddSeries(string name, string unit, Color color)
        {
            _series.Add(new ChartSeries(name, unit, color));
        }

        public void AppendValues(params double[] values)
        {
            int count = Math.Min(values.Length, _series.Count);
            for (int i = 0; i < count; i++)
            {
                List<double> list = _series[i].Values;
                list.Add(values[i]);
                if (list.Count > _maxPoints)
                {
                    list.RemoveAt(0);
                }
            }
            Invalidate();
        }

        public void Clear()
        {
            for (int i = 0; i < _series.Count; i++)
            {
                _series[i].Values.Clear();
            }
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
            if (w < 60 || h < 50) return;

            using (SolidBrush bg = new SolidBrush(Color.FromArgb(22, 27, 34)))
            {
                g.FillRectangle(bg, 0, 0, w, h);
            }

            // Two-row compact header so title & multi-series live legend NEVER overlap at any DPI
            using (Font titleFont = new Font("Segoe UI", 7.4f, FontStyle.Bold))
            using (SolidBrush titleBrush = new SolidBrush(Color.FromArgb(203, 213, 225)))
            {
                g.DrawString(_title, titleFont, titleBrush, 8, 3);
            }

            CultureInfo inv = CultureInfo.InvariantCulture;
            using (Font legendFont = new Font("Consolas", 7.0f, FontStyle.Bold))
            {
                float rightX = w - 6;
                for (int i = _series.Count - 1; i >= 0; i--)
                {
                    ChartSeries s = _series[i];
                    string valStr = s.Values.Count > 0
                        ? string.Format(inv, "{0}:{1:0.0}{2}", s.Name, s.Values[s.Values.Count - 1], s.Unit)
                        : string.Format(inv, "{0}:--", s.Name);
                    SizeF sz = g.MeasureString(valStr, legendFont);
                    rightX -= (sz.Width + 10);
                    using (SolidBrush sb = new SolidBrush(s.LineColor))
                    {
                        g.FillRectangle(sb, rightX, 24, 6, 6);
                        g.DrawString(valStr, legendFont, sb, rightX + 8, 20);
                    }
                }
            }

            RectangleF plot = new RectangleF(48, 38, w - 58, h - 46);
            if (plot.Width < 20 || plot.Height < 20) return;

            using (SolidBrush plotBg = new SolidBrush(Color.FromArgb(13, 17, 23)))
            {
                g.FillRectangle(plotBg, plot);
            }

            // Determine Y scale
            double minV = double.MaxValue;
            double maxV = double.MinValue;
            int maxLen = 0;

            for (int i = 0; i < _series.Count; i++)
            {
                List<double> vals = _series[i].Values;
                if (vals.Count > maxLen) maxLen = vals.Count;
                for (int j = 0; j < vals.Count; j++)
                {
                    double v = vals[j];
                    if (v < minV) minV = v;
                    if (v > maxV) maxV = v;
                }
            }

            if (maxLen == 0)
            {
                minV = 0;
                maxV = _minSpan;
            }
            else
            {
                double span = maxV - minV;
                if (span < _minSpan)
                {
                    double mid = (maxV + minV) / 2.0;
                    minV = mid - _minSpan / 2.0;
                    maxV = mid + _minSpan / 2.0;
                }
                else
                {
                    double pad = span * 0.12;
                    minV -= pad;
                    maxV += pad;
                }
            }

            // Horizontal & vertical grid
            int hLines = 4;
            using (Pen gridPen = new Pen(Color.FromArgb(34, 43, 56), 1f))
            using (Font axisFont = new Font("Consolas", 7.5f))
            using (SolidBrush axisBrush = new SolidBrush(Color.FromArgb(115, 132, 154)))
            {
                for (int i = 0; i <= hLines; i++)
                {
                    float frac = (float)i / hLines;
                    float y = plot.Top + frac * plot.Height;
                    g.DrawLine(gridPen, plot.Left, y, plot.Right, y);

                    double yVal = maxV - frac * (maxV - minV);
                    string lbl = Math.Abs(yVal) >= 100
                        ? yVal.ToString("0", inv)
                        : yVal.ToString("0.0", inv);
                    SizeF sz = g.MeasureString(lbl, axisFont);
                    g.DrawString(lbl, axisFont, axisBrush, plot.Left - sz.Width - 3, y - sz.Height / 2f);
                }

                for (int i = 1; i < 6; i++)
                {
                    float x = plot.Left + (plot.Width * i) / 6f;
                    g.DrawLine(gridPen, x, plot.Top, x, plot.Bottom);
                }
            }

            // Zero reference line if 0 is inside range
            if (minV < 0 && maxV > 0)
            {
                float zeroY = plot.Bottom - (float)((0.0 - minV) / (maxV - minV) * plot.Height);
                using (Pen zeroPen = new Pen(Color.FromArgb(80, 148, 163, 184), 1f))
                {
                    zeroPen.DashStyle = DashStyle.Dash;
                    g.DrawLine(zeroPen, plot.Left, zeroY, plot.Right, zeroY);
                }
            }

            // Draw series traces
            if (maxLen >= 2)
            {
                GraphicsState st = g.Save();
                g.SetClip(plot);

                double range = Math.Max(1e-6, maxV - minV);
                float dx = plot.Width / (float)(_maxPoints - 1);

                for (int sIdx = 0; sIdx < _series.Count; sIdx++)
                {
                    ChartSeries s = _series[sIdx];
                    int n = s.Values.Count;
                    if (n < 2) continue;

                    PointF[] pts = new PointF[n];
                    float startX = plot.Right - (n - 1) * dx;
                    for (int i = 0; i < n; i++)
                    {
                        float x = startX + i * dx;
                        float norm = (float)((s.Values[i] - minV) / range);
                        float y = plot.Bottom - norm * plot.Height;
                        pts[i] = new PointF(x, y);
                    }

                    // Subtle translucent fill under single-series charts
                    if (_series.Count == 1)
                    {
                        PointF[] poly = new PointF[n + 2];
                        Array.Copy(pts, poly, n);
                        poly[n] = new PointF(pts[n - 1].X, plot.Bottom);
                        poly[n + 1] = new PointF(pts[0].X, plot.Bottom);
                        using (SolidBrush fill = new SolidBrush(Color.FromArgb(35, s.LineColor)))
                        {
                            g.FillPolygon(fill, poly);
                        }
                    }

                    using (Pen tracePen = new Pen(s.LineColor, 1.9f))
                    {
                        tracePen.LineJoin = LineJoin.Round;
                        g.DrawLines(tracePen, pts);
                    }

                    // Glowing live tip dot
                    PointF last = pts[n - 1];
                    using (SolidBrush dotBrush = new SolidBrush(s.LineColor))
                    {
                        g.FillEllipse(dotBrush, last.X - 3f, last.Y - 3f, 6f, 6f);
                    }
                }

                g.Restore(st);
            }
            else
            {
                using (Font waitFont = new Font("Segoe UI", 8.5f, FontStyle.Italic))
                using (SolidBrush waitBrush = new SolidBrush(Color.FromArgb(95, 110, 130)))
                {
                    StringFormat sf = new StringFormat();
                    sf.Alignment = StringAlignment.Center;
                    sf.LineAlignment = StringAlignment.Center;
                    g.DrawString("Waiting for telemetry stream...", waitFont, waitBrush, plot, sf);
                }
            }

            // Plot & card borders
            using (Pen plotBorder = new Pen(Color.FromArgb(43, 53, 68), 1f))
            {
                g.DrawRectangle(plotBorder, plot.Left, plot.Top, plot.Width, plot.Height);
                g.DrawRectangle(plotBorder, 0, 0, w - 1, h - 1);
            }
        }
    }
}
