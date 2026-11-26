using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Windows.Forms;

namespace UavGroundStation
{
    public sealed class AttitudeIndicator : Control
    {
        private double _rollDeg;
        private double _pitchDeg;
        private double _headingDeg;
        private double _totalG = 1.0;
        private bool _imuHealthy = true;
        private bool _magHealthy = true;

        public AttitudeIndicator()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint |
                     ControlStyles.UserPaint |
                     ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.ResizeRedraw, true);
            BackColor = Color.FromArgb(18, 24, 34);
            MinimumSize = new Size(180, 190);
        }

        public void UpdateAttitude(double rollDeg, double pitchDeg, double headingDeg, double totalG, bool imuHealthy, bool magHealthy)
        {
            _rollDeg = rollDeg;
            _pitchDeg = pitchDeg;
            _headingDeg = ((headingDeg % 360.0) + 360.0) % 360.0;
            _totalG = totalG;
            _imuHealthy = imuHealthy;
            _magHealthy = magHealthy;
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
            if (w < 60 || h < 60) return;

            using (SolidBrush bg = new SolidBrush(Color.FromArgb(22, 27, 34)))
            {
                g.FillRectangle(bg, 0, 0, w, h);
            }

            // --- TOP COMPASS HEADING TAPE (GY-271) ---
            RectangleF tapeRect = new RectangleF(6, 5, w - 12, 28);
            DrawCompassTape(g, tapeRect);

            // --- ARTIFICIAL HORIZON DIAL (MPU6050) ---
            int topY = 38;
            int pad = 6;
            int availW = w - pad * 2;
            int availH = h - topY - pad;
            int dialSize = Math.Max(70, Math.Min(availW, availH));
            float cx = w / 2.0f;
            float cy = topY + availH / 2.0f;
            float r = dialSize / 2.0f - 3.0f;

            GraphicsState savedState = g.Save();
            using (GraphicsPath clipPath = new GraphicsPath())
            {
                clipPath.AddEllipse(cx - r, cy - r, r * 2, r * 2);
                g.SetClip(clipPath);

                g.TranslateTransform(cx, cy);
                float clampedRoll = (float)Math.Max(-180.0, Math.Min(180.0, _rollDeg));
                float clampedPitch = (float)Math.Max(-60.0, Math.Min(60.0, _pitchDeg));
                float pixelsPerDeg = r / 42.0f;
                float pitchShift = clampedPitch * pixelsPerDeg;

                g.RotateTransform(-clampedRoll);

                float big = r * 3.0f;
                using (LinearGradientBrush skyBrush = new LinearGradientBrush(
                    new PointF(0, -big), new PointF(0, pitchShift + 1),
                    Color.FromArgb(14, 78, 146), Color.FromArgb(46, 138, 214)))
                {
                    g.FillRectangle(skyBrush, -big, -big, big * 2, big + pitchShift);
                }

                using (LinearGradientBrush gndBrush = new LinearGradientBrush(
                    new PointF(0, pitchShift - 1), new PointF(0, big),
                    Color.FromArgb(132, 84, 42), Color.FromArgb(72, 44, 20)))
                {
                    g.FillRectangle(gndBrush, -big, pitchShift, big * 2, big);
                }

                using (Pen horizonPen = new Pen(Color.White, 2.0f))
                {
                    g.DrawLine(horizonPen, -big, pitchShift, big, pitchShift);
                }

                using (Pen ladderPen = new Pen(Color.FromArgb(220, 255, 255, 255), 1.3f))
                using (Font ladderFont = new Font("Consolas", 7.2f, FontStyle.Bold))
                using (SolidBrush txtBrush = new SolidBrush(Color.White))
                {
                    for (int deg = -30; deg <= 30; deg += 10)
                    {
                        if (deg == 0) continue;
                        float y = pitchShift - deg * pixelsPerDeg;
                        float halfLen = (deg % 20 == 0) ? r * 0.30f : r * 0.18f;
                        g.DrawLine(ladderPen, -halfLen, y, halfLen, y);
                        string lbl = Math.Abs(deg).ToString(CultureInfo.InvariantCulture);
                        g.DrawString(lbl, ladderFont, txtBrush, halfLen + 3, y - 6);
                        g.DrawString(lbl, ladderFont, txtBrush, -halfLen - 17, y - 6);
                    }
                }

                g.Restore(savedState);
            }

            // Bank Angle Scale
            using (Pen scalePen = new Pen(Color.FromArgb(190, 226, 232, 240), 1.3f))
            {
                int[] bankTicks = new int[] { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 };
                for (int i = 0; i < bankTicks.Length; i++)
                {
                    double rad = (bankTicks[i] - 90.0) * Math.PI / 180.0;
                    float outer = r - 2;
                    float inner = (bankTicks[i] % 30 == 0) ? r - 10 : r - 6;
                    g.DrawLine(scalePen,
                        cx + (float)(Math.Cos(rad) * outer), cy + (float)(Math.Sin(rad) * outer),
                        cx + (float)(Math.Cos(rad) * inner), cy + (float)(Math.Sin(rad) * inner));
                }
            }

            // Roll Pointer Dot
            {
                double rad = (Math.Max(-60.0, Math.Min(60.0, _rollDeg)) - 90.0) * Math.PI / 180.0;
                float px = cx + (float)(Math.Cos(rad) * (r - 11));
                float py = cy + (float)(Math.Sin(rad) * (r - 11));
                using (SolidBrush ptrBrush = new SolidBrush(Color.FromArgb(251, 191, 36)))
                {
                    g.FillEllipse(ptrBrush, px - 3.2f, py - 3.2f, 6.4f, 6.4f);
                }
            }

            // Fixed Aircraft Center Reticle
            using (Pen wingPen = new Pen(Color.FromArgb(251, 191, 36), 2.8f))
            {
                wingPen.StartCap = LineCap.Round;
                wingPen.EndCap = LineCap.Round;
                float wingOut = r * 0.42f;
                float wingIn = r * 0.14f;
                g.DrawLine(wingPen, cx - wingOut, cy, cx - wingIn, cy);
                g.DrawLine(wingPen, cx - wingIn, cy, cx - wingIn, cy + 5);
                g.DrawLine(wingPen, cx + wingOut, cy, cx + wingIn, cy);
                g.DrawLine(wingPen, cx + wingIn, cy, cx + wingIn, cy + 5);
            }
            using (SolidBrush centerDot = new SolidBrush(Color.FromArgb(251, 191, 36)))
            {
                g.FillEllipse(centerDot, cx - 3.2f, cy - 3.2f, 6.4f, 6.4f);
            }

            // Outer Bezel Ring
            using (Pen bezelPen = new Pen(_imuHealthy ? Color.FromArgb(56, 189, 248) : Color.FromArgb(239, 68, 68), 2.0f))
            {
                g.DrawEllipse(bezelPen, cx - r, cy - r, r * 2, r * 2);
            }

            // Corner Readout Pills
            CultureInfo inv = CultureInfo.InvariantCulture;
            DrawBadge(g, 8, h - 40, string.Format(inv, "R {0:+0.0;-0.0;0.0}\u00B0", _rollDeg), Color.FromArgb(52, 211, 153));
            DrawBadge(g, 8, h - 21, string.Format(inv, "P {0:+0.0;-0.0;0.0}\u00B0", _pitchDeg), Color.FromArgb(251, 191, 36));
            DrawBadge(g, w - 82, h - 40,
                string.Format(inv, "H {0:000}\u00B0 {1}", (int)Math.Round(_headingDeg) % 360, TelemetryPacket.DegreesToCardinal(_headingDeg)),
                _magHealthy ? Color.FromArgb(45, 212, 191) : Color.FromArgb(239, 68, 68));

            Color gColor = _totalG > 3.0 ? Color.FromArgb(239, 68, 68)
                         : (_totalG > 1.8 ? Color.FromArgb(251, 191, 36) : Color.FromArgb(56, 189, 248));
            DrawBadge(g, w - 82, h - 21, string.Format(inv, "{0:0.00} G", _totalG), gColor);

            if (!_imuHealthy)
            {
                using (Font warnFont = new Font("Segoe UI", 8.5f, FontStyle.Bold))
                using (SolidBrush warnBg = new SolidBrush(Color.FromArgb(200, 185, 28, 28)))
                using (SolidBrush white = new SolidBrush(Color.White))
                {
                    RectangleF box = new RectangleF(cx - 50, cy - 11, 100, 22);
                    g.FillRectangle(warnBg, box);
                    StringFormat sf = new StringFormat();
                    sf.Alignment = StringAlignment.Center;
                    sf.LineAlignment = StringAlignment.Center;
                    g.DrawString("IMU FAULT", warnFont, white, box, sf);
                }
            }

            using (Pen borderPen = new Pen(Color.FromArgb(43, 53, 68), 1f))
            {
                g.DrawRectangle(borderPen, 0, 0, w - 1, h - 1);
            }
        }

        private void DrawCompassTape(Graphics g, RectangleF rect)
        {
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(13, 17, 23)))
            {
                g.FillRectangle(bg, rect);
            }

            GraphicsState st = g.Save();
            g.SetClip(rect);

            float centerX = rect.Left + rect.Width / 2.0f;
            float pxPerDeg = rect.Width / 120.0f; // +/- 60 deg visible window

            int baseTick = ((int)Math.Floor(_headingDeg / 15.0)) * 15;
            using (Pen tickPen = new Pen(Color.FromArgb(100, 116, 139), 1.2f))
            using (Font cardFont = new Font("Consolas", 8.0f, FontStyle.Bold))
            using (Font degFont = new Font("Consolas", 7.2f))
            using (SolidBrush cardBrush = new SolidBrush(Color.FromArgb(45, 212, 191)))
            using (SolidBrush degBrush = new SolidBrush(Color.FromArgb(148, 163, 184)))
            {
                for (int offset = -75; offset <= 75; offset += 15)
                {
                    int deg = ((baseTick + offset) % 360 + 360) % 360;
                    double diff = deg - _headingDeg;
                    if (diff > 180.0) diff -= 360.0;
                    if (diff < -180.0) diff += 360.0;

                    float x = centerX + (float)(diff * pxPerDeg);
                    bool isCardinal = (deg % 90 == 0);
                    bool isIntercard = (deg % 45 == 0);

                    g.DrawLine(tickPen, x, rect.Bottom - (isCardinal ? 9 : 6), x, rect.Bottom);

                    string lbl;
                    if (deg == 0) lbl = "N";
                    else if (deg == 45) lbl = "NE";
                    else if (deg == 90) lbl = "E";
                    else if (deg == 135) lbl = "SE";
                    else if (deg == 180) lbl = "S";
                    else if (deg == 225) lbl = "SW";
                    else if (deg == 270) lbl = "W";
                    else if (deg == 315) lbl = "NW";
                    else lbl = deg.ToString("000", CultureInfo.InvariantCulture);

                    Font f = isIntercard ? cardFont : degFont;
                    SolidBrush b = isIntercard ? cardBrush : degBrush;
                    SizeF sz = g.MeasureString(lbl, f);
                    g.DrawString(lbl, f, b, x - sz.Width / 2f, rect.Top + 3);
                }
            }

            // Center lubber heading box
            RectangleF lubber = new RectangleF(centerX - 31, rect.Top + 2, 62, rect.Height - 4);
            using (SolidBrush lbg = new SolidBrush(Color.FromArgb(24, 34, 48)))
            using (Pen lpen = new Pen(_magHealthy ? Color.FromArgb(45, 212, 191) : Color.FromArgb(239, 68, 68), 1.4f))
            using (Font lfont = new Font("Consolas", 8.5f, FontStyle.Bold))
            using (SolidBrush ltxt = new SolidBrush(Color.White))
            {
                g.FillRectangle(lbg, lubber);
                g.DrawRectangle(lpen, lubber.X, lubber.Y, lubber.Width, lubber.Height);
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                string hdgStr = string.Format(CultureInfo.InvariantCulture, "{0:000}\u00B0 {1}",
                    (int)Math.Round(_headingDeg) % 360, TelemetryPacket.DegreesToCardinal(_headingDeg));
                g.DrawString(hdgStr, lfont, ltxt, lubber, sf);
            }

            g.Restore(st);

            using (Pen border = new Pen(Color.FromArgb(43, 53, 68), 1f))
            {
                g.DrawRectangle(border, rect.X, rect.Y, rect.Width, rect.Height);
            }
        }

        private static void DrawBadge(Graphics g, float x, float y, string text, Color accent)
        {
            using (Font f = new Font("Consolas", 8.0f, FontStyle.Bold))
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(190, 13, 17, 23)))
            using (SolidBrush fg = new SolidBrush(accent))
            {
                RectangleF rect = new RectangleF(x, y, 74, 17);
                g.FillRectangle(bg, rect);
                g.DrawString(text, f, fg, x + 3, y + 2);
            }
        }
    }
}
