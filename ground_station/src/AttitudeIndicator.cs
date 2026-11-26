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
        private double _yawDeg;
        private double _totalG = 1.0;
        private bool _imuHealthy = true;

        public AttitudeIndicator()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint |
                     ControlStyles.UserPaint |
                     ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.ResizeRedraw, true);
            BackColor = Color.FromArgb(18, 24, 34);
            MinimumSize = new Size(180, 180);
        }

        public void UpdateAttitude(double rollDeg, double pitchDeg, double yawDeg, double totalG, bool imuHealthy)
        {
            _rollDeg = rollDeg;
            _pitchDeg = pitchDeg;
            _yawDeg = yawDeg;
            _totalG = totalG;
            _imuHealthy = imuHealthy;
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
            if (w < 40 || h < 40) return;

            // Card background
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(22, 27, 34)))
            {
                g.FillRectangle(bg, 0, 0, w, h);
            }

            int pad = 8;
            int headerH = 22;
            int availW = w - pad * 2;
            int availH = h - headerH - pad * 2;
            int dialSize = Math.Max(80, Math.Min(availW, availH));
            float cx = w / 2.0f;
            float cy = headerH + pad + availH / 2.0f;
            float r = dialSize / 2.0f - 4.0f;

            // Title header
            using (Font titleFont = new Font("Segoe UI", 8.5f, FontStyle.Bold))
            using (SolidBrush titleBrush = new SolidBrush(Color.FromArgb(148, 163, 184)))
            {
                g.DrawString("ARTIFICIAL HORIZON (MPU6050)", titleFont, titleBrush, 10, 6);
            }

            // Clip to circular dial
            GraphicsState savedState = g.Save();
            using (GraphicsPath clipPath = new GraphicsPath())
            {
                clipPath.AddEllipse(cx - r, cy - r, r * 2, r * 2);
                g.SetClip(clipPath);

                // Transform for roll & pitch
                g.TranslateTransform(cx, cy);
                float clampedRoll = (float)Math.Max(-180.0, Math.Min(180.0, _rollDeg));
                float clampedPitch = (float)Math.Max(-60.0, Math.Min(60.0, _pitchDeg));
                float pixelsPerDeg = r / 42.0f;
                float pitchShift = clampedPitch * pixelsPerDeg;

                g.RotateTransform(-clampedRoll);

                float big = r * 3.0f;
                // Sky gradient
                using (LinearGradientBrush skyBrush = new LinearGradientBrush(
                    new PointF(0, -big), new PointF(0, pitchShift + 1),
                    Color.FromArgb(14, 78, 146), Color.FromArgb(46, 138, 214)))
                {
                    g.FillRectangle(skyBrush, -big, -big, big * 2, big + pitchShift);
                }

                // Ground gradient
                using (LinearGradientBrush gndBrush = new LinearGradientBrush(
                    new PointF(0, pitchShift - 1), new PointF(0, big),
                    Color.FromArgb(132, 84, 42), Color.FromArgb(72, 44, 20)))
                {
                    g.FillRectangle(gndBrush, -big, pitchShift, big * 2, big);
                }

                // Horizon line
                using (Pen horizonPen = new Pen(Color.White, 2.0f))
                {
                    g.DrawLine(horizonPen, -big, pitchShift, big, pitchShift);
                }

                // Pitch ladder (-30 to +30 deg)
                using (Pen ladderPen = new Pen(Color.FromArgb(220, 255, 255, 255), 1.4f))
                using (Font ladderFont = new Font("Consolas", 7.5f, FontStyle.Bold))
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
                        g.DrawString(lbl, ladderFont, txtBrush, -halfLen - 18, y - 6);
                    }
                }

                g.Restore(savedState);
            }

            // Fixed Bank Angle Scale at top of dial
            using (Pen scalePen = new Pen(Color.FromArgb(190, 226, 232, 240), 1.4f))
            {
                int[] bankTicks = new int[] { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 };
                for (int i = 0; i < bankTicks.Length; i++)
                {
                    double rad = (bankTicks[i] - 90.0) * Math.PI / 180.0;
                    float outer = r - 2;
                    float inner = (bankTicks[i] % 30 == 0) ? r - 11 : r - 7;
                    float x1 = cx + (float)(Math.Cos(rad) * outer);
                    float y1 = cy + (float)(Math.Sin(rad) * outer);
                    float x2 = cx + (float)(Math.Cos(rad) * inner);
                    float y2 = cy + (float)(Math.Sin(rad) * inner);
                    g.DrawLine(scalePen, x1, y1, x2, y2);
                }
            }

            // Moving roll pointer triangle
            {
                double rad = (Math.Max(-60.0, Math.Min(60.0, _rollDeg)) - 90.0) * Math.PI / 180.0;
                float px = cx + (float)(Math.Cos(rad) * (r - 12));
                float py = cy + (float)(Math.Sin(rad) * (r - 12));
                using (SolidBrush ptrBrush = new SolidBrush(Color.FromArgb(251, 191, 36)))
                {
                    g.FillEllipse(ptrBrush, px - 3.5f, py - 3.5f, 7f, 7f);
                }
            }

            // Fixed Aircraft Center Reticle (bright amber-gold wings)
            using (Pen wingPen = new Pen(Color.FromArgb(251, 191, 36), 3.0f))
            {
                wingPen.StartCap = LineCap.Round;
                wingPen.EndCap = LineCap.Round;
                float wingOut = r * 0.42f;
                float wingIn = r * 0.14f;
                g.DrawLine(wingPen, cx - wingOut, cy, cx - wingIn, cy);
                g.DrawLine(wingPen, cx - wingIn, cy, cx - wingIn, cy + 6);
                g.DrawLine(wingPen, cx + wingOut, cy, cx + wingIn, cy);
                g.DrawLine(wingPen, cx + wingIn, cy, cx + wingIn, cy + 6);
            }
            using (SolidBrush centerDot = new SolidBrush(Color.FromArgb(251, 191, 36)))
            {
                g.FillEllipse(centerDot, cx - 3.5f, cy - 3.5f, 7f, 7f);
            }

            // Outer Bezel Ring
            using (Pen bezelPen = new Pen(_imuHealthy ? Color.FromArgb(56, 189, 248) : Color.FromArgb(239, 68, 68), 2.2f))
            {
                g.DrawEllipse(bezelPen, cx - r, cy - r, r * 2, r * 2);
            }

            // Corner Readout Pills (Roll, Pitch, Yaw, Total G)
            CultureInfo inv = CultureInfo.InvariantCulture;
            DrawBadge(g, 8, h - 42, string.Format(inv, "R {0:+0.0;-0.0;0.0}\u00B0", _rollDeg), Color.FromArgb(52, 211, 153));
            DrawBadge(g, 8, h - 22, string.Format(inv, "P {0:+0.0;-0.0;0.0}\u00B0", _pitchDeg), Color.FromArgb(251, 191, 36));
            DrawBadge(g, w - 82, h - 42, string.Format(inv, "Y {0:+0.0;-0.0;0.0}\u00B0", _yawDeg), Color.FromArgb(148, 163, 184));

            Color gColor = _totalG > 3.0 ? Color.FromArgb(239, 68, 68)
                         : (_totalG > 1.8 ? Color.FromArgb(251, 191, 36) : Color.FromArgb(56, 189, 248));
            DrawBadge(g, w - 82, h - 22, string.Format(inv, "{0:0.00} G", _totalG), gColor);

            if (!_imuHealthy)
            {
                using (Font warnFont = new Font("Segoe UI", 9f, FontStyle.Bold))
                using (SolidBrush warnBg = new SolidBrush(Color.FromArgb(200, 185, 28, 28)))
                using (SolidBrush white = new SolidBrush(Color.White))
                {
                    RectangleF box = new RectangleF(cx - 54, cy - 12, 108, 24);
                    g.FillRectangle(warnBg, box);
                    StringFormat sf = new StringFormat();
                    sf.Alignment = StringAlignment.Center;
                    sf.LineAlignment = StringAlignment.Center;
                    g.DrawString("IMU FAULT", warnFont, white, box, sf);
                }
            }

            // Outer border
            using (Pen borderPen = new Pen(Color.FromArgb(43, 53, 68), 1f))
            {
                g.DrawRectangle(borderPen, 0, 0, w - 1, h - 1);
            }
        }

        private static void DrawBadge(Graphics g, float x, float y, string text, Color accent)
        {
            using (Font f = new Font("Consolas", 8.2f, FontStyle.Bold))
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(180, 13, 17, 23)))
            using (SolidBrush fg = new SolidBrush(accent))
            {
                RectangleF rect = new RectangleF(x, y, 74, 17);
                g.FillRectangle(bg, rect);
                g.DrawString(text, f, fg, x + 3, y + 2);
            }
        }
    }
}
