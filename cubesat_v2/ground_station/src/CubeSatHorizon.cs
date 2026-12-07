using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Windows.Forms;

namespace CubeSatGroundStation
{
    // High-smoothness 60 FPS Square Primary Flight Display (PFD) for CubeSat v2.
    // Driven by 100 Hz MPU6050 attitude + 25 Hz Kalman BMP280 altimeter (no magnetometer).
    // Uses exponential angle/value interpolation so 15 Hz RF telemetry renders at silky 60 FPS.
    public sealed class CubeSatHorizon : Control
    {
        // Target values from latest RF telemetry packet
        private double _tRoll;
        private double _tPitch;
        private double _tYaw;
        private double _tAltAgl;
        private double _tVspeed;
        private double _tTotalG = 1.0;
        private double _tVibRms = 0.0;
        private bool _imuHealthy = true;
        private bool _hasReceivedTarget = false;

        // Smoothly interpolated values displayed at 60 FPS
        private double _dRoll;
        private double _dPitch;
        private double _dYaw;
        private double _dAltAgl;
        private double _dVspeed;
        private double _dTotalG = 1.0;
        private double _dVibRms = 0.0;

        public CubeSatHorizon()
        {
            SetStyle(
                ControlStyles.AllPaintingInWmPaint |
                ControlStyles.OptimizedDoubleBuffer |
                ControlStyles.UserPaint |
                ControlStyles.ResizeRedraw,
                true);
            DoubleBuffered = true;
            BackColor = Color.FromArgb(11, 15, 25);
            MinimumSize = new Size(300, 300);
        }

        public void UpdateTarget(
            double rollDeg,
            double pitchDeg,
            double yawDeg,
            double altAglM,
            double vspeedMs,
            double totalG,
            double vibRmsG,
            bool imuHealthy)
        {
            _tRoll = Clamp(rollDeg, -180.0, 180.0);
            _tPitch = Clamp(pitchDeg, -89.0, 89.0);
            _tYaw = NormalizeAngle180(yawDeg);
            _tAltAgl = altAglM;
            _tVspeed = vspeedMs;
            _tTotalG = Math.Max(0.0, totalG);
            _tVibRms = Math.Max(0.0, vibRmsG);

            bool healthChanged = (_imuHealthy != imuHealthy);
            _imuHealthy = imuHealthy;

            if (!_hasReceivedTarget)
            {
                _hasReceivedTarget = true;
                _dRoll = _tRoll;
                _dPitch = _tPitch;
                _dYaw = _tYaw;
                _dAltAgl = _tAltAgl;
                _dVspeed = _tVspeed;
                _dTotalG = _tTotalG;
                _dVibRms = _tVibRms;
                Invalidate();
            }
            else if (healthChanged)
            {
                Invalidate();
            }
        }

        public void ResetToZero()
        {
            _hasReceivedTarget = false;
            _tRoll = _dRoll = 0.0;
            _tPitch = _dPitch = 0.0;
            _tYaw = _dYaw = 0.0;
            _tAltAgl = _dAltAgl = 0.0;
            _tVspeed = _dVspeed = 0.0;
            _tTotalG = _dTotalG = 1.0;
            _tVibRms = _dVibRms = 0.0;
            _imuHealthy = true;
            Invalidate();
        }

        // Called every 16 ms (~60 FPS) by MainForm UI render loop
        public void StepInterpolation(double dtSec)
        {
            if (!_hasReceivedTarget) return;
            if (dtSec < 0.001) dtSec = 0.001;
            if (dtSec > 0.12) dtSec = 0.12;

            // Exponential smoothing tuned for 15 Hz RF -> silky 60 FPS HUD with low latency (~65ms time constant)
            double alphaAtt = 1.0 - Math.Exp(-15.0 * dtSec);
            double alphaVal = 1.0 - Math.Exp(-12.0 * dtSec);

            double dRoll = NormalizeAngle180(_tRoll - _dRoll);
            double dPitch = _tPitch - _dPitch;
            double dYaw = NormalizeAngle180(_tYaw - _dYaw);
            double dAlt = _tAltAgl - _dAltAgl;
            double dVs = _tVspeed - _dVspeed;
            double dG = _tTotalG - _dTotalG;
            double dVib = _tVibRms - _dVibRms;

            bool dirty =
                Math.Abs(dRoll) > 0.015 ||
                Math.Abs(dPitch) > 0.015 ||
                Math.Abs(dYaw) > 0.02 ||
                Math.Abs(dAlt) > 0.004 ||
                Math.Abs(dVs) > 0.005 ||
                Math.Abs(dG) > 0.003 ||
                Math.Abs(dVib) > 0.0008;

            if (!dirty) return;

            _dRoll = NormalizeAngle180(_dRoll + dRoll * alphaAtt);
            _dPitch = Clamp(_dPitch + dPitch * alphaAtt, -89.0, 89.0);
            _dYaw = NormalizeAngle180(_dYaw + dYaw * alphaAtt);
            _dAltAgl += dAlt * alphaVal;
            _dVspeed += dVs * alphaVal;
            _dTotalG += dG * alphaVal;
            _dVibRms += dVib * alphaVal;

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
            if (w < 80 || h < 80) return;

            g.Clear(BackColor);

            // Largest crisp centered square PFD display
            int pad = 6;
            int side = Math.Max(140, Math.Min(w - pad * 2, h - pad * 2));
            RectangleF sq = new RectangleF((w - side) / 2f, (h - side) / 2f, side, side);
            float scale = side / 430f;

            // Bezel background
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(14, 20, 32)))
                g.FillRectangle(bg, sq);

            float topTapeH = 36f * scale;
            float stripH = 44f * scale;
            float leftTapeW = 54f * scale;
            float rightTapeW = 62f * scale;

            // 1) Full-square horizon background clipped to inner square (above bottom HUD strip)
            RectangleF attitudeRect = new RectangleF(sq.Left + 2, sq.Top + 2, sq.Width - 4, sq.Height - stripH - 2);
            float cx = attitudeRect.Left + attitudeRect.Width / 2f;
            float cy = attitudeRect.Top + topTapeH + (attitudeRect.Height - topTapeH) / 2f;
            float pxPerDeg = attitudeRect.Height / 74f;

            GraphicsState baseState = g.Save();
            g.SetClip(attitudeRect);
            DrawHorizonAndGrid(g, attitudeRect, cx, cy, pxPerDeg, scale);
            DrawPitchLadder(g, cx, cy, pxPerDeg, scale, side);
            g.Restore(baseState);

            // 2) Bank angle arc & aircraft reticle (unrotated overlay)
            GraphicsState arcState = g.Save();
            g.SetClip(attitudeRect);
            DrawBankArc(g, cx, cy, side, scale, topTapeH);
            DrawCenterReticle(g, cx, cy, scale);
            g.Restore(arcState);

            // 3) Top Relative Gyro Yaw Tape (no magnetometer)
            RectangleF yawRect = new RectangleF(sq.Left + 2, sq.Top + 2, sq.Width - 4, topTapeH);
            DrawRelativeYawTape(g, yawRect, scale);

            // 4) Left G-Load + Vibration Tape
            RectangleF leftRect = new RectangleF(sq.Left + 4, sq.Top + topTapeH + 6, leftTapeW, attitudeRect.Height - topTapeH - 12);
            DrawGLoadAndVibTape(g, leftRect, scale);

            // 5) Right Kalman Altitude AGL + VSpeed Tape
            RectangleF rightRect = new RectangleF(sq.Right - rightTapeW - 4, sq.Top + topTapeH + 6, rightTapeW, attitudeRect.Height - topTapeH - 12);
            DrawAltitudeTape(g, rightRect, scale);

            // 6) IMU Fault Warning Overlay
            if (!_imuHealthy)
            {
                DrawImuFaultBanner(g, attitudeRect, scale);
            }

            // 7) Bottom Digital HUD Strip (4 columns: ROLL, PITCH, ALT AGL, G-LOAD)
            RectangleF stripRect = new RectangleF(sq.Left + 2, sq.Bottom - stripH, sq.Width - 4, stripH - 2);
            DrawBottomStrip(g, stripRect, scale);

            // 8) Outer crisp border
            using (Pen border = new Pen(Color.FromArgb(46, 62, 86), 1.5f))
                g.DrawRectangle(border, sq.X, sq.Y, sq.Width, sq.Height);
        }

        private void DrawHorizonAndGrid(Graphics g, RectangleF area, float cx, float cy, float pxPerDeg, float scale)
        {
            float diag = (float)Math.Sqrt(area.Width * area.Width + area.Height * area.Height) * 1.45f;
            float pitchOffset = (float)(_dPitch * pxPerDeg);

            GraphicsState st = g.Save();
            g.TranslateTransform(cx, cy);
            g.RotateTransform((float)(-_dRoll));

            // Sky gradient (space navy -> horizon cyan-blue)
            RectangleF skyRect = new RectangleF(-diag, -diag + pitchOffset, diag * 2f, diag);
            using (LinearGradientBrush skyBrush = new LinearGradientBrush(
                new PointF(0, -diag * 0.45f + pitchOffset),
                new PointF(0, pitchOffset + 2f),
                Color.FromArgb(9, 32, 68),
                Color.FromArgb(29, 98, 160)))
            {
                skyBrush.WrapMode = WrapMode.TileFlipXY;
                g.FillRectangle(skyBrush, skyRect);
            }

            // Ground gradient (warm terrain amber-brown -> deep earth)
            RectangleF gndRect = new RectangleF(-diag, pitchOffset, diag * 2f, diag);
            using (LinearGradientBrush gndBrush = new LinearGradientBrush(
                new PointF(0, pitchOffset),
                new PointF(0, diag * 0.45f + pitchOffset),
                Color.FromArgb(92, 54, 30),
                Color.FromArgb(30, 17, 10)))
            {
                gndBrush.WrapMode = WrapMode.TileFlipXY;
                g.FillRectangle(gndBrush, gndRect);
            }

            // Subtle ground perspective grid for strong 3D ground motion perception
            using (Pen gridPen = new Pen(Color.FromArgb(42, 224, 165, 110), 1f))
            {
                for (int k = 1; k <= 6; k++)
                {
                    float y = pitchOffset + (k * k) * 9.5f * scale;
                    if (y < diag) g.DrawLine(gridPen, -diag, y, diag, y);
                }
                for (int ray = -5; ray <= 5; ray++)
                {
                    float topX = ray * 26f * scale;
                    float botX = ray * 150f * scale;
                    g.DrawLine(gridPen, topX, pitchOffset, botX, pitchOffset + diag * 0.55f);
                }
            }

            // Crisp horizon line
            using (Pen horizonGlow = new Pen(Color.FromArgb(90, 56, 189, 248), 3.0f * scale))
                g.DrawLine(horizonGlow, -diag, pitchOffset, diag, pitchOffset);
            using (Pen horizonPen = new Pen(Color.FromArgb(240, 248, 255), 1.6f))
                g.DrawLine(horizonPen, -diag, pitchOffset, diag, pitchOffset);

            g.Restore(st);
        }

        private void DrawPitchLadder(Graphics g, float cx, float cy, float pxPerDeg, float scale, float side)
        {
            GraphicsState st = g.Save();
            g.TranslateTransform(cx, cy);
            g.RotateTransform((float)(-_dRoll));

            float maxVis = side * 0.29f;
            float pitchOffset = (float)(_dPitch * pxPerDeg);

            using (Pen posPen = new Pen(Color.FromArgb(230, 240, 252), 1.4f))
            using (Pen negPen = new Pen(Color.FromArgb(245, 195, 130), 1.4f))
            using (SolidBrush txtBrush = new SolidBrush(Color.FromArgb(238, 245, 255)))
            using (Font f = new Font("Consolas", Math.Max(7.5f, 8.2f * scale), FontStyle.Bold))
            {
                negPen.DashStyle = DashStyle.Dash;

                for (int deg = -50; deg <= 50; deg += 5)
                {
                    if (deg == 0) continue;
                    float y = pitchOffset - deg * pxPerDeg;
                    if (Math.Abs(y) > maxVis) continue;

                    bool major = (deg % 10 == 0);
                    float halfW = (major ? 46f : 22f) * scale;
                    float gap = 14f * scale;
                    Pen p = deg > 0 ? posPen : negPen;

                    g.DrawLine(p, -halfW, y, -gap, y);
                    g.DrawLine(p, gap, y, halfW, y);

                    // Small ticks pointing toward horizon
                    float tipDir = deg > 0 ? 5f * scale : -5f * scale;
                    if (major)
                    {
                        g.DrawLine(p, -halfW, y, -halfW, y + tipDir);
                        g.DrawLine(p, halfW, y, halfW, y + tipDir);

                        string lbl = Math.Abs(deg).ToString(CultureInfo.InvariantCulture);
                        SizeF sz = g.MeasureString(lbl, f);
                        g.DrawString(lbl, f, txtBrush, -halfW - sz.Width - 3f, y - sz.Height / 2f);
                        g.DrawString(lbl, f, txtBrush, halfW + 3f, y - sz.Height / 2f);
                    }
                }
            }

            g.Restore(st);
        }

        private void DrawBankArc(Graphics g, float cx, float cy, float side, float scale, float topTapeH)
        {
            float radius = side * 0.31f;
            // Ensure bank arc stays below yaw tape
            float minTop = cy - radius;
            if (minTop < topTapeH + 14f * scale)
                radius = Math.Max(40f, cy - (topTapeH + 16f * scale));

            using (Pen arcPen = new Pen(Color.FromArgb(165, 210, 232, 250), 1.3f))
            {
                g.DrawArc(arcPen, cx - radius, cy - radius, radius * 2f, radius * 2f, -150f, 120f);

                int[] ticks = new int[] { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 };
                for (int i = 0; i < ticks.Length; i++)
                {
                    double rad = (ticks[i] - 90.0) * Math.PI / 180.0;
                    float len = (ticks[i] % 30 == 0) ? 9f * scale : 5f * scale;
                    float x1 = cx + (float)(Math.Cos(rad) * radius);
                    float y1 = cy + (float)(Math.Sin(rad) * radius);
                    float x2 = cx + (float)(Math.Cos(rad) * (radius + len));
                    float y2 = cy + (float)(Math.Sin(rad) * (radius + len));
                    g.DrawLine(arcPen, x1, y1, x2, y2);
                }
            }

            // Roll pointer triangle sliding along arc
            double bankClamp = Clamp(_dRoll, -60.0, 60.0);
            double pr = (-bankClamp - 90.0) * Math.PI / 180.0;
            float tipX = cx + (float)(Math.Cos(pr) * (radius - 1f));
            float tipY = cy + (float)(Math.Sin(pr) * (radius - 1f));
            float baseR = radius - 9f * scale;
            double spread = 0.055;
            PointF[] tri = new PointF[]
            {
                new PointF(tipX, tipY),
                new PointF(cx + (float)(Math.Cos(pr - spread) * baseR), cy + (float)(Math.Sin(pr - spread) * baseR)),
                new PointF(cx + (float)(Math.Cos(pr + spread) * baseR), cy + (float)(Math.Sin(pr + spread) * baseR))
            };
            using (SolidBrush b = new SolidBrush(Color.FromArgb(250, 204, 21)))
                g.FillPolygon(b, tri);
        }

        private void DrawCenterReticle(Graphics g, float cx, float cy, float scale)
        {
            float wingOut = 44f * scale;
            float wingIn = 14f * scale;
            float wingDrop = 8f * scale;

            using (Pen shadow = new Pen(Color.FromArgb(180, 0, 0, 0), 4.6f * scale))
            using (Pen gold = new Pen(Color.FromArgb(250, 204, 21), 2.5f * scale))
            using (SolidBrush dot = new SolidBrush(Color.FromArgb(250, 204, 21)))
            {
                PointF[] leftWing = new PointF[]
                {
                    new PointF(cx - wingOut, cy),
                    new PointF(cx - wingIn, cy),
                    new PointF(cx - wingIn, cy + wingDrop)
                };
                PointF[] rightWing = new PointF[]
                {
                    new PointF(cx + wingOut, cy),
                    new PointF(cx + wingIn, cy),
                    new PointF(cx + wingIn, cy + wingDrop)
                };

                g.DrawLines(shadow, leftWing);
                g.DrawLines(shadow, rightWing);
                g.DrawLines(gold, leftWing);
                g.DrawLines(gold, rightWing);

                float r = 3.6f * scale;
                g.FillEllipse(Brushes.Black, cx - r - 1f, cy - r - 1f, (r + 1f) * 2f, (r + 1f) * 2f);
                g.FillEllipse(dot, cx - r, cy - r, r * 2f, r * 2f);
            }
        }

        private void DrawRelativeYawTape(Graphics g, RectangleF rect, float scale)
        {
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(205, 11, 17, 29)))
                g.FillRectangle(bg, rect);
            using (Pen bot = new Pen(Color.FromArgb(56, 78, 108), 1f))
                g.DrawLine(bot, rect.Left, rect.Bottom, rect.Right, rect.Bottom);

            GraphicsState st = g.Save();
            g.SetClip(rect);

            float cx = rect.Left + rect.Width / 2f;
            float pxPerDeg = rect.Width / 120f; // 120 deg field of view across tape
            int baseDeg = (int)(Math.Floor(_dYaw / 15.0) * 15.0);

            using (Pen tickPen = new Pen(Color.FromArgb(148, 163, 184), 1.1f))
            using (SolidBrush lblBrush = new SolidBrush(Color.FromArgb(190, 208, 228)))
            using (Font f = new Font("Consolas", Math.Max(7.2f, 7.8f * scale), FontStyle.Bold))
            {
                for (int offset = -75; offset <= 75; offset += 15)
                {
                    int tickVal = baseDeg + offset;
                    double diff = NormalizeAngle180(tickVal - _dYaw);
                    float x = cx + (float)(diff * pxPerDeg);
                    if (x < rect.Left + 6 || x > rect.Right - 6) continue;

                    int normTick = (int)Math.Round(NormalizeAngle180(tickVal));
                    bool major = (Math.Abs(normTick) % 30 == 0);
                    float th = major ? 9f * scale : 5f * scale;
                    g.DrawLine(tickPen, x, rect.Bottom - th, x, rect.Bottom);

                    if (major)
                    {
                        string text;
                        if (normTick == 0) text = "0°";
                        else if (normTick == 180 || normTick == -180) text = "180°";
                        else text = string.Format(CultureInfo.InvariantCulture, "{0:+0;-0;0}", normTick);

                        SizeF sz = g.MeasureString(text, f);
                        g.DrawString(text, f, lblBrush, x - sz.Width / 2f, rect.Top + 3f);
                    }
                }
            }

            // Centered relative yaw readout box
            float boxW = 92f * scale;
            float boxH = 22f * scale;
            RectangleF box = new RectangleF(cx - boxW / 2f, rect.Top + 4f * scale, boxW, boxH);
            using (SolidBrush boxBg = new SolidBrush(Color.FromArgb(240, 15, 23, 42)))
            using (Pen boxPen = new Pen(Color.FromArgb(56, 189, 248), 1.4f))
            using (SolidBrush valBrush = new SolidBrush(Color.FromArgb(56, 189, 248)))
            using (Font vf = new Font("Consolas", Math.Max(8f, 9f * scale), FontStyle.Bold))
            {
                g.FillRectangle(boxBg, box);
                g.DrawRectangle(boxPen, box.X, box.Y, box.Width, box.Height);
                string yTxt = string.Format(CultureInfo.InvariantCulture, "YAW {0:+000;-000;000}°", (int)Math.Round(_dYaw));
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString(yTxt, vf, valBrush, box, sf);
            }

            g.Restore(st);
        }

        private void DrawGLoadAndVibTape(Graphics g, RectangleF rect, float scale)
        {
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(185, 11, 17, 29)))
                g.FillRectangle(bg, rect);
            using (Pen border = new Pen(Color.FromArgb(46, 62, 86), 1f))
                g.DrawRectangle(border, rect.X, rect.Y, rect.Width, rect.Height);

            float hdrH = 18f * scale;
            float vibH = 34f * scale;
            RectangleF barArea = new RectangleF(rect.X + 8f * scale, rect.Y + hdrH + 6f, rect.Width - 16f * scale, Math.Max(30f, rect.Height - hdrH - vibH - 18f));

            using (Font hf = new Font("Consolas", Math.Max(7f, 7.6f * scale), FontStyle.Bold))
            using (SolidBrush hb = new SolidBrush(Color.FromArgb(148, 163, 184)))
            {
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString("G-LOAD", hf, hb, new RectangleF(rect.X, rect.Y + 2f, rect.Width, hdrH), sf);
            }

            // Track background (0G to 4G)
            using (SolidBrush trk = new SolidBrush(Color.FromArgb(26, 36, 52)))
                g.FillRectangle(trk, barArea);

            double clampedG = Clamp(_dTotalG, 0.0, 4.0);
            float fillFrac = (float)(clampedG / 4.0);
            float fillH = barArea.Height * fillFrac;
            Color gColor = _dTotalG >= 2.8 ? Color.FromArgb(248, 113, 113)
                         : (_dTotalG >= 1.8 ? Color.FromArgb(245, 158, 11)
                         : Color.FromArgb(56, 189, 248));

            using (SolidBrush fill = new SolidBrush(gColor))
                g.FillRectangle(fill, barArea.X + 2f, barArea.Bottom - fillH, barArea.Width - 4f, fillH);

            // 1G, 2G, 3G tick markers
            using (Pen tick = new Pen(Color.FromArgb(180, 226, 232, 240), 1f))
            {
                for (int gMark = 1; gMark <= 3; gMark++)
                {
                    float y = barArea.Bottom - (barArea.Height * gMark / 4f);
                    g.DrawLine(tick, barArea.Left, y, barArea.Right, y);
                }
            }

            // Vibration RMS mini readout at bottom of left tape
            RectangleF vibBox = new RectangleF(rect.X + 2f, rect.Bottom - vibH - 2f, rect.Width - 4f, vibH);
            using (SolidBrush vbBg = new SolidBrush(Color.FromArgb(220, 15, 23, 42)))
            using (Pen vbPen = new Pen(Color.FromArgb(51, 65, 85), 1f))
            using (Font lf = new Font("Consolas", Math.Max(6.5f, 6.8f * scale), FontStyle.Bold))
            using (Font vf = new Font("Consolas", Math.Max(7.2f, 7.6f * scale), FontStyle.Bold))
            using (SolidBrush lblB = new SolidBrush(Color.FromArgb(148, 163, 184)))
            using (SolidBrush valB = new SolidBrush(_dVibRms > 0.15 ? Color.FromArgb(245, 158, 11) : Color.FromArgb(45, 212, 191)))
            {
                g.FillRectangle(vbBg, vibBox);
                g.DrawRectangle(vbPen, vibBox.X, vibBox.Y, vibBox.Width, vibBox.Height);
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString("VIB RMS", lf, lblB, new RectangleF(vibBox.X, vibBox.Y + 1f, vibBox.Width, vibBox.Height * 0.44f), sf);
                g.DrawString(string.Format(CultureInfo.InvariantCulture, "{0:F3}g", _dVibRms), vf, valB, new RectangleF(vibBox.X, vibBox.Y + vibBox.Height * 0.44f, vibBox.Width, vibBox.Height * 0.54f), sf);
            }
        }

        private void DrawAltitudeTape(Graphics g, RectangleF rect, float scale)
        {
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(185, 11, 17, 29)))
                g.FillRectangle(bg, rect);
            using (Pen border = new Pen(Color.FromArgb(46, 62, 86), 1f))
                g.DrawRectangle(border, rect.X, rect.Y, rect.Width, rect.Height);

            float hdrH = 18f * scale;
            float vsH = 34f * scale;
            RectangleF tapeArea = new RectangleF(rect.X + 2f, rect.Y + hdrH, rect.Width - 4f, Math.Max(40f, rect.Height - hdrH - vsH - 4f));

            using (Font hf = new Font("Consolas", Math.Max(7f, 7.6f * scale), FontStyle.Bold))
            using (SolidBrush hb = new SolidBrush(Color.FromArgb(148, 163, 184)))
            {
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString("ALT m", hf, hb, new RectangleF(rect.X, rect.Y + 2f, rect.Width, hdrH), sf);
            }

            // Scrolling altitude ticks (every 5 m)
            GraphicsState st = g.Save();
            g.SetClip(tapeArea);

            float midY = tapeArea.Top + tapeArea.Height / 2f;
            float pxPerM = tapeArea.Height / 30f; // 30 m window visible
            int baseAlt = (int)(Math.Floor(_dAltAgl / 5.0) * 5.0);

            using (Pen tickPen = new Pen(Color.FromArgb(148, 163, 184), 1.1f))
            using (SolidBrush lblBrush = new SolidBrush(Color.FromArgb(190, 208, 228)))
            using (Font tf = new Font("Consolas", Math.Max(7f, 7.5f * scale), FontStyle.Regular))
            {
                for (int off = -25; off <= 25; off += 5)
                {
                    int val = baseAlt + off;
                    float y = midY - (float)((val - _dAltAgl) * pxPerM);
                    if (y < tapeArea.Top + 4 || y > tapeArea.Bottom - 4) continue;

                    bool major = (val % 10 == 0);
                    float tw = major ? 9f * scale : 5f * scale;
                    g.DrawLine(tickPen, tapeArea.Left, y, tapeArea.Left + tw, y);

                    if (major)
                    {
                        string s = val.ToString(CultureInfo.InvariantCulture);
                        SizeF sz = g.MeasureString(s, tf);
                        g.DrawString(s, tf, lblBrush, tapeArea.Left + tw + 3f, y - sz.Height / 2f);
                    }
                }
            }

            // Current Altitude center box
            float boxH = 22f * scale;
            RectangleF altBox = new RectangleF(tapeArea.Left + 1f, midY - boxH / 2f, tapeArea.Width - 2f, boxH);
            using (SolidBrush boxBg = new SolidBrush(Color.FromArgb(242, 15, 23, 42)))
            using (Pen boxPen = new Pen(Color.FromArgb(52, 211, 153), 1.4f))
            using (SolidBrush valB = new SolidBrush(Color.FromArgb(52, 211, 153)))
            using (Font af = new Font("Consolas", Math.Max(7.8f, 8.6f * scale), FontStyle.Bold))
            {
                g.FillRectangle(boxBg, altBox);
                g.DrawRectangle(boxPen, altBox.X, altBox.Y, altBox.Width, altBox.Height);
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString(string.Format(CultureInfo.InvariantCulture, "{0:F1}", _dAltAgl), af, valB, altBox, sf);
            }

            g.Restore(st);

            // Vertical Speed sub-box at bottom of right tape
            RectangleF vsBox = new RectangleF(rect.X + 2f, rect.Bottom - vsH - 2f, rect.Width - 4f, vsH);
            Color vsCol = _dVspeed > 0.25 ? Color.FromArgb(52, 211, 153)
                        : (_dVspeed < -0.25 ? Color.FromArgb(245, 158, 11)
                        : Color.FromArgb(148, 163, 184));
            using (SolidBrush vbBg = new SolidBrush(Color.FromArgb(220, 15, 23, 42)))
            using (Pen vbPen = new Pen(Color.FromArgb(51, 65, 85), 1f))
            using (Font lf = new Font("Consolas", Math.Max(6.5f, 6.8f * scale), FontStyle.Bold))
            using (Font vf = new Font("Consolas", Math.Max(7.2f, 7.6f * scale), FontStyle.Bold))
            using (SolidBrush lblB = new SolidBrush(Color.FromArgb(148, 163, 184)))
            using (SolidBrush valB = new SolidBrush(vsCol))
            {
                g.FillRectangle(vbBg, vsBox);
                g.DrawRectangle(vbPen, vsBox.X, vsBox.Y, vsBox.Width, vsBox.Height);
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString("V-SPD", lf, lblB, new RectangleF(vsBox.X, vsBox.Y + 1f, vsBox.Width, vsBox.Height * 0.44f), sf);
                g.DrawString(string.Format(CultureInfo.InvariantCulture, "{0:+0.0;-0.0;0.0}m/s", _dVspeed), vf, valB, new RectangleF(vsBox.X, vsBox.Y + vsBox.Height * 0.44f, vsBox.Width, vsBox.Height * 0.54f), sf);
            }
        }

        private void DrawImuFaultBanner(Graphics g, RectangleF area, float scale)
        {
            float bw = Math.Min(area.Width - 40f, 210f * scale);
            float bh = 30f * scale;
            RectangleF box = new RectangleF(area.Left + (area.Width - bw) / 2f, area.Top + area.Height * 0.56f, bw, bh);
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(225, 153, 27, 27)))
            using (Pen border = new Pen(Color.FromArgb(248, 113, 113), 1.6f))
            using (Font f = new Font("Consolas", Math.Max(8.5f, 9.5f * scale), FontStyle.Bold))
            using (SolidBrush txt = new SolidBrush(Color.White))
            {
                g.FillRectangle(bg, box);
                g.DrawRectangle(border, box.X, box.Y, box.Width, box.Height);
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString("MPU6050 FAULT", f, txt, box, sf);
            }
        }

        private void DrawBottomStrip(Graphics g, RectangleF rect, float scale)
        {
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(14, 21, 35)))
                g.FillRectangle(bg, rect);
            using (Pen top = new Pen(Color.FromArgb(56, 78, 108), 1.2f))
                g.DrawLine(top, rect.Left, rect.Top, rect.Right, rect.Top);

            string[] labels = new string[] { "ROLL", "PITCH", "ALT AGL", "G-LOAD" };
            string[] values = new string[]
            {
                string.Format(CultureInfo.InvariantCulture, "{0:+0.0;-0.0;0.0}°", _dRoll),
                string.Format(CultureInfo.InvariantCulture, "{0:+0.0;-0.0;0.0}°", _dPitch),
                string.Format(CultureInfo.InvariantCulture, "{0:F2} m", _dAltAgl),
                string.Format(CultureInfo.InvariantCulture, "{0:F2} g", _dTotalG)
            };
            Color[] colors = new Color[]
            {
                Color.FromArgb(56, 189, 248),
                Color.FromArgb(245, 158, 11),
                Color.FromArgb(52, 211, 153),
                Color.FromArgb(226, 232, 240)
            };

            float colW = rect.Width / 4f;
            using (Font lf = new Font("Segoe UI", Math.Max(6.8f, 7.2f * scale), FontStyle.Bold))
            using (Font vf = new Font("Consolas", Math.Max(8.8f, 10.2f * scale), FontStyle.Bold))
            using (SolidBrush lb = new SolidBrush(Color.FromArgb(148, 163, 184)))
            using (Pen div = new Pen(Color.FromArgb(36, 49, 70), 1f))
            {
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;

                for (int i = 0; i < 4; i++)
                {
                    float x = rect.Left + i * colW;
                    if (i > 0) g.DrawLine(div, x, rect.Top + 5f, x, rect.Bottom - 5f);

                    g.DrawString(labels[i], lf, lb, new RectangleF(x, rect.Top + 2f, colW, rect.Height * 0.40f), sf);
                    using (SolidBrush vb = new SolidBrush(colors[i]))
                        g.DrawString(values[i], vf, vb, new RectangleF(x, rect.Top + rect.Height * 0.38f, colW, rect.Height * 0.60f), sf);
                }
            }
        }

        private static double Clamp(double v, double lo, double hi)
        {
            if (v < lo) return lo;
            if (v > hi) return hi;
            return v;
        }

        private static double NormalizeAngle180(double deg)
        {
            while (deg > 180.0) deg -= 360.0;
            while (deg < -180.0) deg += 360.0;
            return deg;
        }
    }
}
