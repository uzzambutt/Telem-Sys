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
        private double _headingDeg;
        private double _totalG = 1.0;
        private double _altAglM;
        private double _vspeedMs;
        private bool _imuHealthy = true;
        private bool _magHealthy = true;

        public AttitudeIndicator()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint |
                     ControlStyles.UserPaint |
                     ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.ResizeRedraw, true);
            BackColor = Color.FromArgb(13, 17, 23);
            MinimumSize = new Size(260, 260);
        }

        public void UpdateFlightData(double rollDeg, double pitchDeg, double yawDeg,
                                     double headingDeg, double totalG,
                                     double altAglM, double vspeedMs,
                                     bool imuHealthy, bool magHealthy)
        {
            _rollDeg = rollDeg;
            _pitchDeg = pitchDeg;
            _yawDeg = yawDeg;
            _headingDeg = ((headingDeg % 360.0) + 360.0) % 360.0;
            _totalG = totalG;
            _altAglM = altAglM;
            _vspeedMs = vspeedMs;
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
            if (w < 80 || h < 80) return;

            using (SolidBrush outerBg = new SolidBrush(Color.FromArgb(18, 23, 30)))
            {
                g.FillRectangle(outerBg, 0, 0, w, h);
            }

            // Full-square PFD display centered cleanly inside the panel
            int pad = 8;
            int squareSide = Math.Max(120, Math.Min(w - pad * 2, h - pad * 2));
            float sx = (w - squareSide) / 2.0f;
            float sy = (h - squareSide) / 2.0f;
            RectangleF pfd = new RectangleF(sx, sy, squareSide, squareSide);

            float scale = squareSide / 460.0f;
            if (scale < 0.55f) scale = 0.55f;
            if (scale > 1.55f) scale = 1.55f;

            // --- 1. CLIP TO LARGE SQUARE HORIZON VIEWPORT ---
            GraphicsState baseState = g.Save();
            using (GraphicsPath roundClip = CreateRoundedRect(pfd, 10f))
            {
                g.SetClip(roundClip);

                float cx = pfd.Left + pfd.Width / 2.0f;
                float cy = pfd.Top + pfd.Height * 0.53f; // Leave breathing room for top compass tape
                float pxPerDeg = pfd.Height / 68.0f;

                float clampedRoll = (float)Math.Max(-180.0, Math.Min(180.0, _rollDeg));
                float clampedPitch = (float)Math.Max(-65.0, Math.Min(65.0, _pitchDeg));
                float pitchShift = clampedPitch * pxPerDeg;

                // Rotate & shift Sky + Ground across the ENTIRE large square
                GraphicsState attState = g.Save();
                g.TranslateTransform(cx, cy);
                g.RotateTransform(-clampedRoll);

                float big = pfd.Width * 2.2f;

                // Sky gradient (deep upper atmosphere -> crisp horizon blue)
                using (LinearGradientBrush skyBrush = new LinearGradientBrush(
                    new PointF(0, -big * 0.6f), new PointF(0, pitchShift + 2f),
                    Color.FromArgb(10, 56, 122), Color.FromArgb(42, 148, 226)))
                {
                    g.FillRectangle(skyBrush, -big, -big, big * 2f, big + pitchShift + 1f);
                }

                // Ground gradient (warm terrain ochre -> deep ground brown)
                using (LinearGradientBrush gndBrush = new LinearGradientBrush(
                    new PointF(0, pitchShift - 2f), new PointF(0, big * 0.6f),
                    Color.FromArgb(148, 92, 40), Color.FromArgb(62, 36, 15)))
                {
                    g.FillRectangle(gndBrush, -big, pitchShift, big * 2f, big);
                }

                // Subtle ground perspective reference grid lines below horizon
                using (Pen gndGridPen = new Pen(Color.FromArgb(42, 255, 224, 180), 1.1f))
                {
                    for (int gDeg = 10; gDeg <= 50; gDeg += 10)
                    {
                        float gy = pitchShift + gDeg * pxPerDeg;
                        g.DrawLine(gndGridPen, -big, gy, big, gy);
                    }
                    // Perspective ground rails radiating from horizon center
                    for (int ray = -3; ray <= 3; ray++)
                    {
                        float topX = ray * 36f * scale;
                        float botX = ray * 180f * scale;
                        g.DrawLine(gndGridPen, topX, pitchShift, botX, pitchShift + pfd.Height * 0.9f);
                    }
                }

                // Bright Horizon Line
                using (Pen horizonGlow = new Pen(Color.FromArgb(90, 255, 255, 255), 5.0f))
                using (Pen horizonPen = new Pen(Color.White, 2.4f))
                {
                    g.DrawLine(horizonGlow, -big, pitchShift, big, pitchShift);
                    g.DrawLine(horizonPen, -big, pitchShift, big, pitchShift);
                }

                // Pitch Ladder (-40 to +40 deg, every 5 deg; dashed below horizon!)
                using (Pen skyLadderPen = new Pen(Color.FromArgb(235, 255, 255, 255), 1.8f))
                using (Pen gndLadderPen = new Pen(Color.FromArgb(235, 255, 232, 200), 1.8f))
                using (Font ladderFont = new Font("Consolas", 9.0f * scale, FontStyle.Bold))
                using (SolidBrush txtBrush = new SolidBrush(Color.White))
                {
                    gndLadderPen.DashStyle = DashStyle.Dash;
                    float clipTop = -pfd.Height * 0.34f;
                    float clipBot = pfd.Height * 0.36f;

                    for (int deg = -40; deg <= 40; deg += 5)
                    {
                        if (deg == 0) continue;
                        float y = pitchShift - deg * pxPerDeg;
                        if (y < clipTop || y > clipBot) continue;

                        bool major = (deg % 10 == 0);
                        float halfLen = major ? (58f * scale) : (26f * scale);
                        float gap = 16f * scale;
                        Pen pen = deg > 0 ? skyLadderPen : gndLadderPen;

                        if (major)
                        {
                            // Split chevron bars with wingtips pointing toward horizon
                            float tip = (deg > 0) ? (6f * scale) : (-6f * scale);
                            g.DrawLine(pen, -halfLen, y, -gap, y);
                            g.DrawLine(pen, -halfLen, y, -halfLen, y + tip);
                            g.DrawLine(pen, gap, y, halfLen, y);
                            g.DrawLine(pen, halfLen, y, halfLen, y + tip);

                            string lbl = Math.Abs(deg).ToString(CultureInfo.InvariantCulture);
                            SizeF sz = g.MeasureString(lbl, ladderFont);
                            g.DrawString(lbl, ladderFont, txtBrush, halfLen + 4f, y - sz.Height / 2f);
                            g.DrawString(lbl, ladderFont, txtBrush, -halfLen - sz.Width - 4f, y - sz.Height / 2f);
                        }
                        else
                        {
                            g.DrawLine(pen, -halfLen, y, halfLen, y);
                        }
                    }
                }

                g.Restore(attState);

                // --- 2. FIXED BANK ANGLE ARC AT TOP OF HORIZON ---
                float arcR = pfd.Width * 0.36f;
                using (Pen arcPen = new Pen(Color.FromArgb(215, 241, 245, 249), 1.8f))
                {
                    g.DrawArc(arcPen, cx - arcR, cy - arcR, arcR * 2f, arcR * 2f, 210f, 120f);
                    int[] ticks = new int[] { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 };
                    for (int i = 0; i < ticks.Length; i++)
                    {
                        double rad = (ticks[i] - 90.0) * Math.PI / 180.0;
                        float outer = arcR + ((ticks[i] % 30 == 0) ? 10f * scale : 6f * scale);
                        float inner = arcR;
                        g.DrawLine(arcPen,
                            cx + (float)(Math.Cos(rad) * inner), cy + (float)(Math.Sin(rad) * inner),
                            cx + (float)(Math.Cos(rad) * outer), cy + (float)(Math.Sin(rad) * outer));
                    }
                }

                // Moving Roll Triangle Pointer on Bank Arc
                {
                    float bankClamped = (float)Math.Max(-60.0, Math.Min(60.0, _rollDeg));
                    double rad = (bankClamped - 90.0) * Math.PI / 180.0;
                    float tipX = cx + (float)(Math.Cos(rad) * (arcR - 2f));
                    float tipY = cy + (float)(Math.Sin(rad) * (arcR - 2f));
                    float baseR = arcR - 12f * scale;
                    double spread = 0.055;
                    PointF[] tri = new PointF[]
                    {
                        new PointF(tipX, tipY),
                        new PointF(cx + (float)(Math.Cos(rad - spread) * baseR), cy + (float)(Math.Sin(rad - spread) * baseR)),
                        new PointF(cx + (float)(Math.Cos(rad + spread) * baseR), cy + (float)(Math.Sin(rad + spread) * baseR))
                    };
                    using (SolidBrush ptrBrush = new SolidBrush(Color.FromArgb(251, 191, 36)))
                    {
                        g.FillPolygon(ptrBrush, tri);
                    }
                }

                // --- 3. FIXED AIRCRAFT CENTER WINGS RETICLE ---
                float wingOut = 74f * scale;
                float wingIn = 22f * scale;
                float wingDrop = 10f * scale;
                using (Pen outline = new Pen(Color.FromArgb(190, 0, 0, 0), 6.2f * scale))
                using (Pen wingPen = new Pen(Color.FromArgb(251, 191, 36), 3.4f * scale))
                {
                    outline.StartCap = LineCap.Round; outline.EndCap = LineCap.Round; outline.LineJoin = LineJoin.Round;
                    wingPen.StartCap = LineCap.Round; wingPen.EndCap = LineCap.Round; wingPen.LineJoin = LineJoin.Round;

                    PointF[] leftWing = new PointF[] { new PointF(cx - wingOut, cy), new PointF(cx - wingIn, cy), new PointF(cx - wingIn, cy + wingDrop) };
                    PointF[] rightWing = new PointF[] { new PointF(cx + wingOut, cy), new PointF(cx + wingIn, cy), new PointF(cx + wingIn, cy + wingDrop) };
                    g.DrawLines(outline, leftWing);
                    g.DrawLines(outline, rightWing);
                    g.DrawLines(wingPen, leftWing);
                    g.DrawLines(wingPen, rightWing);
                }
                using (SolidBrush blk = new SolidBrush(Color.FromArgb(210, 0, 0, 0)))
                using (SolidBrush gold = new SolidBrush(Color.FromArgb(251, 191, 36)))
                {
                    float dOut = 5.5f * scale;
                    float dIn = 3.8f * scale;
                    g.FillEllipse(blk, cx - dOut, cy - dOut, dOut * 2f, dOut * 2f);
                    g.FillEllipse(gold, cx - dIn, cy - dIn, dIn * 2f, dIn * 2f);
                }

                // --- 4. TOP GY-271 MAGNETIC HEADING COMPASS TAPE ---
                RectangleF tapeRect = new RectangleF(pfd.Left, pfd.Top, pfd.Width, 38f * scale);
                DrawCompassTape(g, tapeRect, scale);

                // --- 5. RIGHT-SIDE ALTITUDE AGL & VSPEED TAPE (BMP280) ---
                float tapeW = 72f * scale;
                RectangleF altRect = new RectangleF(pfd.Right - tapeW - 6f, tapeRect.Bottom + 10f, tapeW, pfd.Height - tapeRect.Height - 76f * scale);
                DrawAltitudeTape(g, altRect, scale);

                // --- 6. LEFT-SIDE G-LOAD & VERTICAL GROUND PROXIMITY BAR ---
                RectangleF gRect = new RectangleF(pfd.Left + 6f, tapeRect.Bottom + 10f, 68f * scale, pfd.Height - tapeRect.Height - 76f * scale);
                DrawGLoadTape(g, gRect, scale);

                // --- 7. BOTTOM HUD STATUS STRIP INSIDE THE SQUARE PFD ---
                float stripH = 44f * scale;
                RectangleF botStrip = new RectangleF(pfd.Left, pfd.Bottom - stripH, pfd.Width, stripH);
                using (SolidBrush sbg = new SolidBrush(Color.FromArgb(205, 11, 16, 23)))
                {
                    g.FillRectangle(sbg, botStrip);
                }
                using (Pen sdiv = new Pen(Color.FromArgb(70, 148, 163, 184), 1f))
                {
                    g.DrawLine(sdiv, botStrip.Left, botStrip.Top, botStrip.Right, botStrip.Top);
                }

                CultureInfo inv = CultureInfo.InvariantCulture;
                float colW = botStrip.Width / 4.0f;
                DrawHudReadout(g, new RectangleF(botStrip.Left + colW * 0f, botStrip.Top, colW, stripH),
                    "ROLL", string.Format(inv, "{0:+0.0;-0.0;0.0}\u00B0", _rollDeg), Color.FromArgb(52, 211, 153), scale);
                DrawHudReadout(g, new RectangleF(botStrip.Left + colW * 1f, botStrip.Top, colW, stripH),
                    "PITCH", string.Format(inv, "{0:+0.0;-0.0;0.0}\u00B0", _pitchDeg), Color.FromArgb(251, 191, 36), scale);
                DrawHudReadout(g, new RectangleF(botStrip.Left + colW * 2f, botStrip.Top, colW, stripH),
                    "ALT AGL", string.Format(inv, "{0:0.0} m", _altAglM), Color.FromArgb(56, 189, 248), scale);
                Color gCol = _totalG > 3.0 ? Color.FromArgb(239, 68, 68)
                           : (_totalG > 1.8 ? Color.FromArgb(251, 191, 36) : Color.FromArgb(45, 212, 191));
                DrawHudReadout(g, new RectangleF(botStrip.Left + colW * 3f, botStrip.Top, colW, stripH),
                    "G-LOAD", string.Format(inv, "{0:0.00} g", _totalG), gCol, scale);

                // IMU Fault overlay if MPU6050 offline
                if (!_imuHealthy)
                {
                    using (Font wf = new Font("Segoe UI", 12f * scale, FontStyle.Bold))
                    using (SolidBrush wbg = new SolidBrush(Color.FromArgb(215, 185, 28, 28)))
                    using (SolidBrush wt = new SolidBrush(Color.White))
                    {
                        RectangleF wbox = new RectangleF(cx - 88f * scale, cy - 18f * scale, 176f * scale, 36f * scale);
                        g.FillRectangle(wbg, wbox);
                        StringFormat sf = new StringFormat();
                        sf.Alignment = StringAlignment.Center;
                        sf.LineAlignment = StringAlignment.Center;
                        g.DrawString("MPU6050 FAULT", wf, wt, wbox, sf);
                    }
                }

                g.Restore(baseState);
            }

            // Crisp Avionics Square Bezel Frame
            using (GraphicsPath borderPath = CreateRoundedRect(pfd, 10f))
            using (Pen bezelPen = new Pen(_imuHealthy ? Color.FromArgb(56, 189, 248) : Color.FromArgb(239, 68, 68), 2.2f))
            {
                g.DrawPath(bezelPen, borderPath);
            }

            // Outer container border
            using (Pen outerBorder = new Pen(Color.FromArgb(43, 53, 68), 1f))
            {
                g.DrawRectangle(outerBorder, 0, 0, w - 1, h - 1);
            }
        }

        private void DrawCompassTape(Graphics g, RectangleF rect, float scale)
        {
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(205, 11, 16, 23)))
            {
                g.FillRectangle(bg, rect);
            }
            using (Pen sep = new Pen(Color.FromArgb(80, 148, 163, 184), 1f))
            {
                g.DrawLine(sep, rect.Left, rect.Bottom, rect.Right, rect.Bottom);
            }

            GraphicsState st = g.Save();
            g.SetClip(rect);

            float centerX = rect.Left + rect.Width / 2.0f;
            float pxPerDeg = rect.Width / 120.0f;
            int baseTick = ((int)Math.Floor(_headingDeg / 10.0)) * 10;

            using (Pen tickPen = new Pen(Color.FromArgb(148, 163, 184), 1.3f))
            using (Font cardFont = new Font("Consolas", 9.5f * scale, FontStyle.Bold))
            using (Font degFont = new Font("Consolas", 8.2f * scale))
            using (SolidBrush cardBrush = new SolidBrush(Color.FromArgb(45, 212, 191)))
            using (SolidBrush degBrush = new SolidBrush(Color.FromArgb(203, 213, 225)))
            {
                for (int offset = -70; offset <= 70; offset += 10)
                {
                    int deg = ((baseTick + offset) % 360 + 360) % 360;
                    double diff = deg - _headingDeg;
                    if (diff > 180.0) diff -= 360.0;
                    if (diff < -180.0) diff += 360.0;

                    float x = centerX + (float)(diff * pxPerDeg);
                    bool major = (deg % 30 == 0 || deg % 45 == 0);
                    g.DrawLine(tickPen, x, rect.Bottom - (major ? 10f * scale : 6f * scale), x, rect.Bottom);

                    if (deg % 45 == 0 || deg % 30 == 0)
                    {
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

                        bool isCard = (deg % 45 == 0);
                        Font f = isCard ? cardFont : degFont;
                        SolidBrush b = isCard ? cardBrush : degBrush;
                        SizeF sz = g.MeasureString(lbl, f);
                        g.DrawString(lbl, f, b, x - sz.Width / 2f, rect.Top + 4f * scale);
                    }
                }
            }

            // Center Heading Lubber Box
            float boxW = 86f * scale;
            RectangleF lubber = new RectangleF(centerX - boxW / 2f, rect.Top + 3f, boxW, rect.Height - 6f);
            using (SolidBrush lbg = new SolidBrush(Color.FromArgb(240, 15, 23, 36)))
            using (Pen lpen = new Pen(_magHealthy ? Color.FromArgb(45, 212, 191) : Color.FromArgb(239, 68, 68), 1.8f))
            using (Font lfont = new Font("Consolas", 10.0f * scale, FontStyle.Bold))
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
        }

        private void DrawAltitudeTape(Graphics g, RectangleF rect, float scale)
        {
            if (rect.Height < 60) return;
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(145, 11, 16, 23)))
            using (Pen border = new Pen(Color.FromArgb(90, 56, 189, 248), 1.1f))
            {
                g.FillRectangle(bg, rect);
                g.DrawRectangle(border, rect.X, rect.Y, rect.Width, rect.Height);
            }

            GraphicsState st = g.Save();
            g.SetClip(rect);

            float midY = rect.Top + rect.Height / 2.0f;
            float pxPerM = rect.Height / 40.0f; // +/- 20 m scrolling window
            int baseAlt = ((int)Math.Floor(_altAglM / 5.0)) * 5;

            using (Pen tickPen = new Pen(Color.FromArgb(180, 203, 213, 225), 1.2f))
            using (Font f = new Font("Consolas", 7.8f * scale))
            using (SolidBrush tb = new SolidBrush(Color.FromArgb(203, 213, 225)))
            {
                for (int off = -25; off <= 25; off += 5)
                {
                    int a = baseAlt + off;
                    float y = midY - (float)((a - _altAglM) * pxPerM);
                    if (y < rect.Top + 14 || y > rect.Bottom - 20) continue;
                    g.DrawLine(tickPen, rect.Left, y, rect.Left + 8f * scale, y);
                    g.DrawString(a.ToString(CultureInfo.InvariantCulture), f, tb, rect.Left + 10f * scale, y - 6f * scale);
                }
            }

            // Center current Altitude AGL pointer box
            float boxH = 24f * scale;
            RectangleF box = new RectangleF(rect.Left + 2f, midY - boxH / 2f, rect.Width - 4f, boxH);
            using (SolidBrush bbg = new SolidBrush(Color.FromArgb(240, 12, 24, 38)))
            using (Pen bpen = new Pen(Color.FromArgb(56, 189, 248), 1.6f))
            using (Font bf = new Font("Consolas", 8.8f * scale, FontStyle.Bold))
            using (SolidBrush bt = new SolidBrush(Color.White))
            {
                g.FillRectangle(bbg, box);
                g.DrawRectangle(bpen, box.X, box.Y, box.Width, box.Height);
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString(string.Format(CultureInfo.InvariantCulture, "{0:0.0}m", _altAglM), bf, bt, box, sf);
            }

            // Header "ALT" and Footer "VSPD"
            using (Font hf = new Font("Segoe UI", 7.2f * scale, FontStyle.Bold))
            using (SolidBrush hb = new SolidBrush(Color.FromArgb(56, 189, 248)))
            using (SolidBrush vsb = new SolidBrush(_vspeedMs >= -0.05 ? Color.FromArgb(52, 211, 153) : Color.FromArgb(251, 191, 36)))
            {
                g.DrawString("AGL (m)", hf, hb, rect.Left + 4f, rect.Top + 2f);
                string vsStr = string.Format(CultureInfo.InvariantCulture, "VS {0:+0.0;-0.0;0.0}", _vspeedMs);
                g.DrawString(vsStr, hf, vsb, rect.Left + 4f, rect.Bottom - 15f * scale);
            }

            g.Restore(st);
        }

        private void DrawGLoadTape(Graphics g, RectangleF rect, float scale)
        {
            if (rect.Height < 60) return;
            using (SolidBrush bg = new SolidBrush(Color.FromArgb(145, 11, 16, 23)))
            using (Pen border = new Pen(Color.FromArgb(90, 148, 163, 184), 1.1f))
            {
                g.FillRectangle(bg, rect);
                g.DrawRectangle(border, rect.X, rect.Y, rect.Width, rect.Height);
            }

            // Vertical G-force bar (0g to 4g, marker at 1g)
            float barTop = rect.Top + 20f * scale;
            float barBot = rect.Bottom - 26f * scale;
            float barH = Math.Max(20f, barBot - barTop);
            float barX = rect.Left + 10f * scale;
            float barW = 14f * scale;

            using (SolidBrush track = new SolidBrush(Color.FromArgb(30, 41, 59)))
            {
                g.FillRectangle(track, barX, barTop, barW, barH);
            }

            double clampedG = Math.Max(0.0, Math.Min(4.0, _totalG));
            float fillH = (float)(clampedG / 4.0) * barH;
            Color fillCol = _totalG > 3.0 ? Color.FromArgb(239, 68, 68)
                          : (_totalG > 1.8 ? Color.FromArgb(251, 191, 36) : Color.FromArgb(45, 212, 191));
            using (SolidBrush fb = new SolidBrush(fillCol))
            {
                g.FillRectangle(fb, barX, barBot - fillH, barW, fillH);
            }

            // Tick labels 0G, 1G, 2G, 3G, 4G
            using (Pen tp = new Pen(Color.FromArgb(160, 203, 213, 225), 1.1f))
            using (Font tf = new Font("Consolas", 7.4f * scale))
            using (SolidBrush tb = new SolidBrush(Color.FromArgb(203, 213, 225)))
            {
                for (int gv = 0; gv <= 4; gv++)
                {
                    float y = barBot - (gv / 4.0f) * barH;
                    g.DrawLine(tp, barX + barW, y, barX + barW + 5f * scale, y);
                    g.DrawString(gv + "G", tf, tb, barX + barW + 7f * scale, y - 6f * scale);
                }
            }

            using (Font hf = new Font("Segoe UI", 7.2f * scale, FontStyle.Bold))
            using (SolidBrush hb = new SolidBrush(Color.FromArgb(45, 212, 191)))
            using (Font vf = new Font("Consolas", 8.2f * scale, FontStyle.Bold))
            using (SolidBrush vb = new SolidBrush(Color.White))
            {
                g.DrawString("G-LOAD", hf, hb, rect.Left + 5f, rect.Top + 2f);
                g.DrawString(string.Format(CultureInfo.InvariantCulture, "{0:0.00}g", _totalG), vf, vb, rect.Left + 6f, rect.Bottom - 18f * scale);
            }
        }

        private static void DrawHudReadout(Graphics g, RectangleF box, string label, string val, Color accent, float scale)
        {
            using (Font lf = new Font("Segoe UI", 6.6f * scale, FontStyle.Bold))
            using (Font vf = new Font("Consolas", 9.0f * scale, FontStyle.Bold))
            using (SolidBrush lb = new SolidBrush(Color.FromArgb(148, 163, 184)))
            using (SolidBrush vb = new SolidBrush(accent))
            {
                StringFormat sf = new StringFormat();
                sf.Alignment = StringAlignment.Center;
                sf.LineAlignment = StringAlignment.Center;
                g.DrawString(label, lf, lb, new RectangleF(box.X, box.Y + 2f, box.Width, 14f * scale), sf);
                g.DrawString(val, vf, vb, new RectangleF(box.X, box.Y + 17f * scale, box.Width, box.Height - 19f * scale), sf);
            }
        }

        private static GraphicsPath CreateRoundedRect(RectangleF r, float radius)
        {
            float d = radius * 2f;
            GraphicsPath path = new GraphicsPath();
            path.AddArc(r.Left, r.Top, d, d, 180, 90);
            path.AddArc(r.Right - d, r.Top, d, d, 270, 90);
            path.AddArc(r.Right - d, r.Bottom - d, d, d, 0, 90);
            path.AddArc(r.Left, r.Bottom - d, d, d, 90, 90);
            path.CloseFigure();
            return path;
        }
    }
}
