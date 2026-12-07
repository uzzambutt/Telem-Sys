using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Windows.Forms;

namespace CubeSatGroundStation
{
    // 60 FPS Smoothly Interpolated 3D 1U CubeSat ADCS Attitude Wireframe Visualizer.
    // Supports mouse-drag camera orbiting and double-click camera reset.
    // Austere B&W instrument chrome with universal aerospace R/G/B body axes (+X red, +Y green, +Z blue).
    public sealed class CubeSat3DControl : Control
    {
        private static readonly Color ColBg = Color.FromArgb(7, 7, 9);
        private static readonly Color ColHdr = Color.FromArgb(19, 19, 22);
        private static readonly Color ColLine = Color.FromArgb(44, 44, 48);
        private static readonly Color ColWhite = Color.FromArgb(240, 240, 242);
        private static readonly Color ColMid = Color.FromArgb(122, 124, 132);
        private static readonly Color ColDim = Color.FromArgb(74, 76, 84);
        private static readonly Color ColOk = Color.FromArgb(34, 197, 94);
        private static readonly Color ColWarn = Color.FromArgb(234, 179, 8);
        private static readonly Color ColErr = Color.FromArgb(220, 38, 38);
        private static readonly Color ColBlue = Color.FromArgb(96, 165, 250);

        // Target values from latest telemetry packet
        private double _tRoll, _tPitch, _tYaw;
        private double _tRateMag, _tTotalG = 1.0, _tVibRms = 0.0;
        private bool _imuHealthy = true;
        private bool _hasTarget = false;

        // Smoothly interpolated 60 FPS display values
        private double _dRoll, _dPitch, _dYaw;
        private double _dRateMag, _dTotalG = 1.0, _dVibRms = 0.0;

        // Interactive camera orbit offsets (radians)
        private double _camAz = -0.52;
        private double _camEl = 0.34;
        private bool _dragging = false;
        private Point _lastMouse;

        private struct Vec3
        {
            public double X, Y, Z;
            public Vec3(double x, double y, double z) { X = x; Y = y; Z = z; }
        }

        private sealed class FaceInfo
        {
            public int[] Indices;
            public Color Fill;
            public bool HasSolarGrid;
            public double AvgZ;
        }

        public CubeSat3DControl()
        {
            SetStyle(
                ControlStyles.AllPaintingInWmPaint |
                ControlStyles.OptimizedDoubleBuffer |
                ControlStyles.UserPaint |
                ControlStyles.ResizeRedraw,
                true);
            DoubleBuffered = true;
            BackColor = ColBg;
            MinimumSize = new Size(340, 260);
            Cursor = Cursors.Hand;
        }

        public void UpdateTarget(
            double rollDeg, double pitchDeg, double yawDeg,
            double gxDps, double gyDps, double gzDps,
            double totalG, double vibRmsG, bool imuHealthy)
        {
            _tRoll = NormalizeAngle180(rollDeg);
            _tPitch = Clamp(pitchDeg, -89.0, 89.0);
            _tYaw = NormalizeAngle180(yawDeg);
            _tRateMag = Math.Sqrt(gxDps * gxDps + gyDps * gyDps + gzDps * gzDps);
            _tTotalG = Math.Max(0.0, totalG);
            _tVibRms = Math.Max(0.0, vibRmsG);

            bool healthChanged = (_imuHealthy != imuHealthy);
            _imuHealthy = imuHealthy;

            if (!_hasTarget)
            {
                _hasTarget = true;
                _dRoll = _tRoll;
                _dPitch = _tPitch;
                _dYaw = _tYaw;
                _dRateMag = _tRateMag;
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
            _hasTarget = false;
            _tRoll = _dRoll = 0.0;
            _tPitch = _dPitch = 0.0;
            _tYaw = _dYaw = 0.0;
            _tRateMag = _dRateMag = 0.0;
            _tTotalG = _dTotalG = 1.0;
            _tVibRms = _dVibRms = 0.0;
            _imuHealthy = true;
            _camAz = -0.52;
            _camEl = 0.34;
            Invalidate();
        }

        public void StepInterpolation(double dtSec)
        {
            if (!_hasTarget) return;
            if (dtSec < 0.001) dtSec = 0.001;
            if (dtSec > 0.12) dtSec = 0.12;

            double alphaAtt = 1.0 - Math.Exp(-15.0 * dtSec);
            double alphaVal = 1.0 - Math.Exp(-12.0 * dtSec);

            double dRoll = NormalizeAngle180(_tRoll - _dRoll);
            double dPitch = _tPitch - _dPitch;
            double dYaw = NormalizeAngle180(_tYaw - _dYaw);
            double dRate = _tRateMag - _dRateMag;
            double dG = _tTotalG - _dTotalG;
            double dVib = _tVibRms - _dVibRms;

            bool dirty =
                Math.Abs(dRoll) > 0.015 ||
                Math.Abs(dPitch) > 0.015 ||
                Math.Abs(dYaw) > 0.02 ||
                Math.Abs(dRate) > 0.04 ||
                Math.Abs(dG) > 0.003 ||
                Math.Abs(dVib) > 0.0008;

            if (!dirty) return;

            _dRoll = NormalizeAngle180(_dRoll + dRoll * alphaAtt);
            _dPitch = Clamp(_dPitch + dPitch * alphaAtt, -89.0, 89.0);
            _dYaw = NormalizeAngle180(_dYaw + dYaw * alphaAtt);
            _dRateMag += dRate * alphaVal;
            _dTotalG += dG * alphaVal;
            _dVibRms += dVib * alphaVal;

            Invalidate();
        }

        protected override void OnMouseDown(MouseEventArgs e)
        {
            base.OnMouseDown(e);
            if (e.Button == MouseButtons.Left)
            {
                _dragging = true;
                _lastMouse = e.Location;
            }
        }

        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e);
            if (_dragging)
            {
                int dx = e.X - _lastMouse.X;
                int dy = e.Y - _lastMouse.Y;
                _lastMouse = e.Location;
                _camAz += dx * 0.011;
                _camEl = Clamp(_camEl + dy * 0.011, -1.25, 1.25);
                Invalidate();
            }
        }

        protected override void OnMouseUp(MouseEventArgs e)
        {
            base.OnMouseUp(e);
            _dragging = false;
        }

        protected override void OnDoubleClick(EventArgs e)
        {
            base.OnDoubleClick(e);
            _camAz = -0.52;
            _camEl = 0.34;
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
            if (w < 120 || h < 120) return;

            g.Clear(ColBg);

            // 1) Austere B&W Header Strip (24px)
            int hdrH = 24;
            int stripH = 52;
            using (SolidBrush hb = new SolidBrush(ColHdr))
                g.FillRectangle(hb, 0, 0, w, hdrH);
            using (Pen hp = new Pen(ColLine, 1f))
                g.DrawLine(hp, 0, hdrH, w, hdrH);

            bool tumbling = _dRateMag > 25.0;
            string adcsMode = !_imuHealthy ? "ADCS FAULT" : (tumbling ? "TUMBLING" : "STABILIZED");
            Color modeCol = !_imuHealthy ? ColErr : (tumbling ? ColWarn : ColOk);

            using (Font fSec = new Font("Consolas", 8.4f, FontStyle.Bold))
            using (Font fMicro = new Font("Consolas", 7.6f, FontStyle.Regular))
            using (Font fBig = new Font("Consolas", 11.4f, FontStyle.Bold))
            using (SolidBrush bW = new SolidBrush(ColWhite))
            using (SolidBrush bM = new SolidBrush(ColMid))
            using (SolidBrush bD = new SolidBrush(ColDim))
            using (SolidBrush bMode = new SolidBrush(modeCol))
            {
                g.DrawString("ADCS 3D ATTITUDE / 1U CUBESAT", fSec, bW, 10f, 5f);

                StringFormat sfR = new StringFormat();
                sfR.Alignment = StringAlignment.Far;
                sfR.LineAlignment = StringAlignment.Center;
                string modeStr = string.Format(CultureInfo.InvariantCulture, "{0}  |w| {1:F1} °/s", adcsMode, _dRateMag);
                g.DrawString(modeStr, fMicro, bMode, new RectangleF(w - 210f, 0f, 200f, hdrH), sfR);

                // 2) 3D Space Viewport
                Rectangle vp = new Rectangle(0, hdrH + 1, w, Math.Max(80, h - hdrH - stripH - 1));
                float cx = vp.Left + vp.Width * 0.5f;
                float cy = vp.Top + vp.Height * 0.52f;
                float unitScale = Math.Min(vp.Width, vp.Height) * 0.22f;

                // Subtle celestial gimbal reference rings
                float rSphere = unitScale * 2.02f;
                using (Pen pGimbal = new Pen(Color.FromArgb(30, 255, 255, 255), 1f))
                {
                    g.DrawEllipse(pGimbal, cx - rSphere, cy - rSphere, rSphere * 2f, rSphere * 2f);
                    g.DrawEllipse(pGimbal, cx - rSphere, cy - rSphere * 0.34f, rSphere * 2f, rSphere * 0.68f);
                    g.DrawEllipse(pGimbal, cx - rSphere * 0.34f, cy - rSphere, rSphere * 0.68f, rSphere * 2f);
                }

                // Build 1U CubeSat 8 vertices in body frame: +X nose, +Y right, +Z up
                // Map body frame (X=nose, Y=starboard, Z=up) into screen 3D world (wx=X, wy=Z, wz=Y)
                Vec3[] bodyVerts = new Vec3[]
                {
                    new Vec3(-1, -1, -1), // 0
                    new Vec3( 1, -1, -1), // 1
                    new Vec3( 1,  1, -1), // 2
                    new Vec3(-1,  1, -1), // 3
                    new Vec3(-1, -1,  1), // 4
                    new Vec3( 1, -1,  1), // 5
                    new Vec3( 1,  1,  1), // 6
                    new Vec3(-1,  1,  1)  // 7
                };

                Vec3[] worldVerts = new Vec3[8];
                PointF[] projVerts = new PointF[8];
                for (int i = 0; i < 8; i++)
                {
                    worldVerts[i] = TransformBodyToCamera(bodyVerts[i]);
                    projVerts[i] = ProjectPoint(worldVerts[i], cx, cy, unitScale);
                }

                // Draw dim dotted rear wireframe first (full cube edges)
                int[][] edges = new int[][]
                {
                    new int[] {0,1}, new int[] {1,2}, new int[] {2,3}, new int[] {3,0},
                    new int[] {4,5}, new int[] {5,6}, new int[] {6,7}, new int[] {7,4},
                    new int[] {0,4}, new int[] {1,5}, new int[] {2,6}, new int[] {3,7}
                };
                using (Pen pBack = new Pen(ColDim, 1f))
                {
                    pBack.DashStyle = DashStyle.Dot;
                    for (int i = 0; i < edges.Length; i++)
                        g.DrawLine(pBack, projVerts[edges[i][0]], projVerts[edges[i][1]]);
                }

                // Painter's algorithm sorted faces (6 CubeSat faces)
                List<FaceInfo> faces = new List<FaceInfo>(6);
                faces.Add(MakeFace(new int[] { 4, 5, 6, 7 }, Color.FromArgb(195, 44, 36, 18), false, worldVerts)); // +Z Top Payload Deck (Gold Kapton)
                faces.Add(MakeFace(new int[] { 0, 3, 2, 1 }, Color.FromArgb(195, 16, 18, 24), false, worldVerts)); // -Z Bottom Baseplate
                faces.Add(MakeFace(new int[] { 1, 2, 6, 5 }, Color.FromArgb(195, 20, 26, 36), true, worldVerts));  // +X Front Solar Panel
                faces.Add(MakeFace(new int[] { 0, 4, 7, 3 }, Color.FromArgb(195, 13, 18, 26), true, worldVerts));  // -X Rear Solar Panel
                faces.Add(MakeFace(new int[] { 2, 3, 7, 6 }, Color.FromArgb(195, 17, 22, 32), true, worldVerts));  // +Y Right Solar Panel
                faces.Add(MakeFace(new int[] { 0, 1, 5, 4 }, Color.FromArgb(195, 14, 19, 28), true, worldVerts));  // -Y Left Solar Panel

                faces.Sort(delegate(FaceInfo a, FaceInfo b) { return a.AvgZ.CompareTo(b.AvgZ); });

                using (Pen pRail = new Pen(ColWhite, 1.9f))
                using (Pen pSolar = new Pen(Color.FromArgb(68, 185, 205, 230), 1f))
                {
                    for (int f = 0; f < faces.Count; f++)
                    {
                        FaceInfo fi = faces[f];
                        // Backface cull using 2D screen cross product
                        PointF p0 = projVerts[fi.Indices[0]];
                        PointF p1 = projVerts[fi.Indices[1]];
                        PointF p2 = projVerts[fi.Indices[2]];
                        float cross = (p1.X - p0.X) * (p2.Y - p0.Y) - (p1.Y - p0.Y) * (p2.X - p0.X);
                        if (cross >= 0) continue; // Facing away

                        PointF[] poly = new PointF[]
                        {
                            projVerts[fi.Indices[0]],
                            projVerts[fi.Indices[1]],
                            projVerts[fi.Indices[2]],
                            projVerts[fi.Indices[3]]
                        };

                        using (SolidBrush fb = new SolidBrush(fi.Fill))
                            g.FillPolygon(fb, poly);

                        // Solar cell 4x4 grid lines on side faces
                        if (fi.HasSolarGrid)
                        {
                            Vec3 b0 = bodyVerts[fi.Indices[0]];
                            Vec3 b1 = bodyVerts[fi.Indices[1]];
                            Vec3 b2 = bodyVerts[fi.Indices[2]];
                            Vec3 b3 = bodyVerts[fi.Indices[3]];
                            for (int k = 1; k <= 3; k++)
                            {
                                double t = k / 4.0;
                                PointF a1 = ProjectPoint(TransformBodyToCamera(Lerp(b0, b1, t)), cx, cy, unitScale);
                                PointF a2 = ProjectPoint(TransformBodyToCamera(Lerp(b3, b2, t)), cx, cy, unitScale);
                                g.DrawLine(pSolar, a1, a2);

                                PointF c1 = ProjectPoint(TransformBodyToCamera(Lerp(b0, b3, t)), cx, cy, unitScale);
                                PointF c2 = ProjectPoint(TransformBodyToCamera(Lerp(b1, b2, t)), cx, cy, unitScale);
                                g.DrawLine(pSolar, c1, c2);
                            }
                        }

                        g.DrawPolygon(pRail, poly);
                    }
                }

                // Deployed dipole antenna whips mounted on +Z top deck
                PointF antRoot = ProjectPoint(TransformBodyToCamera(new Vec3(0, 0, 1.0)), cx, cy, unitScale);
                PointF antTip1 = ProjectPoint(TransformBodyToCamera(new Vec3(1.05, 0.55, 1.65)), cx, cy, unitScale);
                PointF antTip2 = ProjectPoint(TransformBodyToCamera(new Vec3(-1.05, -0.55, 1.65)), cx, cy, unitScale);
                using (Pen pAnt = new Pen(Color.FromArgb(205, 212, 176, 96), 1.6f))
                {
                    g.DrawLine(pAnt, antRoot, antTip1);
                    g.DrawLine(pAnt, antRoot, antTip2);
                }

                // Universal Aerospace R/G/B Body Axes (+X Nose Red, +Y Green, +Z Up Steel-Blue)
                PointF origin = ProjectPoint(TransformBodyToCamera(new Vec3(0, 0, 0)), cx, cy, unitScale);
                PointF axX = ProjectPoint(TransformBodyToCamera(new Vec3(1.85, 0, 0)), cx, cy, unitScale);
                PointF axY = ProjectPoint(TransformBodyToCamera(new Vec3(0, 1.85, 0)), cx, cy, unitScale);
                PointF axZ = ProjectPoint(TransformBodyToCamera(new Vec3(0, 0, 1.85)), cx, cy, unitScale);

                using (Pen pX = new Pen(ColErr, 1.8f))
                using (Pen pY = new Pen(ColOk, 1.8f))
                using (Pen pZ = new Pen(ColBlue, 1.8f))
                using (SolidBrush bX = new SolidBrush(ColErr))
                using (SolidBrush bY = new SolidBrush(ColOk))
                using (SolidBrush bZ = new SolidBrush(ColBlue))
                {
                    g.DrawLine(pX, origin, axX);
                    g.DrawLine(pY, origin, axY);
                    g.DrawLine(pZ, origin, axZ);
                    g.DrawString("+X NOSE", fMicro, bX, axX.X + 3, axX.Y - 6);
                    g.DrawString("+Y", fMicro, bY, axY.X + 3, axY.Y - 6);
                    g.DrawString("+Z UP", fMicro, bZ, axZ.X + 3, axZ.Y - 11);
                }

                // Subtle corner metadata tags
                g.DrawString("BODY FRAME  1U", fMicro, bD, 10f, vp.Top + 6f);
                g.DrawString(string.Format(CultureInfo.InvariantCulture, "VIB {0:F3} Grms", _dVibRms), fMicro, bM, 10f, vp.Bottom - 18f);

                g.DrawString("DRAG TO ORBIT", fMicro, bD, new RectangleF(w - 130f, vp.Top + 6f, 120f, 14f), sfR);
                g.DrawString(string.Format(CultureInfo.InvariantCulture, "G-LOAD {0:F2} g", _dTotalG), fMicro, bM, new RectangleF(w - 130f, vp.Bottom - 18f, 120f, 14f), sfR);

                // MPU Fault overlay if sensor offline
                if (!_imuHealthy)
                {
                    RectangleF box = new RectangleF(cx - 88f, cy - 15f, 176f, 30f);
                    using (SolidBrush bg = new SolidBrush(Color.FromArgb(220, 42, 14, 14)))
                    using (Pen bp = new Pen(ColErr, 1.4f))
                    using (SolidBrush bt = new SolidBrush(ColErr))
                    {
                        g.FillRectangle(bg, box);
                        g.DrawRectangle(bp, box.X, box.Y, box.Width, box.Height);
                        StringFormat sfC = new StringFormat();
                        sfC.Alignment = StringAlignment.Center;
                        sfC.LineAlignment = StringAlignment.Center;
                        g.DrawString("MPU6050 FAULT", fSec, bt, box, sfC);
                    }
                }

                // 3) Austere 4-Cell Hairline Attitude Numeric Strip
                int stY = h - stripH;
                using (Pen pDiv = new Pen(ColLine, 1f))
                {
                    g.DrawLine(pDiv, 0, stY, w, stY);
                    float colW = w / 4f;
                    string[] labels = new string[] { "ROLL", "PITCH", "REL YAW", "RATE |w|" };
                    string[] vals = new string[]
                    {
                        string.Format(CultureInfo.InvariantCulture, "{0:+0.0;-0.0;0.0}°", _dRoll),
                        string.Format(CultureInfo.InvariantCulture, "{0:+0.0;-0.0;0.0}°", _dPitch),
                        string.Format(CultureInfo.InvariantCulture, "{0:+0.0;-0.0;0.0}°", _dYaw),
                        string.Format(CultureInfo.InvariantCulture, "{0:F1} °/s", _dRateMag)
                    };

                    for (int i = 0; i < 4; i++)
                    {
                        float x0 = i * colW;
                        if (i > 0) g.DrawLine(pDiv, x0, stY, x0, h);
                        g.DrawString(labels[i], fMicro, bM, x0 + 10f, stY + 7f);
                        g.DrawString(vals[i], fBig, bW, x0 + 10f, stY + 23f);
                    }
                }
            }
        }

        private Vec3 TransformBodyToCamera(Vec3 b)
        {
            // Apply spacecraft attitude (Z-Y-X aerospace Euler: Yaw -> Pitch -> Roll)
            // Aviation sign verified: +pitch lifts +X nose UP toward +Z
            double r = _dRoll * Math.PI / 180.0;
            double p = _dPitch * Math.PI / 180.0;
            double y = _dYaw * Math.PI / 180.0;

            // 1) Roll about X
            double cr = Math.Cos(r), sr = Math.Sin(r);
            double x1 = b.X;
            double y1 = b.Y * cr - b.Z * sr;
            double z1 = b.Y * sr + b.Z * cr;

            // 2) Pitch about Y (+pitch tips +X nose UP into +Z)
            double cp = Math.Cos(p), sp = Math.Sin(p);
            double x2 = x1 * cp - z1 * sp;
            double y2 = y1;
            double z2 = x1 * sp + z1 * cp;

            // 3) Yaw about Z
            double cy = Math.Cos(y), sy = Math.Sin(y);
            double bx = x2 * cy - y2 * sy;
            double by = x2 * sy + y2 * cy;
            double bz = z2;

            // Convert aerospace body (X=forward, Y=right, Z=up) -> camera coords (sx=X, sy=Z_up, sz=Y_depth)
            double sx = bx;
            double sy_up = bz;
            double sz = by;

            // Apply interactive camera orbit (azimuth around vertical axis, elevation tilt)
            double ca = Math.Cos(_camAz), sa = Math.Sin(_camAz);
            double cx1 = sx * ca + sz * sa;
            double cz1 = -sx * sa + sz * ca;
            double cy1 = sy_up;

            double ce = Math.Cos(_camEl), se = Math.Sin(_camEl);
            double cy2 = cy1 * ce - cz1 * se;
            double cz2 = cy1 * se + cz1 * ce;

            return new Vec3(cx1, cy2, cz2);
        }

        private static PointF ProjectPoint(Vec3 cam, float cx, float cy, float scale)
        {
            double dist = 7.2;
            double persp = dist / Math.Max(1.5, dist - cam.Z);
            return new PointF(
                cx + (float)(cam.X * scale * persp),
                cy - (float)(cam.Y * scale * persp));
        }

        private static FaceInfo MakeFace(int[] idx, Color fill, bool solar, Vec3[] verts)
        {
            FaceInfo f = new FaceInfo();
            f.Indices = idx;
            f.Fill = fill;
            f.HasSolarGrid = solar;
            f.AvgZ = 0.25 * (verts[idx[0]].Z + verts[idx[1]].Z + verts[idx[2]].Z + verts[idx[3]].Z);
            return f;
        }

        private static Vec3 Lerp(Vec3 a, Vec3 b, double t)
        {
            return new Vec3(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t, a.Z + (b.Z - a.Z) * t);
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
