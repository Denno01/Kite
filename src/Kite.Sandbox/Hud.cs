using System.Numerics;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>2D overlay: flight status, RC panel, AI panel, event log, picture-in-picture camera, help.</summary>
internal static class Hud
{
    private static readonly Color Panel = new(15, 18, 24, 200);
    private static readonly Color Text = new(235, 235, 235, 255);
    private static readonly Color Dim = new(160, 165, 175, 255);
    private static readonly Color Good = new(90, 220, 120, 255);
    private static readonly Color Bad = new(255, 80, 70, 255);
    private static readonly Color Warn = new(255, 200, 60, 255);

    private static void T(string s, int x, int y, int size = 16, Color? c = null) => Ui.Text(s, x, y, size, c ?? Text);

    public static void Draw(SandboxApp app, int w, int h)
    {
        var host = app.Host;
        var fbw = host.Fbw;
        var tel = fbw.Telemetry;
        var truth = host.World.Truth;

        // ---- top bar ---------------------------------------------------------------------------------------------
        Raylib.DrawRectangle(0, 0, w, 30, Panel);
        string sim = $"KITE  ·  {host.Scene.Title}   t = {host.Time:F1} s   x{app.TimeScale:0.###}{(app.Paused ? "   PAUSED" : "")}   camera: {app.Cam}   (F1 help · Tab map · Esc menu)";
        if (app.Scenario is { } sc) sim += $"   scenario {sc.Run.Scenario.Id}: {sc.LastActionLabel}";
        if (app.Bridge is { } br) sim += $"   external AI: rx {br.Received} rej {br.Rejected} tx {br.Sent}";
        T(sim, 10, 7, 16);

        // critical battery: the countdown before the forced landing, and what the pilot can do about it
        if (tel.Mode == FlightMode.Hold && (tel.Failsafes & FailsafeFlags.BatteryCritical) != 0 && tel.ForcedLandingInS is double cd)
        {
            string a = $"BATTERY CRITICAL - FORCED LANDING IN {cd:F0} s";
            const string hint = "pilot: sticks, MANUAL (1) or return switch (R) to land somewhere else";
            int bw = System.Math.Max(Ui.Measure(a, 24), Ui.Measure(hint, 15)) + 40;
            var r = new Rectangle((w - bw) / 2f, 90, bw, 70);
            bool blink = ((int)(Raylib.GetTime() * 2) & 1) == 0;
            Raylib.DrawRectangleRec(r, new Color(blink ? 170 : 130, 30, 30, 235));
            T(a, (int)(r.X + (bw - Ui.Measure(a, 24)) / 2), (int)r.Y + 10, 24, Color.White);
            T(hint, (int)(r.X + (bw - Ui.Measure(hint, 15)) / 2), (int)r.Y + 44, 15, Color.White);
        }

        // ---- flight panel ------------------------------------------------------------------------------------------
        int x = 10, y = 40, pw = 330;
        Raylib.DrawRectangle(x, y, pw, 330, Panel);
        T("FLY-BY-WIRE", x + 10, y + 8, 18, Dim);
        T(fbw.Mode.ToString().ToUpperInvariant(), x + 10, y + 32, 28, SandboxApp.ModeColor(fbw.Mode));
        T(fbw.Armed ? "ARMED" : "DISARMED", x + pw - 100, y + 8, 18, fbw.Armed ? Warn : Dim);
        int ly = y + 70;
        void Line(string k, string v, Color? c = null) { T(k, x + 10, ly, 16, Dim); T(v, x + 150, ly, 16, c); ly += 20; }
        Line("altitude AGL", $"{truth.AltitudeAgl:F1} m  (est {tel.AltitudeAgl:F1})");
        Line("ground speed", $"{truth.Velocity.HorizontalLength:F1} m/s  limit {tel.SpeedLimit:F0}{(tel.LowSpeedMode ? " LOW" : "")}", tel.LowSpeedMode ? Warn : null);
        Line("home / pilot", $"{tel.DistanceFromHome:F0} m / {tel.DistanceFromPilot:F0} m");
        Line("battery", $"{tel.BatteryRemaining * 100:F0} %  {tel.BatteryVoltage:F1} V" + (tel.ForcedLandingInS is double flIn ? $"  LANDS IN {flIn:F0} s" : ""),
            tel.BatteryRemaining < 0.25 || tel.ForcedLandingInS is < 60 ? Bad : tel.ForcedLandingInS is not null ? Warn : null);
        Line("RC link", tel.RcLinkOk ? "OK" : "LOST", tel.RcLinkOk ? Good : Bad);
        Line("laptop link", tel.LaptopLinkOk ? "OK" : "LOST", tel.LaptopLinkOk ? Good : Bad);
        Line("GNSS / estimator", tel.Estimator.HorizontalPositionValid ? $"OK  err {(fbw.EstimatedState.Position - truth.Position).Length:F1} m" : "NO POSITION", tel.Estimator.HorizontalPositionValid ? Good : Bad);
        Line("tilt / heading", $"{truth.Attitude.TiltAngle * MathUtil.Rad2Deg:F0} deg / {MathUtil.Wrap2Pi(truth.Yaw) * MathUtil.Rad2Deg:F0} deg");
        Line("wind", $"{host.World.WindAtVehicle.HorizontalLength:F1} m/s");
        Line("failsafes", tel.Failsafes == FailsafeFlags.None ? "none" : tel.Failsafes.ToString(), tel.Failsafes == FailsafeFlags.None ? Good : Warn);
        if (host.World.Crashed) Line("CRASH", host.World.CrashReason ?? "", Bad);
        if (tel.PreArmFailures.Length > 0 && !fbw.Armed) Line("pre-arm", tel.PreArmFailures[0], Warn);
        int viol = host.Safety.UnexpectedViolations.Count();
        Line("safety monitor", viol == 0 ? "no violation" : $"{viol} VIOLATION(S)", viol == 0 ? Good : Bad);

        // ---- RC panel ---------------------------------------------------------------------------------------------------
        y += 340;
        Raylib.DrawRectangle(x, y, pw, 140, Panel);
        var p = host.Pilot;
        T("PILOT RC", x + 10, y + 8, 18, Dim);
        string[] modes = ["1 MANUAL", "2 HOLD", "3 SHOT"];
        for (int i = 0; i < 3; i++)
        {
            bool on = (int)p.ModeSwitch == i;
            Raylib.DrawRectangle(x + 10 + i * 105, y + 32, 98, 22, on ? (i == 2 ? new Color(40, 140, 60, 255) : new Color(70, 90, 140, 255)) : new Color(50, 50, 55, 255));
            T(modes[i], x + 16 + i * 105, y + 36, 14);
        }
        T($"Enter arm:{(p.ArmSwitch ? "ON" : "off")}  R rtn:{(p.ReturnSwitch ? "ON" : "off")}  L low:{(p.LowSpeed ? "ON" : "off")}", x + 10, y + 62, 14, Text);
        T($"Shift+K KILL:{(p.KillSwitch ? "ON" : "off")}   link:{(p.LinkCut ? "CUT" : "ok")}", x + 10, y + 80, 14, p.KillSwitch || p.LinkCut ? Bad : Text);
        Stick(x + 60, y + 118, p.Yaw, p.Throttle, "W/S A/D");
        Stick(x + 200, y + 118, p.Roll, p.Pitch, "arrows");

        // ---- AI / laptop panel (right) --------------------------------------------------------------------------
        int rx = w - 500, ry = 40;
        var laptop0 = host.Laptop;
        if (app.ShowPip)
        {
            var pip = app.PipTexture.Texture;
            var tex = (Width: 480, Height: 270); // logical size; the texture itself is rendered at the physical size
            Raylib.DrawRectangle(rx - 4, ry - 4, tex.Width + 8, tex.Height + 98, Panel);
            Raylib.DrawTexturePro(pip, new Rectangle(0, 0, pip.Width, -pip.Height), new Rectangle(rx, ry, tex.Width, tex.Height), Vector2.Zero, 0, Color.White);
            if (app.RecordingTarget is string rec)
            {
                bool blink = ((int)(Raylib.GetTime() * 2) & 1) == 0;
                Raylib.DrawRectangle(rx + 6, ry + 6, Ui.Measure("REC  " + rec, 14) + 30, 24, new Color(0, 0, 0, 150));
                if (blink) Raylib.DrawCircle(rx + 17, ry + 18, 6, new Color(240, 40, 40, 255));
                T("REC  " + rec, rx + 28, ry + 10, 14, Color.White);
            }
            var gs = host.World.Gimbal;
            T($"gimbal  pitch {gs.PitchRad * MathUtil.Rad2Deg:F0}  pan {gs.YawRelRad * MathUtil.Rad2Deg:F0}  roll {gs.RollRad * MathUtil.Rad2Deg:F1} deg{(host.World.GimbalModel.AtLimit ? "  AT LIMIT" : "")}   (C hide)", rx, ry + tex.Height + 4, 14, host.World.GimbalModel.AtLimit ? Bad : Dim);
            var (rs, rh) = app.FootageRaw;
            var (es, eh) = app.FootageEis;
            bool on = host.Stabilizer.Enabled;
            T($"shake {rs:F2}/{es:F2} deg  horizon {rh:F2}/{eh:F2} deg  (gimbal/EIS)  EIS {(on ? "ON" : "off")} [E]{(host.Stabilizer.Saturated ? " CROP LIMIT" : "")}", rx, ry + tex.Height + 22, 14, on ? Good : Dim);
            // the camera: what it is recording with, and how close the picture is to the director's request
            var cs = host.World.Camera.Status;
            string res = cs.Resolution.StartsWith("3840") ? "4K" : cs.Resolution.StartsWith("1920") ? "HD" : cs.Resolution;
            string focus = cs.FocusDistanceM > 999 ? "inf" : $"{cs.FocusDistanceM:0.0} m";
            T($"CAM {res}{cs.FrameRate:0}p {cs.Profile.ToString().ToLowerInvariant()}  f/{cs.Aperture:0.0}  1/{1 / cs.ShutterS:0}  ISO {cs.Iso:0}  ND{cs.Nd:0}  {cs.FocalLengthMm:0} mm {cs.ZoomRatio:0.0}x  focus {focus}  {cs.ExposureErrorEv:+0.0;-0.0} EV{(cs.Recording ? "  REC" : "")}",
                rx, ry + tex.Height + 40, 14, System.Math.Abs(cs.ExposureErrorEv) > 0.7 ? Warn : cs.Recording ? Text : Dim);
            var cmp = host.Compliance;
            string director = laptop0.CameraOp?.Setup is null ? "director: no camera setup in this plan (F4: director's look)"
                : double.IsNaN(cmp.FramingError) ? "director: waiting for the subject in frame"
                : $"director: framing {cmp.FramingError:0.00} (RMS {cmp.FramingRms:0.00})  size {cmp.SubjectHeight * 100:0}%" +
                  (laptop0.CameraOp.DesiredHeight is double dh ? $"/{dh * 100:0}%" : "") +
                  $"  focus blur {cmp.BlurPx:0.0} px  smear {cmp.MotionBlurPx:0.0} px";
            T(director, rx, ry + tex.Height + 58, 14, laptop0.CameraOp?.Setup is null ? Dim : cmp.FramingError < 0.15 && cmp.BlurPx <= 2 ? Good : Warn);
            // who has the zoom: the operator (Z/X), or the AI and what it is doing with it
            string zoom = laptop0.OperatorHoldsZoom ? "zoom: OPERATOR  (Z/X in/out, Shift+Z gives it back to the AI)"
                : laptop0.CameraOp?.ZoomState is string zs ? $"zoom: AI, {zs}  (Z/X to take it)" : "zoom: free  (Z/X to zoom)";
            T(zoom, rx, ry + tex.Height + 76, 14, laptop0.OperatorHoldsZoom ? Warn : Dim);
            ry += tex.Height + 104;
        }
        Raylib.DrawRectangle(rx - 4, ry, 488, 222, Panel);
        T("LAPTOP / AI", rx + 6, ry + 8, 18, Dim);
        var laptop = host.Laptop;
        {
            // operator dashboard button: dismiss warnings and resume the paused shot
            var btn = new Rectangle(rx + 206, ry + 5, 272, 22);
            app.ResumeButton = btn;
            bool hot = laptop.Paused && !laptop.ResumePending;
            var mp = Raylib.GetMousePosition();
            bool hover = mp.X >= btn.X && mp.X <= btn.X + btn.Width && mp.Y >= btn.Y && mp.Y <= btn.Y + btn.Height;
            Raylib.DrawRectangleRec(btn, hot ? new Color(200, 120, 30, hover ? 255 : 220) : new Color(55, 60, 72, hover ? 255 : 220));
            T(laptop.ResumePending ? "RESUMING..." : "CLEAR WARNINGS & RESUME [F11]", (int)btn.X + 8, (int)btn.Y + 4, 14, hot ? Color.White : Text);
        }
        string plan = laptop.ActivePlan is { } ap ? $"{ap.Name} [{laptop.Shot?.SegmentIndex + 1}/{ap.Segments.Length}] {laptop.ShotStatus}" : (app.Bridge is null ? "no shot (F5-F9)" : "external AI");
        T(Clip("shot: " + plan, 56), rx + 6, ry + 32, 16, laptop.Paused ? Warn : laptop.Shot?.Searching == true ? Warn : Text);
        string track = laptop.LastTrack is { } tr ? $"{host.Laptop.Tracker.Describe} · conf {tr.Confidence:F2}" + (laptop.LastBystanders is { Length: > 0 } by ? $" · {by.Length} bystander{(by.Length == 1 ? "" : "s")}" : "") : "-";
        T("tracker: " + track, rx + 6, ry + 54, 16, host.Laptop.Tracker.Detecting ? Good : Dim);
        if (tel.LastVerdict is { } v && v.Time > app.WarningsClearedAt)
        {
            var c = v.Kind switch { VerdictKind.Accepted => Good, VerdictKind.Modified => Warn, _ => Bad };
            string detail = v.Kind == VerdictKind.Rejected ? $"{v.Reject} {v.Detail}"
                : v.Constraints.HasFlag(ConstraintFlags.CameraLimit) ? v.Detail ?? "camera request clipped"
                : v.Constraints == ConstraintFlags.None ? "executed as requested" : "clipped: " + v.Constraints;
            T($"last verdict: {v.Source} #{v.Sequence} {v.Kind}", rx + 6, ry + 76, 16, c);
            T(Clip(detail, 60), rx + 6, ry + 96, 14, c);
        }
        T(Clip(tel.StatusText ?? "", 40), rx + 6, ry + 122, 14, tel.Mode == FlightMode.EmergencyLand ? Bad : Dim);
        {
            // operator dashboard button: forced landing in place
            var fl = new Rectangle(rx + 318, ry + 117, 160, 24);
            app.ForceLandButton = fl;
            var mp = Raylib.GetMousePosition();
            bool hover = mp.X >= fl.X && mp.X <= fl.X + fl.Width && mp.Y >= fl.Y && mp.Y <= fl.Y + fl.Height;
            bool active = tel.Mode == FlightMode.EmergencyLand;
            Raylib.DrawRectangleRec(fl, new Color(active ? 120 : 190, 40, 40, hover ? 255 : 215));
            T(active ? "FORCED LANDING" : "FORCE LAND [Shift+G]", (int)fl.X + 8, (int)fl.Y + 5, 14, Color.White);
        }
        {
            // operator dashboard: take-off with its target height, land / abort landing
            var mp = Raylib.GetMousePosition();
            bool Over(Rectangle r) => mp.X >= r.X && mp.X <= r.X + r.Width && mp.Y >= r.Y && mp.Y <= r.Y + r.Height;
            bool onGround = tel.Mode == FlightMode.Idle && host.World.OnGround;
            var tk = new Rectangle(rx + 6, ry + 151, 150, 24);
            var dn = new Rectangle(rx + 162, ry + 151, 26, 24);
            var up = new Rectangle(rx + 256, ry + 151, 26, 24);
            var ld = new Rectangle(rx + 318, ry + 151, 160, 24);
            app.TakeoffButton = tk; app.AltitudeDownButton = dn; app.AltitudeUpButton = up; app.LandButton = ld;
            Raylib.DrawRectangleRec(tk, onGround ? new Color(40, 120, 70, Over(tk) ? 255 : 220) : new Color(50, 55, 62, 200));
            T(app.LaunchPending && onGround ? "TAKING OFF..." : "TAKE OFF [T]", (int)tk.X + 8, (int)tk.Y + 5, 14, onGround ? Color.White : Dim);
            foreach (var (r, s) in new[] { (dn, "-"), (up, "+") })
            {
                Raylib.DrawRectangleRec(r, new Color(55, 60, 72, Over(r) ? 255 : 220));
                T(s, (int)r.X + 9, (int)r.Y + 4, 16, Text);
            }
            string alt = $"{app.TakeoffAltitudeM:F0} m";
            T(alt, (int)(dn.X + dn.Width + (up.X - dn.X - dn.Width - Ui.Measure(alt, 15)) / 2), (int)tk.Y + 4, 15, Text);
            bool landing = tel.Mode == FlightMode.Land && !host.World.OnGround;
            Raylib.DrawRectangleRec(ld, landing ? new Color(200, 140, 30, Over(ld) ? 255 : 220) : new Color(55, 60, 72, Over(ld) ? 255 : 220));
            T(landing ? "ABORT LANDING [G]" : "LAND [G]", (int)ld.X + 8, (int)ld.Y + 5, 14, landing ? Color.White : Text);
        }
        // operator dashboard: emergency kill (held 1 s), whenever the motors run
        if (KillButton.Draw("hud", new Rectangle(rx + 6, ry + 185, 472, 28), tel.Armed, tel.Mode == FlightMode.Terminated, 14)) app.Kill();
        app.Wind.Draw(host, rx, ry + 230);

        // ---- event log ---------------------------------------------------------------------------------------------
        var log = app.Log;
        int n = System.Math.Min(9, log.Count);
        int ey = h - 20 - n * 18;
        Raylib.DrawRectangle(x, ey - 8, 760, n * 18 + 14, Panel);
        for (int i = 0; i < n; i++)
        {
            var e = log[log.Count - n + i];
            var c = e.Severity switch { EventSeverity.Critical => Bad, EventSeverity.Warning => Warn, EventSeverity.Notice => Text, _ => Dim };
            T($"{e.Time,7:F1}  {e.Category,-9} {Clip(e.Message, 80)}", x + 8, ey + i * 18, 14, c);
        }

        // ---- scenario results / banner -------------------------------------------------------------------------
        if (app.ScenarioChecks is { } checks)
        {
            int cy = 190, cx = w / 2 - 330;
            Raylib.DrawRectangle(cx, cy, 660, 30 + checks.Count * 20, Panel);
            T("SCENARIO CHECKS", cx + 10, cy + 6, 16, Dim);
            for (int i = 0; i < checks.Count; i++)
                T($"{(checks[i].Passed ? "PASS" : "FAIL")}  {Clip(checks[i].Name, 40)}: {Clip(checks[i].Measured, 30)}", cx + 10, cy + 28 + i * 20, 14, checks[i].Passed ? Good : Bad);
        }
        if (app.BannerText is { Length: > 0 } b)
        {
            int bw = Raylib.MeasureText(b, 20) + 30;
            Raylib.DrawRectangle(w / 2 - bw / 2, 44, bw, 34, new Color(0, 0, 0, 170));
            T(b, w / 2 - bw / 2 + 15, 51, 20, Warn);
        }
        if (app.ShowHelp) Help(w, h);
    }

    private static void Stick(int cx, int cy, double x, double y, string label)
    {
        Raylib.DrawRectangleLines(cx - 22, cy - 22, 44, 44, Dim);
        Raylib.DrawCircle(cx + (int)(x * 20), cy - (int)(y * 20), 5, Warn);
        T(label, cx + 28, cy - 6, 12, Dim);
    }

    private static string Clip(string s, int n) => s.Length <= n ? s : s[..(n - 1)] + "...";

    private static void Help(int w, int h)
    {
        string[] lines =
        [
            "PILOT (RC, Mode 2)            W/S throttle  A/D yaw  arrows pitch/roll (gamepad sticks also work)",
            "  1 / 2 / 3  mode switch MANUAL / HOLD / SHOT (SHOT = AI authority enabled)",
            "  Enter      arm switch (arm only on the ground; disarm only when landed)",
            "  R          return-home switch     L   low-speed switch (3 m/s)     Shift+K   KILL switch",
            "  Moving any stick in an automatic mode gives control to the pilot.",
            "OPERATOR (dashboard)          T take off   G land   Shift+G FORCE LAND   H return home   Space hold   Y traffic   KILL: hold the red bar 1 s",
            "  F3 WRITTEN BRIEF: the map opens with a request box; describe the shots in words, a local model draws the route",
            "  F4 director's look (camera suite)   F5 follow car   F6 orbit hiker   F7 dolly   F8 reveal   F9 brief example   F10 stop shot",
            "  F11 (or the button) clear warnings and resume the paused shot",
            "  Z / X (hold) zoom in / out: the operator takes the zoom from the AI     Shift+Z gives the zoom back to the AI",
            "MAP PLANNER     Tab or M: full-screen map, waypoints and targets to record, FLY MISSION.  Esc: boot menu",
            "FAULTS (Ctrl+)  1 laptop link  2 RC link  3 GNSS  4 gust  5 battery 20%  6 motor damage",
            "                7 AI asks 200 m  8 AI target outside fence  9 mag disturbance  B blind camera  0 clear all",
            "SIMULATION      P pause   +/- time scale   V camera (chase, orbit, pilot view, top, gimbal)   E image stabilisation",
            "                right mouse drag = orbit camera, wheel = zoom   C picture-in-picture   N vision panel   I decisions   F2 drone size",
            "                Backspace reset   Esc/close window to quit",
            "WIND            drag the compass (direction the wind comes FROM) and the speed/gust sliders, live",
            "Typical flight: Enter (arm), T (take off), 3 (enable AI), F5 (follow the red car).",
        ];
        int bw = 860, bh = lines.Length * 22 + 40;
        int x = w / 2 - bw / 2, y = h / 2 - bh / 2;
        Raylib.DrawRectangle(x, y, bw, bh, new Color(10, 12, 16, 235));
        T("KITE SANDBOX - CONTROLS", x + 20, y + 12, 20, Warn);
        for (int i = 0; i < lines.Length; i++) T(lines[i], x + 20, y + 42 + i * 22, 16);
    }
}
