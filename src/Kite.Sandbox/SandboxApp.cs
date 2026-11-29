using System.Numerics;
using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Link;
using Kite.Shots;
using Kite.Simulation;
using Kite.Testbed;
using Kite.Testbed.Scenarios;
using Raylib_cs;

namespace Kite.Sandbox;

public sealed record SandboxOptions
{
    public string? ScenarioId { get; init; }
    public bool ExternalAi { get; init; }
    public string? KeyHex { get; init; }
    public int Seed { get; init; } = 1;
    public string? ScreenshotPath { get; init; }
    public double ScreenshotAtS { get; init; } = 40;
    public string ScreenshotCamera { get; init; } = "chase";
    public double WindMps { get; init; }
    /// <summary>Pilot arms automatically at 2.5 s and selects the given RC mode (unattended tests).</summary>
    public string? AutoArmMode { get; init; }
}

internal enum CamMode { Chase, Orbit, Pilot, TopDown, Gimbal }

/// <summary>Interactive 3D software-in-the-loop sandbox.</summary>
internal sealed class SandboxApp : IDisposable
{
    private readonly SandboxOptions _opt;
    private SimulationHost _host = null!;
    private ScenarioExecutor? _scenario;
    private UdpBridge? _bridge;
    private bool _paused;
    private double _timeScale = 1;
    private CamMode _cam = CamMode.Chase;
    private float _orbitYaw = 0.8f, _orbitPitch = 0.45f, _orbitDist = 35f;
    private bool _help;
    private bool _pip = true;
    private float _droneScale = 3f;
    private readonly Queue<Vec3> _trail = new();
    private double _nextTrail;
    private double _nextFootage;
    /// <summary>Shake and horizon RMS (deg) over the last 5 s window, gimbal only and after EIS.</summary>
    internal (double Shake, double Horizon) FootageRaw { get; private set; }
    internal (double Shake, double Horizon) FootageEis { get; private set; }
    private readonly List<FlightEvent> _log = new();
    private int _logSeen;
    private RenderTexture2D _pipTex;
    private string _banner = "";
    private double _bannerUntil;
    private IReadOnlyList<CheckResult>? _scenarioChecks;
    private string? _trackedId;
    internal WindPanel Wind { get; } = new();
    /// <summary>Verdicts and events older than this were dismissed by the operator (F11 / CLEAR button).</summary>
    internal double WarningsClearedAt { get; private set; } = double.NegativeInfinity;
    /// <summary>Screen rectangle of the "clear warnings and resume" button, set by the HUD.</summary>
    internal Rectangle ResumeButton { get; set; }
    internal Rectangle ForceLandButton { get; set; }

    public SandboxApp(SandboxOptions options) => _opt = options;

    // ==================================================================================================================
    public void Run()
    {
        bool shot = _opt.ScreenshotPath is not null;
        Raylib.SetConfigFlags(shot ? ConfigFlags.HiddenWindow : ConfigFlags.ResizableWindow | ConfigFlags.Msaa4xHint | ConfigFlags.VSyncHint);
        Raylib.InitWindow(1600, 900, "Kite sandbox - fly-by-wire software-in-the-loop");
        Raylib.SetTargetFPS(60);
        Raylib.SetExitKey(KeyboardKey.Null);
        _pipTex = Raylib.LoadRenderTexture(480, 270);
        Reset();

        if (shot)
        {
            RunScreenshot();
        }
        else
        {
            while (!Raylib.WindowShouldClose())
            {
                double dt = System.Math.Min(Raylib.GetFrameTime(), 0.1);
                HandleInput(dt);
                AutoArm();
                if (!_paused) Advance(dt * _timeScale);
                RenderPip();
                Raylib.BeginDrawing();
                DrawFrame();
                Raylib.EndDrawing();
            }
        }
        Raylib.UnloadRenderTexture(_pipTex);
        Raylib.CloseWindow();
    }

    private void RunScreenshot()
    {
        _cam = Enum.TryParse<CamMode>(_opt.ScreenshotCamera, true, out var c) ? c : CamMode.Chase;
        double target = _opt.ScreenshotAtS;
        var clock = System.Diagnostics.Stopwatch.StartNew();
        while (_host.Time < target && !(_scenario?.Finished ?? false))
        {
            AutoArm();
            Advance(0.05);
            // with an external AI the simulation must run in real time
            if (_bridge is not null) { double ahead = _host.Time - clock.Elapsed.TotalSeconds; if (ahead > 0) Thread.Sleep((int)(ahead * 1000)); }
        }
        int w = 1600, h = 900;
        var rt = Raylib.LoadRenderTexture(w, h);
        for (int i = 0; i < 3; i++)
        {
            RenderPip();
            Raylib.BeginTextureMode(rt);
            DrawFrame(w, h);
            Raylib.EndTextureMode();
        }
        var img = Raylib.LoadImageFromTexture(rt.Texture);
        Raylib.ImageFlipVertical(ref img);
        Raylib.ExportImage(img, _opt.ScreenshotPath!);
        Raylib.UnloadImage(img);
        Raylib.UnloadRenderTexture(rt);
        Console.WriteLine($"screenshot at t={_host.Time:F1}s -> {_opt.ScreenshotPath} (mode {_host.Fbw.Mode})");
    }

    private void Reset()
    {
        _autoArmed = false;
        _bridge?.Dispose();
        _bridge = null;
        _trail.Clear();
        _nextTrail = _nextFootage = 0;
        _log.Clear();
        _logSeen = 0;
        _scenarioChecks = null;
        _trackedId = null;
        if (_opt.ScenarioId is string id && ScenarioLibrary.Find(id) is Scenario sc)
        {
            var (host, _, exec) = ScenarioRunner.Prepare(sc, _opt.Seed);
            _host = host;
            _scenario = exec;
            Banner($"Scenario {sc.Id}: {sc.Title}");
        }
        else
        {
            var cfg = new HostConfig { Seed = _opt.Seed };
            if (_opt.WindMps > 0) cfg = cfg with { Simulation = new SimulationConfig { Wind = WindSpec.From(_opt.WindMps, 250, _opt.WindMps / 4) } };
            _host = new SimulationHost(cfg);
            _scenario = null;
            Banner("Free flight. F1 = help. Enter = arm, T = take off, 3 = AI authority, F5..F9 = shots.");
        }
        if (_opt.ExternalAi)
        {
            try
            {
                _bridge = new UdpBridge(_host, security: _opt.KeyHex is null ? null : LinkSecurity.FromHex(_opt.KeyHex));
                Banner($"External AI bridge listening on UDP {_bridge.DronePort}, replies to 14551");
            }
            catch (Exception ex) { Banner("UDP bridge failed: " + ex.Message); }
        }
    }

    private bool _autoArmed;

    private void AutoArm()
    {
        if (_opt.AutoArmMode is null || _autoArmed || _host.Time < 2.5) return;
        _autoArmed = true;
        _host.Pilot.ModeSwitch = Enum.TryParse<RcModeSwitch>(_opt.AutoArmMode, true, out var m) ? m : RcModeSwitch.Shot;
        _host.Pilot.ArmSwitch = true;
        Banner($"auto-arm, RC mode switch {_host.Pilot.ModeSwitch}");
    }

    private void Banner(string text, double seconds = 6)
    {
        _banner = text;
        _bannerUntil = Raylib.GetTime() + seconds;
    }

    private void Advance(double seconds)
    {
        _bridge?.Pump();
        if (_scenario is not null)
        {
            _scenario.Advance(seconds);
            if (_scenario.Finished && _scenarioChecks is null)
            {
                _scenarioChecks = _scenario.EvaluateChecks();
                Banner("Scenario finished: " + (_scenarioChecks.All(c => c.Passed) && !_host.Safety.UnexpectedViolations.Any() ? "PASS" : "FAIL"), 15);
            }
        }
        else
        {
            _host.Advance(seconds);
        }
        _trackedId = _host.Laptop.ActivePlan?.SubjectId;

        var events = _host.Recorder.Events;
        for (; _logSeen < events.Count; _logSeen++) _log.Add(events[_logSeen]);
        if (_log.Count > 200) _log.RemoveRange(0, _log.Count - 200);

        if (_host.Time >= _nextFootage)
        {
            _nextFootage = _host.Time + 5;
            FootageRaw = (_host.RawFootage.JitterRmsDeg, _host.RawFootage.HorizonRmsDeg);
            FootageEis = (_host.StabilizedFootage.JitterRmsDeg, _host.StabilizedFootage.HorizonRmsDeg);
            _host.RawFootage.Reset();
            _host.StabilizedFootage.Reset();
        }

        if (_host.Time >= _nextTrail)
        {
            _nextTrail = _host.Time + 0.1;
            _trail.Enqueue(_host.World.Truth.Position);
            while (_trail.Count > 900) _trail.Dequeue();
        }
    }

    // ==================================================================================================================
    // input
    // ==================================================================================================================

    private double _kRoll, _kPitch, _kYaw, _kThr;

    private void HandleInput(double dt)
    {
        bool ctrl = Raylib.IsKeyDown(KeyboardKey.LeftControl) || Raylib.IsKeyDown(KeyboardKey.RightControl);
        bool shift = Raylib.IsKeyDown(KeyboardKey.LeftShift) || Raylib.IsKeyDown(KeyboardKey.RightShift);
        var pilot = _host.Pilot;
        var laptop = _host.Laptop;
        bool P(KeyboardKey k) => Raylib.IsKeyPressed(k);

        // ---- simulation -----------------------------------------------------------------------------------------
        if (P(KeyboardKey.F1)) _help = !_help;
        if (P(KeyboardKey.P)) _paused = !_paused;
        if (P(KeyboardKey.Equal) || P(KeyboardKey.KpAdd)) _timeScale = System.Math.Min(16, _timeScale * 2);
        if (P(KeyboardKey.Minus) || P(KeyboardKey.KpSubtract)) _timeScale = System.Math.Max(0.125, _timeScale / 2);
        if (P(KeyboardKey.Backspace)) { Reset(); return; }
        if (P(KeyboardKey.V)) _cam = (CamMode)(((int)_cam + 1) % 5);
        if (P(KeyboardKey.C)) _pip = !_pip;
        if (P(KeyboardKey.F2)) _droneScale = _droneScale > 1 ? 1 : 3;
        if (P(KeyboardKey.E)) { _host.Stabilizer.Enabled = !_host.Stabilizer.Enabled; Banner("Electronic image stabilisation " + (_host.Stabilizer.Enabled ? "ON" : "OFF")); }

        if (!ctrl)
        {
            // ---- pilot RC switches --------------------------------------------------------------------------------
            if (P(KeyboardKey.One)) { pilot.ModeSwitch = RcModeSwitch.Manual; Banner("RC mode switch: MANUAL"); }
            if (P(KeyboardKey.Two)) { pilot.ModeSwitch = RcModeSwitch.Hold; Banner("RC mode switch: HOLD"); }
            if (P(KeyboardKey.Three)) { pilot.ModeSwitch = RcModeSwitch.Shot; Banner("RC mode switch: SHOT (AI authority enabled)"); }
            if (P(KeyboardKey.Enter)) { pilot.ArmSwitch = !pilot.ArmSwitch; Banner("RC arm switch " + (pilot.ArmSwitch ? "ON" : "OFF")); }
            if (P(KeyboardKey.K) && shift) { pilot.KillSwitch = !pilot.KillSwitch; Banner("RC KILL switch " + (pilot.KillSwitch ? "ON" : "OFF")); }
            if (P(KeyboardKey.R)) { pilot.ReturnSwitch = !pilot.ReturnSwitch; Banner("RC return switch " + (pilot.ReturnSwitch ? "ON" : "OFF")); }
            if (P(KeyboardKey.L)) { pilot.LowSpeed = !pilot.LowSpeed; Banner("RC low-speed switch " + (pilot.LowSpeed ? "ON" : "OFF")); }

            // ---- operator dashboard -------------------------------------------------------------------------------
            if (P(KeyboardKey.T)) { laptop.SendCommand(CommandType.Takeoff, 12); Banner("Operator: take off to 12 m"); }
            if (P(KeyboardKey.G) && !shift) { laptop.SendCommand(CommandType.Land); Banner("Operator: land"); }
            if (P(KeyboardKey.G) && shift) ForceLand();
            if (P(KeyboardKey.H)) { laptop.SendCommand(CommandType.ReturnHome); Banner("Operator: return home"); }
            if (P(KeyboardKey.Space)) { laptop.SendCommand(CommandType.Hold); Banner("Operator: hold"); }
            if (P(KeyboardKey.Y)) { laptop.SendCommand(CommandType.TrafficAvoid); Banner("Operator: manned traffic, descend"); }
            if (P(KeyboardKey.F5)) StartPlan(ShotLibrary.Follow("red-car", 15, 12));
            if (P(KeyboardKey.F6)) StartPlan(ShotLibrary.Orbit("hiker", 20, 12, 12));
            if (P(KeyboardKey.F7)) StartPlan(ShotLibrary.Dolly("hiker", 40, 12, 2, 10));
            if (P(KeyboardKey.F8)) StartPlan(ShotLibrary.Reveal("hiker", 25));
            if (P(KeyboardKey.F9)) StartPlan(ShotLibrary.ExampleFromBrief());
            if (P(KeyboardKey.F10)) { laptop.StopShot(); Banner("Operator: stop shot"); }
            if (P(KeyboardKey.F11)) ClearWarningsAndResume();
        }
        else
        {
            // ---- fault injection ----------------------------------------------------------------------------------
            var f = _host.World.Faults;
            if (P(KeyboardKey.One)) { laptop.LinkCut = !laptop.LinkCut; Banner("FAULT laptop link " + (laptop.LinkCut ? "CUT" : "restored")); }
            if (P(KeyboardKey.Two)) { pilot.LinkCut = !pilot.LinkCut; Banner("FAULT RC link " + (pilot.LinkCut ? "CUT" : "restored")); }
            if (P(KeyboardKey.Three)) { f.GnssOutage = !f.GnssOutage; Banner("FAULT GNSS " + (f.GnssOutage ? "OUTAGE" : "restored")); }
            if (P(KeyboardKey.Four)) { f.ExtraWind = f.ExtraWind == Vec3.Zero ? new Vec3(0, 10, 0) : Vec3.Zero; Banner("FAULT gust " + (f.ExtraWind == Vec3.Zero ? "off" : "+10 m/s from the west")); }
            if (P(KeyboardKey.Five)) { _host.World.ForceBatteryRemaining(0.2); Banner("FAULT battery set to 20 %"); }
            if (P(KeyboardKey.Six)) { f.MotorEfficiency[0] = f.MotorEfficiency[0] < 1 ? 1 : 0.7; Banner("FAULT motor 1 efficiency " + f.MotorEfficiency[0]); }
            if (P(KeyboardKey.Seven)) { laptop.SendObjective(new MotionObjective { Position = new Vec3(0, 0, -200) }); Banner("HOSTILE: AI asks for 200 m altitude"); }
            if (P(KeyboardKey.Eight)) { laptop.SendObjective(new MotionObjective { Position = new Vec3(0, -400, -20) }); Banner("HOSTILE: AI target outside the geofence"); }
            if (P(KeyboardKey.B)) { f.TrackerOcclusion = !f.TrackerOcclusion; Banner("FAULT subject " + (f.TrackerOcclusion ? "HIDDEN from the camera (occlusion)" : "visible again")); }
            if (P(KeyboardKey.Nine)) { f.MagDisturbance = f.MagDisturbance == Vec3.Zero ? new Vec3(0.2, 0.1, 0) : Vec3.Zero; Banner("FAULT magnetometer disturbance"); }
            if (P(KeyboardKey.Zero)) { f.Clear(); laptop.LinkCut = false; pilot.LinkCut = false; Banner("All faults cleared"); }
        }

        // ---- sticks (Mode 2): keyboard with spring return, gamepad when connected --------------------------------
        double rate = 2.5 * dt;
        double Ramp(double v, bool neg, bool pos) => pos ? System.Math.Min(1, v + rate) : neg ? System.Math.Max(-1, v - rate) : MathUtil.MoveTowards(v, 0, rate * 2);
        _kThr = Ramp(_kThr, Raylib.IsKeyDown(KeyboardKey.S), Raylib.IsKeyDown(KeyboardKey.W));
        _kYaw = Ramp(_kYaw, Raylib.IsKeyDown(KeyboardKey.A), Raylib.IsKeyDown(KeyboardKey.D));
        _kPitch = Ramp(_kPitch, Raylib.IsKeyDown(KeyboardKey.Down), Raylib.IsKeyDown(KeyboardKey.Up));
        _kRoll = Ramp(_kRoll, Raylib.IsKeyDown(KeyboardKey.Left), Raylib.IsKeyDown(KeyboardKey.Right));
        double roll = _kRoll, pitch = _kPitch, yaw = _kYaw, thr = _kThr;
        if (Raylib.IsGamepadAvailable(0))
        {
            double G(GamepadAxis a) { double v = Raylib.GetGamepadAxisMovement(0, a); return System.Math.Abs(v) > 0.08 ? v : 0; }
            double gy = G(GamepadAxis.LeftX), gt = -G(GamepadAxis.LeftY), gr = G(GamepadAxis.RightX), gp = -G(GamepadAxis.RightY);
            if (gy != 0) yaw = gy;
            if (gt != 0) thr = gt;
            if (gr != 0) roll = gr;
            if (gp != 0) pitch = gp;
        }
        if (_scenario is null || System.Math.Max(System.Math.Max(System.Math.Abs(roll), System.Math.Abs(pitch)), System.Math.Max(System.Math.Abs(yaw), System.Math.Abs(thr))) > 0.01)
            pilot.SetSticks(roll, pitch, yaw, thr);

        // ---- dashboard button and wind panel (mouse) ------------------------------------------------------------------
        var mouse = Raylib.GetMousePosition();
        var rb = ResumeButton;
        if (Raylib.IsMouseButtonPressed(MouseButton.Left) && mouse.X >= rb.X && mouse.X <= rb.X + rb.Width && mouse.Y >= rb.Y && mouse.Y <= rb.Y + rb.Height)
            ClearWarningsAndResume();
        var fb = ForceLandButton;
        if (Raylib.IsMouseButtonPressed(MouseButton.Left) && mouse.X >= fb.X && mouse.X <= fb.X + fb.Width && mouse.Y >= fb.Y && mouse.Y <= fb.Y + fb.Height)
            ForceLand();
        Wind.HandleInput(_host);

        // ---- orbit camera -------------------------------------------------------------------------------------------
        if (Raylib.IsMouseButtonDown(MouseButton.Right))
        {
            var d = Raylib.GetMouseDelta();
            _orbitYaw -= d.X * 0.005f;
            _orbitPitch = System.Math.Clamp(_orbitPitch + d.Y * 0.005f, 0.05f, 1.5f);
            if (_cam != CamMode.Orbit) _cam = CamMode.Orbit;
        }
        float wheel = Raylib.GetMouseWheelMove();
        if (wheel != 0) _orbitDist = System.Math.Clamp(_orbitDist * (1 - wheel * 0.1f), 4, 600);
    }

    /// <summary>Operator dashboard: dismiss the warnings on screen and resume the paused shot, if any.</summary>
    private void ClearWarningsAndResume()
    {
        _log.Clear();
        WarningsClearedAt = _host.Time;
        if (_bridge is not null) { Banner("Warnings cleared (external AI mode: the external process resumes its shot)"); return; }
        bool resuming = _host.Laptop.ResumeShot();
        Banner(resuming ? "Operator: warnings cleared, resuming the shot (needs RC switch in SHOT)" : "Operator: warnings cleared (no paused shot to resume)");
    }

    /// <summary>Operator dashboard: forced landing in place, whatever the wind. Only the pilot can take over afterwards.</summary>
    private void ForceLand()
    {
        _host.Laptop.SendCommand(CommandType.ForceLand);
        Banner("Operator: FORCED LANDING - descending in place, drifting with the wind if needed (pilot sticks take over)");
    }

    private void StartPlan(ShotPlan plan)
    {
        if (_bridge is not null) { Banner("External AI mode: shots come from the external process"); return; }
        _host.Laptop.StartShot(plan);
        Banner($"Operator: start shot '{plan.Name}' (needs RC switch in SHOT and the drone holding in flight)");
    }

    // ==================================================================================================================
    // rendering
    // ==================================================================================================================

    private Camera3D MainCamera(int w, int h)
    {
        var t = _host.World.Truth;
        var p = R.V(t.Position);
        var up = Vector3.UnitY;
        switch (_cam)
        {
            case CamMode.Chase:
            {
                var back = R.V(Frames.HeadingVector(t.Yaw)) * -14f;
                return new Camera3D(p + back + new Vector3(0, 5, 0), p, up, 55, CameraProjection.Perspective);
            }
            case CamMode.Pilot:
            {
                var eye = R.V(_host.FlightControlConfig.Site.PilotPosition) + new Vector3(0, 1.7f, 0);
                double dist = (t.Position - _host.FlightControlConfig.Site.PilotPosition).Length;
                float fov = (float)System.Math.Clamp(2 * System.Math.Atan(8 / System.Math.Max(dist, 1)) * MathUtil.Rad2Deg, 8, 60);
                return new Camera3D(eye, p, up, fov, CameraProjection.Perspective);
            }
            case CamMode.TopDown:
                return new Camera3D(p + new Vector3(0, 160, 0.01f), p, new Vector3(0, 0, -1), 60, CameraProjection.Perspective);
            case CamMode.Gimbal:
                return GimbalCamera();
            default:
            {
                var off = new Vector3(MathF.Cos(_orbitYaw) * MathF.Cos(_orbitPitch), MathF.Sin(_orbitPitch), MathF.Sin(_orbitYaw) * MathF.Cos(_orbitPitch)) * _orbitDist;
                return new Camera3D(p + off, p, up, 50, CameraProjection.Perspective);
            }
        }
    }

    private Camera3D GimbalCamera()
    {
        // what the viewer sees: the real gimbal camera, through electronic stabilisation when enabled
        var w = _host.World;
        var eis = _host.Stabilizer;
        var att = eis.Enabled ? eis.Output : w.CameraAttitude;
        double fov = eis.Enabled ? eis.OutputVerticalFovDeg : w.Config.Camera.VerticalFovDeg;
        var pos = w.CameraPosition;
        var fwd = att.Rotate(Vec3.UnitX);
        var upv = att.Rotate(-Vec3.UnitZ);
        return new Camera3D(R.V(pos), R.V(pos + fwd * 10), R.V(upv), (float)fov, CameraProjection.Perspective);
    }

    private void RenderPip()
    {
        if (!_pip) return;
        Raylib.BeginTextureMode(_pipTex);
        Raylib.ClearBackground(new Color(150, 190, 230, 255));
        Raylib.BeginMode3D(GimbalCamera());
        DrawScene(false);
        Raylib.EndMode3D();
        // thirds grid
        int w = _pipTex.Texture.Width, h = _pipTex.Texture.Height;
        var gc = new Color(255, 255, 255, 70);
        Raylib.DrawLine(w / 3, 0, w / 3, h, gc); Raylib.DrawLine(2 * w / 3, 0, 2 * w / 3, h, gc);
        Raylib.DrawLine(0, h / 3, w, h / 3, gc); Raylib.DrawLine(0, 2 * h / 3, w, 2 * h / 3, gc);
        Raylib.EndTextureMode();
    }

    private void DrawScene(bool overlays)
    {
        var scene = _host.Scene;
        WorldRenderer.Ground(scene);
        WorldRenderer.Obstacles(scene);
        WorldRenderer.Subjects(_host.World.Subjects, overlays ? _trackedId : null);
        WorldRenderer.Drone(_host.World, overlays ? _droneScale : 1, ModeColor(_host.Fbw.Mode));
        if (!overlays) return;

        // trail, reference, target, return path
        Vector3? prev = null;
        foreach (var p in _trail)
        {
            var v = R.V(p);
            if (prev is Vector3 pv) Raylib.DrawLine3D(pv, v, new Color(255, 255, 255, 140));
            prev = v;
        }
        var tel = _host.Fbw.Telemetry;
        if (_host.Fbw.Armed)
        {
            Raylib.DrawSphere(R.V(_host.Fbw.CurrentReference.Position), 0.35f, Color.Yellow);
            if (tel.ActiveTarget is Vec3 at)
            {
                Raylib.DrawSphereWires(R.V(at), 0.8f, 6, 6, Color.Magenta);
                Raylib.DrawLine3D(R.V(_host.World.Truth.Position), R.V(at), R.A(Color.Magenta, 0.5f));
            }
            if (_host.Laptop.LastObjectiveSent?.Position is Vec3 raw && _host.Fbw.Mode == FlightMode.Shot)
                Raylib.DrawSphereWires(R.V(raw), 0.5f, 6, 6, Color.SkyBlue);
            var path = _host.Fbw.ReturnPath;
            if (_host.Fbw.Mode == FlightMode.ReturnHome && path.Count > 0)
            {
                var last = R.V(_host.World.Truth.Position);
                foreach (var wp in path)
                {
                    var v = R.V(wp, _host.World.Truth.AltitudeAgl);
                    Raylib.DrawLine3D(last, v, Color.Lime);
                    Raylib.DrawSphere(v, 0.6f, Color.Lime);
                    last = v;
                }
            }
        }
        var wind = _host.World.WindAtVehicle;
        if (wind.Length > 0.3)
        {
            var p0 = R.V(_host.World.Truth.Position) + new Vector3(0, 3, 0);
            Raylib.DrawLine3D(p0, p0 + R.V(wind) * 0.8f, Color.SkyBlue);
        }
        WorldRenderer.Envelope(_host.FlightControlConfig.Site, _host.FlightControlConfig.Limits.MaxDistanceFromPilot, _host.FlightControlConfig.Limits.MaxAltitudeAgl);
    }

    private void DrawFrame(int? width = null, int? height = null)
    {
        int w = width ?? Raylib.GetScreenWidth(), h = height ?? Raylib.GetScreenHeight();
        Raylib.ClearBackground(new Color(150, 190, 230, 255));
        Raylib.BeginMode3D(MainCamera(w, h));
        DrawScene(_cam != CamMode.Gimbal);
        Raylib.EndMode3D();
        Hud.Draw(this, w, h);
    }

    internal static Color ModeColor(FlightMode m) => m switch
    {
        FlightMode.Shot => new Color(60, 200, 90, 255),
        FlightMode.Manual or FlightMode.ManualAltitude => new Color(60, 140, 255, 255),
        FlightMode.ReturnHome or FlightMode.Land => new Color(240, 200, 40, 255),
        FlightMode.EmergencyLand or FlightMode.Terminated => new Color(240, 50, 50, 255),
        FlightMode.Hold or FlightMode.Takeoff => new Color(230, 230, 230, 255),
        _ => new Color(150, 150, 150, 255),
    };

    // ---- accessors for the HUD ------------------------------------------------------------------------------------
    internal SimulationHost Host => _host;
    internal bool Paused => _paused;
    internal double TimeScale => _timeScale;
    internal CamMode Cam => _cam;
    internal bool ShowHelp => _help;
    internal bool ShowPip => _pip;
    internal RenderTexture2D PipTexture => _pipTex;
    internal IReadOnlyList<FlightEvent> Log => _log;
    internal string? BannerText => Raylib.GetTime() < _bannerUntil || _opt.ScreenshotPath is not null ? _banner : null;
    internal ScenarioExecutor? Scenario => _scenario;
    internal IReadOnlyList<CheckResult>? ScenarioChecks => _scenarioChecks;
    internal UdpBridge? Bridge => _bridge;

    public void Dispose() => _bridge?.Dispose();
}
