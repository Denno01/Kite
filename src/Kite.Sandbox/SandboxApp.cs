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
using Kite.Testbed.Recording;
using Raylib_cs;

namespace Kite.Sandbox;

public sealed record SandboxOptions
{
    public VisionOptions Vision { get; } = new();
    public string? ScenarioId { get; init; }
    public bool ExternalAi { get; init; }
    public string? KeyHex { get; init; }
    public string? OperatorKeyHex { get; init; }
    public string? BindAddress { get; init; }
    public int Seed { get; init; } = 1;
    public string? ScreenshotPath { get; init; }
    public double ScreenshotAtS { get; init; } = 40;
    public string ScreenshotCamera { get; init; } = "chase";
    public double WindMps { get; init; }
    /// <summary>Pilot arms automatically at 2.5 s and selects the given RC mode (unattended tests).</summary>
    public string? AutoArmMode { get; init; }
    /// <summary>Environment id ("default", "citylife"); skips the boot menu.</summary>
    public string? Env { get; init; }
    /// <summary>Screen to start on / capture: boot, flight or map.</summary>
    public string? Screen { get; init; }
    /// <summary>What the boot menu starts in at first: flight, map or brief.</summary>
    public string? StartIn { get; init; }
    /// <summary>Mission to load in the planner and fly: "example" or a ShotPlan JSON file.</summary>
    public string? Mission { get; init; }
    /// <summary>A ShotPlan JSON file to open in the map planner (not flown until the operator says so).</summary>
    public string? Open { get; init; }
    /// <summary>Screenshots: the step of the opened plan to select in the sidebar (1-based; route steps open on the map).</summary>
    public int? SelectStep { get; init; }
    /// <summary>Opens the written-brief screen with this request and plans it.</summary>
    public string? Brief { get; init; }
    /// <summary>Screenshots of a brief: take the picture once the model has written this many steps (the live preview).</summary>
    public int? ShotAtStep { get; init; }
    /// <summary>Wind panel tab to show: horizontal or vertical.</summary>
    public string? WindTab { get; init; }
    /// <summary>Window (or screenshot) size in pixels; null = 90 % of the monitor.</summary>
    public (int W, int H)? Size { get; init; }
    /// <summary>Start in borderless fullscreen at the monitor's resolution.</summary>
    public bool Fullscreen { get; init; }
    /// <summary>Fixed UI scale; 0 = automatic (window height / 900).</summary>
    public double UiScale { get; init; }
}

internal enum CamMode { Chase, Orbit, Pilot, TopDown, Gimbal }

internal enum AppScreen { Boot, Flight, Map }

/// <summary>Interactive 3D software-in-the-loop sandbox.</summary>
internal sealed partial class SandboxApp : IDisposable
{
    private readonly SandboxOptions _opt;
    private SimulationHost _host = null!;
    private FlightArchive? _archive;
    private bool _inspector;
    private int _decisionFilter;
    private int _sourceFilter;

    private void CloseArchive()
    {
        if (_archive is null) return;
        _archive.Dispose();
        if (_archive.Error is string error) Console.Error.WriteLine("Flight archive: " + error);
        else Console.WriteLine($"Flight archive: {_archive.DirectoryPath}; dropped {_archive.Dropped}");
        _archive = null;
    }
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
    internal Rectangle TakeoffButton { get; set; }
    internal Rectangle AltitudeDownButton { get; set; }
    internal Rectangle AltitudeUpButton { get; set; }
    internal Rectangle LandButton { get; set; }

    /// <summary>Operator's take-off height (m above the ground), set on the dashboard.</summary>
    internal double TakeoffAltitudeM { get; private set; } = 12;

    private AppScreen _screen = AppScreen.Flight;
    private string _envId = "default";
    private int _windIdx;
    private BootMenu? _boot;
    private readonly Dictionary<string, MissionPlanner> _planners = new();
    private BriefModel? _briefModel;
    /// <summary>The local model for the written brief (one connection for every environment).</summary>
    internal BriefModel BriefModel => _briefModel ??= new BriefModel();
    private bool _sessionStarted;
    private MissionLaunch? _launch;
    private readonly Dictionary<string, Texture2D?> _aerial = new();
    /// <summary>Seconds each record target has been in frame while its leg was recording.</summary>
    internal Dictionary<string, double> RecordedS { get; } = new();
    private double _lastRecTime = double.NaN;

    public SandboxApp(SandboxOptions options)
    {
        _opt = options;
        _envId = options.Env ?? "default";
        if (options.WindMps > 0) _windIdx = Array.FindLastIndex(BootMenu.WindSpeeds, v => v <= options.WindMps);
    }

    /// <summary>Repository root (for assets/ and missions/), or the working directory.</summary>
    internal static string RepoRoot { get; } = FindRoot();

    private static string FindRoot()
    {
        foreach (var start in new[] { Directory.GetCurrentDirectory(), AppContext.BaseDirectory })
        {
            for (var d = new DirectoryInfo(start); d is not null; d = d.Parent)
                if (Directory.Exists(Path.Combine(d.FullName, "src", "Kite.Sandbox"))) return d.FullName;
        }
        return Directory.GetCurrentDirectory();
    }

    /// <summary>Aerial image of a scene from assets/maps (not shipped), loaded once; null if absent.</summary>
    internal Texture2D? AerialFor(WorldScene scene)
    {
        // Local aerial photos are licensed per user: they must not end up in training images.
        if (scene.Image is not MapImage mi || Settings.Dataset != null) return null;
        if (_aerial.TryGetValue(mi.FileName, out var t)) return t;
        var path = Path.Combine(RepoRoot, "assets", "maps", mi.FileName);
        Texture2D? tex = null;
        if (File.Exists(path))
        {
            var loaded = Raylib.LoadTexture(path);
            if (loaded.Id != 0) { Raylib.GenTextureMipmaps(ref loaded); Raylib.SetTextureFilter(loaded, TextureFilter.Trilinear); tex = loaded; }
        }
        _aerial[mi.FileName] = tex;
        return tex;
    }

    // ==================================================================================================================
    public void Run()
    {
        bool shot = _opt.ScreenshotPath is not null || _opt.Vision.Duration > 0;
        Raylib.SetConfigFlags(shot ? ConfigFlags.HiddenWindow : ConfigFlags.ResizableWindow | ConfigFlags.Msaa4xHint | ConfigFlags.VSyncHint);
        var (iw, ih) = _opt.Size ?? (1600, 900);
        Raylib.InitWindow(iw, ih, "Kite sandbox - fly-by-wire software-in-the-loop");
        if (!shot)
        {
            Raylib.SetWindowMinSize(960, 600);
            if (_opt.Size is null) FitToMonitor(0.9);
            if (_opt.Fullscreen) Raylib.ToggleBorderlessWindowed();
        }
        Raylib.SetTargetFPS(60);
        Raylib.SetExitKey(KeyboardKey.Null);
        Ui.Load();
        if (_opt.WindTab == "vertical") Wind.Tab = 1;
        if (shot) UpdateUiScale(iw, ih); else UpdateUiScale(Raylib.GetScreenWidth(), Raylib.GetScreenHeight());
        bool skipBoot = _opt.ScenarioId is not null || _opt.Env is not null || _opt.ExternalAi || (shot && _opt.Screen != "boot");
        Reset();
        _sessionStarted = skipBoot;
        _screen = _opt.Screen switch { "map" or "brief" => AppScreen.Map, "boot" => AppScreen.Boot, "flight" => AppScreen.Flight, _ => skipBoot ? AppScreen.Flight : AppScreen.Boot };
        if (_opt.Mission is string mission)
        {
            try { LoadMissionOption(mission); }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException or System.Text.Json.JsonException)
            { Banner($"Cannot open {mission}: {e.Message}", 12); }
        }
        if (_opt.Brief is string brief) { _screen = AppScreen.Map; Planner.Ask(brief); }
        if (_opt.Open is string open)
        {
            _screen = AppScreen.Map;
            try { Planner.Open(ShotPlanJson.ReadFile(open), (_opt.SelectStep ?? 0) - 1); }
            catch (Exception e) { Banner($"cannot open {open}: {e.Message}", 12); }
        }

        if (_opt.Vision.Duration > 0)
        {
            if (Settings.Dataset != null) ExportDataset();
            else RunVisionBenchmark();
            if (_opt.ScreenshotPath != null) RunScreenshot();
        }
        else if (shot)
        {
            RunScreenshot();
        }
        else
        {
            bool quit = false;
            while (!Raylib.WindowShouldClose() && !quit)
            {
                double dt = System.Math.Min(Raylib.GetFrameTime(), 0.1);
                Raylib.SetMouseCursor(MouseCursor.Default);
                WindowKeys();
                UpdateUiScale(Raylib.GetScreenWidth(), Raylib.GetScreenHeight());
                if (_screen == AppScreen.Boot)
                {
                    BootMenuFor(_uiScale);
                    Raylib.BeginDrawing();
                    BeginUi();
                    var act = _boot!.Frame(UiW, UiH, _sessionStarted);
                    EndUi();
                    Raylib.EndDrawing();
                    if (act == BootMenu.Action.Quit) quit = true;
                    else if (act == BootMenu.Action.Resume) _screen = AppScreen.Flight;
                    else if (act == BootMenu.Action.Start) StartFromBoot();
                    continue;
                }
                HandleInput(dt);
                AutoArm();
                UpdateLaunch();
                if (!_paused) Advance(dt * _timeScale);
                TickVision();
                if (_screen == AppScreen.Flight) RenderPip();
                Raylib.BeginDrawing();
                if (_screen == AppScreen.Map) { BeginUi(); Planner.Frame(UiW, UiH); EndUi(); }
                else DrawFrame();
                Raylib.EndDrawing();
            }
        }
        CloseVision();
        CloseArchive();
        _boot?.Dispose();
        foreach (var t in _aerial.Values) if (t is Texture2D tex) Raylib.UnloadTexture(tex);
        Raylib.UnloadRenderTexture(_pipTex);
        Ui.Unload();
        Raylib.CloseWindow();
    }

    /// <summary>Planner of the current environment (one draft per environment, kept across resets).</summary>
    // ---- resolution and UI scale -------------------------------------------------------------------------------------
    // All 2D (HUD, map planner, boot menu) is laid out for a logical screen about 900 px high and drawn through a scale
    // matrix, so text and lines are rendered at the native resolution, never stretched as a bitmap. The 3D view and the
    // camera picture-in-picture render at full resolution.

    private float _uiScale = 1, _uiUser = 1;
    private int _physW = 1600, _physH = 900;
    internal int UiW => (int)(_physW / _uiScale);
    internal int UiH => (int)(_physH / _uiScale);
    internal float UiScale => _uiScale;

    private void FitToMonitor(double fraction)
    {
        int m = Raylib.GetCurrentMonitor();
        int mw = Raylib.GetMonitorWidth(m), mh = Raylib.GetMonitorHeight(m);
        if (mw <= 0 || mh <= 0) return;
        int w = (int)(mw * fraction), h = (int)(mh * fraction);
        var pos = Raylib.GetMonitorPosition(m);
        Raylib.SetWindowSize(w, h);
        Raylib.SetWindowPosition((int)pos.X + (mw - w) / 2, (int)pos.Y + (mh - h) / 2);
    }

    private void UpdateUiScale(int w, int h)
    {
        _physW = System.Math.Max(1, w);
        _physH = System.Math.Max(1, h);
        double auto = _opt.UiScale > 0 ? _opt.UiScale : System.Math.Clamp(_physH / 900.0, 1.0, 3.0);
        float s = (float)(System.Math.Round(auto * _uiUser * 20) / 20);
        s = System.Math.Clamp(s, 0.75f, 4f);
        _uiScale = s;
        Ui.Scale = s;
        Raylib.SetMouseScale(1 / s, 1 / s);
        // the camera picture-in-picture is 480 x 270 logical pixels: render it at the physical size it is shown at
        int pw = (int)(480 * s), ph = (int)(270 * s);
        if (_pipTex.Id == 0 || _pipTex.Texture.Width != pw || _pipTex.Texture.Height != ph)
        {
            if (_pipTex.Id != 0) Raylib.UnloadRenderTexture(_pipTex);
            _pipTex = Raylib.LoadRenderTexture(pw, ph);
            Raylib.SetTextureFilter(_pipTex.Texture, TextureFilter.Bilinear);
        }
    }

    private void BeginUi() { Rlgl.PushMatrix(); Rlgl.Scalef(_uiScale, _uiScale, 1); }
    private void EndUi() { Rlgl.DrawRenderBatchActive(); Rlgl.PopMatrix(); }

    private float _bootScale;
    private void BootMenuFor(float scale)
    {
        if (_boot is not null && System.Math.Abs(_bootScale - scale) < 0.01f) return;
        int sel = _boot?.Selected ?? -1, wind = _boot?.Wind ?? _windIdx;
        int startIn = _boot?.StartIn ?? _opt.StartIn switch { "map" => 1, "brief" => 2, _ => 0 };
        _boot?.Dispose();
        _boot = new BootMenu(this, _envId, scale) { Wind = wind, StartIn = startIn };
        if (sel >= 0) _boot.Selected = sel;
        _bootScale = scale;
    }

    /// <summary>Alt+Enter: borderless fullscreen. Ctrl+= / Ctrl+-: UI scale.</summary>
    private void WindowKeys()
    {
        bool alt = Raylib.IsKeyDown(KeyboardKey.LeftAlt) || Raylib.IsKeyDown(KeyboardKey.RightAlt);
        bool ctrl = Raylib.IsKeyDown(KeyboardKey.LeftControl) || Raylib.IsKeyDown(KeyboardKey.RightControl);
        if (alt && Raylib.IsKeyPressed(KeyboardKey.Enter)) Raylib.ToggleBorderlessWindowed();
        if (ctrl && (Raylib.IsKeyPressed(KeyboardKey.Equal) || Raylib.IsKeyPressed(KeyboardKey.KpAdd))) { _uiUser = System.Math.Min(2.5f, _uiUser * 1.1f); Banner($"UI scale {_uiScale * 1.1:0.00}"); }
        if (ctrl && (Raylib.IsKeyPressed(KeyboardKey.Minus) || Raylib.IsKeyPressed(KeyboardKey.KpSubtract))) { _uiUser = System.Math.Max(0.5f, _uiUser / 1.1f); Banner($"UI scale {_uiScale / 1.1:0.00}"); }
    }

    private MissionPlanner Planner => _planners.TryGetValue(_host.Scene.Id, out var p) ? p : (_planners[_host.Scene.Id] = new MissionPlanner(this, _host.Scene.Id));

    private void StartFromBoot()
    {
        var boot = _boot!;
        bool envChanged = boot.SelectedId != _envId || boot.Wind != _windIdx || !_sessionStarted;
        _envId = boot.SelectedId;
        _windIdx = boot.Wind;
        if (envChanged) Reset();
        _sessionStarted = true;
        _screen = boot.StartIn switch { 1 or 2 => AppScreen.Map, _ => AppScreen.Flight };
        if (boot.StartIn == 2) Planner.FocusPrompt();
    }

    internal void OpenMap() { _screen = AppScreen.Map; }
    internal void CloseMap() { _screen = AppScreen.Flight; }
    /// <summary>F3: the map with the keyboard in the request box of the written brief.</summary>
    internal void OpenBrief() { _screen = AppScreen.Map; Planner.FocusPrompt(); }

    private void LoadMissionOption(string mission)
    {
        ShotPlan? plan = mission == "example" ? MissionPlanner.Example(_host.Scene.Id)
            : File.Exists(mission) ? ShotPlanJson.ReadFile(mission) : null;
        if (plan is null) { Banner($"mission '{mission}' not found"); return; }
        Planner.Load(plan);
        // LaunchMission also checks imported multi-step plans against the selected scene.
        bool singleRoute = plan.Segments.Length == 1 && plan.Segments[0].Preset == ShotPreset.Route;
        if (!singleRoute) { Banner($"Mission '{plan.Name}': {plan.Segments.Length} segments, flown as written"); LaunchMission(plan); }
        else if (Planner.CheckNow()) LaunchMission(Planner.ToPlan(flown: true));
        else Banner($"mission '{mission}' not flown: {Planner.Issues.First(i => i.Level == RouteIssueLevel.Error).Message}", 12);
    }

    // ---- mission launch: the simulated pilot and operator do the steps a crew would do -----------------------------

    internal bool LaunchPending => _launch != null;
    internal string LaunchStatus => _launch?.Status ?? "";

    /// <summary>Arms (pilot), takes off (operator), enables AI authority (pilot switch to SHOT) and starts the route.</summary>
    internal void LaunchMission(ShotPlan plan)
    {
        if (LaunchPending) return;
        if (_bridge is not null) { Banner("External AI mode: missions come from the external process"); return; }
        if (_host.Fbw.Mode is FlightMode.ReturnHome or FlightMode.Land or FlightMode.EmergencyLand)
        {
            Banner("The drone is returning or landing: wait until it is on the ground or take over first");
            return;
        }
        var check = MissionFlight.Preflight(_host, plan);
        if (check.Issues.FirstOrDefault(i => i.Level == RouteIssueLevel.Error) is { } problem)
        {
            Banner($"Cannot launch: {problem.Message}", 12);
            return;
        }
        var feasibility = MissionFeasibility.Analyze(_host, check.Plan);
        _host.Recorder.AddMission(_host.Time, check.Plan, feasibility);
        if (feasibility.Status == FeasibilityStatus.InsufficientBattery)
        {
            Banner("Cannot launch: estimated mission and recovery exceed the battery reserve", 12);
            return;
        }
        _launch = new MissionLaunch(_host, check.Plan, MissionFlight.TakeoffHeight(check.Plan));
        // the crew fits the ND filter the plan asks for (only possible on the ground)
        if (plan.CameraSetup?.Settings?.Nd is double nd && _host.World.OnGround)
        {
            _host.Laptop.SendCamera(new Kite.Core.Camera.CameraSettings { Nd = nd }, MessageSource.Operator);
            Banner($"Crew: ND{nd:0} filter fitted. Mission: the pilot arms and switches to SHOT, the operator takes off and starts the route");
        }
        RecordedS.Clear();
        Banner("Mission: the pilot arms and switches to SHOT, the operator takes off and starts the route");
    }

    private void UpdateLaunch()
    {
        if (_launch?.Update() is not string message) return;
        CancelLaunch();
        Banner(message);
    }

    private void CancelLaunch()
    {
        _launch?.Cancel();
        _launch = null;
    }

    internal void StopMission()
    {
        CancelLaunch();
        _host.Laptop.StopShot();
        Banner("Operator: mission stopped, holding");
    }

    internal void ForceLandPublic() => ForceLand();

    /// <summary>Operator emergency kill (dashboard button held 1 s): motors off, the drone falls.</summary>
    internal void Kill()
    {
        CancelLaunch();
        _host.Laptop.Kill();
        Banner("Operator: EMERGENCY KILL - motors stopped");
    }

    private void RunScreenshot()
    {
        _cam = Enum.TryParse<CamMode>(_opt.ScreenshotCamera, true, out var c) ? c : CamMode.Chase;
        double target = _opt.ScreenshotAtS;
        var clock = System.Diagnostics.Stopwatch.StartNew();
        while (_screen != AppScreen.Boot && _host.Time < target && !(_scenario?.Finished ?? false))
        {
            AutoArm();
            UpdateLaunch();
            Advance(0.05);
            // with an external AI the simulation must run in real time
            if (_bridge is not null) { double ahead = _host.Time - clock.Elapsed.TotalSeconds; if (ahead > 0) Thread.Sleep((int)(ahead * 1000)); }
        }
        if (_vision != null && Settings.Duration == 0)
        {
            _vision.Ready.GetAwaiter().GetResult();
            TickVision();
            DrainVision();
        }
        // a request typed with --brief: wait (in real time) for the model's plan before the picture
        if (_screen == AppScreen.Map && Planner.BriefWaiting)
        {
            var wait = System.Diagnostics.Stopwatch.StartNew();
            while (Planner.BriefWaiting && wait.Elapsed.TotalSeconds < 300 && !(_opt.ShotAtStep is int k && Planner.PreviewSteps >= k)) { Planner.UpdateBrief(); Thread.Sleep(100); }
            if (_opt.ShotAtStep is null) Planner.UpdateBrief();
        }
        var (w, h) = _opt.Size ?? (1600, 900);
        UpdateUiScale(w, h);
        if (_screen == AppScreen.Boot) BootMenuFor(_uiScale);
        var rt = Raylib.LoadRenderTexture(w, h);
        for (int i = 0; i < 3; i++)
        {
            RenderPip();
            Raylib.BeginTextureMode(rt);
            if (_screen == AppScreen.Map) { BeginUi(); Planner.Frame(UiW, UiH); EndUi(); }
            else if (_screen == AppScreen.Boot) { BeginUi(); _boot!.Frame(UiW, UiH, false); EndUi(); }
            else DrawFrame(w, h);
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
        CloseArchive();
        _autoArmed = false;
        _bridge?.Dispose();
        _bridge = null;
        _trail.Clear();
        _nextTrail = _nextFootage = 0;
        _log.Clear();
        _logSeen = 0;
        _scenarioChecks = null;
        _trackedId = null;
        _launch = null;
        RecordedS.Clear();
        _lastRecTime = double.NaN;
        if (_opt.ScenarioId is string id && ScenarioLibrary.Find(id) is Scenario sc)
        {
            var (host, _, exec) = ScenarioRunner.Prepare(sc, _opt.Seed, new RunOptions { Oracle = _opt.Vision.Oracle });
            _host = host;
            _scenario = exec;
            Banner($"Scenario {sc.Id}: {sc.Title}");
        }
        else
        {
            var env = Environments.Find(_envId) ?? Environments.All[0];
            _envId = env.Id;
            var cfg = new HostConfig { Seed = _opt.Seed, Scene = env.Create(),
                Perception = _opt.Vision.Oracle ? PerceptionMode.Oracle : PerceptionMode.Vision };
            double wind = _opt.WindMps > 0 && !_sessionStarted ? _opt.WindMps : BootMenu.WindSpeeds[System.Math.Clamp(_windIdx, 0, BootMenu.WindSpeeds.Length - 1)];
            if (wind > 0) cfg = cfg with { Simulation = new SimulationConfig { Wind = WindSpec.From(wind, 250, wind / 4) } };
            _host = new SimulationHost(cfg);
            _scenario = null;
            Banner($"{env.Title}. F1 = help, Tab = map planner, F3 = tell the drone in words, Esc = menu. Enter = arm, T = take off, 3 = AI authority, F5..F9 = shots.");
        }
        if (_opt.ScreenshotPath is null)
        {
            _archive = new FlightArchive(Path.GetFullPath(Path.Combine("flightlogs",
                $"{DateTime.UtcNow:yyyyMMdd-HHmmss}-{Guid.NewGuid():N}")));
            _host.Recorder.Archive = _archive;
            _host.Recorder.AddSession(_host);
        }
        ResetVision();
        if (_opt.ExternalAi)
        {
            try
            {
                _bridge = new UdpBridge(_host, security: _opt.KeyHex is null ? null : LinkSecurity.FromHex(_opt.KeyHex),
                    operatorSecurity: _opt.OperatorKeyHex is null ? null : LinkSecurity.FromHex(_opt.OperatorKeyHex),
                    bindAddress: _opt.BindAddress is null ? null : System.Net.IPAddress.Parse(_opt.BindAddress));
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
        _trackedId = _host.Laptop.TrackedSubjectId ?? _host.Laptop.ActivePlan?.SubjectId;
        UpdateRecording();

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

    /// <summary>Accumulates, per record target, the time it was in the camera frame while its route leg was recording.</summary>
    private void UpdateRecording()
    {
        double now = _host.Time;
        double dt = double.IsNaN(_lastRecTime) ? 0 : System.Math.Clamp(now - _lastRecTime, 0, 1);
        _lastRecTime = now;
        RecordingTarget = null;
        if (_host.Laptop.Shot is not { Recording: true } sh || _host.Fbw.Mode != FlightMode.Shot) return;
        var t = sh.ActiveTarget;
        RecordingTarget = t?.Name ?? t?.Id ?? "ahead";
        if (t is null) return;
        var point = t.SubjectId is string id ? _host.World.Subjects.FirstOrDefault(x => x.Id == id)?.Centre : new Vec3(t.North, t.East, -t.HeightM);
        if (point is not Vec3 pt) return;
        var w = _host.World;
        if (Frames.ProjectToImage(pt, w.CameraPosition, w.CameraAttitude, w.Config.Camera, out double x, out double y) && System.Math.Abs(x) <= 1 && System.Math.Abs(y) <= 1)
            RecordedS[t.Id] = RecordedS.GetValueOrDefault(t.Id) + dt;
    }

    /// <summary>Name of the target being recorded now (null = not recording).</summary>
    internal string? RecordingTarget { get; private set; }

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

        // ---- screens ----------------------------------------------------------------------------------------------
        if (_screen == AppScreen.Map)
        {
            // typing in the request box: the keys are text; Esc leaves the box
            if (Planner.Typing) { if (P(KeyboardKey.Escape)) Planner.Unfocus(); return; }
            if (P(KeyboardKey.Tab) || P(KeyboardKey.M) || P(KeyboardKey.Escape)) CloseMap();
            if (P(KeyboardKey.F3)) Planner.FocusPrompt();
            if (P(KeyboardKey.P)) _paused = !_paused;
            return;
        }
        if (P(KeyboardKey.Tab) || (P(KeyboardKey.M) && !ctrl)) { OpenMap(); return; }
        if (P(KeyboardKey.F3)) { OpenBrief(); return; }
        if (P(KeyboardKey.Escape)) { if (_help) _help = false; else { _screen = AppScreen.Boot; return; } }

        // ---- simulation -----------------------------------------------------------------------------------------
        if (P(KeyboardKey.F1)) _help = !_help;
        if (P(KeyboardKey.I) && !ctrl) _inspector = !_inspector;
        if (P(KeyboardKey.N) && !ctrl) _visionDebug = !_visionDebug;
        if (P(KeyboardKey.P)) _paused = !_paused;
        if (P(KeyboardKey.Equal) || P(KeyboardKey.KpAdd)) _timeScale = System.Math.Min(16, _timeScale * 2);
        if (P(KeyboardKey.Minus) || P(KeyboardKey.KpSubtract)) _timeScale = System.Math.Max(0.125, _timeScale / 2);
        if (P(KeyboardKey.Backspace)) { Reset(); return; }
        if (P(KeyboardKey.V)) _cam = (CamMode)(((int)_cam + 1) % 5);
        if (P(KeyboardKey.C)) _pip = !_pip;
        if (P(KeyboardKey.F2)) _droneScale = _droneScale > 1 ? 1 : 3;
        if (P(KeyboardKey.E)) { _host.Stabilizer.Enabled = !_host.Stabilizer.Enabled; Banner("Electronic image stabilisation " + (_host.Stabilizer.Enabled ? "ON" : "OFF")); }

        // manual override: any pilot input cancels the automatic launch sequence (the pilot always wins)
        if (LaunchPending && !ctrl && (P(KeyboardKey.One) || P(KeyboardKey.Two) || P(KeyboardKey.Three) || P(KeyboardKey.Enter) || P(KeyboardKey.R)
            || P(KeyboardKey.H) || P(KeyboardKey.Space) || P(KeyboardKey.F10) || (shift && P(KeyboardKey.K))
            || Raylib.IsKeyDown(KeyboardKey.W) || Raylib.IsKeyDown(KeyboardKey.S) || Raylib.IsKeyDown(KeyboardKey.A) || Raylib.IsKeyDown(KeyboardKey.D)
            || Raylib.IsKeyDown(KeyboardKey.Up) || Raylib.IsKeyDown(KeyboardKey.Down) || Raylib.IsKeyDown(KeyboardKey.Left) || Raylib.IsKeyDown(KeyboardKey.Right)))
        {
            // Enter below toggles the existing switch position itself.
            if (P(KeyboardKey.Enter)) _launch = null;
            else CancelLaunch();
            Banner("Pilot input: automatic launch cancelled, you have control");
        }

        if (!ctrl)
        {
            // ---- pilot RC switches --------------------------------------------------------------------------------
            if (P(KeyboardKey.One)) { pilot.ModeSwitch = RcModeSwitch.Manual; Banner("RC mode switch: MANUAL"); }
            if (P(KeyboardKey.Two)) { pilot.ModeSwitch = RcModeSwitch.Hold; Banner("RC mode switch: HOLD"); }
            if (P(KeyboardKey.Three)) { pilot.ModeSwitch = RcModeSwitch.Shot; Banner("RC mode switch: SHOT (AI authority enabled)"); }
            if (P(KeyboardKey.Enter) && !Raylib.IsKeyDown(KeyboardKey.LeftAlt) && !Raylib.IsKeyDown(KeyboardKey.RightAlt)) { pilot.ArmSwitch = !pilot.ArmSwitch; Banner("RC arm switch " + (pilot.ArmSwitch ? "ON" : "OFF")); }
            if (P(KeyboardKey.K) && shift) { pilot.KillSwitch = !pilot.KillSwitch; Banner("RC KILL switch " + (pilot.KillSwitch ? "ON" : "OFF")); }
            if (P(KeyboardKey.R)) { pilot.ReturnSwitch = !pilot.ReturnSwitch; Banner("RC return switch " + (pilot.ReturnSwitch ? "ON" : "OFF")); }
            if (P(KeyboardKey.L)) { pilot.LowSpeed = !pilot.LowSpeed; Banner("RC low-speed switch " + (pilot.LowSpeed ? "ON" : "OFF")); }

            // ---- operator dashboard -------------------------------------------------------------------------------
            if (P(KeyboardKey.T)) Takeoff();
            if (P(KeyboardKey.PageUp)) SetTakeoffAltitude(TakeoffAltitudeM + 1);
            if (P(KeyboardKey.PageDown)) SetTakeoffAltitude(TakeoffAltitudeM - 1);
            if (P(KeyboardKey.G) && !shift) LandOrAbort();
            if (P(KeyboardKey.G) && shift) ForceLand();
            if (P(KeyboardKey.H)) { laptop.SendCommand(CommandType.ReturnHome); Banner("Operator: return home"); }
            if (P(KeyboardKey.Space)) { laptop.SendCommand(CommandType.Hold); Banner("Operator: hold"); }
            if (P(KeyboardKey.Y)) { laptop.SendCommand(CommandType.TrafficAvoid); Banner("Operator: manned traffic, descend"); }
            if (P(KeyboardKey.F4)) StartPlan(ShotLibrary.DirectorsLook());
            if (P(KeyboardKey.F5)) StartPlan(ShotLibrary.Follow("red-car", 15, 12));
            if (P(KeyboardKey.F6)) StartPlan(ShotLibrary.Orbit("hiker", 20, 12, 12));
            if (P(KeyboardKey.F7)) StartPlan(ShotLibrary.Dolly("hiker", 40, 12, 2, 10));
            if (P(KeyboardKey.F8)) StartPlan(ShotLibrary.Reveal("hiker", 25));
            if (P(KeyboardKey.F9)) StartPlan(ShotLibrary.ExampleFromBrief());
            if (P(KeyboardKey.F10)) { laptop.StopShot(); Banner("Operator: stop shot"); }
            if (P(KeyboardKey.Z) && shift) { laptop.ReleaseZoom(); Banner("Operator: zoom given back to the AI (director and camera operator)"); }
            else if ((P(KeyboardKey.Z) || P(KeyboardKey.X)) && !laptop.OperatorHoldsZoom) Banner("Operator: zoom taken from the AI (Shift+Z gives it back)");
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
            if (P(KeyboardKey.B)) { f.TrackerOcclusion = !f.TrackerOcclusion; Banner(f.TrackerOcclusion ? "FAULT camera BLIND (dust, glare): the detector finds nobody" : "camera sees again"); }
            if (P(KeyboardKey.Nine)) { f.MagDisturbance = f.MagDisturbance == Vec3.Zero ? new Vec3(0.2, 0.1, 0) : Vec3.Zero; Banner("FAULT magnetometer disturbance"); }
            if (P(KeyboardKey.Zero)) { f.Clear(); laptop.LinkCut = false; pilot.LinkCut = false; Banner("All faults cleared"); }
        }

        // ---- operator zoom: hold Z (in) or X (out); released (or Ctrl/Shift held) = stop where it is ------------------
        int zoomDir = ctrl || shift ? 0 : Raylib.IsKeyDown(KeyboardKey.Z) ? 1 : Raylib.IsKeyDown(KeyboardKey.X) ? -1 : 0;
        if (zoomDir != _host.Laptop.OperatorZoomDirection) _host.Laptop.OperatorZoom(zoomDir);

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
        bool Hit(Rectangle r) => r.Width > 0 && mouse.X >= r.X && mouse.X <= r.X + r.Width && mouse.Y >= r.Y && mouse.Y <= r.Y + r.Height;
        if (Raylib.IsMouseButtonPressed(MouseButton.Left))
        {
            if (Hit(TakeoffButton)) Takeoff();
            else if (Hit(LandButton)) LandOrAbort();
            else if (Hit(AltitudeDownButton)) SetTakeoffAltitude(TakeoffAltitudeM - (shift ? 5 : 1));
            else if (Hit(AltitudeUpButton)) SetTakeoffAltitude(TakeoffAltitudeM + (shift ? 5 : 1));
        }
        Wind.HandleInput(_host);

        // ---- orbit camera -------------------------------------------------------------------------------------------
        if (Raylib.IsMouseButtonDown(MouseButton.Right))
        {
            var d = Raylib.GetMouseDelta() * _uiScale;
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

    internal void SetTakeoffAltitude(double m)
        => TakeoffAltitudeM = System.Math.Clamp(System.Math.Round(m), 2, System.Math.Clamp(_host.Fbw.Envelope.Limits.EffectiveCeilingAgl, 2, 40));

    /// <summary>
    /// Operator dashboard: take off to <see cref="TakeoffAltitudeM"/>. On the ground and disarmed, the simulated pilot
    /// arms first (same steps as a mission launch, cancelled by any pilot input); armed on the ground, the operator
    /// sends the take-off at once.
    /// </summary>
    internal void Takeoff()
    {
        if (LaunchPending) return;
        var fbw = _host.Fbw;
        if (fbw.Mode != FlightMode.Idle || !_host.World.OnGround) { Banner($"Already flying ({fbw.Mode})"); return; }
        if (fbw.Armed)
        {
            _host.Laptop.SendCommand(CommandType.Takeoff, TakeoffAltitudeM);
            Banner($"Operator: take off to {TakeoffAltitudeM:F0} m");
            return;
        }
        _launch = new MissionLaunch(_host, null, TakeoffAltitudeM);
        Banner($"Take-off to {TakeoffAltitudeM:F0} m: the pilot arms, the operator takes off (any pilot input cancels)");
    }

    /// <summary>Operator dashboard: land; while an ordinary landing is in progress, abort it (hold, at least 3 m up).</summary>
    internal void LandOrAbort()
    {
        CancelLaunch();
        if (_host.Fbw.Mode == FlightMode.Land && !_host.World.OnGround)
        {
            _host.Laptop.SendCommand(CommandType.AbortLanding);
            Banner("Operator: abort landing - hold (refused if a failsafe started the landing)");
            return;
        }
        _host.Laptop.SendCommand(CommandType.Land);
        Banner("Operator: land (G again to abort before touchdown)");
    }

    /// <summary>Operator dashboard: forced landing in place, whatever the wind. Only the pilot can take over afterwards.</summary>
    private void ForceLand()
    {
        CancelLaunch();
        _host.Laptop.SendCommand(CommandType.ForceLand);
        Banner("Operator: FORCED LANDING - descending in place, drifting with the wind if needed (pilot sticks take over)");
    }

    private void StartPlan(ShotPlan plan)
    {
        if (_bridge is not null)
        {
            _host.Laptop.SendCommand(CommandType.StartShot);
            Banner("Requested SHOT for external objectives");
            return;
        }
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
        // the zoom narrows the field of view
        double zoom = System.Math.Max(1, w.Camera.ZoomRatio);
        var pos = w.CameraPosition;
        if (_exportView is { } view) (pos, att, zoom, fov) = (view.Position, view.Attitude, view.Zoom, w.Config.Camera.VerticalFovDeg);
        fov = 2 * System.Math.Atan(System.Math.Tan(0.5 * fov * MathUtil.Deg2Rad) / zoom) * MathUtil.Rad2Deg;
        var fwd = att.Rotate(Vec3.UnitX);
        var upv = att.Rotate(-Vec3.UnitZ);
        return new Camera3D(R.V(pos), R.V(pos + fwd * 10), R.V(upv), (float)fov, CameraProjection.Perspective);
    }

    private void DrawGimbalImage(int w, int h, double evOffset = 0, bool backgroundOnly = false)
    {
        Raylib.ClearBackground(new Color(150, 190, 230, 255));
        Raylib.BeginMode3D(GimbalCamera());
        DrawScene(false, backgroundOnly);
        Raylib.EndMode3D();
        double ev = _host.World.Camera.Status.ExposureErrorEv + evOffset;
        if (ev > 0.3) Raylib.DrawRectangle(0, 0, w, h, new Color(255, 255, 255, (int)System.Math.Min(190, 45 * ev)));
        else if (ev < -0.3) Raylib.DrawRectangle(0, 0, w, h, new Color(0, 0, 0, (int)System.Math.Min(210, 50 * -ev)));
    }

    private void RenderPip()
    {
        if (!_pip) return;
        Raylib.BeginTextureMode(_pipTex);
        // thirds grid
        int w = _pipTex.Texture.Width, h = _pipTex.Texture.Height;
        DrawGimbalImage(w, h);
        var gc = new Color(255, 255, 255, 70);
        Raylib.DrawLine(w / 3, 0, w / 3, h, gc); Raylib.DrawLine(2 * w / 3, 0, 2 * w / 3, h, gc);
        Raylib.DrawLine(0, h / 3, w, h / 3, gc); Raylib.DrawLine(0, 2 * h / 3, w, 2 * h / 3, gc);
        Raylib.EndTextureMode();
    }

    private void DrawScene(bool overlays, bool backgroundOnly = false)
    {
        var scene = _host.Scene;
        WorldRenderer.Ground(scene, AerialFor(scene), overlays);
        WorldRenderer.Obstacles(scene);
        if (!backgroundOnly) WorldRenderer.Subjects(_host.World.Subjects, overlays ? _trackedId : null, overlays);
        // the gimbal camera does not draw its own airframe
        if (overlays) WorldRenderer.Drone(_host.World, _droneScale, ModeColor(_host.Fbw.Mode));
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
        // the route: the running plan's (every route segment, e.g. a plan from the written brief), else the planner's draft
        var activePlan = _host.Laptop.ActivePlan;
        var draft = _planners.GetValueOrDefault(_host.Scene.Id);
        var shotNow = _host.Laptop.Shot;
        var routeC = new Color(90, 170, 255, 255);
        IReadOnlyList<Waypoint> wps = activePlan is not null
            ? activePlan.Segments.Where(sg => sg.Preset == ShotPreset.Route && sg.Waypoints is not null).SelectMany(sg => sg.Waypoints!).ToList()
            : (IReadOnlyList<Waypoint>?)draft?.Waypoints ?? [];
        IEnumerable<RecordTarget> targets = activePlan?.Targets ?? (IEnumerable<RecordTarget>?)draft?.Targets ?? [];
        // the path actually flown (curves at fly-by waypoints): the running one, or the planned one
        if ((shotNow?.Path ?? (activePlan is null ? draft?.PlannedPath : null)) is { } flown)
        {
            Vector3? last = null;
            foreach (var (q, _, _) in flown.Samples(2.0))
            {
                var v = R.V(q.Horizontal, -q.Z);
                if (last is Vector3 lv && Vector3.DistanceSquared(lv, v) > 1e-4f) Raylib.DrawLine3D(lv, v, routeC);
                last = v;
            }
        }
        // index of the active waypoint among all the route segments' waypoints
        int active = -1;
        if (shotNow?.CurrentSegment?.Preset == ShotPreset.Route && activePlan is not null)
            active = activePlan.Segments.Take(shotNow.SegmentIndex).Where(sg => sg.Preset == ShotPreset.Route).Sum(sg => sg.Waypoints?.Length ?? 0) + shotNow.WaypointIndex;
        for (int i = 0; i < wps.Count; i++)
        {
            var wp = wps[i];
            var v = R.V(new Vec2(wp.North, wp.East), wp.HeightM);
            Raylib.DrawSphere(v, i == active ? 1.4f : 0.9f, i == active ? Color.Lime : routeC);
            Raylib.DrawLine3D(v, R.V(new Vec2(wp.North, wp.East), 0.1), R.A(routeC, 0.35f));
        }
        foreach (var t in targets)
        {
            if (t.SubjectId is not null) continue;
            var v = R.V(new Vec2(t.North, t.East), t.HeightM);
            Raylib.DrawSphereWires(v, 2.5f, 6, 8, new Color(236, 92, 220, 255));
            Raylib.DrawLine3D(v, R.V(new Vec2(t.North, t.East), 0.1), new Color(236, 92, 220, 120));
        }
        // vertical structure of the wind: thermal / downburst columns near the drone and the shear layer
        var ws = _host.World.Wind;
        if (ws.ThermalStrengthMps != 0)
        {
            // faint column per cell (core radius) with rings at 10, 40 and 70 m; cyan = rising, orange = sinking
            var cellC = ws.ThermalStrengthMps > 0 ? new Color(80, 210, 240, 255) : new Color(255, 140, 60, 255);
            float rr = (float)ws.ThermalRadiusM;
            Rlgl.DisableDepthMask();
            foreach (var (c, k) in _host.World.WindField.CellsNear(_host.World.Truth.Position.Horizontal, 300))
            {
                Raylib.DrawCylinder(R.V(c, 0.2), rr * 0.6f, rr * 0.6f, 80, 20, R.A(cellC, (float)(0.04 + 0.05 * k)));
                foreach (float hgt in new[] { 10f, 40f, 70f })
                    Raylib.DrawCircle3D(R.V(c, hgt), rr, new Vector3(1, 0, 0), 90, R.A(cellC, (float)(0.25 + 0.35 * k)));
            }
            Rlgl.EnableDepthMask();
        }
        if (ws.ShearLayerHeightM > 0 && (ws.ShearLayerDeltaMps != 0 || ws.ShearLayerTurnDeg != 0))
        {
            var centre = R.V(_host.World.Truth.Position.Horizontal, ws.ShearLayerHeightM);
            Raylib.DrawCircle3D(centre, 40, new Vector3(1, 0, 0), 90, new Color(80, 210, 240, 160));
            Raylib.DrawCircle3D(centre, 60, new Vector3(1, 0, 0), 90, new Color(80, 210, 240, 90));
        }
        var wind = _host.World.WindAtVehicle;
        if (wind.Length > 0.3)
        {
            var p0 = R.V(_host.World.Truth.Position) + new Vector3(0, 3, 0);
            Raylib.DrawLine3D(p0, p0 + R.V(wind) * 0.8f, Color.SkyBlue);
        }
        WorldRenderer.Envelope(_host.FlightControlConfig.Site, _host.FlightControlConfig.Limits.MaxDistanceFromPilot, _host.Fbw.Envelope.Limits.MaxAltitudeAgl);
    }

    private void DrawFrame(int? width = null, int? height = null)
    {
        int w = width ?? Raylib.GetScreenWidth(), h = height ?? Raylib.GetScreenHeight();
        Raylib.ClearBackground(new Color(150, 190, 230, 255));
        Raylib.BeginMode3D(MainCamera(w, h));
        DrawScene(_cam != CamMode.Gimbal);
        Raylib.EndMode3D();
        BeginUi();
        Hud.Draw(this, UiW, UiH);
        DrawVision();
        if (_inspector) DrawDecisionInspector();
        EndUi();
    }

    private void DrawDecisionInspector()
    {
        // Keep the FBW/RC HUD, critical-battery banner and right-side flight/kill controls unobscured.
        int x = 350, y = 170;
        var w = System.Math.Min(660, UiW - x - 512);
        if (w < 340) { x = 12; y = 530; w = System.Math.Min(660, UiW - x - 512); }
        if (w < 310 || UiH - y < 180) return;
        Ui.Box(new Rectangle(x, y, w, UiH - y - 16), Ui.Panel2);
        x += 12; y += 12; w -= 24;
        Ui.Text("AI Decision Inspector   (I to close)", x, y, 19, Ui.Fg); y += 29;
        _decisionFilter = Ui.Segmented(new Rectangle(x, y, w, 28), ["All", "Accepted", "Modified", "Rejected", "Events"], _decisionFilter, 13);
        y += 34;
        _sourceFilter = Ui.Segmented(new Rectangle(x, y, w, 28), ["All sources", "AI", "Operator"], _sourceFilter, 13);
        y += 34;
        Ui.Text(_archive is null ? "Archive disabled" : _archive.Error is string err ? $"Archive error: {err}" :
            $"Recording • {_archive.Dropped} dropped • exports on reset/exit", x, y, 13, _archive?.Error is null ? Ui.Dim : Ui.Bad);
        y += 23;
        if (_archive is not null)
        {
            Ui.Text(Ui.Clip("flightlogs/" + Path.GetFileName(_archive.DirectoryPath), w, 12), x, y, 12, Ui.Dim);
            y += 20;
        }
        Ui.BeginClip(new Rectangle(x, y, w, System.Math.Max(1, UiH - y - 28)));
        if (_decisionFilter == 4)
        {
            foreach (var e in _host.Recorder.Events.Reverse().Take(12))
            {
                if (y + 40 > UiH - 20) break;
                y += Ui.Wrapped($"{e.Time:0.00}s  {e.Severity} / {e.Category}: {e.Message}", x, y, w, 14,
                    e.Severity >= EventSeverity.Warning ? Ui.Warn : Ui.Fg, 2) + 8;
            }
            Ui.EndClip();
            return;
        }
        foreach (var d in _host.Recorder.RecentDecisions.Reverse().Where(d =>
            (_decisionFilter == 0 || _decisionFilter == 1 && d.Verdict.Kind == VerdictKind.Accepted ||
                _decisionFilter == 2 && d.Verdict.Kind == VerdictKind.Modified ||
                _decisionFilter == 3 && d.Verdict.Kind == VerdictKind.Rejected) &&
            (_sourceFilter == 0 || _sourceFilter == 1 && d.Verdict.Source == MessageSource.Ai ||
                _sourceFilter == 2 && d.Verdict.Source == MessageSource.Operator)))
        {
            if (y + 90 > UiH - 20) break;
            var v = d.Verdict;
            var color = v.Kind == VerdictKind.Rejected ? Ui.Bad : v.Kind == VerdictKind.Modified ? Ui.Warn : Ui.Good;
            Ui.Text($"{v.Time:0.00}s  #{d.Id}  {v.Source}/{v.Sequence}  {d.MessageType}  {v.Kind}", x, y, 14, color);
            y += 19;
            y += Ui.Wrapped($"{d.ModeBefore} → {d.ModeAfter} | {v.Constraints} / {v.Reject} {v.Detail}", x, y, w, 13, Ui.Fg, 2);
            string request = d.Request switch
            {
                ObjectiveMessage o => $"Requested pos {o.Objective.Position} vel {o.Objective.Velocity}",
                CommandMessage c => $"Requested {c.Command.Type} ({c.Command.Param:0.##})",
                CameraMessage c => $"Camera: {c.Settings}",
                _ => d.MessageType
            };
            y += Ui.Wrapped(request, x, y, w, 13, Ui.Dim, 2);
            if (d.AppliedTarget is { } a)
                y += Ui.Wrapped($"FBW target pos {a.Position} vel {a.Velocity}; limit {a.SpeedLimit:0.0} m/s", x, y, w, 13, Ui.Fg, 2);
            y += 10;
        }
        Ui.EndClip();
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
    internal IEnumerable<Vec3> Trail => _trail;
    internal string? TrackedId => _trackedId;
    internal string? EnvironmentTitle => _host.Scene.Title;

    public void Dispose()
    {
        CloseArchive();
        _bridge?.Dispose();
        _briefModel?.Dispose();
    }
}
