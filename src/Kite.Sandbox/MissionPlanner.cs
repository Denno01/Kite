using Kite.Testbed;
using System.Numerics;
using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Shots;
using Kite.Simulation;
using Kite.Testbed.Scenarios;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// Full-screen 2D map of the loaded environment and of what the drone has in memory (operating area, ceiling,
/// no-fly zones, VLOS ring), with a waypoint and record-target editor. The route is checked against the drone's
/// memory and against the map's buildings, and flown as a <see cref="ShotPreset.Route"/> plan through the laptop:
/// the fly-by-wire still validates every objective.
/// </summary>
internal sealed partial class MissionPlanner
{
    public enum Tool { Select, Waypoint, Target }

    private const int SideW = 392, TopH = 54, BottomH = 30;

    private readonly SandboxApp _app;
    public MapView View { get; } = new();
    public MapLayers Layers { get; } = new();
    public Tool CurrentTool { get; private set; } = Tool.Waypoint;
    public List<Waypoint> Waypoints { get; } = new();
    public List<RecordTarget> Targets { get; } = new();
    public PlanEndAction EndAction { get; private set; } = PlanEndAction.ReturnHome;
    /// <summary>Camera aimed by the gimbal independently of the nose (see <see cref="ShotPlan.IndependentCamera"/>).</summary>
    public bool IndependentCamera { get; private set; }
    /// <summary>Open A3 (the check keeps 150 m from residential, commercial, industrial and recreational areas) or Specific (authorised).</summary>
    public OperatingCategory Category { get; private set; } = OperatingCategory.OpenA3;
    /// <summary>The plan's camera setup (from a loaded plan: the planner does not edit it yet).</summary>
    public CameraSetup? PlanCamera { get; private set; }

    /// <summary>An undo step: the route or the step being edited, targets and settings, and the plan from the brief.</summary>
    private sealed record Draft(Waypoint[] W, RecordTarget[] T, PlanEndAction E, bool Ind, OperatingCategory C, ShotPlan? Aw, int Seg, bool Edited, BriefRun? Run);
    private const string FixedDirection = "@direction";
    public string EnvironmentId { get; }

    private int _sel = -1;
    private string? _selTarget;
    private int _dragWp = -1;
    private string? _dragTarget;
    private bool _panning, _moved;
    private Vector2 _press;
    private Draft? _pressSnapshot;
    private readonly Stack<Draft> _undo = new();
    private List<RouteIssue> _issues = new();
    private FeasibilityReport? _feasibility;
    private double _nextFeasibility;
    private string _checkKey = "";
    private bool _fitted;
    private int _listScroll;
    private float _sideScroll;
    private Vec2? _hoverWorld;
    private string _toast = "";
    private double _toastUntil;

    // ---- written brief: the request box on the map, the model's live preview, the result in the sidebar ----
    private BriefSession? _briefSession;
    private BriefSession Brief => _briefSession ??= new BriefSession(_app, _app.BriefModel, EnvironmentId);
    private readonly TextBox _prompt = new()
    {
        MaxLength = 1000,
        Placeholder = "Tell the drone what to film, in Italian or English: \"Gira attorno al boschetto a 40 metri, poi segui la macchina rossa e torna a casa\"",
    };
    private Rectangle _promptR;
    private bool _autoAsk;
    private int _example;
    /// <summary>The brief run whose result the sidebar shows.</summary>
    private BriefRun? _shown;
    /// <summary>The brief run whose plan is loaded: its operator checks must be ticked before flying.</summary>
    private BriefRun? _loaded;
    /// <summary>A plan with subject shots or several routes (from the brief or a file): shown and flown as written.</summary>
    private ShotPlan? _asWritten;
    private ShotPlan? AsWritten => Waypoints.Count == 0 ? _asWritten : null;

    public MissionPlanner(SandboxApp app, string environmentId)
    {
        _app = app;
        EnvironmentId = environmentId;
    }

    /// <summary>True while the request box has the keyboard (the app then leaves the keys alone).</summary>
    public bool Typing => _prompt.Focused;
    public void FocusPrompt() => _prompt.Focused = true;
    public void Unfocus() => _prompt.Focused = false;

    /// <summary>Puts a request in the box and plans it as soon as the model server has answered the check.</summary>
    public void Ask(string text)
    {
        _prompt.Set(text);
        _autoAsk = true;
        _ = Brief;
    }

    /// <summary>True until a request given with <see cref="Ask"/> has been planned (screenshots wait for it).</summary>
    public bool BriefWaiting => _autoAsk || (_briefSession?.Busy ?? false);
    public int PreviewSteps => _briefSession?.Current is { Busy: true } r ? r.PreviewSteps : 0;

    /// <summary>Background work of the brief (also without drawing): starts a queued request, loads a finished plan.</summary>
    public void UpdateBrief()
    {
        if (_briefSession is null && !_autoAsk) return;
        var b = Brief;
        if (_autoAsk && b.Model.Checked && !b.Model.Checking) { _autoAsk = false; AskNow(); }
        if (b.Update() is { } done) TakeResult(done);
    }

    private void AskNow()
    {
        var briefed = Targets.Where(t => t.Briefed && t.SubjectId is not null).Select(t => t.SubjectId!);
        if (Brief.Start(_prompt.Text, Category, briefed) is string why) { Toast(why); return; }
        _prompt.Focused = false;
        _shown = Brief.Current;
    }

    /// <summary>A finished request: its plan goes into the planner (single route: editable; otherwise as written).</summary>
    private void TakeResult(BriefRun run)
    {
        _shown = run;
        if (run.Result?.Plan is not { } plan)
        {
            Toast(run.Error is not null ? "The model could not answer: see the sidebar" : "The model asks something: see the sidebar");
            return;
        }
        Load(plan);
        _loaded = run;
        FitRoute();
        int pending = run.Result.OperatorChecks.Count;
        Toast(!run.Result.Ok ? "Plan drawn, with problems: see the sidebar"
            : pending > 0 ? $"Plan ready: confirm {pending} check{(pending == 1 ? "" : "s")} in the sidebar, then fly"
            : "Plan ready: press FLY");
    }

    /// <summary>True when the mouse is over the map canvas (the app uses it to route scroll and clicks).</summary>
    public IReadOnlyList<RouteIssue> Issues => _issues;
    public bool HasErrors => _issues.Any(i => i.Level == RouteIssueLevel.Error);

    private void Toast(string s) { _toast = s; _toastUntil = Raylib.GetTime() + 4; }

    /// <summary>An Open A3 distance issue: about the operating category, not about the route's geometry (orange, grouped).</summary>
    private static bool IsCategoryIssue(RouteIssue i) => i.Message.StartsWith("Open A3", StringComparison.Ordinal);
    private IEnumerable<RouteIssue> GeometryErrors => _issues.Where(i => i.Level == RouteIssueLevel.Error && !IsCategoryIssue(i));
    private IEnumerable<RouteIssue> CategoryErrors => _issues.Where(i => i.Level == RouteIssueLevel.Error && IsCategoryIssue(i));
    /// <summary>Red for a route problem, orange for an Open A3 distance (the category), null when the item is fine.</summary>
    private Color? IssueColor(int index, bool leg)
    {
        var mine = _issues.Where(i => i.Level == RouteIssueLevel.Error && i.Waypoint == index && i.IsLeg == leg).ToList();
        return mine.Count == 0 ? null : mine.Any(i => !IsCategoryIssue(i)) ? Ui.Bad : Ui.Warn;
    }
    private float _checksY;
    private bool _scrollToChecks;

    private void SetCategory(OperatingCategory c)
    {
        if (c == Category) return;
        PushUndo();
        Category = c;
        Toast(Category == OperatingCategory.Specific
            ? "Specific category: only with an ENAC operational authorisation or a declared standard scenario; the A3 distances are not checked"
            : "Open A3: the route must keep 150 m from residential, commercial, industrial and recreational areas");
    }

    // ==================================================================================================================
    // model
    // ==================================================================================================================

    private Draft Snapshot() => new(Waypoints.ToArray(), Targets.ToArray(), EndAction, IndependentCamera, Category, _asWritten, _editSeg, _planEdited, _loaded);

    private void PushUndo() { _undo.Push(Snapshot()); if (_undo.Count > 100) { var keep = _undo.Take(60).Reverse().ToList(); _undo.Clear(); keep.ForEach(_undo.Push); } }

    private void Restore(Draft s)
    {
        Waypoints.Clear(); Waypoints.AddRange(s.W);
        Targets.Clear(); Targets.AddRange(s.T);
        EndAction = s.E;
        IndependentCamera = s.Ind;
        Category = s.C;
        _asWritten = s.Aw;
        _editSeg = s.Aw is null ? -1 : s.Seg;
        if (_editSeg >= 0) _editStart = StartOfStep(s.Aw!, _editSeg);
        _checkKey = "";
        _planEdited = s.Edited;
        _loaded = s.Run;
        _planVersion++;
        if (_selStep >= (_asWritten?.Segments.Length ?? 0)) _selStep = -1;
        _sel = System.Math.Min(_sel, Waypoints.Count - 1);
        if (_selTarget is not null && Targets.All(t => t.Id != _selTarget)) _selTarget = null;
    }

    public void Clear() { PushUndo(); Waypoints.Clear(); Targets.Clear(); _sel = -1; _selTarget = null; _asWritten = null; _loaded = null; ResetSteps(); }

    public void Load(ShotPlan plan)
    {
        PushUndo();
        Waypoints.Clear(); Targets.Clear();
        _loaded = null;
        ResetSteps();
        // the planner edits a single route; anything else (a route then a follow, several routes) is shown and flown as written
        bool single = plan.Segments.Length == 1 && plan.Segments[0].Preset == ShotPreset.Route;
        _asWritten = single || plan.Segments.Length == 0 ? null : plan;
        var seg = single ? plan.Segments[0] : null;
        if (seg?.Waypoints is { } w) Waypoints.AddRange(w);
        if (plan.Targets is { } t) Targets.AddRange(t);
        EndAction = plan.EndAction;
        IndependentCamera = plan.IndependentCamera;
        Category = plan.Category;
        PlanCamera = plan.CameraSetup;
        _sel = Waypoints.Count > 0 ? 0 : -1;
        _selTarget = null;
    }

    /// <summary>The route as edited, or (<paramref name="flown"/>) with the curves fitted around obstacles: what the drone flies.</summary>
    public ShotPlan ToPlan(bool flown = false) => new()
    {
        Name = $"{_app.Host.Scene.Title} mission",
        SubjectId = Targets.FirstOrDefault(t => t.SubjectId is not null)?.SubjectId,
        Targets = Targets.ToArray(),
        EndAction = EndAction,
        IndependentCamera = IndependentCamera,
        Category = Category,
        CameraSetup = PlanCamera,
        Segments = [new ShotSegment { Preset = ShotPreset.Route, TransitionS = 0, Description = "map planner route", Waypoints = flown && _flown.Length == Waypoints.Count ? _flown : Waypoints.ToArray() }],
    };

    public static ShotPlan? Example(string env) => env switch
    {
        "citylife" => ScenarioLibrary.CityLifeTour(),
        "default" => new ShotPlan
        {
            Name = "Test field: lap of the road loop",
            Targets = [new RecordTarget { Id = "car", Name = "red car", SubjectId = "red-car", Briefed = true }, new RecordTarget { Id = "farm", Name = "farmhouse", North = 150, East = -90, HeightM = 6 }],
            EndAction = PlanEndAction.ReturnHome,
            Segments =
            [
                new ShotSegment
                {
                    Preset = ShotPreset.Route, TransitionS = 0,
                    Waypoints =
                    [
                        new Waypoint { North = 40, East = -40, HeightM = 25, LookAt = "car" },
                        new Waypoint { North = 190, East = 10, HeightM = 35, LookAt = "car" },
                        new Waypoint { North = 190, East = 170, HeightM = 35, LookAt = "car" },
                        new Waypoint { North = 80, East = 60, HeightM = 40, LookAt = "farm", HoldS = 6, SpeedMps = 4 },
                        new Waypoint { North = 20, East = 20, HeightM = 30 },
                    ],
                },
            ],
        },
        _ => null,
    };

    private string MissionFile => Path.Combine(SandboxApp.RepoRoot, "missions", $"{EnvironmentId}.json");

    private void Save()
    {
        try
        {
            Directory.CreateDirectory(Path.GetDirectoryName(MissionFile)!);
            if (EditingStep) CommitStepEdit();
            File.WriteAllText(MissionFile, ShotPlanJson.Serialize(AsWritten is { } aw ? aw with { EndAction = EndAction, Category = Category, Targets = Targets.ToArray() } : ToPlan()));
            Toast($"Saved to missions/{EnvironmentId}.json");
        }
        catch (Exception ex) { Toast("Save failed: " + ex.Message); }
    }

    private void LoadFile()
    {
        try
        {
            if (!File.Exists(MissionFile)) { Toast($"No saved mission (missions/{EnvironmentId}.json)"); return; }
            var plan = ShotPlanJson.ReadFile(MissionFile);
            Load(plan);
            Toast($"Loaded missions/{EnvironmentId}.json");
        }
        catch (Exception ex) { Toast("Load failed: " + ex.Message); }
    }

    private Waypoint[] _flown = [];

    /// <summary>The path the drone will fly (curves fitted to the map), or null without waypoints.</summary>
    public RoutePath? PlannedPath { get; private set; }

    private Vec3 RouteStart()
    {
        var host = _app.Host;
        // a step of a plan from the brief starts where the step before it ends
        if (EditingStep) return _editStart;
        double h = Waypoints.Count > 0 ? Waypoints[0].HeightM : 30;
        return host.Airborne ? host.World.Truth.Position : new Vec3(0, 0, -System.Math.Min(h, 30));
    }

    /// <summary>Runs the pre-flight check now; true when the route has no errors.</summary>
    public bool CheckNow() { _checkKey = ""; Recheck(); return Waypoints.Count > 0 && !HasErrors; }

    private void Recheck()
    {
        if (_asWritten is not null && Waypoints.Count > 0 && _editSeg < 0) { _asWritten = null; _loaded = null; }
        var key = string.Join(";", Waypoints.Select(w => $"{w.North:F1},{w.East:F1},{w.HeightM},{w.SpeedMps},{w.HoldS},{w.TurnRadiusM},{w.LookAt},{w.Camera}"))
                  + "|" + string.Join(";", Targets.Select(t => $"{t.Id}:{t.Briefed}")) + "|" + EndAction + "|" + Category + "|" + (_app.Host.Airborne ? "air" : "ground");
        if (key == _checkKey) return;
        _checkKey = key;
        var host = _app.Host;
        var scene = host.Scene;
        string? ObstacleAt(Vec3 p) => scene.ObstacleNear(p);
        _issues = Waypoints.Count == 0 ? new() : RoutePlanning.Check(Waypoints, Targets, host.FlightControlConfig.Site, host.FlightControlConfig.Limits, RouteStart(), ObstacleAt, scene.LandUse, Category);
        _flown = RoutePlanning.FitCorners(Waypoints, host.FlightControlConfig.Site, host.FlightControlConfig.Limits, RouteStart(), ObstacleAt);
        PlannedPath = Waypoints.Count == 0 ? null : RoutePath.Build(RouteStart(), _flown, host.FlightControlConfig.Limits);
        if (Waypoints.Count > 0)
            _issues.AddRange(CameraPlanning.Check(ToPlan(), host.FlightControlConfig.Camera, host.World.Config.LightEv100));
        if (Waypoints.Count > 0)
            foreach (var e in ShotPlanJson.Validate(ToPlan()))
                _issues.Add(new RouteIssue(RouteIssueLevel.Error, -1, false, e));

    }

    // ==================================================================================================================
    // frame
    // ==================================================================================================================

    /// <summary>Handles input and draws the whole map screen.</summary>
    public void Frame(int w, int h)
    {
        var host = _app.Host;
        View.Rect = new Rectangle(0, TopH, w - SideW, h - TopH - BottomH);
        if (!_fitted) { View.FitScene(host.Scene, host.FlightControlConfig.Site); _fitted = true; }
        if (Waypoints.Count == 0 && _asWritten is null && !Brief.Busy && host.Laptop.ActivePlan is { } ap && ap.Segments.Any(s => s.Preset == ShotPreset.Route)) Load(ap);
        UpdateBrief();
        Recheck();
        RecheckPlan();
        float pw = System.Math.Max(320, System.Math.Min(820, View.Rect.Width - 28 - 250));
        _promptR = new Rectangle(View.Rect.X + 14, View.Rect.Y + View.Rect.Height - 14 - 104, pw, 104);

        Raylib.ClearBackground(Ui.Bg);
        Keys();
        CanvasInput();

        MapRenderer.Begin(View);
        MapRenderer.World(View, host.Scene, _app.AerialFor(host.Scene), Layers);
        MapRenderer.Memory(View, host.FlightControlConfig.Site, host.FlightControlConfig.Limits, Layers, _hoverWorld);
        if (Layers.Zones && Category == OperatingCategory.OpenA3) DrawLandUse(host.Scene);
        // while the model writes: its route so far; a plan shown as written; else the route being edited
        var live = Brief.Current is { Busy: true } cur ? cur.Preview : null;
        if (live is not null) PlanOverlay.Draw(View, live, host, Layers.Labels, pen: true);
        else if (_asWritten is not null && (AsWritten is not null || EditingStep))
        {
            // the plan from the brief; the step being edited is drawn (and dragged) as an ordinary route
            PlanOverlay.Draw(View, ShownPlan!, host, Layers.Labels, skip: _editSeg, focus: _selStep);
            if (EditingStep) DrawRoute();
        }
        else DrawRoute();
        MapRenderer.Live(View, host, _app.Trail, _app.TrackedId, Layers);
        MapRenderer.End();
        MapRenderer.ScaleAndNorth(View);
        Legend();
        PromptBar();

        TopBar(w);
        Sidebar(w, h);
        BottomBar(w, h);
        IssueTooltip();
        if (Raylib.GetTime() < _toastUntil)
        {
            int tw = Ui.Measure(_toast, 15) + 30;
            var r = new Rectangle(View.Rect.X + (View.Rect.Width - tw) / 2, View.Rect.Y + 14, tw, 32);
            Ui.Box(r, new Color(24, 30, 42, 240));
            Ui.Outline(r, Ui.Accent);
            Ui.TextCentered(_toast, r, 15, Ui.Fg);
        }
    }

    /// <summary>Open A3: outlines of the residential, commercial, industrial and recreational areas the route must keep 150 m from.</summary>
    private void DrawLandUse(WorldScene scene)
    {
        foreach (var a in scene.LandUse)
        {
            var c = a.Kind switch
            {
                LandUseKind.Residential => new Color(255, 200, 90, 110),
                LandUseKind.Commercial => new Color(200, 140, 255, 110),
                LandUseKind.Industrial => new Color(170, 170, 170, 110),
                _ => new Color(110, 230, 130, 110),
            };
            var v = a.Area.Vertices;
            for (int i = 0; i < v.Length; i++) Raylib.DrawLineEx(View.S(v[i]), View.S(v[(i + 1) % v.Length]), 1.5f, c);
        }
    }

    // ---- keyboard -----------------------------------------------------------------------------------------------

    private void Keys()
    {
        if (_prompt.Focused) return;
        bool ctrl = Raylib.IsKeyDown(KeyboardKey.LeftControl) || Raylib.IsKeyDown(KeyboardKey.RightControl);
        bool P(KeyboardKey k) => Raylib.IsKeyPressed(k) || Raylib.IsKeyPressedRepeat(k);
        if (ctrl)
        {
            if (P(KeyboardKey.Z) && _undo.Count > 0) Restore(_undo.Pop());
            if (P(KeyboardKey.S)) Save();
            if (P(KeyboardKey.O)) LoadFile();
            return;
        }
        if (P(KeyboardKey.Q)) CurrentTool = Tool.Select;
        if (P(KeyboardKey.W)) CurrentTool = Tool.Waypoint;
        if (P(KeyboardKey.T)) CurrentTool = Tool.Target;
        if (P(KeyboardKey.F)) FitRoute();
        if (P(KeyboardKey.C)) View.Centre = _app.Host.World.Truth.Position.Horizontal;
        if (P(KeyboardKey.Enter) || P(KeyboardKey.KpEnter)) Fly();
        if (P(KeyboardKey.Delete) || P(KeyboardKey.Backspace)) DeleteSelected();
        if (_sel >= 0 && _sel < Waypoints.Count)
        {
            var wp = Waypoints[_sel];
            if (P(KeyboardKey.Up)) Edit(wp with { HeightM = System.Math.Min(115, wp.HeightM + 5) });
            if (P(KeyboardKey.Down)) Edit(wp with { HeightM = System.Math.Max(5, wp.HeightM - 5) });
            if (P(KeyboardKey.Right)) Edit(wp with { SpeedMps = System.Math.Min(12, wp.SpeedMps + 1) });
            if (P(KeyboardKey.Left)) Edit(wp with { SpeedMps = System.Math.Max(1, wp.SpeedMps - 1) });
        }
    }

    private void Edit(Waypoint w)
    {
        if (_sel < 0 || _sel >= Waypoints.Count || Waypoints[_sel] == w) return;
        PushUndo();
        Waypoints[_sel] = w;
    }

    private void DeleteSelected()
    {
        if (_sel >= 0 && _sel < Waypoints.Count)
        {
            PushUndo();
            Waypoints.RemoveAt(_sel);
            _sel = System.Math.Min(_sel, Waypoints.Count - 1);
        }
        else if (_selTarget is string id)
        {
            PushUndo();
            Targets.RemoveAll(t => t.Id == id);
            for (int i = 0; i < Waypoints.Count; i++) if (Waypoints[i].LookAt == id) Waypoints[i] = Waypoints[i] with { LookAt = null };
            _selTarget = null;
        }
    }

    private void FitRoute()
    {
        var pts = Waypoints.Concat(AsWritten?.Segments.SelectMany(sg => sg.Waypoints ?? []) ?? []).Select(w => new Vec2(w.North, w.East))
            .Concat(Targets.Where(t => t.SubjectId is null).Select(t => new Vec2(t.North, t.East))).Append(Vec2.Zero).ToList();
        if (pts.Count < 2) { View.FitScene(_app.Host.Scene, _app.Host.FlightControlConfig.Site); return; }
        View.Fit(new Vec2(pts.Min(p => p.X), pts.Min(p => p.Y)) - new Vec2(40, 40), new Vec2(pts.Max(p => p.X), pts.Max(p => p.Y)) + new Vec2(40, 40));
    }

    // ---- mouse on the canvas -----------------------------------------------------------------------------------

    private Vector2 TargetScreen(RecordTarget t)
    {
        // a subject: where the tracker sees it, else on its route (the operator does not know where it is)
        if (t.SubjectId is string id && OperatorView.Where(_app.Host, id) is Vec2 at) return View.S(at);
        return View.S(new Vec2(t.North, t.East));
    }

    private int HitWaypoint(Vector2 m)
    {
        for (int i = Waypoints.Count - 1; i >= 0; i--)
            if (Vector2.Distance(View.S(new Vec2(Waypoints[i].North, Waypoints[i].East)), m) < 13) return i;
        return -1;
    }

    private RecordTarget? HitTarget(Vector2 m) => Targets.LastOrDefault(t => Vector2.Distance(TargetScreen(t), m) < 13);

    /// <summary>A participant under the mouse (its marker or its route); passers-by are not on the operator's map.</summary>
    private SimSubject? HitSubject(Vector2 m) => OperatorView.Hit(View, _app.Host, m);

    private int HitLeg(Vector2 m)
    {
        for (int i = 1; i < Waypoints.Count; i++)
        {
            var a = View.S(new Vec2(Waypoints[i - 1].North, Waypoints[i - 1].East));
            var b = View.S(new Vec2(Waypoints[i].North, Waypoints[i].East));
            var ab = b - a;
            float u = ab.LengthSquared() < 1 ? 0 : System.Math.Clamp(Vector2.Dot(m - a, ab) / ab.LengthSquared(), 0, 1);
            if (u > 0.08f && u < 0.92f && Vector2.Distance(a + ab * u, m) < 7) return i;
        }
        return -1;
    }

    private Obstacle? BuildingAt(Vec2 p) => _app.Host.Scene.Obstacles.LastOrDefault(o => o.Kind == ObstacleKind.Building && new Polygon2 { Vertices = o.Footprint() }.Contains(p));

    private void CanvasInput()
    {
        var m = Raylib.GetMousePosition();
        bool overPrompt = m.X >= _promptR.X && m.X < _promptR.X + _promptR.Width && m.Y >= _promptR.Y - (Brief.Busy ? 70 : 0) && m.Y < _promptR.Y + _promptR.Height;
        bool over = View.Contains(m) && !overPrompt;
        _hoverWorld = over ? View.W(m) : null;
        if (over)
        {
            float wheel = Raylib.GetMouseWheelMove();
            if (wheel != 0) View.ZoomAt(m, System.Math.Pow(1.18, wheel));
            if (Raylib.IsMouseButtonDown(MouseButton.Right) || Raylib.IsMouseButtonDown(MouseButton.Middle)) View.Pan(Raylib.GetMouseDelta());
        }

        if (over && Raylib.IsMouseButtonPressed(MouseButton.Left))
        {
            _press = m;
            _moved = false;
            // a waypoint of the plan from the brief: its step opens for editing, and the drag below moves the waypoint
            var (ps, pk) = HitPlanWaypoint(m);
            if (HitWaypoint(m) < 0 && ps >= 0) BeginStepEdit(ps, pk);
            _pressSnapshot = Snapshot();
            int wi = HitWaypoint(m);
            var ti = HitTarget(m);
            if (wi >= 0) { _sel = wi; _selTarget = null; _dragWp = wi; }
            else if (ti is not null && CurrentTool != Tool.Waypoint) { _selTarget = ti.Id; _sel = -1; if (ti.SubjectId is null) _dragTarget = ti.Id; }
            else
            {
                var world = View.W(m);
                switch (CurrentTool)
                {
                    case Tool.Waypoint when _asWritten is { } awp && _editSeg < 0
                                            && !(_selStep >= 0 && _selStep < awp.Segments.Length && awp.Segments[_selStep].Preset == ShotPreset.Route):
                        // a plan from the brief is not replaced by a stray click: waypoints go into a route step
                        Toast("Select a route step in the sidebar to add waypoints to it, or Clear to draw a new route");
                        _panning = true;
                        break;
                    case Tool.Waypoint:
                    {
                        if (_asWritten is not null && _editSeg < 0) BeginStepEdit(_selStep, -1);
                        PushUndo();
                        var prev = _sel >= 0 && _sel < Waypoints.Count ? Waypoints[_sel] : Waypoints.LastOrDefault();
                        var wp = new Waypoint
                        {
                            North = System.Math.Round(world.X, 1), East = System.Math.Round(world.Y, 1),
                            HeightM = prev?.HeightM ?? 30, SpeedMps = prev?.SpeedMps ?? 6, LookAt = prev?.LookAt,
                        };
                        int leg = HitLeg(m);
                        if (leg > 0) { Waypoints.Insert(leg, wp); _sel = leg; }
                        else { Waypoints.Add(wp); _sel = Waypoints.Count - 1; }
                        _selTarget = null;
                        _dragWp = _sel;
                        break;
                    }
                    case Tool.Target:
                        AddTargetAt(m, world);
                        break;
                    default:
                        _panning = true;
                        break;
                }
            }
        }

        if (Raylib.IsMouseButtonDown(MouseButton.Left) && Vector2.Distance(m, _press) > 3) _moved = true;
        if (Raylib.IsMouseButtonDown(MouseButton.Left) && _moved)
        {
            var world = View.W(m);
            if (_dragWp >= 0 && _dragWp < Waypoints.Count)
            {
                if (_pressSnapshot is { } s && !_undo.Contains(s)) { _undo.Push(s); _pressSnapshot = null; }
                Waypoints[_dragWp] = Waypoints[_dragWp] with { North = System.Math.Round(world.X, 1), East = System.Math.Round(world.Y, 1) };
            }
            else if (_dragTarget is string id)
            {
                if (_pressSnapshot is { } s) { _undo.Push(s); _pressSnapshot = null; }
                int k = Targets.FindIndex(t => t.Id == id);
                if (k >= 0) Targets[k] = Targets[k] with { North = System.Math.Round(world.X, 1), East = System.Math.Round(world.Y, 1) };
            }
            else if (_panning) View.Pan(Raylib.GetMouseDelta());
        }
        if (Raylib.IsMouseButtonReleased(MouseButton.Left))
        {
            if (_panning && !_moved) { _sel = -1; _selTarget = null; }
            _dragWp = -1; _dragTarget = null; _panning = false; _pressSnapshot = null;
        }
    }

    private void AddTargetAt(Vector2 m, Vec2 world)
    {
        RecordTarget t;
        if (HitSubject(m) is { } subj)
        {
            var existing = Targets.FirstOrDefault(x => x.SubjectId == subj.Id);
            if (existing is not null) { _selTarget = existing.Id; _sel = -1; return; }
            t = new RecordTarget { Id = UniqueId(subj.Id), Name = subj.DisplayName, SubjectId = subj.Id };
        }
        else if (BuildingAt(world) is { } b)
        {
            double hgt = System.Math.Round(System.Math.Min(b.Height * 0.85, 140));
            t = new RecordTarget { Id = UniqueId(b.Label is null ? "building" : b.Name), Name = b.Label ?? $"building ({b.Height:F0} m)", North = System.Math.Round(world.X, 1), East = System.Math.Round(world.Y, 1), HeightM = hgt };
        }
        else t = new RecordTarget { Id = UniqueId("point"), Name = $"point {Targets.Count(x => x.SubjectId is null) + 1}", North = System.Math.Round(world.X, 1), East = System.Math.Round(world.Y, 1), HeightM = 1.5 };
        PushUndo();
        Targets.Add(t);
        _selTarget = t.Id;
        // handy: the selected waypoint starts filming the new target if it was filming nothing
        if (_sel >= 0 && _sel < Waypoints.Count && Waypoints[_sel].LookAt is null) Waypoints[_sel] = Waypoints[_sel] with { LookAt = t.Id };
        _sel = -1;
        Toast($"Target added: {t.Name}. Assign it to waypoints in the sidebar.");
    }

    private string UniqueId(string baseId)
    {
        string id = baseId; int n = 2;
        while (Targets.Any(t => t.Id == id)) id = $"{baseId}-{n++}";
        return id;
    }

    // ---- route drawing -------------------------------------------------------------------------------------------

    private void DrawRoute()
    {
        var host = _app.Host;
        var running = host.Laptop.Shot is { } sh && sh.CurrentSegment?.Preset == ShotPreset.Route ? sh : null;
        var legColor = new Dictionary<int, Color>();
        for (int i = 0; i < Waypoints.Count; i++) if (IssueColor(i, leg: true) is Color lc) legColor[i] = lc;

        // look-at lines
        for (int i = 0; i < Waypoints.Count; i++)
        {
            if (Waypoints[i].LookAt is not string id || Targets.FirstOrDefault(t => t.Id == id) is not { } t) continue;
            float alpha = i == _sel ? 0.8f : 0.22f;
            MapRenderer.Dashed(View.S(new Vec2(Waypoints[i].North, Waypoints[i].East)), TargetScreen(t), 1.5f, Ui.A(Ui.Magenta, alpha), 5);
        }
        // the straight lines through the waypoints (faint), then the path that is actually flown: curves at fly-by waypoints
        if (Waypoints.Count > 0)
        {
            var start = View.S(running?.Path?.Start ?? RouteStart());
            MapRenderer.Dashed(start, View.S(new Vec2(Waypoints[0].North, Waypoints[0].East)), 1, new Color(170, 200, 255, 70), 6);
            for (int i = 1; i < Waypoints.Count; i++)
                Raylib.DrawLineEx(View.S(new Vec2(Waypoints[i - 1].North, Waypoints[i - 1].East)), View.S(new Vec2(Waypoints[i].North, Waypoints[i].East)), 1, new Color(170, 200, 255, 60));
        }
        if ((running?.Path ?? PlannedPath) is { } flown)
        {
            var pts = flown.Samples(1.5).Select(q => (P: View.S(q.Point.Horizontal), q.Leg)).ToList();
            for (int pass = 0; pass < 2; pass++)
                for (int k = 1; k < pts.Count; k++)
                {
                    var (a, _) = pts[k - 1];
                    var (b, leg) = pts[k];
                    if (Vector2.DistanceSquared(a, b) < 0.01f) continue;
                    if (pass == 0) { Raylib.DrawLineEx(a, b, 6, new Color(0, 0, 0, 90)); continue; }
                    bool bad = legColor.TryGetValue(leg, out var badC);
                    bool active = running is not null && running.WaypointIndex == leg;
                    var c = bad ? badC : active ? Ui.Good : leg == 0 ? new Color(170, 200, 255, 170) : new Color(92, 172, 255, 255);
                    Raylib.DrawLineEx(a, b, bad ? 3 : 3.5f, c);
                    Raylib.DrawCircleV(b, (bad ? 3 : 3.5f) / 2, c);
                }
        }
        for (int i = 1; i < Waypoints.Count; i++)
        {
            var a = View.S(new Vec2(Waypoints[i - 1].North, Waypoints[i - 1].East));
            var b = View.S(new Vec2(Waypoints[i].North, Waypoints[i].East));
            bool bad = legColor.TryGetValue(i, out var badC);
            bool active = running is not null && running.WaypointIndex == i;
            var c = bad ? badC : active ? Ui.Good : new Color(92, 172, 255, 255);
            // direction chevron and leg label
            var mid = (a + b) / 2; var dir = Vector2.Normalize(b - a); var nrm = new Vector2(-dir.Y, dir.X);
            if (Vector2.Distance(a, b) > 40)
            {
                Raylib.DrawTriangle(mid + dir * 7, mid - dir * 5 - nrm * 6, mid - dir * 5 + nrm * 6, c);
                Raylib.DrawTriangle(mid + dir * 7, mid - dir * 5 + nrm * 6, mid - dir * 5 - nrm * 6, c);
            }
            if (Vector2.Distance(a, b) > 120 && Layers.Labels)
            {
                double len = (new Vec2(Waypoints[i].North, Waypoints[i].East) - new Vec2(Waypoints[i - 1].North, Waypoints[i - 1].East)).Length;
                string s = $"{len:F0} m  {Waypoints[i].SpeedMps:F0} m/s";
                var p = mid + nrm * 14;
                Ui.Text(s, p.X - Ui.Measure(s, 11) / 2f + 1, p.Y - 6, 11, new Color(0, 0, 0, 200));
                Ui.Text(s, p.X - Ui.Measure(s, 11) / 2f, p.Y - 7, 11, new Color(200, 220, 255, 230));
            }
        }
        // targets
        foreach (var t in Targets)
        {
            var p = TargetScreen(t);
            bool sel = t.Id == _selTarget;
            if (t.SubjectId is null)
            {
                float s = sel ? 11 : 9;
                Raylib.DrawTriangle(p + new Vector2(0, -s), p + new Vector2(-s, 0), p + new Vector2(0, s), Ui.Magenta);
                Raylib.DrawTriangle(p + new Vector2(0, -s), p + new Vector2(0, s), p + new Vector2(s, 0), Ui.Magenta);
                Raylib.DrawCircleV(p, 2.5f, Color.White);
            }
            else Raylib.DrawRing(p, 15, sel ? 19 : 17.5f, 0, 360, 32, Ui.Magenta);
            if (sel) Raylib.DrawCircleLinesV(p, 22, Color.White);
            string label = t.Name ?? t.Id;
            Ui.Text(label, p.X + 14, p.Y - 20, 12, new Color(0, 0, 0, 200));
            Ui.Text(label, p.X + 13, p.Y - 21, 12, new Color(250, 190, 245, 255));
        }
        // fixed camera directions: an arrow, plus an arc for the pan
        for (int i = 0; i < Waypoints.Count; i++)
        {
            if (Waypoints[i].Camera is not { } cam) continue;
            var p = View.S(new Vec2(Waypoints[i].North, Waypoints[i].East));
            float a0 = (float)cam.BearingDeg, alpha = i == _sel ? 1f : 0.6f;
            if (System.Math.Abs(cam.SweepDeg) > 1)
            {
                float sweep = (float)System.Math.Clamp(cam.SweepDeg, -359.9, 359.9);
                // raylib angles: 0 = +x (east on the map), clockwise on screen = compass clockwise
                float s0 = a0 - 90, s1 = a0 - 90 + sweep;
                Raylib.DrawRing(p, 22, 25, System.Math.Min(s0, s1), System.Math.Max(s0, s1), 36, Ui.A(CamColor, 0.55f * alpha));
            }
            foreach (var (ang, len) in new[] { (a0, 40f), (a0 + (float)cam.SweepDeg, System.Math.Abs(cam.SweepDeg) > 1 ? 30f : 0f) })
            {
                if (len <= 0) continue;
                double r = ang * MathUtil.Deg2Rad;
                var d = new Vector2((float)System.Math.Sin(r), (float)-System.Math.Cos(r));
                var tip = p + d * len; var nrm = new Vector2(-d.Y, d.X);
                Raylib.DrawLineEx(p + d * 12, tip, 2.5f, Ui.A(CamColor, alpha));
                Raylib.DrawTriangle(tip + d * 6, tip - nrm * 5, tip + nrm * 5, Ui.A(CamColor, alpha));
                Raylib.DrawTriangle(tip + d * 6, tip + nrm * 5, tip - nrm * 5, Ui.A(CamColor, alpha));
            }
        }

        // waypoints
        for (int i = 0; i < Waypoints.Count; i++)
        {
            var w = Waypoints[i];
            var p = View.S(new Vec2(w.North, w.East));
            var badC = IssueColor(i, leg: false);
            bool sel = i == _sel, bad = badC is not null;
            bool active = running is not null && running.WaypointIndex == i;
            if (active) Raylib.DrawRing(p, 16, 18 + 3 * MathF.Sin((float)Raylib.GetTime() * 6), 0, 360, 32, Ui.Good);
            var fill = bad ? badC!.Value : sel ? new Color(255, 255, 255, 255) : new Color(40, 116, 214, 255);
            Raylib.DrawCircleV(p, 12, new Color(0, 0, 0, 110));
            Raylib.DrawCircleV(p, 11, fill);
            Raylib.DrawRing(p, 10, 12, 0, 360, 32, sel ? Ui.Accent : Color.White);
            Ui.TextCentered((i + 1).ToString(), new Rectangle(p.X - 11, p.Y - 11, 22, 22), 13, sel ? new Color(20, 30, 50, 255) : Color.White);
            if (Layers.Labels)
            {
                string tag = $"{w.HeightM:F0} m" + (w.HoldS > 0 ? $" · hold {w.HoldS:F0} s" : w.TurnRadiusM == 0 && i < Waypoints.Count - 1 ? " · stop" : "") + (w.Record ? "" : " · no rec");
                Ui.Text(tag, p.X + 15, p.Y + 3, 11, new Color(0, 0, 0, 200));
                Ui.Text(tag, p.X + 14, p.Y + 2, 11, new Color(210, 226, 255, 255));
            }
        }
    }

    private void Legend()
    {
        var r = new Rectangle(View.Rect.X + View.Rect.Width - 236, View.Rect.Y + View.Rect.Height - 128, 224, 116);
        Ui.Box(r, new Color(12, 14, 19, 215));
        int x = (int)r.X + 12, y = (int)r.Y + 10;
        Ui.Text("DRONE MEMORY", x, y, 11, Ui.Faint); y += 18;
        void Row(Color c, string s, bool dashed = false)
        {
            if (dashed) MapRenderer.Dashed(new Vector2(x, y + 7), new Vector2(x + 22, y + 7), 2.5f, c, 5);
            else { Raylib.DrawRectangle(x, y + 1, 22, 12, Ui.A(c, 0.3f)); Raylib.DrawRectangleLines(x, y + 1, 22, 12, c); }
            Ui.Text(s, x + 30, y, 12, Ui.Dim); y += 18;
        }
        Row(new Color(90, 170, 255, 255), "operating area", true);
        Row(MapRenderer.ZoneRed, "no-fly zone");
        Row(MapRenderer.ZoneOrange, "no-fly below a height");
        Row(new Color(255, 255, 255, 160), "VLOS limit around the pilot", true);
        Ui.Text("Buildings: map only, no obstacle sensing", x, y + 1, 11, Ui.Faint);
    }

    // ---- chrome ----------------------------------------------------------------------------------------------------

    private void TopBar(int w)
    {
        var host = _app.Host;
        Raylib.DrawRectangle(0, 0, w, TopH, Ui.Panel);
        Raylib.DrawLine(0, TopH, w, TopH, Ui.Line);
        Ui.Text("MAP", 18, 10, 20, Ui.Fg);
        Ui.Text(host.Scene.Title, 18, 32, 12, Ui.Dim);
        int x = 190;
        int tool = Ui.Segmented(new Rectangle(x, 11, 330, 32), ["Select  Q", "Waypoint  W", "Target  T"], (int)CurrentTool, 14);
        CurrentTool = (Tool)tool;
        x += 350;
        Layers.Aerial = Ui.Toggle(new Rectangle(x, 14, 86, 26), "Aerial", Layers.Aerial && _app.AerialFor(host.Scene) is not null, _app.AerialFor(host.Scene) is not null); x += 92;
        Layers.Zones = Ui.Toggle(new Rectangle(x, 14, 76, 26), "Zones", Layers.Zones); x += 82;
        Layers.Buildings = Ui.Toggle(new Rectangle(x, 14, 96, 26), "Buildings", Layers.Buildings); x += 102;
        Layers.People = Ui.Toggle(new Rectangle(x, 14, 82, 26), "People", Layers.People); x += 88;
        Layers.Labels = Ui.Toggle(new Rectangle(x, 14, 78, 26), "Labels", Layers.Labels); x += 84;
        Layers.Truth = Ui.Toggle(new Rectangle(x, 14, 96, 26), "Sim truth", Layers.Truth); x += 110;

        string mode = host.Fbw.Mode.ToString().ToUpperInvariant();
        int mx = w - SideW - 8 - Ui.Measure(mode, 13) - 14 - 140;
        if (mx > x) Ui.Chip(mode, mx, 18, SandboxApp.ModeColor(host.Fbw.Mode), 13);
        if (mx > x) Ui.Text($"t {host.Time:F0} s{(_app.Paused ? "  PAUSED" : "")}", mx + Ui.Measure(mode, 13) + 24, 19, 13, Ui.Dim);
        if (Ui.Button(new Rectangle(w - 180, 11, 166, 32), "3D VIEW   Tab", Ui.Style.Normal)) _app.CloseMap();
    }

    private void BottomBar(int w, int h)
    {
        var host = _app.Host;
        Raylib.DrawRectangle(0, h - BottomH, w - SideW, BottomH, Ui.Panel);
        Raylib.DrawLine(0, h - BottomH, w - SideW, h - BottomH, Ui.Line);
        int y = h - BottomH + 8;
        if (_hoverWorld is Vec2 p)
        {
            string pos = $"N {p.X:F0}  E {p.Y:F0} m";
            if (host.FlightControlConfig.Site.Origin is { } geo)
            {
                var g = geo.ToGeo(p.ToVec3(0));
                pos += $"   {g.LatitudeDeg:F5}, {g.LongitudeDeg:F5}";
            }
            Ui.Text(pos, 14, y, 13, Ui.Dim);
            var what = new List<string>();
            if (BuildingAt(p) is { } b) what.Add($"{b.Label ?? "building"} · {b.Height:F0} m");
            var e = host.FlightControlConfig.Site.Geofence;
            foreach (var z in e.NoFlyZones) if (z.HorizontalClearance(p) < 0) what.Add($"no-fly: {z.Name}");
            if (e.KeepIn is Polygon2 k && !k.Contains(p)) what.Add("outside the operating area");
            if (what.Count > 0) Ui.Text(Ui.Clip(string.Join("   |   ", what), (int)View.Rect.Width - 560, 13), 330, y, 13, Ui.Fg);
        }
        string hint = CurrentTool switch
        {
            Tool.Waypoint => "click: add waypoint · click a leg: insert · drag: move · Del: delete",
            Tool.Target => "click a car/person: track it · click a building or the ground: fixed target",
            _ => "click: select · drag: pan · wheel: zoom · F: fit route · C: centre drone",
        };
        int hw = Ui.Measure(hint, 12);
        Ui.Text(hint, w - SideW - hw - 14, y + 1, 12, Ui.Faint);
    }

    private void Sidebar(int w, int h)
    {
        var host = _app.Host;
        int x0 = w - SideW, x = x0 + 18, cw = SideW - 36;
        Raylib.DrawRectangle(x0, TopH, SideW, h - TopH, Ui.Panel);
        Raylib.DrawLine(x0, TopH, x0, h, Ui.Line);
        int y = TopH + 14;

        // ---- header ----
        Ui.Text("Mission", x, y, 20, Ui.Fg);
        int errors = _issues.Count(i => i.Level == RouteIssueLevel.Error), warnings = _issues.Count - errors;
        int geomErrors = GeometryErrors.Count(), catErrors = errors - geomErrors;
        string ready = Category == OperatingCategory.Specific ? "READY · SPECIFIC" : "READY · A3";
        var (chip, cc) = AsWritten is { } awp ? (!PlanOk ? "BRIEF PLAN · PROBLEMS" : $"BRIEF PLAN · {awp.Segments.Length} STEPS", !PlanOk ? Ui.Warn : Ui.Accent)
            : Waypoints.Count == 0 ? ("EMPTY", Ui.Faint)
            : geomErrors == 0 && catErrors > 0 ? ("OPEN A3 · TOO CLOSE TO AREAS", Ui.Warn)
            : geomErrors > 0 ? ($"{geomErrors} ERROR{(geomErrors > 1 ? "S" : "")}" + (catErrors > 0 ? " + A3" : ""), Ui.Bad) : errors > 0 ? ($"{errors} ERROR{(errors > 1 ? "S" : "")}", Ui.Bad) : warnings > 0 ? (ready + " · WARNINGS", Ui.Warn) : (ready, Ui.Good);
        Ui.Chip(chip, x0 + SideW - 18 - Ui.Measure(chip, 12) - 14, y + 4, cc);
        var chipR = new Rectangle(x0 + SideW - 18 - Ui.Measure(chip, 12) - 14, y + 4, Ui.Measure(chip, 12) + 14, 20);
        if (errors > 0 && Ui.Hover(chipR))
        {
            Raylib.SetMouseCursor(MouseCursor.PointingHand);
            if (Raylib.IsMouseButtonPressed(MouseButton.Left)) _scrollToChecks = true;
        }
        y += 36;

        // everything between the header and the buttons at the bottom scrolls (mouse wheel) when it does not fit
        // while the motors run, the emergency kill sits above the actions (the panel scrolls 40 px less)
        var telK = host.Laptop.LastTelemetry;
        bool armedK = telK?.Armed == true, terminatedK = telK?.Mode == FlightMode.Terminated;
        int contentTop = y, contentBottom = h - 104 - 42 - (armedK || terminatedK ? 42 : 0);
        // (the clip starts a little higher: the first row's toggle sits 6 px above its line)
        var contentR = new Rectangle(x0, contentTop - 8, SideW, contentBottom - contentTop + 8);
        float wheel = Raylib.GetMouseWheelMove();
        bool wheelUsed = false;
        Ui.BeginClip(contentR);
        y = contentTop - (int)_sideScroll;

        y = BriefCard(x, y, cw);

        // ---- the plan from the brief, step by step (click one to change it) ----
        if (_asWritten is not null) y = PlanSteps(x, y, cw);

        // ---- route list (or the waypoints of the step being edited) ----
        const int rowH = 24, rows = 6;
        if (EditingStep)
        {
            Ui.SectionTitle($"Step {_editSeg + 1} · {Waypoints.Count} waypoint{(Waypoints.Count == 1 ? "" : "s")}", x, y, x + cw - 90);
            if (Ui.Button(new Rectangle(x + cw - 82, y - 5, 82, 22), "Done", Ui.Style.Primary, true, 12)) CommitStepEdit();
            y += 24;
        }
        else if (AsWritten is null)
        {
            Ui.SectionTitle($"Route · {Waypoints.Count} waypoint{(Waypoints.Count == 1 ? "" : "s")}", x, y, x + cw - 178);
            bool ind = Ui.Toggle(new Rectangle(x + cw - 170, y - 6, 170, 24), "Independent camera", IndependentCamera, true, 12);
            if (ind != IndependentCamera) { PushUndo(); IndependentCamera = ind; Toast(ind ? "Independent camera: the nose follows the route, the gimbal aims the camera" : "Coupled camera: the drone turns to point the camera"); }
            y += 24;
        }
        if (AsWritten is not null)
        {
            // the steps above stand for the route
        }
        else if (Waypoints.Count == 0 && _shown is null && !Brief.Busy && !EditingStep)
        {
            y = QuickStart(x, y, cw);
        }
        else if (Waypoints.Count == 0 && EditingStep)
        {
            y += Ui.Wrapped("No waypoints left: click on the map to add some, or Done to remove the step.", x, y, cw, 13, Ui.Dim) + 6;
        }
        else if (Waypoints.Count == 0)
        {
            y += Ui.Wrapped("Write what to film in the box on the map (Enter), or pick the Waypoint tool (W) and click on the map. Click on a leg to insert a waypoint, drag to move it. Load the example to see a finished mission.", x, y, cw, 13, Ui.Dim) + 6;
        }
        else
        {
            var listR = new Rectangle(x, y, cw, rows * rowH);
            if (Ui.Hover(listR) && Waypoints.Count > rows && wheel != 0)
            {
                _listScroll = System.Math.Clamp(_listScroll - System.Math.Sign(wheel), 0, Waypoints.Count - rows);
                wheelUsed = true;
            }
            _listScroll = System.Math.Clamp(_listScroll, 0, System.Math.Max(0, Waypoints.Count - rows));
            Color Dot(int i)
            {
                Color?[] c = [IssueColor(i, false), IssueColor(i, true)];
                return c.Any(k => k is Color v && v.Equals(Ui.Bad)) ? Ui.Bad : c.Any(k => k is not null) ? Ui.Warn : new Color(40, 116, 214, 255);
            }
            for (int k = 0; k < rows && k + _listScroll < Waypoints.Count; k++)
            {
                int i = k + _listScroll;
                var wp = Waypoints[i];
                var r = new Rectangle(x, y + k * rowH, cw, rowH - 2);
                bool sel = i == _sel;
                if (sel) Ui.Box(r, new Color(40, 72, 118, 255), 0.3f);
                else if (Ui.Hover(r)) Ui.Box(r, new Color(34, 40, 54, 255), 0.3f);
                if (Ui.Clicked(r)) { _sel = i; _selTarget = null; }
                Raylib.DrawCircleV(new Vector2(r.X + 12, r.Y + 11), 9, Dot(i));
                Ui.TextCentered((i + 1).ToString(), new Rectangle(r.X + 3, r.Y + 2, 18, 18), 11, Color.White);
                Ui.Text($"{wp.HeightM:F0} m", r.X + 30, r.Y + 4, 13, Ui.Fg);
                Ui.Text($"{wp.SpeedMps:F0} m/s", r.X + 82, r.Y + 4, 13, Ui.Dim);
                Ui.Text(wp.HoldS > 0 ? $"hold {wp.HoldS:F0}s" : "", r.X + 140, r.Y + 4, 13, Ui.Dim);
                string look = wp.LookAt is string id ? "→ " + (Targets.FirstOrDefault(t => t.Id == id)?.Name ?? id)
                    : wp.Camera is { } ca ? $"→ {Mod360(ca.BearingDeg):000}°" + (ca.SweepDeg != 0 ? $" pan {ca.SweepDeg:+0;-0}°" : "") : "→ ahead";
                Ui.Text(Ui.Clip(look, (int)cw - 214, 13), r.X + 210, r.Y + 4, 13, wp.LookAt is not null ? new Color(250, 190, 245, 255) : wp.Camera is not null ? CamColor : Ui.Faint);
            }
            if (Waypoints.Count > rows) Ui.Text($"{_listScroll + 1}-{System.Math.Min(Waypoints.Count, _listScroll + rows)} of {Waypoints.Count} (scroll)", x, y + rows * rowH, 11, Ui.Faint);
            y += System.Math.Min(rows, Waypoints.Count) * rowH + (Waypoints.Count > rows ? 16 : 4);
        }
        y += 6;

        // ---- selection editor ----
        if (_sel >= 0 && _sel < Waypoints.Count)
        {
            var wp = Waypoints[_sel];
            Ui.SectionTitle($"Waypoint {_sel + 1}", x, y, x + cw); y += 20;
            double hgt = Ui.Stepper(new Rectangle(x, y, cw, 26), "Height above ground", wp.HeightM, 5, 5, System.Math.Min(115, host.FlightControlConfig.Limits.MaxAltitudeAgl), "{0:F0} m"); y += 30;
            double spd = Ui.Stepper(new Rectangle(x, y, cw, 26), "Speed on the leg", wp.SpeedMps, 1, 1, host.FlightControlConfig.Limits.MaxHorizontalSpeed, "{0:F0} m/s"); y += 30;
            double hold = Ui.Stepper(new Rectangle(x, y, cw, 26), "Hover when reached", wp.HoldS, 5, 0, 120, "{0:F0} s"); y += 30;
            bool last = _sel == Waypoints.Count - 1;
            bool canCurve = hold == 0 && !last;
            var pp = PlannedPath;
            string curveLabel = !canCurve ? (last ? "Stops here (last waypoint)" : "Stops here (hovers)")
                : wp.TurnRadiusM == 0 ? "Curve through (off: stops, then turns)"
                : pp is not null && _sel < pp.Radius.Length && pp.Radius[_sel] > 0 ? $"Curve through (radius {pp.Radius[_sel]:F0} m)"
                : "Curve through";
            bool curve = Ui.Toggle(new Rectangle(x, y, cw, 26), curveLabel, canCurve && wp.TurnRadiusM != 0, canCurve, 13); y += 30;
            double? turnR = !canCurve ? wp.TurnRadiusM : curve ? (wp.TurnRadiusM == 0 ? null : wp.TurnRadiusM) : 0;
            Ui.Text("Camera", x, y + 6, 14, Ui.Dim);
            var options = new List<string?> { null, FixedDirection };
            options.AddRange(Targets.Select(t => t.Id));
            int cur = System.Math.Max(0, options.IndexOf(wp.Camera is not null ? FixedDirection : wp.LookAt));
            float bx = x + cw - 220;
            if (Ui.Button(new Rectangle(bx, y, 30, 26), "<", Ui.Style.Normal, true, 15)) cur = (cur + options.Count - 1) % options.Count;
            string name = options[cur] switch { null => "look ahead", FixedDirection => "fixed direction", string sid => Targets.First(t => t.Id == sid).Name ?? sid };
            Ui.TextCentered(Ui.Clip(name, 150, 14), new Rectangle(bx + 30, y, 160, 26), 14, options[cur] is null ? Ui.Dim : options[cur] == FixedDirection ? CamColor : new Color(250, 190, 245, 255));
            if (Ui.Button(new Rectangle(bx + 190, y, 30, 26), ">", Ui.Style.Normal, true, 15)) cur = (cur + 1) % options.Count;
            y += 32;
            string? lookAt = options[cur] is string o && o != FixedDirection ? o : null;
            CameraAim? camAim = null;
            if (options[cur] == FixedDirection)
            {
                var c = wp.Camera ?? new CameraAim { BearingDeg = System.Math.Round(LegCourseDeg(_sel) / 15) * 15 % 360, PitchDeg = -10 };
                float mw = (cw - 16) / 3f;
                double b = Ui.MiniStepper(new Rectangle(x, y, mw, 40), "direction", Mod360(c.BearingDeg), 15, 0, 360, "{0:000}°", wrap: true);
                double p = Ui.MiniStepper(new Rectangle(x + mw + 8, y, mw, 40), "tilt", c.PitchDeg, 5, -90, 30, "{0:+0;-0;0}°");
                double sw = Ui.MiniStepper(new Rectangle(x + 2 * (mw + 8), y, mw, 40), wp.HoldS > 0 ? "pan while hovering" : "pan along the leg", c.SweepDeg, 45, -720, 720, "{0:+0;-0;0}°");
                camAim = new CameraAim { BearingDeg = b, PitchDeg = p, SweepDeg = sw };
                y += 46;
            }
            bool rec = Ui.Toggle(new Rectangle(x, y, 150, 26), "Record this leg", wp.Record);
            if (Ui.Button(new Rectangle(x + cw - 110, y, 110, 26), "Delete", Ui.Style.Ghost, true, 13)) { DeleteSelected(); }
            else Edit(wp with { HeightM = hgt, SpeedMps = spd, HoldS = hold, TurnRadiusM = turnR, LookAt = lookAt, Camera = camAim, Record = rec });
            y += 36;
        }
        else if (_selTarget is string tid && Targets.FirstOrDefault(t => t.Id == tid) is { } tg)
        {
            Ui.SectionTitle("Target", x, y, x + cw); y += 20;
            Ui.Text(tg.Name ?? tg.Id, x, y, 16, new Color(250, 190, 245, 255)); y += 22;
            Ui.Text(tg.SubjectId is null ? $"fixed point · N {tg.North:F0} E {tg.East:F0}" : $"tracked subject '{tg.SubjectId}' (the laptop's tracker follows it)", x, y, 13, Ui.Dim); y += 22;
            if (tg.SubjectId is null)
            {
                double hh = Ui.Stepper(new Rectangle(x, y, cw, 26), "Aim height", tg.HeightM, 5, 0, 250, "{0:F0} m");
                if (hh != tg.HeightM) { PushUndo(); Targets[Targets.IndexOf(tg)] = tg with { HeightM = hh }; }
                y += 30;
            }
            if (tg.SubjectId is string sid)
            {
                // UAS.OPEN.050: the people filmed must be involved persons, informed of the risks and explicitly agreeing
                var simSubject = host.Scene.Subjects.FirstOrDefault(s => s.Id == sid);
                bool canBrief = simSubject?.Involved != false;
                bool br = Ui.Toggle(new Rectangle(x, y, cw, 26), canBrief ? "Briefed and agreed to take part" : "Not part of the shoot: cannot be filmed", tg.Briefed && canBrief, canBrief, 13);
                if (br != tg.Briefed && canBrief) { PushUndo(); Targets[Targets.IndexOf(tg)] = tg with { Briefed = br }; }
                y += 30;
                y += Ui.Wrapped(canBrief
                    ? "Involved person (or the people in this vehicle): told the risks and explicitly agreed (UAS.OPEN.050). Filming them is personal data (GDPR)."
                    : "This person is uninvolved (a passer-by). Keep away from them; never make them a target.", x, y, cw, 12, canBrief ? Ui.Faint : Ui.Bad) + 6;
            }
            var used = Waypoints.Select((wpt, i) => (wpt, i)).Where(p => p.wpt.LookAt == tid).Select(p => (p.i + 1).ToString()).ToList();
            Ui.Text(used.Count > 0 ? $"filmed from waypoint {string.Join(", ", used)}" : "not used yet: pick it as Camera on a waypoint", x, y, 13, used.Count > 0 ? Ui.Fg : Ui.Warn);
            if (Ui.Button(new Rectangle(x + cw - 110, y - 4, 110, 26), "Delete", Ui.Style.Ghost, true, 13)) DeleteSelected();
            y += 34;
        }

        // ---- targets ----
        Ui.SectionTitle($"Targets to record · {Targets.Count}", x, y, x + cw); y += 20;
        if (Targets.Count == 0) { y += Ui.Wrapped("Target tool (T): click a car or a person to track it, or a building or the ground for a fixed point.", x, y, cw, 13, Ui.Dim) + 4; }
        foreach (var t in Targets.Take(5))
        {
            var r = new Rectangle(x, y, cw, 22);
            if (t.Id == _selTarget) Ui.Box(r, new Color(70, 40, 76, 255), 0.3f);
            else if (Ui.Hover(r)) Ui.Box(r, new Color(34, 40, 54, 255), 0.3f);
            if (Ui.Clicked(r)) { _selTarget = t.Id; _sel = -1; }
            var ic = new Vector2(x + 11, y + 11);
            if (t.SubjectId is null) { Raylib.DrawTriangle(ic + new Vector2(0, -6), ic + new Vector2(-6, 0), ic + new Vector2(0, 6), Ui.Magenta); Raylib.DrawTriangle(ic + new Vector2(0, -6), ic + new Vector2(0, 6), ic + new Vector2(6, 0), Ui.Magenta); }
            else Raylib.DrawRing(ic, 4, 6.5f, 0, 360, 20, Ui.Magenta);
            Ui.Text(Ui.Clip(t.Name ?? t.Id, 200, 13), x + 24, y + 3, 13, Ui.Fg);
            double sec = _app.RecordedS.GetValueOrDefault(t.Id);
            Ui.Text(sec > 0 ? $"in frame {sec:F0} s" : t.SubjectId is null ? $"{t.HeightM:F0} m" : t.Briefed ? "tracked, briefed" : "NOT BRIEFED", x + cw - 110, y + 3, 12,
                sec > 0 ? Ui.Good : t.SubjectId is not null && !t.Briefed ? Ui.Bad : Ui.Faint);
            y += 24;
        }
        if (Targets.Count > 5) { Ui.Text($"+{Targets.Count - 5} more", x, y, 12, Ui.Faint); y += 16; }
        y += 6;

        // ---- checks ----
        if (_scrollToChecks) { _sideScroll = y - contentTop + _sideScroll - 4; _scrollToChecks = false; }
        _checksY = y - contentTop + _sideScroll;
        Ui.SectionTitle("Pre-flight check", x, y, x + cw); y += 20;
        Ui.Text("Category", x, y + 6, 14, Ui.Dim);
        SetCategory((OperatingCategory)Ui.Segmented(new Rectangle(x + 90, y, cw - 90, 28), ["Open A3", "Specific (authorised)"], (int)Category, 13));
        y += 34;
        if (host.Scene.CategoryNote is string note)
            y += Ui.Wrapped(note, x, y, cw, 12, Category == OperatingCategory.Specific ? Ui.Faint : Ui.Warn, Category == OperatingCategory.Specific ? 1 : 3) + 6;
        if (Waypoints.Count == 0) { Ui.Text("-", x, y, 13, Ui.Faint); y += 20; }
        else if (_issues.Count == 0)
        {
            int nz = host.FlightControlConfig.Site.Geofence.NoFlyZones.Length;
            y += Ui.Wrapped($"Route inside the operating area and the VLOS ring, under {host.FlightControlConfig.Limits.MaxAltitudeAgl:F0} m, clear of all {nz} no-fly zones and of the buildings on the map.", x + 14, y, cw - 14, 13, Ui.Good);
            Raylib.DrawCircle(x + 4, y - 30, 4, Ui.Good);
        }
        else
        {
            // route problems first (red: move the waypoint, hover it on the map for details), then warnings
            int shown = 0;
            var geom = GeometryErrors.ToList();
            foreach (var i in geom.Concat(_issues.Where(i => i.Level == RouteIssueLevel.Warning)))
            {
                if (shown == 6) { Ui.Text($"+{geom.Count + _issues.Count(q => q.Level == RouteIssueLevel.Warning) - shown} more (hover the red waypoints and legs on the map)", x + 14, y, 12, Ui.Faint); y += 16; break; }
                var c = i.Level == RouteIssueLevel.Error ? Ui.Bad : new Color(200, 170, 90, 255);
                Raylib.DrawCircle(x + 4, y + 8, 4, c);
                string where = i.Waypoint < 0 ? "" : i.IsLeg ? $"leg to WP{i.Waypoint + 1}: " : $"WP{i.Waypoint + 1}: ";
                y += Ui.Wrapped(where + i.Message, x + 14, y, cw - 14, 13, c, 2) + 2;
                shown++;
            }
            // Open A3 distances: one entry, with the way out (the operator's decision, not the route's)
            var cat = CategoryErrors.ToList();
            if (cat.Count > 0)
            {
                y += 2;
                Raylib.DrawCircle(x + 4, y + 8, 4, Ui.Warn);
                string first = cat[0].Message.Split(". Plan it elsewhere")[0];
                string what = cat.Count == 1 ? first + "." : $"{first}, and {cat.Count - 1} more part{(cat.Count > 2 ? "s" : "")} of the route within 150 m of residential, commercial or recreational areas (orange on the map).";
                string advice = host.Scene.CategoryNote is not null
                    ? " This whole site is Specific category only: no route here is Open A3."
                    : " Move the orange waypoints away, or fly it as Specific with an authorisation.";
                y += Ui.Wrapped(what + advice, x + 14, y, cw - 14, 13, Ui.Warn, 2) + 4;
                if (Ui.Button(new Rectangle(x + 14, y, cw - 14, 26), "I have the authorisation: fly as Specific", Ui.Style.Normal, true, 13))
                    SetCategory(OperatingCategory.Specific);
                y += 32;
            }
        }
        y += 8;

        // ---- feasibility and end action ----
        if (Waypoints.Count > 0 || AsWritten is not null)
        {
            if (_feasibility is null || Raylib.GetTime() >= _nextFeasibility)
            {
                var draft = (AsWritten is { } aw ? (_planCheck?.Fitted ?? aw) : ToPlan(flown: true))
                    with { EndAction = EndAction, Category = Category, Targets = Targets.ToArray() };
                _feasibility = MissionFeasibility.Analyze(_app.Host, draft);
                _nextFeasibility = Raylib.GetTime() + 1;
            }
            var e = _feasibility;
            var color = e.Status == FeasibilityStatus.EstimatedFeasible ? Ui.Good : Ui.Warn;
            Ui.Text($"Feasibility: {e.Status}", x, y, 14, color); y += 20;
            y += Ui.Wrapped($"Mission {e.MissionSeconds / 60:0.0} min + recovery {e.RecoverySeconds / 60:0.0} min; route {e.DistanceM:0} m", x, y, cw, 13, Ui.Fg, 2) + 3;
            y += Ui.Wrapped($"Charge {e.RemainingFraction:P0}; estimated use {e.RequiredFraction:P0}; reserve {e.ReserveFraction:P0}; wind {e.WindMps:0.0} m/s", x, y, cw, 13, Ui.Fg, 3) + 3;
            foreach (var warning in e.Warnings.Take(3)) y += Ui.Wrapped(warning, x, y, cw, 12, Ui.Warn, 3) + 3;
        }
        else _feasibility = null;
        Ui.Text("At the end", x, y + 6, 14, Ui.Dim);
        int end = Ui.Segmented(new Rectangle(x + 90, y, cw - 90, 28), ["Hold", "Return home", "Land"], (int)EndAction, 13);
        if (end != (int)EndAction) { PushUndo(); EndAction = (PlanEndAction)end; }
        y += 40;

        // ---- end of the scrolling part: clamp, wheel, scroll bar and a fade where more content is hidden ----
        Ui.EndClip();
        float contentH = y + _sideScroll - contentTop, viewH = contentBottom - contentTop;
        float maxScroll = System.Math.Max(0, contentH - viewH);
        if (!wheelUsed && wheel != 0 && Ui.Hover(contentR)) _sideScroll -= wheel * 48;
        _sideScroll = System.Math.Clamp(_sideScroll, 0, maxScroll);
        if (maxScroll > 0)
        {
            float barH = System.Math.Max(30, viewH * viewH / contentH);
            float barY = contentTop + (viewH - barH) * (_sideScroll / maxScroll);
            Raylib.DrawRectangleRounded(new Rectangle(x0 + SideW - 7, barY, 4, barH), 1, 4, Ui.A(Ui.Faint, 0.8f));
            if (_sideScroll < maxScroll - 1)
                Raylib.DrawRectangleGradientV(x0 + 1, contentBottom - 28, SideW - 10, 28, Ui.A(Ui.Panel, 0f), Ui.Panel);
            if (_sideScroll > 1)
                Raylib.DrawRectangleGradientV(x0 + 1, contentTop, SideW - 10, 20, Ui.Panel, Ui.A(Ui.Panel, 0f));
        }

        // ---- actions (anchored to the bottom) ----
        int by = h - 104;
        var shot = host.Laptop.Shot;
        bool running = shot is not null && host.Laptop.ActivePlan?.Segments.Any(s => s.Preset == ShotPreset.Route) == true;
        if (armedK || terminatedK)
        {
            float ky = by - 42 - (running || _app.LaunchPending ? 34 : 0);
            if (KillButton.Draw("map", new Rectangle(x, ky, cw, 34), armedK, terminatedK, 15)) _app.Kill();
        }
        if (running || _app.LaunchPending)
        {
            Ui.Box(new Rectangle(x, by - 34, cw, 28), new Color(30, 60, 40, 255), 0.3f);
            Ui.Text(Ui.Clip(_app.LaunchPending ? _app.LaunchStatus : "flying: " + host.Laptop.ShotStatus, cw - 16, 13), x + 8, by - 28, 13, Ui.Good);
            if (Ui.Button(new Rectangle(x, by, cw / 2 - 4, 40), "STOP  (hold)", Ui.Style.Normal, true, 15)) _app.StopMission();
            if (Ui.Button(new Rectangle(x + cw / 2 + 4, by, cw / 2 - 4, 40), "FORCE LAND", Ui.Style.Danger, true, 15)) _app.ForceLandPublic();
        }
        else
        {
            bool asWritten = AsWritten is not null;
            bool checksOk = _loaded?.AllConfirmed ?? true;
            bool planOk = asWritten ? PlanOk : Waypoints.Count > 0 && errors == 0;
            bool can = planOk && checksOk && _app.Bridge is null;
            string label = EditingStep ? $"DONE WITH STEP {_editSeg + 1}   Enter"
                : can ? (asWritten ? "FLY THE PLAN   Enter" : "FLY MISSION   Enter")
                : _app.Bridge is not null ? "EXTERNAL AI MODE"
                : !planOk && asWritten ? "THE PLAN HAS PROBLEMS"
                : !planOk && Waypoints.Count == 0 ? "ASK THE MODEL OR ADD WAYPOINTS"
                : !planOk && geomErrors == 0 ? "OPEN A3: TOO CLOSE TO AREAS (SEE CHECK)"
                : !planOk ? "FIX THE RED ERRORS TO FLY"
                : "CONFIRM THE CHECKS ABOVE";
            if (Ui.Button(new Rectangle(x, by, cw, 40), label, Ui.Style.Primary, can || EditingStep, 16)) Fly();
        }
        by += 50;
        float bw = (cw - 3 * 8) / 4f;
        if (Ui.Button(new Rectangle(x, by, bw, 30), "Undo", Ui.Style.Normal, _undo.Count > 0, 13)) Restore(_undo.Pop());
        if (Ui.Button(new Rectangle(x + (bw + 8), by, bw, 30), "Save", Ui.Style.Normal, Waypoints.Count > 0 || AsWritten is not null, 13)) Save();
        if (Ui.Button(new Rectangle(x + 2 * (bw + 8), by, bw, 30), "Load", Ui.Style.Normal, true, 13)) LoadFile();
        if (Waypoints.Count == 0 && AsWritten is null && Example(EnvironmentId) is { } ex)
        {
            if (Ui.Button(new Rectangle(x + 3 * (bw + 8), by, bw, 30), "Example", Ui.Style.Normal, true, 13)) { Load(ex); FitRoute(); Toast("Example mission loaded: press FLY MISSION"); }
        }
        else if (Ui.Button(new Rectangle(x + 3 * (bw + 8), by, bw, 30), "Clear", Ui.Style.Normal, Waypoints.Count + Targets.Count > 0 || AsWritten is not null, 13)) Clear();
    }

    /// <summary>Over a red or orange waypoint or leg: what is wrong with it, next to the mouse.</summary>
    private void IssueTooltip()
    {
        if (_hoverWorld is null || _issues.Count == 0 || AsWritten is not null) return;
        var m = Raylib.GetMousePosition();
        List<RouteIssue> mine;
        string title;
        int wi = HitWaypoint(m);
        if (wi >= 0)
        {
            mine = _issues.Where(i => i.Waypoint == wi && !i.IsLeg).ToList();
            title = $"Waypoint {wi + 1}";
        }
        else
        {
            // the leg under the mouse: the nearest point of the path that is flown
            int leg = -1; float best = 8;
            if (PlannedPath is { } path)
                foreach (var q in path.Samples(2.0))
                {
                    float d = Vector2.Distance(View.S(q.Point.Horizontal), m);
                    if (d < best) { best = d; leg = q.Leg; }
                }
            if (leg < 0) return;
            mine = _issues.Where(i => i.Waypoint == leg && i.IsLeg).ToList();
            title = leg == 0 ? "From the start to waypoint 1" : $"Leg from waypoint {leg} to {leg + 1}";
        }
        if (mine.Count == 0) return;
        const int w = 380;
        var lines = mine.Select(i => (Lines: Ui.WrapLines(i.Message, w - 34, 13), C: i.Level == RouteIssueLevel.Warning ? new Color(200, 170, 90, 255) : IsCategoryIssue(i) ? Ui.Warn : Ui.Bad)).ToList();
        int h = 30 + lines.Sum(l => l.Lines.Count * 18 + 4);
        float x = System.Math.Min(m.X + 18, View.Rect.X + View.Rect.Width - w - 8), y = System.Math.Max(View.Rect.Y + 8, m.Y - h - 10);
        var r = new Rectangle(x, y, w, h);
        Ui.Box(r, new Color(12, 14, 19, 240), 0.2f);
        Ui.Outline(r, lines.Any(l => l.C.Equals(Ui.Bad)) ? Ui.Bad : Ui.Warn, 1.5f, 0.2f);
        Ui.Text(title, x + 12, y + 8, 12, Ui.Dim);
        float yy = y + 28;
        foreach (var (ls, c) in lines)
        {
            Raylib.DrawCircle((int)x + 16, (int)yy + 8, 3.5f, c);
            foreach (var l in ls) { Ui.Text(l, x + 26, yy, 13, Ui.Fg); yy += 18; }
            yy += 4;
        }
    }

    // ---- written brief ---------------------------------------------------------------------------------------------

    /// <summary>The request box at the bottom of the map; above it, while the model writes, its summary and current step.</summary>
    private void PromptBar()
    {
        var b = Brief;
        var model = b.Model;
        var run = b.Current;
        bool busy = b.Busy;
        var r = _promptR;
        int x = (int)r.X + 12, y = (int)r.Y + 8;

        if (busy && run is not null)
        {
            // what the model has written so far
            string head = run.PreviewSteps > 0 ? $"drawing the route: {run.PreviewSteps} step{(run.PreviewSteps == 1 ? "" : "s")} so far" : "reading the map and the request...";
            if (run.WritingStep is string ws) head += $"   ·   now: {ws}";
            var lines = Ui.WrapLines(run.PreviewSummary ?? "", (int)r.Width - 24, 14).TakeLast(3).ToList();
            int h = 30 + lines.Count * 19;
            var lr = new Rectangle(r.X, r.Y - h - 8, r.Width, h);
            Ui.Box(lr, new Color(12, 14, 19, 225), 0.3f);
            float a = (float)(Raylib.GetTime() * 360 % 360);
            Raylib.DrawRing(new Vector2(lr.X + 18, lr.Y + 15), 5, 8, a, a + 270, 24, Ui.Accent);
            Ui.Text(Ui.Clip(head, (int)r.Width - 50, 13), lr.X + 34, lr.Y + 7, 13, Ui.Accent);
            for (int i = 0; i < lines.Count; i++) Ui.Text(lines[i], lr.X + 12, lr.Y + 28 + i * 19, 14, Ui.Fg);
        }

        Ui.Box(r, new Color(14, 17, 24, 240), 0.3f);
        Ui.Outline(r, _prompt.Focused ? Ui.Accent : Ui.Line, _prompt.Focused ? 2f : 1.5f, 0.3f);
        Ui.Text("ASK THE MODEL", x, y + 2, 11, Ui.Faint);
        int hx = x + Ui.Measure("ASK THE MODEL", 11) + 14;
        if (model.Downloading)
        {
            // the built-in model on its way: bar, GB so far, speed, time left; Pause keeps the part for later
            var p = model.DownloadState;
            int bw = System.Math.Max(120, (int)r.Width - (hx - (int)r.X) - 420);
            var bar = new Rectangle(hx, y + 3, bw, 9);
            Ui.Box(bar, new Color(34, 40, 54, 255), 1f);
            Ui.Box(bar with { Width = System.Math.Max(2, bw * (float)p.Fraction) }, Ui.Accent, 1f);
            string eta = p.BytesPerS > 1e5 && p.Total > p.Done ? $" · {System.TimeSpan.FromSeconds((p.Total - p.Done) / p.BytesPerS):h\\:mm\\:ss} left" : "";
            // Stage is null until the download thread reports (the first frame after the click)
            string stage = p.Stage ?? "starting the download...";
            string t = stage.StartsWith("downloading")
                ? $"{p.Done / 1e9:0.00} / {p.Total / 1e9:0.0} GB · {p.BytesPerS / 1e6:0} MB/s{eta}"
                : stage;
            Ui.Text(Ui.Clip(t, 270, 12), hx + bw + 10, y + 1, 12, Ui.Dim);
            if (Ui.Button(new Rectangle(r.X + r.Width - 10 - 64, y - 3, 64, 20), "Pause", Ui.Style.Ghost, true, 11)) model.CancelDownload();
        }
        else if (model.Checking) Ui.Text(model.Status, hx, y + 1, 12, Ui.Dim);
        else if (!model.Ready && model.DownloadPlan is { Nothing: false } plan)
        {
            // a fresh clone: no model on this PC yet; one click fetches the built-in one (checked, then started)
            Raylib.DrawCircle(hx + 3, y + 8, 3.5f, Ui.Warn);
            string msg = model.DownloadError ?? (plan.ModelPath is null ? "the model server is not downloaded yet" : "no model on this PC yet");
            string label = $"Download the model ({plan.Bytes / 1e9:0.0} GB)";
            int lw = Ui.Measure(label, 11) + 20;
            msg = Ui.Clip(msg, (int)r.Width - (hx - (int)r.X) - lw - 150, 12);
            Ui.Text(msg, hx + 12, y + 1, 12, model.DownloadError is null ? Ui.Warn : Ui.Bad);
            if (Ui.Button(new Rectangle(hx + 22 + Ui.Measure(msg, 12), y - 3, lw, 20), label, Ui.Style.Primary, true, 11)) model.Download();
        }
        else if (model.Ready)
        {
            // the model's name; a click picks the next one the server offers
            string name = model.Model ?? "server's model";
            var nr = new Rectangle(hx - 4, y - 2, Ui.Measure(name, 12) + 8 + (model.Models.Length > 1 ? 16 : 0), 18);
            bool hov = !busy && model.Models.Length > 1 && Ui.Hover(nr);
            if (hov) { Ui.Box(nr, new Color(34, 40, 54, 255), 0.4f); Raylib.SetMouseCursor(MouseCursor.PointingHand); }
            Raylib.DrawCircle(hx + 3, y + 8, 3.5f, Ui.Good);
            Ui.Text(name + (model.Models.Length > 1 ? "  >" : ""), hx + 12, y + 1, 12, Ui.Good);
            if (hov && Raylib.IsMouseButtonPressed(MouseButton.Left)) model.Selected = (model.Selected + 1) % model.Models.Length;
        }
        else
        {
            Raylib.DrawCircle(hx + 3, y + 8, 3.5f, Ui.Bad);
            string msg = Ui.Clip($"{model.Status}: start LM Studio's server (lms server start)", (int)r.Width - 300, 12);
            Ui.Text(msg, hx + 12, y + 1, 12, Ui.Bad);
            if (Ui.Button(new Rectangle(hx + 22 + Ui.Measure(msg, 12), y - 3, 56, 20), "Retry", Ui.Style.Normal, true, 11)) model.Check();
        }
        if (busy && run is not null)
        {
            string t = $"{run.Progress}  ·  {Raylib.GetTime() - run.StartedAt:F0} s";
            Ui.Text(Ui.Clip(t, 260, 12), r.X + r.Width - 12 - System.Math.Min(260, Ui.Measure(t, 12)), y + 1, 12, Ui.Dim);
        }
        else
        {
            const string ex = "try an example";
            var er = new Rectangle(r.X + r.Width - 20 - Ui.Measure(ex, 12), y - 2, Ui.Measure(ex, 12) + 8, 18);
            bool hov = Ui.Hover(er);
            Ui.Text(ex, er.X + 4, y + 1, 12, hov ? Ui.Fg : Ui.Accent);
            if (hov) Raylib.SetMouseCursor(MouseCursor.PointingHand);
            if (hov && Raylib.IsMouseButtonPressed(MouseButton.Left))
            {
                var all = BriefSession.Examples(EnvironmentId);
                _prompt.Set(all[_example++ % all.Length]);
                _prompt.Focused = true;
            }
        }

        var box = new Rectangle(r.X + 10, r.Y + 28, r.Width - 20 - 104, r.Height - 38);
        if (_prompt.Frame(box, 14, !busy)) AskNow();
        var btn = new Rectangle(r.X + r.Width - 10 - 96, box.Y, 96, box.Height);
        if (busy) { if (Ui.Button(btn, "STOP", Ui.Style.Ghost, true, 14)) b.Cancel(); }
        else if (Ui.Button(btn, "PLAN IT", Ui.Style.Primary, _prompt.Text.Trim().Length > 0, 15)) AskNow();
    }

    /// <summary>The model's answer in the sidebar: summary, questions, steps, problems and the operator's checks.</summary>
    private int BriefCard(int x, int y, int cw)
    {
        if (_shown is not { } run || run.Busy) return y;
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        Ui.SectionTitle("From the written brief", x, y, x + cw - 30);
        if (Ui.Button(new Rectangle(x + cw - 24, y - 3, 24, 20), "x", Ui.Style.Ghost, true, 12)) { _shown = null; return y; }
        y += 22;
        if (run.Error is string err)
        {
            y += Ui.Wrapped(err == "cancelled" ? "Stopped." : "The model could not answer: " + err, x, y, cw, 13, err == "cancelled" ? Ui.Dim : Ui.Bad, 3) + 10;
            return y;
        }
        var r = run.Result!;
        Ui.Text($"{run.Model ?? "model"}: {r.Rounds} round{(r.Rounds == 1 ? "" : "s")}, {r.Elapsed.TotalSeconds.ToString("0.0", inv)} s", x, y, 11, Ui.Faint);
        if (run.LogDir is string dir && Ui.Button(new Rectangle(x + cw - 72, y - 3, 72, 18), "open log", Ui.Style.Ghost, true, 11))
        {
            try { System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo { FileName = dir, UseShellExecute = true }); }
            catch (Exception e) { Toast("Cannot open the folder: " + e.Message); }
        }
        y += 18;
        if (r.Summary is string sum && sum.Length > 0) y += Ui.Wrapped(sum, x, y, cw, 13, Ui.Fg, 3) + 6;
        if (r.Questions.Count > 0)
        {
            foreach (var q in r.Questions) { Raylib.DrawCircle(x + 4, y + 8, 3, Ui.Warn); y += Ui.Wrapped(q, x + 14, y, cw - 14, 13, Ui.Warn, 3) + 3; }
            if (Ui.Button(new Rectangle(x, y + 2, 200, 24), "Answer in the request box", Ui.Style.Normal, true, 12))
            {
                _prompt.Set(run.Request.TrimEnd() + " ");
                _prompt.Focused = true;
            }
            y += 32;
        }
        bool isLoaded = _loaded == run;
        if (r.Plan is { } plan && isLoaded)
        {
            if (_asWritten is null) y += Ui.Wrapped("Loaded as the route below: drag, add or delete waypoints like any route.", x, y, cw, 11, Ui.Faint, 2) + 4;
            if (BriefSession.CameraText(plan) is string cam) y += Ui.Wrapped("camera: " + cam, x, y, cw, 12, CamColor, 2) + 4;
        }
        if (r.Problems.Count > 0 && !(isLoaded && _planEdited))
        {
            Ui.Text("The model could not fix (edit the steps below, or change the request):", x, y, 12, Ui.Bad); y += 17;
            foreach (var pr in r.Problems.Take(4)) { Raylib.DrawCircle(x + 4, y + 7, 3, Ui.Bad); y += Ui.Wrapped(pr, x + 14, y, cw - 14, 12, Ui.Bad, 2) + 3; }
            if (r.Problems.Count > 4) { Ui.Text($"+{r.Problems.Count - 4} more (see the log)", x + 14, y, 11, Ui.Faint); y += 15; }
            y += 4;
        }
        if (isLoaded && r.OperatorChecks.Count > 0)
        {
            Ui.Text("Only you can confirm these:", x, y, 12, Ui.Warn); y += 18;
            for (int i = 0; i < r.OperatorChecks.Count; i++)
            {
                // the category check is the planner's category: ticking it is flying as Specific
                bool isCategory = r.OperatorChecks[i].Contains("Specific category", StringComparison.Ordinal);
                if (isCategory) { if (Category == OperatingCategory.Specific) run.Confirmed.Add(i); else run.Confirmed.Remove(i); }
                bool on = run.Confirmed.Contains(i);
                int th = Ui.Wrapped(isCategory ? (on ? "Flying as Specific category (you have the ENAC authorisation). " : "Tick to fly as Specific category (needs an ENAC authorisation): ") + r.OperatorChecks[i] : r.OperatorChecks[i], x + 28, y + 1, cw - 28, 12, on ? Ui.Dim : Ui.Fg, 2);
                var row = new Rectangle(x, y - 2, cw, System.Math.Max(24, th + 6));
                var bx = new Rectangle(x + 2, y + 1, 17, 17);
                Ui.Box(bx, on ? Ui.Good : new Color(30, 36, 48, 255), 0.2f);
                Ui.Outline(bx, on ? Ui.Good : Ui.Faint, 1.5f, 0.2f);
                if (on)
                {
                    var ink = new Color(12, 16, 24, 255);
                    Raylib.DrawLineEx(new Vector2(bx.X + 4, bx.Y + 9), new Vector2(bx.X + 7.5f, bx.Y + 12.5f), 2.5f, ink);
                    Raylib.DrawLineEx(new Vector2(bx.X + 7.5f, bx.Y + 12.5f), new Vector2(bx.X + 13, bx.Y + 5), 2.5f, ink);
                }
                if (Ui.Hover(row)) Raylib.SetMouseCursor(MouseCursor.PointingHand);
                if (Ui.Clicked(row))
                {
                    on = !on;
                    if (on) run.Confirmed.Add(i); else run.Confirmed.Remove(i);
                    if (isCategory) SetCategory(on ? OperatingCategory.Specific : OperatingCategory.OpenA3);
                    // a consent check: the target in the route is briefed (the pre-flight check stops asking)
                    if (BriefSession.SubjectOf(run, i) is string sid)
                        for (int k = 0; k < Targets.Count; k++)
                            if (Targets[k].SubjectId == sid) Targets[k] = Targets[k] with { Briefed = on };
                }
                y += (int)row.Height + 3;
            }
            y += 4;
        }
        if (r.Notes.Count > 0)
        {
            Ui.Text($"{r.Notes.Count} adjustment{(r.Notes.Count == 1 ? "" : "s")} by the software:", x, y, 11, Ui.Faint); y += 15;
            foreach (var nt in r.Notes.Take(3)) y += Ui.Wrapped("· " + nt, x + 4, y, cw - 4, 11, Ui.Faint, 1) + 1;
            if (r.Notes.Count > 3) { Ui.Text("(the rest in the log)", x + 4, y, 11, Ui.Faint); y += 14; }
        }
        Raylib.DrawLine(x, y + 8, x + cw, y + 8, Ui.Line);
        return y + 18;
    }

    private static readonly Color CamColor = new(255, 214, 90, 255);

    /// <summary>The empty planner: how a written brief becomes a flight, and requests a click puts in the request box.</summary>
    private int QuickStart(int x, int y, int cw)
    {
        string[] steps =
        [
            "Write what to film in the box at the bottom of the map, in Italian or English, then PLAN IT (Enter).",
            "Look at the route on the map and tick what only you can confirm: consent of the people filmed, the category.",
            "FLY THE PLAN (Enter): the drone arms, takes off and flies it. The sticks, LAND (G) or FORCE LAND take over at any time.",
        ];
        for (int i = 0; i < steps.Length; i++)
        {
            Raylib.DrawCircle(x + 9, y + 9, 9, Ui.Accent);
            Ui.TextCentered((i + 1).ToString(System.Globalization.CultureInfo.InvariantCulture), new Rectangle(x, y, 18, 18), 12, Color.White);
            y += System.Math.Max(20, Ui.Wrapped(steps[i], x + 28, y + 1, cw - 28, 13, Ui.Fg, 3)) + 6;
        }
        y += 6;
        Ui.SectionTitle("Try one: click, then PLAN IT", x, y, x + cw);
        y += 22;
        foreach (var (title, request) in BriefSession.Guided(EnvironmentId))
        {
            int lines = Ui.WrapLines("«" + request + "»", cw - 16, 12).Count;
            var row = new Rectangle(x, y - 4, cw, 22 + lines * 16);
            bool hov = Ui.Hover(row);
            Ui.Box(row, hov ? new Color(34, 40, 54, 255) : new Color(22, 26, 36, 255), 0.15f);
            if (hov) Raylib.SetMouseCursor(MouseCursor.PointingHand);
            Ui.Text(title, x + 8, y, 12, hov ? Ui.Fg : Ui.Accent);
            Ui.Wrapped("«" + request + "»", x + 8, y + 17, cw - 16, 12, Ui.Dim, 3);
            if (hov && Raylib.IsMouseButtonPressed(MouseButton.Left))
            {
                _prompt.Set(request);
                _prompt.Focused = true;
            }
            y += (int)row.Height + 4;
        }
        y += 2;
        y += Ui.Wrapped("Or draw the route yourself: Waypoint tool (W), click on the map. Example loads a finished mission.", x, y, cw, 11, Ui.Faint, 2) + 6;
        return y;
    }

    private static double Mod360(double d) => ((d % 360) + 360) % 360;

    /// <summary>Compass course of the leg that ends at waypoint <paramref name="i"/> (from home for the first).</summary>
    private double LegCourseDeg(int i)
    {
        var to = new Vec2(Waypoints[i].North, Waypoints[i].East);
        var from = i > 0 ? new Vec2(Waypoints[i - 1].North, Waypoints[i - 1].East) : Vec2.Zero;
        var d = to - from;
        return d.Length < 1 ? 0 : Mod360(System.Math.Atan2(d.Y, d.X) * MathUtil.Rad2Deg);
    }

    private void Fly()
    {
        if (EditingStep) { CommitStepEdit(); Toast(PlanOk ? "Step updated: FLY THE PLAN (Enter) flies it" : "Step updated: the plan still has problems (sidebar)"); return; }
        Recheck();
        RecheckPlan();
        if (_loaded is { AllConfirmed: false }) { Toast("Confirm the checks from the brief first (sidebar)"); return; }
        if (AsWritten is { } aw)
        {
            if (!PlanOk) { Toast(_planEdited ? "The edited plan has problems: see the steps in the sidebar" : "The plan has problems: edit its steps in the sidebar, or change the request and ask again"); return; }
            // edited by hand: the plan as the planner checked it (curves fitted to the map); else the model's
            var basePlan = (_planEdited && _planCheck is { } pc ? pc.Fitted : aw) with { Targets = Targets.ToArray() };
            var plan = (_loaded is not null ? BriefSession.Confirmed(_loaded, basePlan) : basePlan) with { EndAction = EndAction, Category = Category };
            foreach (var t in plan.Targets ?? []) if (t.SubjectId is string id && t.Briefed) Brief.Briefed.Add(id);
            _app.LaunchMission(plan);
            return;
        }
        if (Waypoints.Count == 0) { Toast("Add waypoints first, or ask the model"); return; }
        if (HasErrors) { Toast("Fix the errors in the pre-flight check first"); return; }
        foreach (var t in Targets) if (t.SubjectId is string id && t.Briefed) _briefSession?.Briefed.Add(id);
        _app.LaunchMission(ToPlan(flown: true));
    }
}
