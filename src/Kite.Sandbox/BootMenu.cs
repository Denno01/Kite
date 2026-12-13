using System.Numerics;
using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Simulation;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>Start screen: choose the environment, the wind and where to start (3D flight or the map planner).</summary>
internal sealed class BootMenu : IDisposable
{
    public enum Action { None, Start, Resume, Quit }

    private sealed record Card(EnvironmentInfo Env, WorldScene Scene, RenderTexture2D Thumb, string Stats);

    private readonly List<Card> _cards = new();
    private readonly SandboxApp _app;
    private double _lastClick;
    private int _lastClicked = -1;

    public int Selected { get; set; }
    public int Wind { get; set; }
    /// <summary>0 = 3D flight, 1 = map planner, 2 = written brief.</summary>
    public int StartIn { get; set; }
    public static readonly double[] WindSpeeds = [0, 5, 10, 20];
    private static readonly string[] WindLabels = ["Calm", "5 m/s", "10 m/s", "20 m/s storm"];

    public BootMenu(SandboxApp app, string selectedId, float scale = 1)
    {
        _app = app;
        // thumbnails rendered at the physical size they are shown at
        float k = System.Math.Max(1, scale);
        foreach (var env in Environments.All)
        {
            var scene = env.Create();
            _cards.Add(new Card(env, scene, RenderThumb(scene, (int)(560 * k), (int)(400 * k)), Stats(scene)));
        }
        Selected = System.Math.Max(0, _cards.FindIndex(c => c.Env.Id == selectedId));
    }

    public string SelectedId => _cards[Selected].Env.Id;

    private RenderTexture2D RenderThumb(WorldScene scene, int w, int h)
    {
        var rt = Raylib.LoadRenderTexture(w, h);
        Raylib.SetTextureFilter(rt.Texture, TextureFilter.Bilinear);
        var v = new MapView { Rect = new Rectangle(0, 0, w, h) };
        v.FitScene(scene, scene.SuggestedSite);
        Raylib.BeginTextureMode(rt);
        Raylib.ClearBackground(MapRenderer.Ground);
        Rlgl.DisableBackfaceCulling();
        var layers = new MapLayers { Labels = false, People = false };
        MapRenderer.World(v, scene, _app.AerialFor(scene), layers);
        MapRenderer.Memory(v, scene.SuggestedSite, OperationalLimits.Default, layers, null);
        foreach (var s in scene.Subjects)
            Raylib.DrawCircleV(v.S(s.Position), 4, s.Kind == SubjectKind.Car ? new Color(220, 44, 40, 255) : s.Involved ? new Color(60, 170, 250, 255) : new Color(255, 160, 40, 255));
        Rlgl.DrawRenderBatchActive();
        Rlgl.EnableBackfaceCulling();
        Raylib.EndTextureMode();
        return rt;
    }

    private static string Stats(WorldScene s)
    {
        double area = s.SuggestedSite.Geofence.KeepIn is Polygon2 k ? Area(k.Vertices) / 1e6 : 0;
        int b = s.Obstacles.Count(o => o.Kind == ObstacleKind.Building);
        double tallest = s.Obstacles.Where(o => o.Kind == ObstacleKind.Building).Select(o => o.Height).DefaultIfEmpty(0).Max();
        return $"{area:0.00} km² area  ·  {b} buildings (tallest {tallest:F0} m)  ·  {s.SuggestedSite.Geofence.NoFlyZones.Length} no-fly zones  ·  {s.Subjects.Count} subjects";
    }

    private static double Area(Vec2[] p)
    {
        double a = 0;
        for (int i = 0; i < p.Length; i++) { var q = p[(i + 1) % p.Length]; a += p[i].X * q.Y - q.X * p[i].Y; }
        return System.Math.Abs(a) / 2;
    }

    public Action Frame(int w, int h, bool canResume)
    {
        var action = Action.None;
        Raylib.ClearBackground(Ui.Bg);
        for (int gx = 0; gx < w; gx += 40) Raylib.DrawLine(gx, 0, gx, h, new Color(255, 255, 255, 6));
        for (int gy = 0; gy < h; gy += 40) Raylib.DrawLine(0, gy, w, gy, new Color(255, 255, 255, 6));
        Raylib.DrawCircleGradient(new Vector2(160, 80), 520, new Color(40, 90, 160, 60), new Color(13, 15, 20, 0));

        // ---- header ----
        int m = 64;
        Ui.Text("KITE", m, 44, 54, Ui.Fg);
        Ui.Text("KITE", m + 1, 44, 54, Ui.Fg);
        Ui.Text("fly-by-wire sandbox  ·  software in the loop", m + 4, 106, 17, Ui.Dim);
        Ui.Text("Choose where to fly. The drone loads the environment's operating area, ceiling and no-fly zones into its memory.", m + 4, 132, 14, Ui.Faint);

        // ---- cards ----
        int optW = 360, top = 176;
        int cardsW = w - 2 * m - optW - 32;
        int n = _cards.Count;
        int cw = System.Math.Min(760, (cardsW - (n - 1) * 24) / n);
        int thumbH = (int)System.Math.Min(cw * 400.0 / 560, h - top - 250);
        int ch = thumbH + 170;
        for (int i = 0; i < n; i++)
        {
            var c = _cards[i];
            var r = new Rectangle(m + i * (cw + 24), top, cw, ch);
            bool sel = i == Selected, hover = Ui.Hover(r);
            Ui.Box(r, sel ? new Color(24, 33, 48, 255) : hover ? new Color(24, 28, 37, 255) : new Color(19, 23, 31, 255), 0.4f);
            Raylib.DrawTexturePro(c.Thumb.Texture, new Rectangle(0, 0, c.Thumb.Texture.Width, -c.Thumb.Texture.Height),
                new Rectangle(r.X + 10, r.Y + 10, cw - 20, thumbH - 10), Vector2.Zero, 0, Color.White);
            Ui.Outline(r, sel ? Ui.Accent : hover ? Ui.Faint : Ui.Line, sel ? 2.5f : 1.5f, 0.4f);
            int ty = (int)r.Y + thumbH + 14;
            Ui.Text(c.Env.Title, r.X + 18, ty, 22, Ui.Fg);
            // which category the place can realistically be flown in (the Open A3 150 m rule, geographical zones)
            Ui.Chip(c.Scene.CategoryNote is null ? "OPEN A3" : "SPECIFIC CATEGORY ONLY", (int)r.X + 18 + Ui.Measure(c.Env.Title, 22) + 14, ty + 4,
                c.Scene.CategoryNote is null ? Ui.Good : Ui.Warn, 11);
            if (sel) Ui.Chip("SELECTED", (int)(r.X + cw - 100), ty + 4, Ui.Accent, 11);
            ty += 34;
            ty += Ui.Wrapped(c.Env.Description, (int)r.X + 18, ty, cw - 36, 14, Ui.Dim, 3) + 6;
            Ui.Wrapped(c.Stats, (int)r.X + 18, (int)(r.Y + ch - 44), cw - 36, 12, Ui.Faint, 2);
            if (c.Scene.Image is MapImage mi && _app.AerialFor(c.Scene) is null)
                Ui.Text($"aerial image: add assets/maps/{mi.FileName}", r.X + 18, r.Y + thumbH - 22, 11, new Color(200, 200, 210, 200));
            if (hover) Raylib.SetMouseCursor(MouseCursor.PointingHand);
            if (hover && Raylib.IsMouseButtonPressed(MouseButton.Left))
            {
                if (_lastClicked == i && Raylib.GetTime() - _lastClick < 0.35) action = Action.Start;
                Selected = i; _lastClicked = i; _lastClick = Raylib.GetTime();
            }
        }

        // ---- options ----
        var o = new Rectangle(w - m - optW, top, optW, ch);
        Ui.Box(o, new Color(19, 23, 31, 255), 0.4f);
        Ui.Outline(o, Ui.Line, 1.5f, 0.4f);
        int x = (int)o.X + 22, y = (int)o.Y + 20, ow = optW - 44;
        Ui.SectionTitle("Wind", x, y, x + ow); y += 22;
        Wind = Ui.Segmented(new Rectangle(x, y, ow, 34), WindLabels, Wind, 13); y += 42;
        Ui.Text(Wind == 0 ? "No wind. Change it any time with the WIND panel." : Wind == 3 ? "From 250°, 5 m/s gusts: beyond what the drone can hold. Try FORCE LAND." : $"From 250° (WSW) with {WindSpeeds[Wind] / 4:F2} m/s gusts.", x, y, 12, Ui.Faint);
        y += 34;
        Ui.SectionTitle("Start in", x, y, x + ow); y += 22;
        StartIn = Ui.Segmented(new Rectangle(x, y, ow, 34), ["3D flight", "Map planner", "Written brief"], StartIn, 13); y += 42;
        Ui.Text(StartIn switch
        {
            1 => "Plan waypoints and targets first, then fly.",
            2 => "The map, with a box to describe the shots in words.",
            _ => "Fly from the RC and the dashboard; Tab opens the map.",
        }, x, y, 12, Ui.Faint);
        y += 34;
        Ui.SectionTitle("Controls", x, y, x + ow); y += 24;
        void K(string k, string s) { Ui.Key(k, x, y); Ui.Text(s, x + Ui.Measure(k, 12) + 22, y + 2, 13, Ui.Dim); y += 26; }
        K("Enter", "arm");
        K("T", "take off, then 3 to give the AI authority");
        K("Tab", "map planner: waypoints and targets");
        K("F3", "tell the drone in words (local model)");
        K("F1", "all controls");

        int by = (int)(o.Y + o.Height - (canResume ? 140 : 96));
        if (Ui.Button(new Rectangle(x, by, ow, 46), $"START  ·  {_cards[Selected].Env.Title}", Ui.Style.Primary, true, 17)) action = Action.Start;
        by += 54;
        if (canResume && Ui.Button(new Rectangle(x, by, ow, 36), "Resume current flight   Esc", Ui.Style.Normal, true, 14)) action = Action.Resume;
        if (canResume) by += 44;
        if (Ui.Button(new Rectangle(x, by, ow, 30), "Quit", Ui.Style.Ghost, true, 13)) action = Action.Quit;

        // ---- footer ----
        int fy = top + ch + 26;
        if (fy < h - 30)
        {
            int fx = m;
            void F(string k, string s) { Ui.Key(k, fx, fy); fx += Ui.Measure(k, 12) + 16; Ui.Text(s, fx, fy + 2, 13, Ui.Faint); fx += Ui.Measure(s, 13) + 28; }
            F("← →", "choose environment");
            F("Enter", "start");
            F("M", "start in the map");
            F("B", "written brief");
            if (canResume) F("Esc", "resume");
        }
        Ui.Text("Simulation only: the CityLife site is urban airspace (Milano, Linate CTR) and needs an authorisation to fly for real.", m, h - 28, 12, Ui.Faint);

        // ---- keys ----
        if (Raylib.IsKeyPressed(KeyboardKey.Right)) Selected = (Selected + 1) % n;
        if (Raylib.IsKeyPressed(KeyboardKey.Left)) Selected = (Selected + n - 1) % n;
        if (Raylib.IsKeyPressed(KeyboardKey.Enter) || Raylib.IsKeyPressed(KeyboardKey.KpEnter)) action = Action.Start;
        if (Raylib.IsKeyPressed(KeyboardKey.M)) { StartIn = 1; action = Action.Start; }
        if (Raylib.IsKeyPressed(KeyboardKey.B)) { StartIn = 2; action = Action.Start; }
        if (canResume && Raylib.IsKeyPressed(KeyboardKey.Escape)) action = Action.Resume;
        return action;
    }

    public void Dispose()
    {
        foreach (var c in _cards) Raylib.UnloadRenderTexture(c.Thumb);
        _cards.Clear();
    }
}
