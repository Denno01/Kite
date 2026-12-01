using System.Numerics;
using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Simulation;
using Kite.Testbed;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>North-up 2D map camera: a screen rectangle, a centre (N/E metres) and a zoom (pixels per metre).</summary>
internal sealed class MapView
{
    public Rectangle Rect;
    public Vec2 Centre;
    public double Zoom = 1;

    public Vector2 S(Vec2 ne) => new((float)(Rect.X + Rect.Width / 2 + (ne.Y - Centre.Y) * Zoom), (float)(Rect.Y + Rect.Height / 2 - (ne.X - Centre.X) * Zoom));
    public Vector2 S(Vec3 ned) => S(ned.Horizontal);
    public Vec2 W(Vector2 s) => new(Centre.X - (s.Y - (Rect.Y + Rect.Height / 2)) / Zoom, Centre.Y + (s.X - (Rect.X + Rect.Width / 2)) / Zoom);
    public float L(double metres) => (float)(metres * Zoom);

    public void Fit(Vec2 lo, Vec2 hi, double margin = 0.06)
    {
        Centre = (lo + hi) / 2;
        double spanN = System.Math.Max(hi.X - lo.X, 20), spanE = System.Math.Max(hi.Y - lo.Y, 20);
        Zoom = System.Math.Min(Rect.Height / spanN, Rect.Width / spanE) * (1 - 2 * margin);
    }

    public void ZoomAt(Vector2 screen, double factor)
    {
        var before = W(screen);
        Zoom = System.Math.Clamp(Zoom * factor, 0.08, 12);
        var after = W(screen);
        Centre += before - after;
    }

    public void Pan(Vector2 deltaPx) => Centre += new Vec2(deltaPx.Y / Zoom, -deltaPx.X / Zoom);

    public bool Contains(Vector2 p) => p.X >= Rect.X && p.X < Rect.X + Rect.Width && p.Y >= Rect.Y && p.Y < Rect.Y + Rect.Height;

    /// <summary>Fits the view to the scene's operating area (or its ground if it has none).</summary>
    public void FitScene(WorldScene scene, SiteConfig site)
    {
        if (site.Geofence.KeepIn is Polygon2 k)
        {
            var lo = new Vec2(k.Vertices.Min(v => v.X), k.Vertices.Min(v => v.Y));
            var hi = new Vec2(k.Vertices.Max(v => v.X), k.Vertices.Max(v => v.Y));
            Fit(lo - new Vec2(60, 60), hi + new Vec2(60, 60), 0.02);
        }
        else Fit(new Vec2(-scene.GroundSizeM / 2, -scene.GroundSizeM / 2), new Vec2(scene.GroundSizeM / 2, scene.GroundSizeM / 2));
    }
}

internal sealed class MapLayers
{
    public bool Aerial = true, Buildings = true, Zones = true, Labels = true, People = true;
}

/// <summary>Draws the world (map knowledge), the drone's memory (site configuration) and live objects on a <see cref="MapView"/>.</summary>
internal static class MapRenderer
{
    public static readonly Color Ground = new(30, 33, 38, 255);
    private static readonly Color RoadFill = new(70, 75, 86, 255);
    private static readonly Color RoadCase = new(44, 47, 55, 255);
    private static readonly Color PathFill = new(88, 98, 84, 255);
    public static readonly Color ZoneRed = new(240, 76, 66, 255);
    public static readonly Color ZoneOrange = new(255, 150, 60, 255);

    // ---- primitives ------------------------------------------------------------------------------------------------

    public static void FillPoly(MapView v, IReadOnlyList<Vec2> poly, Color c)
    {
        if (poly.Count < 3) return;
        var pts = new Vector2[poly.Count];
        for (int i = 0; i < pts.Length; i++) pts[i] = v.S(poly[i]);
        // convex fan; winding does not matter with back-face culling disabled (see Begin)
        for (int i = 1; i < pts.Length - 1; i++) Raylib.DrawTriangle(pts[0], pts[i], pts[i + 1], c);
    }

    public static void PolyLine(MapView v, IReadOnlyList<Vec2> poly, bool closed, float thick, Color c, float dash = 0)
    {
        int n = closed ? poly.Count : poly.Count - 1;
        for (int i = 0; i < n; i++)
        {
            var a = v.S(poly[i]);
            var b = v.S(poly[(i + 1) % poly.Count]);
            if (dash <= 0) Raylib.DrawLineEx(a, b, thick, c);
            else Dashed(a, b, thick, c, dash);
        }
    }

    public static void Dashed(Vector2 a, Vector2 b, float thick, Color c, float dash = 8)
    {
        float len = Vector2.Distance(a, b);
        if (len < 0.5f) return;
        var d = (b - a) / len;
        for (float s = 0; s < len; s += dash * 2) Raylib.DrawLineEx(a + d * s, a + d * MathF.Min(s + dash, len), thick, c);
    }

    public static void DashedCircle(Vector2 c, float r, Color col, float thick = 1.5f)
    {
        int n = System.Math.Clamp((int)(r / 3) & ~1, 24, 400);
        for (int i = 0; i < n; i += 2)
        {
            float a0 = i * 360f / n, a1 = (i + 1) * 360f / n;
            Raylib.DrawRing(c, r - thick / 2, r + thick / 2, a0, a1, 3, col);
        }
    }

    private static void Label(string s, Vector2 at, int size, Color c, bool centred = true)
    {
        int w = Ui.Measure(s, size);
        float x = centred ? at.X - w / 2f : at.X, y = at.Y - size / 2f;
        Ui.Text(s, x + 1, y + 1, size, new Color(0, 0, 0, 200));
        Ui.Text(s, x, y, size, c);
    }

    public static void Begin(MapView v)
    {
        float s = Ui.Scale; // the scissor works in physical pixels
        Raylib.BeginScissorMode((int)(v.Rect.X * s), (int)(v.Rect.Y * s), (int)(v.Rect.Width * s), (int)(v.Rect.Height * s));
        Rlgl.DisableBackfaceCulling();
    }

    public static void End()
    {
        Rlgl.DrawRenderBatchActive();
        Rlgl.EnableBackfaceCulling();
        Raylib.EndScissorMode();
    }

    // ---- world -------------------------------------------------------------------------------------------------------

    public static void World(MapView v, WorldScene scene, Texture2D? aerial, MapLayers layers)
    {
        Raylib.DrawRectangleRec(v.Rect, Ground);
        bool img = layers.Aerial && aerial is Texture2D t && scene.Image is MapImage mi;
        if (img)
        {
            var tex = aerial!.Value;
            var mi2 = scene.Image!;
            var tl = v.S(mi2.ToNe(0, 0));
            var br = v.S(mi2.ToNe(mi2.WidthPx, mi2.HeightPx));
            Raylib.DrawTexturePro(tex, new Rectangle(0, 0, tex.Width, tex.Height), new Rectangle(tl.X, tl.Y, br.X - tl.X, br.Y - tl.Y), Vector2.Zero, 0, new Color(205, 205, 205, 255));
        }
        else
        {
            if (scene.Style == SceneStyle.Countryside)
                FillPoly(v, Polygon2.Rectangle(-scene.GroundSizeM / 2, -scene.GroundSizeM / 2, scene.GroundSizeM / 2, scene.GroundSizeM / 2).Vertices, new Color(36, 52, 38, 255));
            foreach (var a in scene.Areas)
            {
                var c = a.Kind switch
                {
                    AreaKind.Park => new Color(40, 66, 46, 255),
                    AreaKind.Field => new Color(44, 74, 50, 255),
                    AreaKind.Plaza => new Color(56, 58, 64, 255),
                    AreaKind.Sand => new Color(74, 66, 50, 255),
                    _ => new Color(36, 60, 92, 255),
                };
                FillPoly(v, a.Polygon, c);
            }
            Roads(v, scene);
        }

        if (v.Zoom > 0.22)
        {
            foreach (var o in scene.Obstacles)
            {
                if (o.Kind != ObstacleKind.Tree || img) continue;
                Raylib.DrawCircleV(v.S(o.CentreNE), MathF.Max(1.2f, v.L(o.Radius)), new Color(52, 100, 62, 230));
            }
        }
        if (layers.Buildings)
        {
            foreach (var o in scene.Obstacles)
            {
                if (o.Kind != ObstacleKind.Building) continue;
                var fp = o.Footprint();
                float ht = (float)System.Math.Clamp(o.Height / 60, 0, 1);
                var fill = o.Height > 100 ? new Color(118, 128, 196, 255) : Ui.Mix(new Color(58, 63, 76, 255), new Color(104, 114, 138, 255), ht);
                if (img) PolyLine(v, fp, true, 1.5f, Ui.A(fill, 0.9f));
                else
                {
                    FillPoly(v, fp, fill);
                    PolyLine(v, fp, true, 1, Ui.Mix(fill, Color.Black, 0.35f));
                }
            }
        }
        if (layers.Labels)
        {
            if (!img && v.Zoom > 0.5)
            {
                foreach (var r in scene.Roads)
                {
                    if (r.Name is null || r.Points.Length < 2) continue;
                    int best = 0; double bl = 0;
                    for (int i = 0; i < r.Points.Length - 1; i++) { double l = (r.Points[i + 1] - r.Points[i]).Length; if (l > bl) { bl = l; best = i; } }
                    var a = v.S(r.Points[best]); var b = v.S(r.Points[best + 1]);
                    if (Vector2.Distance(a, b) < Ui.Measure(r.Name, 12) + 20) continue;
                    float deg = MathF.Atan2(b.Y - a.Y, b.X - a.X) * 180 / MathF.PI;
                    if (deg > 90) deg -= 180; else if (deg < -90) deg += 180;
                    Ui.TextRotated(r.Name, (a + b) / 2, deg, 12, new Color(170, 176, 190, 255));
                }
            }
            foreach (var (text, at) in scene.MapLabels)
                if (v.Zoom > 0.3) Label(text, v.S(at), 13, new Color(200, 214, 200, 230));
            foreach (var o in scene.Obstacles)
                if (o.Label is string lb && v.Zoom > 0.32) Label(lb, v.S(o.CentreNE) + new Vector2(0, v.L(System.Math.Max(o.Size.X, o.Size.Y)) / 2 + 10), 12, new Color(230, 232, 240, 255));
        }
    }

    private static void Roads(MapView v, WorldScene scene)
    {
        for (int pass = 0; pass < 2; pass++)
        {
            foreach (var r in scene.Roads)
            {
                bool path = r.WidthM < 6;
                float w = MathF.Max(path ? 1.2f : 2.5f, v.L(r.WidthM));
                if (pass == 0 && path) continue;
                var col = pass == 0 ? RoadCase : path ? PathFill : RoadFill;
                float ww = pass == 0 ? w + 2 : w;
                int n = r.Closed ? r.Points.Length : r.Points.Length - 1;
                for (int i = 0; i < n; i++)
                {
                    var a = v.S(r.Points[i]); var b = v.S(r.Points[(i + 1) % r.Points.Length]);
                    Raylib.DrawLineEx(a, b, ww, col);
                    if (ww > 3) Raylib.DrawCircleV(b, ww / 2, col);
                }
                if (ww > 3 && !r.Closed) Raylib.DrawCircleV(v.S(r.Points[0]), ww / 2, col);
            }
        }
    }

    // ---- drone memory --------------------------------------------------------------------------------------------------

    public static void Memory(MapView v, SiteConfig site, OperationalLimits limits, MapLayers layers, Vec2? hover)
    {
        if (site.Geofence.KeepIn is Polygon2 k)
        {
            FillPoly(v, k.Vertices, new Color(70, 160, 255, 12));
            PolyLine(v, k.Vertices, true, 2.5f, new Color(90, 170, 255, 230), 10);
        }
        if (layers.Zones)
        {
            foreach (var z in site.Geofence.NoFlyZones)
            {
                var verts = z.Polygon?.Vertices ?? Polygon2.Circle(z.Centre, z.Radius, 48).Vertices;
                bool limited = double.IsFinite(z.CeilingAgl);
                var c = limited ? ZoneOrange : ZoneRed;
                FillPoly(v, verts, Ui.A(c, limited ? 0.16f : 0.22f));
                PolyLine(v, verts, true, 2, Ui.A(c, 0.9f));
                bool hot = hover is Vec2 h && z.HorizontalClearance(h) < 0;
                if (layers.Labels && (v.Zoom > 1.6 || hot))
                {
                    var centre = new Vec2(verts.Average(p => p.X), verts.Average(p => p.Y));
                    Label(z.Name, v.S(centre) - new Vector2(0, 2), 12, hot ? Color.White : Ui.A(Ui.Mix(c, Color.White, 0.35f), 0.95f));
                }
            }
        }
        // VLOS ring around the pilot, home pad and pilot
        var pilot = v.S(site.PilotPosition);
        DashedCircle(pilot, v.L(limits.MaxDistanceFromPilot), new Color(255, 255, 255, 120), 2);
        Label($"VLOS {limits.MaxDistanceFromPilot:F0} m", pilot - new Vector2(0, v.L(limits.MaxDistanceFromPilot) + 10), 12, new Color(220, 220, 230, 160));
        var home = v.S(Vec2.Zero);
        Raylib.DrawCircleV(home, 10, new Color(235, 235, 240, 255));
        Raylib.DrawCircleLinesV(home, 10, new Color(30, 30, 30, 255));
        Ui.TextCentered("H", new Rectangle(home.X - 10, home.Y - 10, 20, 20), 13, new Color(20, 20, 24, 255));
        Raylib.DrawCircleV(pilot + new Vector2(14, 12), 7, Ui.Accent);
        Ui.TextCentered("P", new Rectangle(pilot.X + 7, pilot.Y + 5, 14, 14), 11, Color.White);
    }

    // ---- live ------------------------------------------------------------------------------------------------------

    public static void Live(MapView v, SimulationHost host, IEnumerable<Vec3> trail, string? tracked, MapLayers layers)
    {
        // trail
        Vector2? prev = null;
        foreach (var p in trail)
        {
            var s = v.S(p);
            if (prev is Vector2 q) Raylib.DrawLineEx(q, s, 2, new Color(255, 255, 255, 70));
            prev = s;
        }

        if (layers.People)
        {
            foreach (var s in host.World.Subjects)
            {
                var p = v.S(s.Position);
                if (s.Kind == SubjectKind.Car)
                {
                    float len = MathF.Max(9, v.L(s.Size.X)), wid = MathF.Max(5, v.L(s.Size.Y));
                    float deg = (float)(s.Heading * MathUtil.Rad2Deg) - 90;
                    Raylib.DrawRectanglePro(new Rectangle(p.X, p.Y, len, wid), new Vector2(len / 2, wid / 2), deg + 90, new Color(220, 44, 40, 255));
                }
                else
                {
                    if (!s.Involved)
                    {
                        float r = v.L(30);
                        if (r > 12) { Raylib.DrawCircleV(p, r, new Color(255, 160, 40, 18)); Raylib.DrawCircleLinesV(p, r, new Color(255, 160, 40, 90)); }
                    }
                    Raylib.DrawCircleV(p, 5, s.Involved ? new Color(60, 170, 250, 255) : new Color(255, 160, 40, 255));
                    Raylib.DrawCircleLinesV(p, 5, Color.White);
                }
                if (s.Id == tracked) Raylib.DrawCircleLinesV(p, 13, Ui.Warn);
                if (v.Zoom > 0.6 || s.Id == tracked) Label(s.DisplayName, p + new Vector2(0, 16), 11, new Color(225, 225, 230, 220));
            }
        }

        var t = host.World.Truth;
        var d = v.S(t.Position);
        // camera footprint wedge (horizontal field of view, along the camera's heading)
        var fwd = host.World.CameraAttitude.Rotate(Vec3.UnitX);
        double camYaw = System.Math.Atan2(fwd.Y, fwd.X);
        double half = 0.5 * host.World.Config.Camera.HorizontalFovDeg * MathUtil.Deg2Rad;
        float reach = MathF.Max(40, v.L(70));
        Vector2 Dir(double a) => new((float)System.Math.Sin(a), (float)-System.Math.Cos(a));
        var w1 = d + Dir(camYaw - half) * reach; var w2 = d + Dir(camYaw + half) * reach;
        Raylib.DrawTriangle(d, w1, w2, new Color(255, 230, 110, 40));
        Raylib.DrawLineEx(d, w1, 1, new Color(255, 230, 110, 140));
        Raylib.DrawLineEx(d, w2, 1, new Color(255, 230, 110, 140));
        // drone arrow
        var h = Dir(t.Yaw);
        var side = new Vector2(-h.Y, h.X);
        var tip = d + h * 13; var l = d - h * 8 + side * 8; var r2 = d - h * 8 - side * 8;
        var mc = SandboxApp.ModeColor(host.Fbw.Mode);
        Raylib.DrawTriangle(tip, l, d - h * 3, mc);
        Raylib.DrawTriangle(tip, d - h * 3, r2, mc);
        Raylib.DrawLineEx(tip, l, 1.5f, Color.White); Raylib.DrawLineEx(l, d - h * 3, 1.5f, Color.White);
        Raylib.DrawLineEx(d - h * 3, r2, 1.5f, Color.White); Raylib.DrawLineEx(r2, tip, 1.5f, Color.White);
        Label($"{System.Math.Max(0, t.AltitudeAgl):F0} m", d + new Vector2(22, -12), 12, Color.White, false);
    }

    // ---- furniture -------------------------------------------------------------------------------------------------

    public static void ScaleAndNorth(MapView v)
    {
        double[] nice = [5, 10, 20, 50, 100, 200, 500, 1000, 2000];
        double len = nice.FirstOrDefault(n => n * v.Zoom >= 70, 2000);
        float px = v.L(len);
        float x = v.Rect.X + 18, y = v.Rect.Y + v.Rect.Height - 26;
        Raylib.DrawRectangleRec(new Rectangle(x - 8, y - 18, px + 16, 30), new Color(10, 12, 16, 170));
        Raylib.DrawLineEx(new Vector2(x, y), new Vector2(x + px, y), 3, Color.White);
        Raylib.DrawLineEx(new Vector2(x, y - 5), new Vector2(x, y + 4), 2, Color.White);
        Raylib.DrawLineEx(new Vector2(x + px, y - 5), new Vector2(x + px, y + 4), 2, Color.White);
        Ui.Text(len >= 1000 ? $"{len / 1000:0.#} km" : $"{len:F0} m", x + px / 2 - 14, y - 17, 12, Color.White);

        var c = new Vector2(v.Rect.X + 34, v.Rect.Y + 34);
        Raylib.DrawCircleV(c, 20, new Color(10, 12, 16, 190));
        Raylib.DrawTriangle(c + new Vector2(0, -15), c + new Vector2(-6, 3), c + new Vector2(6, 3), Ui.Bad);
        Raylib.DrawTriangle(c + new Vector2(0, 13), c + new Vector2(6, 3), c + new Vector2(-6, 3), new Color(200, 200, 205, 255));
        Ui.Text("N", c.X - 4, c.Y - 36, 12, Color.White);
    }
}
