using System.Numerics;
using Kite.Core.Math;
using Kite.Simulation;
using Kite.Testbed;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// Wind control and readouts. Left: a map compass (north up) to set where the wind blows FROM, and the vertical profile
/// at the drone (horizontal speed and vertical current from the ground up). Right, in two tabs: horizontal wind (speed,
/// gusts, drift readouts) and vertical structure (power-law shear, a shear layer, updraft/downdraft, thermal cells).
/// </summary>
internal sealed class WindPanel
{
    private enum Drag { None, Compass, Speed, Gust, Shear, LayerHeight, LayerDelta, LayerTurn, Updraft, Thermals }

    public const int Width = 488, Height = 270;
    public const double MaxSpeed = 20, MaxGust = 5, MaxVertical = 6, ProfileTopM = 100;

    private Drag _drag;
    private Rectangle _rect;
    private Vector2 _compass;
    private const float CompassR = 56;
    private readonly Dictionary<Drag, Rectangle> _bars = new();
    private int _tab;

    /// <summary>0 = horizontal, 1 = vertical.</summary>
    public int Tab { get => _tab; set => _tab = System.Math.Clamp(value, 0, 1); }

    public double FromDeg { get; private set; } = 270;
    public double Speed { get; private set; }
    public double Gust { get; private set; }
    public double ShearExponent { get; private set; }
    public double LayerHeight { get; private set; }
    public double LayerDelta { get; private set; }
    public double LayerTurn { get; private set; }
    public double Updraft { get; private set; }
    public double Thermals { get; private set; }

    /// <summary>Reads the current wind of the world (after a reset or when a scenario sets it).</summary>
    public void SyncFrom(SimWorld world)
    {
        var w = world.Wind;
        Speed = w.MeanNed.HorizontalLength;
        if (Speed > 0.05) FromDeg = MathUtil.Wrap2Pi(System.Math.Atan2(-w.MeanNed.Y, -w.MeanNed.X)) * MathUtil.Rad2Deg;
        Gust = w.GustSigma.X;
        ShearExponent = w.ShearExponent;
        LayerHeight = w.ShearLayerHeightM;
        LayerDelta = w.ShearLayerDeltaMps;
        LayerTurn = w.ShearLayerTurnDeg;
        Updraft = w.UpdraftMps;
        Thermals = w.ThermalStrengthMps;
    }

    private static (double Min, double Max, double Step) Range(Drag d) => d switch
    {
        Drag.Speed => (0, MaxSpeed, 0.5),
        Drag.Gust => (0, MaxGust, 0.25),
        Drag.Shear => (0, 0.45, 0.01),
        Drag.LayerHeight => (0, 120, 5),
        Drag.LayerDelta => (-10, 10, 0.5),
        Drag.LayerTurn => (-180, 180, 15),
        Drag.Updraft => (-MaxVertical, MaxVertical, 0.25),
        Drag.Thermals => (-MaxVertical, MaxVertical, 0.5),
        _ => (0, 1, 1),
    };

    private double Get(Drag d) => d switch
    {
        Drag.Speed => Speed, Drag.Gust => Gust, Drag.Shear => ShearExponent, Drag.LayerHeight => LayerHeight,
        Drag.LayerDelta => LayerDelta, Drag.LayerTurn => LayerTurn, Drag.Updraft => Updraft, Drag.Thermals => Thermals, _ => 0,
    };

    private void Set(Drag d, double v)
    {
        switch (d)
        {
            case Drag.Speed: Speed = v; break;
            case Drag.Gust: Gust = v; break;
            case Drag.Shear: ShearExponent = v; break;
            case Drag.LayerHeight: LayerHeight = v; break;
            case Drag.LayerDelta: LayerDelta = v; break;
            case Drag.LayerTurn: LayerTurn = v; break;
            case Drag.Updraft: Updraft = v; break;
            case Drag.Thermals: Thermals = v; break;
        }
    }

    /// <summary>Handles input. Returns true if the mouse is being used by the panel.</summary>
    public bool HandleInput(SimulationHost host)
    {
        var m = Raylib.GetMousePosition();
        if (Raylib.IsMouseButtonPressed(MouseButton.Left))
        {
            if (Vector2.Distance(m, _compass) <= CompassR + 8) _drag = Drag.Compass;
            else foreach (var (d, r) in _bars) if (Hit(new Rectangle(r.X - 6, r.Y - 7, r.Width + 12, r.Height + 14), m)) { _drag = d; break; }
        }
        if (!Raylib.IsMouseButtonDown(MouseButton.Left)) _drag = Drag.None;
        if (_drag == Drag.None) return Hit(_rect, m);

        if (_drag == Drag.Compass)
        {
            var d = m - _compass;
            if (d.Length() > 4) FromDeg = MathUtil.Wrap2Pi(System.Math.Atan2(d.X, -d.Y)) * MathUtil.Rad2Deg;
        }
        else if (_bars.TryGetValue(_drag, out var bar))
        {
            var (min, max, step) = Range(_drag);
            double v = min + Slider(bar, m) * (max - min);
            Set(_drag, System.Math.Round(v / step) * step);
        }
        Apply(host);
        return true;
    }

    private void Apply(SimulationHost host)
    {
        var basic = WindSpec.From(Speed, System.Math.Round(FromDeg), Gust);
        host.World.SetWind(host.World.Wind with
        {
            MeanNed = basic.MeanNed,
            GustSigma = basic.GustSigma,
            ShearExponent = ShearExponent,
            ShearLayerHeightM = LayerHeight,
            ShearLayerDeltaMps = LayerDelta,
            ShearLayerTurnDeg = LayerTurn,
            UpdraftMps = Updraft,
            ThermalStrengthMps = Thermals,
        });
    }

    private static bool Hit(Rectangle r, Vector2 p) => p.X >= r.X && p.X <= r.X + r.Width && p.Y >= r.Y && p.Y <= r.Y + r.Height;
    private static double Slider(Rectangle r, Vector2 p) => MathUtil.Clamp01((p.X - r.X) / r.Width);

    public void Draw(SimulationHost host, int x, int y)
    {
        if (_drag == Drag.None) SyncFrom(host.World); // follow changes made by scenarios or keys
        var panel = new Color(15, 18, 24, 200);
        var text = new Color(235, 235, 235, 255);
        var dim = new Color(160, 165, 175, 255);
        var cyan = new Color(80, 210, 240, 255);
        _rect = new Rectangle(x - 4, y, Width, Height);
        Raylib.DrawRectangleRec(_rect, panel);
        Ui.Text("WIND", x + 6, y + 8, 16, dim);
        int tab = Ui.Segmented(new Rectangle(x + Width - 238, y + 5, 226, 24), ["Horizontal", "Vertical"], _tab, 12);
        if (tab != _tab) { _tab = tab; _drag = Drag.None; }

        // ---- compass (map view, north up) ---------------------------------------------------------------------------
        _compass = new Vector2(x + 78, y + 96);
        Raylib.DrawCircleV(_compass, CompassR, new Color(30, 36, 46, 255));
        Raylib.DrawCircleLines((int)_compass.X, (int)_compass.Y, CompassR, dim);
        foreach (var (label, deg) in new[] { ("N", 0.0), ("E", 90.0), ("S", 180.0), ("W", 270.0) })
        {
            var p = Dir(deg, CompassR + 2);
            Ui.Text(label, (int)(p.X - 4), (int)(p.Y - 7), 13, label == "N" ? new Color(255, 90, 80, 255) : dim);
        }
        for (int i = 0; i < 36; i++) Raylib.DrawLineV(Dir(i * 10, CompassR - (i % 9 == 0 ? 10 : 5)), Dir(i * 10, CompassR - 1), dim);
        Arrow(FromDeg, CompassR - 12, new Color(120, 170, 255, 255), 3, Speed > 0.05);
        var truth = host.World.WindAtVehicle.Horizontal;
        ArrowScaled(truth, new Color(255, 255, 255, 220));
        var est = host.Fbw.WindEstimateValid ? host.Fbw.WindEstimate.Horizontal : (Vec2?)null;
        if (est is Vec2 e) ArrowScaled(e, new Color(90, 220, 120, 255));
        Raylib.DrawCircleV(Dir(MathUtil.Wrap2Pi(host.World.Truth.Yaw) * MathUtil.Rad2Deg, CompassR - 4), 4, new Color(255, 210, 60, 255));

        // ---- vertical profile at the drone ---------------------------------------------------------------------------
        Profile(host, new Rectangle(x + 8, y + 166, 148, Height - 176), cyan);

        // ---- tab content ----------------------------------------------------------------------------------------------
        _bars.Clear();
        int sx = x + 172, sw = 300;
        int ty;
        void Line(string s, Color c) { Ui.Text(s, sx, ty, 13, c); ty += 17; }
        if (_tab == 0)
        {
            Bar(Drag.Speed, sx, y + 36, sw, $"mean {Speed:F1} m/s from {FromDeg:F0} deg ({Cardinal(FromDeg)})");
            Bar(Drag.Gust, sx, y + 76, sw, $"gusts {Gust:F2} m/s (1 sigma)");
            ty = y + 112;
            double tSpeed = truth.Length;
            Line($"at the drone   {tSpeed:F1} m/s from {FromOf(truth):F0} deg   (white)", text);
            Line(est is Vec2 ev ? $"drone estimate {ev.Length:F1} m/s from {FromOf(ev):F0} deg   (green)" : "drone estimate  n/a (needs flight + GNSS)", est is null ? dim : new Color(90, 220, 120, 255));
            var t = host.World.Truth;
            var r = host.Fbw.CurrentReference.Position;
            bool flying = host.Airborne && host.Fbw.Armed;
            double drift = flying ? (t.Position - r).HorizontalLength : 0;
            double ctl = flying ? (host.Fbw.EstimatedState.Position - r).HorizontalLength : 0;
            double nav = (host.Fbw.EstimatedState.Position - t.Position).HorizontalLength;
            Line($"drift {drift:F2} m  (control {ctl:F2}, GNSS/IMU nav {nav:F2})", drift > 2 ? new Color(255, 200, 60, 255) : text);
            double tilt = t.Attitude.TiltAngle * MathUtil.Rad2Deg, max = host.FlightControlConfig.Limits.MaxTiltDeg;
            Line($"tilt {tilt:F1} of {max:F0} deg   margin {System.Math.Max(0, 100 * (1 - tilt / max)):F0} %", tilt > max - 4 ? new Color(255, 80, 70, 255) : text);
            ty += 6;
            Ui.Text("compass: blue = setting, white = actual wind,", sx, ty, 12, dim);
            Ui.Text("green = drone's estimate, yellow = nose", sx, ty + 15, 12, dim);
        }
        else
        {
            string terrain = ShearExponent < 0.01 ? "off" : ShearExponent < 0.1 ? "sea / flat" : ShearExponent < 0.2 ? "open terrain" : ShearExponent < 0.3 ? "suburbs" : "city";
            Bar(Drag.Shear, sx, y + 34, sw, $"gradual shear  alpha {ShearExponent:F2}  ({terrain}, mean set at 10 m)");
            Bar(Drag.LayerHeight, sx, y + 66, sw, LayerHeight <= 0 ? "shear layer  off" : $"shear layer at {LayerHeight:F0} m");
            Bar(Drag.LayerDelta, sx, y + 98, sw / 2 - 8, $"above: {LayerDelta:+0.0;-0.0;0} m/s", centred: true);
            Bar(Drag.LayerTurn, sx + sw / 2 + 8, y + 98, sw / 2 - 8, $"turned {LayerTurn:+0;-0;0} deg", centred: true);
            Bar(Drag.Updraft, sx, y + 130, sw, Updraft == 0 ? "vertical current  none" : $"vertical current {Updraft:+0.00;-0.00} m/s ({(Updraft > 0 ? "updraft" : "downdraft")})", centred: true, color: cyan);
            Bar(Drag.Thermals, sx, y + 162, sw, Thermals == 0 ? "thermal cells  none" : $"{(Thermals > 0 ? "thermals" : "downbursts")} {System.Math.Abs(Thermals):F1} m/s, {host.World.Wind.ThermalRadiusM:F0} m cores", centred: true, color: cyan);
            ty = y + 196;
            var wv = host.World.WindAtVehicle;
            double altErr = host.Airborne && host.Fbw.Armed ? -host.World.Truth.Position.Z + host.Fbw.CurrentReference.Position.Z : 0;
            Line($"at the drone: vertical {-wv.Z:+0.0;-0.0;0.0} m/s, horizontal {wv.HorizontalLength:F1} m/s", text);
            Line($"altitude error {altErr:+0.0;-0.0;0.0} m   climb rate {-host.World.Truth.Velocity.Z:+0.0;-0.0;0.0} m/s", System.Math.Abs(altErr) > 2 ? new Color(255, 200, 60, 255) : text);
            Ui.Text("vertical air motion fades out in the lowest 10 m", sx, ty + 4, 12, dim);
        }
    }

    /// <summary>Wind speed (white, 0..20 m/s) and vertical current (cyan, +/-6 m/s around the centre line) from 0 to 100 m.</summary>
    private static void Profile(SimulationHost host, Rectangle r, Color cyan)
    {
        Raylib.DrawRectangleRec(r, new Color(24, 29, 38, 255));
        Raylib.DrawRectangleLinesEx(r, 1, new Color(60, 68, 84, 255));
        float cx = r.X + r.Width / 2;
        for (float sy = r.Y; sy < r.Y + r.Height; sy += 6) Raylib.DrawLineV(new Vector2(cx, sy), new Vector2(cx, sy + 3), new Color(90, 100, 120, 255));
        var field = host.World.WindField;
        var at = host.World.Truth.Position.Horizontal;
        Vector2? ph = null, pv = null;
        for (int k = 0; k <= 40; k++)
        {
            double h = ProfileTopM * k / 40.0;
            var w = field.MeanAt(at.ToVec3(-h));
            float py = r.Y + r.Height - (float)(h / ProfileTopM) * r.Height;
            var a = new Vector2(r.X + (float)MathUtil.Clamp01(w.HorizontalLength / MaxSpeed) * r.Width, py);
            var b = new Vector2(cx + (float)(MathUtil.Clamp(-w.Z, -MaxVertical, MaxVertical) / MaxVertical) * r.Width / 2, py);
            if (ph is Vector2 p1) Raylib.DrawLineEx(p1, a, 2, new Color(235, 235, 235, 230));
            if (pv is Vector2 p2) Raylib.DrawLineEx(p2, b, 2, cyan);
            ph = a; pv = b;
        }
        double alt = System.Math.Clamp(host.World.Truth.AltitudeAgl, 0, ProfileTopM);
        float ay = r.Y + r.Height - (float)(alt / ProfileTopM) * r.Height;
        Raylib.DrawLineEx(new Vector2(r.X, ay), new Vector2(r.X + r.Width, ay), 1.5f, new Color(255, 210, 60, 220));
        Ui.Text($"{ProfileTopM:F0} m", r.X + 3, r.Y + 2, 10, new Color(150, 156, 170, 255));
        Ui.Text("speed", r.X + 3, r.Y + r.Height - 13, 10, new Color(220, 220, 225, 255));
        Ui.Text("vertical", r.X + r.Width - 40, r.Y + r.Height - 13, 10, cyan);
    }

    private Vector2 Dir(double bearingDeg, float r)
    {
        double a = bearingDeg * MathUtil.Deg2Rad;
        return _compass + new Vector2((float)(System.Math.Sin(a) * r), (float)(-System.Math.Cos(a) * r));
    }

    /// <summary>Arrow across the dial for wind coming FROM <paramref name="fromDeg"/>.</summary>
    private void Arrow(double fromDeg, float r, Color c, float thick, bool visible)
    {
        if (!visible) return;
        var tail = Dir(fromDeg, r);
        var head = Dir(fromDeg + 180, r);
        Raylib.DrawLineEx(tail, head, thick, c);
        var back = Dir(fromDeg + 180, r - 14);
        var side = Vector2.Normalize(head - tail);
        var n = new Vector2(-side.Y, side.X) * 7;
        Raylib.DrawTriangle(head, back + n, back - n, c);
        Raylib.DrawTriangle(head, back - n, back + n, c);
    }

    /// <summary>Arrow from the centre in the direction the air moves; 20 m/s = full radius.</summary>
    private void ArrowScaled(Vec2 towardsNe, Color c)
    {
        double sp = towardsNe.Length;
        if (sp < 0.2) return;
        double bearing = System.Math.Atan2(towardsNe.Y, towardsNe.X) * MathUtil.Rad2Deg;
        float len = (float)(System.Math.Min(sp / MaxSpeed, 1) * (CompassR - 8));
        var tip = Dir(bearing, len);
        Raylib.DrawLineEx(_compass, tip, 2, c);
        Raylib.DrawCircleV(tip, 3, c);
    }

    private static double FromOf(Vec2 towards) => towards.Length < 0.05 ? 0 : MathUtil.Wrap2Pi(System.Math.Atan2(-towards.Y, -towards.X)) * MathUtil.Rad2Deg;

    private static string Cardinal(double deg)
    {
        string[] n = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
        return n[(int)System.Math.Round(MathUtil.Wrap2Pi(deg * MathUtil.Deg2Rad) / (System.Math.PI / 4)) % 8];
    }

    /// <summary>Labelled slider. <paramref name="centred"/> fills from the middle (signed values).</summary>
    private void Bar(Drag d, int x, int y, int w, string label, bool centred = false, Color? color = null)
    {
        var (min, max, _) = Range(d);
        double v = Get(d);
        Ui.Text(label, x, y, 13, new Color(235, 235, 235, 255));
        var r = new Rectangle(x, y + 17, w, 10);
        _bars[d] = r;
        float f = (float)MathUtil.Clamp01((v - min) / (max - min));
        var fill = color ?? new Color(90, 140, 230, 255);
        Raylib.DrawRectangleRec(r, new Color(45, 50, 60, 255));
        if (centred || min < 0)
        {
            float z = (float)MathUtil.Clamp01((0 - min) / (max - min));
            float a = System.Math.Min(f, z), b = System.Math.Max(f, z);
            Raylib.DrawRectangle((int)(r.X + r.Width * a), (int)r.Y, (int)(r.Width * (b - a)), (int)r.Height, fill);
            Raylib.DrawLine((int)(r.X + r.Width * z), (int)r.Y - 2, (int)(r.X + r.Width * z), (int)(r.Y + r.Height + 2), new Color(150, 156, 170, 255));
        }
        else Raylib.DrawRectangle((int)r.X, (int)r.Y, (int)(r.Width * f), (int)r.Height, fill);
        Raylib.DrawCircle((int)(r.X + r.Width * f), (int)(r.Y + r.Height / 2), 7, new Color(220, 225, 235, 255));
    }
}
