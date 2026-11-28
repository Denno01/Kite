using System.Numerics;
using Kite.Core.Math;
using Kite.Simulation;
using Kite.Testbed;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// Wind control and drift readouts: a map compass (north up) to set where the wind blows FROM, sliders for mean
/// speed and gust strength, and live numbers showing how well the drone holds against it.
/// </summary>
internal sealed class WindPanel
{
    private enum Drag { None, Compass, Speed, Gust }

    public const int Width = 488, Height = 214;
    public const double MaxSpeed = 20, MaxGust = 5;

    private Drag _drag;
    private Rectangle _rect;
    private Vector2 _compass;
    private const float CompassR = 62;
    private Rectangle _speedBar, _gustBar;

    public double FromDeg { get; private set; } = 270;
    public double Speed { get; private set; }
    public double Gust { get; private set; }

    /// <summary>Reads the current wind of the world (after a reset or when a scenario sets it).</summary>
    public void SyncFrom(SimWorld world)
    {
        var w = world.Wind;
        Speed = w.MeanNed.HorizontalLength;
        if (Speed > 0.05) FromDeg = MathUtil.Wrap2Pi(System.Math.Atan2(-w.MeanNed.Y, -w.MeanNed.X)) * MathUtil.Rad2Deg;
        Gust = w.GustSigma.X;
    }

    /// <summary>Handles mouse input. Returns true if the mouse is being used by the panel.</summary>
    public bool HandleInput(SimulationHost host)
    {
        var m = Raylib.GetMousePosition();
        if (Raylib.IsMouseButtonPressed(MouseButton.Left))
        {
            if (Vector2.Distance(m, _compass) <= CompassR + 8) _drag = Drag.Compass;
            else if (Hit(_speedBar, m)) _drag = Drag.Speed;
            else if (Hit(_gustBar, m)) _drag = Drag.Gust;
        }
        if (!Raylib.IsMouseButtonDown(MouseButton.Left)) _drag = Drag.None;
        if (_drag == Drag.None) return Hit(_rect, m);

        switch (_drag)
        {
            case Drag.Compass:
                var d = m - _compass;
                if (d.Length() > 4) FromDeg = MathUtil.Wrap2Pi(System.Math.Atan2(d.X, -d.Y)) * MathUtil.Rad2Deg;
                break;
            case Drag.Speed:
                Speed = System.Math.Round(Slider(_speedBar, m) * MaxSpeed * 2) / 2;
                break;
            case Drag.Gust:
                Gust = System.Math.Round(Slider(_gustBar, m) * MaxGust * 4) / 4;
                break;
        }
        host.World.SetWind(WindSpec.From(Speed, System.Math.Round(FromDeg), Gust));
        return true;
    }

    private static bool Hit(Rectangle r, Vector2 p) => p.X >= r.X && p.X <= r.X + r.Width && p.Y >= r.Y && p.Y <= r.Y + r.Height;
    private static double Slider(Rectangle r, Vector2 p) => MathUtil.Clamp01((p.X - r.X) / r.Width);

    public void Draw(SimulationHost host, int x, int y)
    {
        if (_drag == Drag.None) SyncFrom(host.World); // follow changes made by scenarios or keys
        var panel = new Color(15, 18, 24, 200);
        var text = new Color(235, 235, 235, 255);
        var dim = new Color(160, 165, 175, 255);
        _rect = new Rectangle(x - 4, y, Width, Height);
        Raylib.DrawRectangleRec(_rect, panel);
        Raylib.DrawText("WIND  (drag the compass and the sliders)", x + 6, y + 8, 16, dim);

        // ---- compass (map view, north up) ---------------------------------------------------------------------------
        _compass = new Vector2(x + 80, y + 112);
        Raylib.DrawCircleV(_compass, CompassR, new Color(30, 36, 46, 255));
        Raylib.DrawCircleLines((int)_compass.X, (int)_compass.Y, CompassR, dim);
        foreach (var (label, deg) in new[] { ("N", 0.0), ("E", 90.0), ("S", 180.0), ("W", 270.0) })
        {
            var p = Dir(deg, CompassR + 2);
            Raylib.DrawText(label, (int)(p.X - 4), (int)(p.Y - 7), 14, label == "N" ? new Color(255, 90, 80, 255) : dim);
        }
        for (int i = 0; i < 36; i++)
        {
            var a = Dir(i * 10, CompassR - (i % 9 == 0 ? 10 : 5));
            var b = Dir(i * 10, CompassR - 1);
            Raylib.DrawLineV(a, b, dim);
        }

        // setting (where the wind comes from) as a wide arrow blowing across the dial
        Arrow(FromDeg, CompassR - 12, new Color(120, 170, 255, 255), 3, Speed > 0.05);
        // actual wind at the drone (with gusts) and the drone's own estimate, length scaled by speed
        var truth = host.World.WindAtVehicle.Horizontal;
        ArrowScaled(truth, new Color(255, 255, 255, 220));
        var est = host.Fbw.WindEstimateValid ? host.Fbw.WindEstimate.Horizontal : (Vec2?)null;
        if (est is Vec2 e) ArrowScaled(e, new Color(90, 220, 120, 255));
        // drone heading
        var hd = Dir(MathUtil.Wrap2Pi(host.World.Truth.Yaw) * MathUtil.Rad2Deg, CompassR - 4);
        Raylib.DrawCircleV(hd, 4, new Color(255, 210, 60, 255));

        // ---- sliders -------------------------------------------------------------------------------------------------
        int sx = x + 170, sw = 300;
        _speedBar = new Rectangle(sx, y + 46, sw, 12);
        _gustBar = new Rectangle(sx, y + 88, sw, 12);
        Bar(_speedBar, Speed / MaxSpeed, $"mean {Speed:F1} m/s from {FromDeg:F0} deg ({Cardinal(FromDeg)})", sx, y + 30);
        Bar(_gustBar, Gust / MaxGust, $"gusts {Gust:F2} m/s (1 sigma)", sx, y + 72);

        // ---- readouts --------------------------------------------------------------------------------------------------
        int ty = y + 112;
        void Line(string s, Color c) { Raylib.DrawText(s, sx, ty, 14, c); ty += 17; }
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
        Raylib.DrawText("blue = setting, white = actual wind, green = drone's estimate", x + 6, y + Height - 18, 12, dim);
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

    private static void Bar(Rectangle r, double f, string label, int lx, int ly)
    {
        Raylib.DrawText(label, lx, ly, 14, new Color(235, 235, 235, 255));
        Raylib.DrawRectangleRec(r, new Color(45, 50, 60, 255));
        Raylib.DrawRectangle((int)r.X, (int)r.Y, (int)(r.Width * MathUtil.Clamp01(f)), (int)r.Height, new Color(90, 140, 230, 255));
        Raylib.DrawCircle((int)(r.X + r.Width * MathUtil.Clamp01(f)), (int)(r.Y + r.Height / 2), 8, new Color(220, 225, 235, 255));
    }
}
