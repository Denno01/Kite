using System.Numerics;
using Kite.Core.Math;
using Kite.Core.Vision;
using Kite.Simulation;
using Kite.Testbed;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// What the operator's map knows about subjects: the routes the production gave for the participants, and what the
/// camera has seen (the vision model's tracks). Not where everyone really is: that is the simulator's truth, shown only
/// with the "Sim truth" layer.
/// </summary>
internal static class OperatorView
{
    public static readonly Color CarColor = new(220, 44, 40, 255), PersonColor = new(60, 170, 250, 255), BystanderColor = new(255, 160, 40, 255);

    /// <summary>The participants: subjects with a production brief (passers-by are not known in advance).</summary>
    public static IEnumerable<SimSubject> Participants(SimulationHost host) => host.Scene.Subjects.Where(s => s.Brief is not null);

    /// <summary>
    /// Where the map puts a participant: the tracker's estimate while it is tracked, else the point of its route nearest
    /// the drone (it will be somewhere on that route).
    /// </summary>
    public static Vec2? Where(SimulationHost host, string id)
    {
        if (host.Laptop.LastTrack is { } t && t.SubjectId == id && host.Laptop.TrackedSubjectId == id && host.Time - t.Time < 5)
            return t.Position.Horizontal;
        var s = host.Scene.Subjects.FirstOrDefault(x => x.Id == id);
        if (s?.Brief is not { } b || b.Route.Length == 0) return null;
        var near = (host.Laptop.LastTelemetry?.Position ?? Kite.Core.Math.Vec3.Zero).Horizontal;
        return Nearest(b, near);
    }

    public static Vec2 Nearest(SubjectBrief b, Vec2 p)
    {
        Vec2 best = b.Route[0];
        int n = b.Closed ? b.Route.Length : b.Route.Length - 1;
        for (int i = 0; i < n; i++)
        {
            var a = b.Route[i];
            var d = b.Route[(i + 1) % b.Route.Length] - a;
            double u = d.LengthSquared > 1e-9 ? System.Math.Clamp(Vec2.Dot(p - a, d) / d.LengthSquared, 0, 1) : 0;
            var q = a + d * u;
            if ((q - p).Length < (best - p).Length) best = q;
        }
        return best;
    }

    /// <summary>The participant whose marker or route is under the mouse.</summary>
    public static SimSubject? Hit(MapView v, SimulationHost host, Vector2 m)
    {
        foreach (var s in Participants(host))
            if (Where(host, s.Id) is Vec2 w && Vector2.Distance(v.S(w), m) < 12) return s;
        foreach (var s in Participants(host))
        {
            var r = s.Brief!.Route;
            int n = s.Brief.Closed ? r.Length : r.Length - 1;
            for (int i = 0; i < n; i++)
                if (DistanceToSegment(m, v.S(r[i]), v.S(r[(i + 1) % r.Length])) < 6) return s;
        }
        return null;
    }

    private static float DistanceToSegment(Vector2 p, Vector2 a, Vector2 b)
    {
        var d = b - a;
        float l2 = d.LengthSquared();
        float u = l2 > 1e-6f ? Math.Clamp(Vector2.Dot(p - a, d) / l2, 0, 1) : 0;
        return Vector2.Distance(p, a + d * u);
    }

    /// <summary>The participants' routes, faint and dashed, each named once.</summary>
    public static void Routes(MapView v, IEnumerable<SimSubject> participants, bool labels)
    {
        foreach (var s in participants)
        {
            var r = s.Brief!.Route;
            var c = s.Kind == SubjectKind.Car ? CarColor : PersonColor;
            int n = s.Brief.Closed ? r.Length : r.Length - 1;
            for (int i = 0; i < n; i++) MapRenderer.Dashed(v.S(r[i]), v.S(r[(i + 1) % r.Length]), 2, Ui.A(c, 0.45f), 6);
            if (labels && r.Length > 0) Ui.Text($"{s.DisplayName}'s route", v.S(r[0]).X + 6, v.S(r[0]).Y + 4, 11, Ui.A(c, 0.9f));
        }
    }

    /// <summary>
    /// What the camera has seen: the vision model's tracks (the subject ringed, people who are not the subject with the
    /// 30 m they are given), the designation it is still looking for, or the oracle tracker's estimate.
    /// </summary>
    public static void Tracks(MapView v, SimulationHost host, bool labels)
    {
        double now = host.Time;
        if (host.Laptop.Tracker is VisionTracker vt)
        {
            var perc = vt.Perception;
            var subject = perc.Subject;
            foreach (var tr in perc.Objects.Tracks)
            {
                double age = now - tr.LastSeen;
                if (!tr.Confirmed || age > 5) continue;
                var p = v.S(tr.PositionAt(System.Math.Min(now, tr.LastSeen + 2)));
                float fade = age < 1 ? 1f : 0.45f;
                bool isSubject = subject?.Id == tr.Id;
                var c = tr.Class == ObjectClass.Car ? CarColor : isSubject ? PersonColor : BystanderColor;
                float err = v.L(2 * tr.LastSigmaM);
                if (err > 7) Raylib.DrawCircleLinesV(p, err, Ui.A(c, 0.35f * fade));
                if (tr.Class == ObjectClass.Person && !isSubject)
                {
                    float r = v.L(30);
                    if (r > 12) { Raylib.DrawCircleV(p, r, Ui.A(c, 0.07f * fade)); Raylib.DrawCircleLinesV(p, r, Ui.A(c, 0.35f * fade)); }
                }
                Raylib.DrawCircleV(p, 5, Ui.A(c, fade));
                Raylib.DrawCircleLinesV(p, 5, Ui.A(Color.White, fade));
                if (isSubject)
                {
                    Raylib.DrawCircleLinesV(p, 13, Ui.Warn);
                    if (perc.Designation is { } d) Label(d.SubjectId, p + new Vector2(0, 16));
                }
                else if (labels && v.Zoom > 0.6) Label(tr.Class == ObjectClass.Person ? $"person {tr.Id}" : $"{tr.Class.ToString().ToLowerInvariant()} {tr.Id}", p + new Vector2(0, 16));
            }
            if (subject is null && perc.Designation is { } des)
            {
                // still looking: the operator's point, where it should be by now
                var at = des.Position + des.Velocity * System.Math.Min(10, now - des.Time);
                var p = v.S(at);
                MapRenderer.DashedCircle(p, System.Math.Max(10, v.L(des.UncertaintyM)), Ui.Warn);
                Label($"looking for {des.SubjectId}", p + new Vector2(0, 16));
            }
            return;
        }
        if (host.Laptop.LastTrack is { } t && host.Laptop.TrackedSubjectId is string id && now - t.Time < 5)
        {
            var p = v.S(t.Position);
            Raylib.DrawCircleV(p, 5, PersonColor);
            Raylib.DrawCircleLinesV(p, 13, Ui.Warn);
            Label(id, p + new Vector2(0, 16));
        }
    }

    /// <summary>The simulator's truth: where every subject really is (a debugging layer, not something the operator has).</summary>
    public static void Truth(MapView v, SimulationHost host)
    {
        foreach (var s in host.World.Subjects)
        {
            var p = v.S(s.Position);
            var c = s.Kind == SubjectKind.Car ? CarColor : s.Involved ? PersonColor : BystanderColor;
            Raylib.DrawCircleLinesV(p, 4, Ui.A(c, 0.9f));
            Raylib.DrawLineEx(p + new Vector2(-3, -3), p + new Vector2(3, 3), 1.5f, Ui.A(c, 0.9f));
            Raylib.DrawLineEx(p + new Vector2(-3, 3), p + new Vector2(3, -3), 1.5f, Ui.A(c, 0.9f));
            if (v.Zoom > 0.6) Label($"{s.DisplayName} (sim)", p + new Vector2(0, -14));
        }
    }

    private static void Label(string s, Vector2 at)
    {
        int w = Ui.Measure(s, 11);
        Ui.Text(s, at.X - w / 2f + 1, at.Y + 1, 11, new Color(0, 0, 0, 200));
        Ui.Text(s, at.X - w / 2f, at.Y, 11, new Color(225, 225, 230, 220));
    }
}
