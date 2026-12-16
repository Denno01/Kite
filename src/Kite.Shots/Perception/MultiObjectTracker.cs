using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Core.Vision;

namespace Kite.Shots.Perception;

/// <summary>One object followed over time on the ground (positions in metres, NED, Down = 0).</summary>
public sealed class ObjectTrack
{
    internal Axis N, E;
    internal double FilterTime;

    public int Id { get; init; }
    public ObjectClass Class { get; init; }
    public double FirstSeen { get; init; }
    /// <summary>Time of the last frame in which the object was detected.</summary>
    public double LastSeen { get; internal set; }
    public int Hits { get; internal set; }
    /// <summary>Running mean of its appearance embeddings (null if the detector gives none).</summary>
    public float[]? Look { get; internal set; }
    /// <summary>Its box in the last frame it was detected in.</summary>
    public Detection LastDetection { get; internal set; }
    /// <summary>Ground position error of the last detection (m).</summary>
    public double LastSigmaM { get; internal set; }

    /// <summary>Seen often enough not to be clutter.</summary>
    public bool Confirmed => Hits >= MultiObjectTracker.ConfirmHits;

    /// <summary>Filtered position at its last update.</summary>
    public Vec3 Position => new(N.P, E.P, 0);
    public Vec3 Velocity => new(N.V, E.V, 0);
    /// <summary>Position predicted at <paramref name="time"/> from the last update.</summary>
    public Vec3 PositionAt(double time) => Position + Velocity * System.Math.Max(0, time - FilterTime);
    /// <summary>Standard deviation (m) of the predicted position at <paramref name="time"/>, largest axis.</summary>
    public double SigmaAt(double time, double q)
    {
        double dt = System.Math.Max(0, time - FilterTime);
        return System.Math.Sqrt(System.Math.Max(N.Predicted(dt, q), E.Predicted(dt, q)));
    }
}

/// <summary>Constant-velocity Kalman filter on one axis.</summary>
internal struct Axis
{
    public double P, V, Ppp, Ppv, Pvv;

    public Axis(double p, double sigmaP, double sigmaV) { P = p; V = 0; Ppp = sigmaP * sigmaP; Ppv = 0; Pvv = sigmaV * sigmaV; }

    public readonly double Predicted(double dt, double q) => Ppp + 2 * dt * Ppv + dt * dt * Pvv + q * dt * dt * dt / 3;

    public void Predict(double dt, double q)
    {
        if (dt <= 0) return;
        P += V * dt;
        double pp = Ppp + 2 * dt * Ppv + dt * dt * Pvv + q * dt * dt * dt / 3;
        double pv = Ppv + dt * Pvv + q * dt * dt / 2;
        double vv = Pvv + q * dt;
        Ppp = pp; Ppv = pv; Pvv = vv;
    }

    public void Update(double z, double r)
    {
        double s = Ppp + r;
        double kp = Ppp / s, kv = Ppv / s;
        double y = z - P;
        P += kp * y;
        V += kv * y;
        double pp = (1 - kp) * Ppp, pv = (1 - kp) * Ppv, vv = Pvv - kv * Ppv;
        Ppp = pp; Ppv = pv; Pvv = vv;
    }
}

/// <summary>
/// Follows every object the detector reports, on the ground: each detection is placed with the camera pose of its frame
/// (<see cref="Geolocator"/>), then matched to the track whose prediction it fits best, by position and by look
/// (re-identification). Working on the ground and not in the image means the drone's own motion needs no compensation.
/// A track is confirmed after a few detections (clutter is seen once), and remembered for a while after it is lost so
/// the same object can be recognised when it comes back.
/// </summary>
public sealed class MultiObjectTracker
{
    public const int ConfirmHits = 3;
    /// <summary>An unconfirmed track not seen for this long is clutter and is dropped.</summary>
    public const double TentativeLifeS = 0.6;
    /// <summary>A confirmed track is remembered this long after it was last seen.</summary>
    public double MemoryS { get; init; } = 30;
    /// <summary>Lowest look similarity for a detection to continue a track.</summary>
    public double MinSimilarity { get; init; } = 0.35;

    private readonly List<ObjectTrack> _tracks = new();
    private readonly CameraSpec _camera;
    private int _nextId = 1;

    public MultiObjectTracker(CameraSpec camera) => _camera = camera;

    public IReadOnlyList<ObjectTrack> Tracks => _tracks;
    /// <summary>Detections that could not be placed on the ground in the last frame (no pose, or above the horizon).</summary>
    public int Unplaced { get; private set; }

    /// <summary>Process noise (m²/s³): how hard an object of this class can change its velocity.</summary>
    public static double Agility(ObjectClass c) => c switch { ObjectClass.Car => 6.0, ObjectClass.Bicycle => 3.0, _ => 1.5 };
    /// <summary>Fastest an object of this class is assumed to move (m/s).</summary>
    public static double MaxSpeed(ObjectClass c) => c switch { ObjectClass.Car => 25, ObjectClass.Bicycle => 12, _ => 6 };

    public void Update(DetectionFrame frame, CameraPoseHistory poses)
    {
        double t = frame.Time;
        Unplaced = 0;
        var placed = new List<(Detection D, Vec3 P, double Sigma)>();
        if (poses.TryAt(t, out var pose))
        {
            foreach (var d in frame.Detections)
            {
                if (Geolocator.Locate(d.X, d.Y, d.Class, pose, _camera, out var g, out double sg)) placed.Add((d, g, sg));
                else Unplaced++;
            }
        }
        else Unplaced = frame.Detections.Count;

        // candidate pairs, cheapest first (greedy assignment is enough for a handful of objects)
        var pairs = new List<(double Cost, int T, int D, double Sim)>();
        for (int ti = 0; ti < _tracks.Count; ti++)
        {
            var tr = _tracks[ti];
            if (t - tr.LastSeen > 3.0) continue;   // long lost: only re-identification brings it back (see SubjectPerception)
            var pred = tr.PositionAt(t);
            double sp = tr.SigmaAt(t, Agility(tr.Class));
            for (int di = 0; di < placed.Count; di++)
            {
                var (d, p, sd) = placed[di];
                if (d.Class != tr.Class) continue;
                double gate = System.Math.Sqrt(sp * sp + sd * sd);
                double dist = (p - pred).HorizontalLength;
                if (dist > 4 * gate + 1.0) continue;
                double sim = Appearance.Similarity(tr.Look, d.Appearance);
                bool looks = tr.Look is not null && d.Appearance is not null;
                if (looks && sim < MinSimilarity) continue;
                pairs.Add((dist / gate + (looks ? 3 * (1 - sim) : 0), ti, di, looks ? sim : double.NaN));
            }
        }
        pairs.Sort((a, b) => a.Cost.CompareTo(b.Cost));
        var usedT = new HashSet<int>();
        var usedD = new HashSet<int>();
        foreach (var (_, ti, di, sim) in pairs)
        {
            if (usedT.Contains(ti) || usedD.Contains(di)) continue;
            usedT.Add(ti); usedD.Add(di);
            Apply(_tracks[ti], placed[di].D, placed[di].P, placed[di].Sigma, t, sim);
        }
        for (int di = 0; di < placed.Count; di++)
        {
            if (usedD.Contains(di)) continue;
            var (d, p, sd) = placed[di];
            var tr = new ObjectTrack { Id = _nextId++, Class = d.Class, FirstSeen = t };
            tr.N = new Axis(p.X, sd, MaxSpeed(d.Class) / 2);
            tr.E = new Axis(p.Y, sd, MaxSpeed(d.Class) / 2);
            tr.FilterTime = t;
            tr.LastSeen = t;
            tr.Hits = 1;
            tr.Look = d.Appearance is null ? null : (float[])d.Appearance.Clone();
            tr.LastDetection = d;
            tr.LastSigmaM = sd;
            _tracks.Add(tr);
        }
        _tracks.RemoveAll(tr => tr.Confirmed ? t - tr.LastSeen > MemoryS : t - tr.LastSeen > TentativeLifeS);
    }

    private static void Apply(ObjectTrack tr, Detection d, Vec3 p, double sigma, double t, double sim)
    {
        double q = Agility(tr.Class);
        double dt = t - tr.FilterTime;
        tr.N.Predict(dt, q);
        tr.E.Predict(dt, q);
        tr.N.Update(p.X, sigma * sigma);
        tr.E.Update(p.Y, sigma * sigma);
        tr.FilterTime = t;
        tr.LastSeen = t;
        tr.Hits++;
        tr.LastDetection = d;
        tr.LastSigmaM = sigma;
        // learn the look only from confident matches, so another object passing close does not blur it
        if (double.IsNaN(sim) || sim > 0.6) tr.Look = Appearance.Blend(tr.Look, d.Appearance, 0.1);
    }
}
