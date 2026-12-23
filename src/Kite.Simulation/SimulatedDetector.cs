using Kite.Core;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Core.Vision;

namespace Kite.Simulation;

/// <summary>
/// Quality of the emulated object detector (a COCO-pretrained model such as RF-DETR or YOLO run on the camera feed).
/// Defaults describe a COCO detector run on full-HD frames: a person needs about 8 px of height to be found at all and
/// is found reliably from about 24 px (small-object recall drops fast below that). Measure the real model on drone
/// footage and put its numbers here.
/// </summary>
public sealed record DetectorSpec
{
    /// <summary>Height (px) of the frames the detector sees.</summary>
    public int InputHeightPx { get; init; } = 1080;
    /// <summary>Below this box height (px) nothing is detected.</summary>
    public double MinPixels { get; init; } = 8;
    /// <summary>From this box height (px) the detection probability is <see cref="PeakProbability"/>.</summary>
    public double GoodPixels { get; init; } = 24;
    public double PeakProbability { get; init; } = 0.97;
    /// <summary>Delay between the camera frame and its detections reaching the laptop's tracker (s).</summary>
    public double LatencyS { get; init; } = 0.1;
    /// <summary>Box centre jitter, image units (0.003 is about 1.6 px at 1080 lines).</summary>
    public double BoxJitter { get; init; } = 0.003;
    /// <summary>Relative jitter of the box size.</summary>
    public double SizeJitter { get; init; } = 0.04;
    /// <summary>Spurious detections per frame (clutter: a bin, a shadow, a sign taken for a person). One frame each.</summary>
    public double FalsePositivesPerFrame { get; init; } = 0.03;
    /// <summary>Noise on the re-identification embedding; it doubles for subjects near the size limit.</summary>
    public double AppearanceNoise { get; init; } = 0.12;
    /// <summary>Trees and buildings hide what is behind them.</summary>
    public bool Occlusion { get; init; } = true;
    /// <summary>Probability that a line of sight through a tree canopy is blocked in a frame (gaps in the foliage).</summary>
    public double TreeBlockProbability { get; init; } = 0.85;
}

/// <summary>
/// Emulates the vision model's detector from simulator ground truth: every subject in the frame (the one being filmed,
/// passers-by, other cars) becomes a box with a class, a confidence and an appearance embedding, as a real detector
/// would report it. It gives no identity and no world position: telling who is who and where they are is the laptop's
/// job (<c>Kite.Shots.Perception</c>). Small subjects are missed, trees and buildings hide what is behind them, and some
/// detections are clutter.
/// </summary>
public sealed class SimulatedDetector
{
    private const int EmbeddingSize = 8;
    private readonly GaussianRandom _rng;
    private readonly Queue<(DetectionFrame Frame, string?[] Truth)> _pending = new();
    private readonly Dictionary<string, float[]> _looks = new();

    public SimulatedDetector(DetectorSpec spec, int seed)
    {
        Spec = spec;
        _rng = new GaussianRandom(seed);
    }

    public DetectorSpec Spec { get; }

    /// <summary>Fault injection: the camera sees nothing useful (dust, sun glare, a dirty lens).</summary>
    public bool Blind { get; set; }

    /// <summary>Ground truth behind the last delivered frame, for metrics only: the subject id of each detection (null = clutter).</summary>
    public IReadOnlyList<string?> LastTruth { get; private set; } = [];

    /// <summary>Frame corresponding to LastTruth. Only for evaluating associations after tracking.</summary>
    public DetectionFrame? LastDeliveredFrame { get; private set; }

    /// <summary>Ids of the subjects hidden by trees or buildings in the last frame taken (metrics and the HUD only).</summary>
    public IReadOnlyCollection<string> LastOccluded => _occluded;
    private readonly HashSet<string> _occluded = new();

    /// <summary>
    /// Takes one frame with the camera at <paramref name="cameraPosition"/> / <paramref name="cameraAttitude"/> and
    /// returns the frames whose detections reach the laptop now (after <see cref="DetectorSpec.LatencyS"/>).
    /// </summary>
    public List<DetectionFrame> Detect(double time, IReadOnlyList<SimSubject> subjects, IReadOnlyList<Obstacle> obstacles,
                                       Vec3 cameraPosition, Quat cameraAttitude, CameraSpec camera)
    {
        var dets = new List<Detection>();
        var truth = new List<string?>();
        _occluded.Clear();
        if (!Blind)
        {
            foreach (var s in subjects)
            {
                if (!s.ImageBox(cameraPosition, cameraAttitude, camera, out double x, out double y, out double hw, out double hh)) continue;
                if (System.Math.Abs(x) > 0.98 || System.Math.Abs(y) > 0.98) continue;
                double px = hh * Spec.InputHeightPx;   // ImageBox returns a fraction of the full frame height.
                double quality = MathUtil.Clamp01((px - Spec.MinPixels) / System.Math.Max(1e-6, Spec.GoodPixels - Spec.MinPixels));
                if (quality <= 0) continue;
                double p = Spec.PeakProbability * quality;
                if (Spec.Occlusion)
                {
                    double seen = Visibility(s, cameraPosition, obstacles);
                    if (seen <= 0) { _occluded.Add(s.Id); continue; }
                    p *= seen;
                }
                if (_rng.NextDouble() >= p) continue;
                double conf = MathUtil.Clamp(0.35 + 0.6 * quality + _rng.NextGaussian() * 0.05, 0.05, 0.99);
                dets.Add(new Detection(ClassOf(s.Kind),
                    x + _rng.NextGaussian() * Spec.BoxJitter, y + _rng.NextGaussian() * Spec.BoxJitter,
                    System.Math.Max(1e-4, hw * (1 + _rng.NextGaussian() * Spec.SizeJitter)),
                    System.Math.Max(1e-4, hh * (1 + _rng.NextGaussian() * Spec.SizeJitter)),
                    conf, Look(s.Id, Spec.AppearanceNoise * (2 - quality))));
                truth.Add(s.Id);
            }
            if (Spec.FalsePositivesPerFrame > 0 && _rng.NextDouble() < Spec.FalsePositivesPerFrame)
            {
                double hh = _rng.NextUniform(0.006, 0.03);
                dets.Add(new Detection(ObjectClass.Person, _rng.NextUniform(-0.9, 0.9), _rng.NextUniform(-0.3, 0.9), hh * 0.3, hh,
                    _rng.NextUniform(0.3, 0.55), Noisy(Random(), 0)));
                truth.Add(null);
            }
        }
        _pending.Enqueue((new DetectionFrame(time, dets), truth.ToArray()));

        var delivered = new List<DetectionFrame>();
        while (_pending.Count > 0 && _pending.Peek().Frame.Time + Spec.LatencyS <= time + 1e-9)
        {
            var (f, t) = _pending.Dequeue();
            delivered.Add(f);
            LastDeliveredFrame = f;
            LastTruth = t;
        }
        return delivered;
    }

    public static ObjectClass ClassOf(SubjectKind kind) => kind switch
    {
        SubjectKind.Person => ObjectClass.Person,
        SubjectKind.Car => ObjectClass.Car,
        _ => ObjectClass.Other,
    };

    /// <summary>
    /// How much of the subject the camera can see past trees and buildings (0 hidden .. 1 clear), from lines of sight
    /// to its head and its middle. A line through a canopy is blocked in most frames, not all.
    /// </summary>
    public double Visibility(SimSubject s, Vec3 camera, IReadOnlyList<Obstacle> obstacles)
    {
        int clear = 0;
        Span<Vec3> pts = [s.Position + new Vec3(0, 0, -0.9 * s.Size.Z), s.Centre];
        foreach (var p in pts)
        {
            var block = Blocked(camera, p, obstacles);
            if (block == Block.None || (block == Block.Tree && _rng.NextDouble() >= Spec.TreeBlockProbability)) clear++;
        }
        return clear / (double)pts.Length;
    }

    public enum Block { None, Tree, Building }

    /// <summary>What stands between <paramref name="a"/> and <paramref name="b"/>: a building, else a tree, else nothing.</summary>
    public static Block Blocked(Vec3 a, Vec3 b, IReadOnlyList<Obstacle> obstacles)
    {
        var result = Block.None;
        var a2 = a.Horizontal;
        var d2 = b.Horizontal - a2;
        double len2 = d2.LengthSquared;
        foreach (var o in obstacles)
        {
            double bound = o.Kind == ObstacleKind.Tree ? o.Radius : 0.5 * System.Math.Sqrt(o.Size.X * o.Size.X + o.Size.Y * o.Size.Y);
            // broad phase: distance from the obstacle's centre to the segment
            double t = len2 > 1e-9 ? MathUtil.Clamp01(Vec2.Dot(o.CentreNE - a2, d2) / len2) : 0;
            if ((a2 + d2 * t - o.CentreNE).Length > bound) continue;
            if (!Span(o, a2, d2, out double t0, out double t1)) continue;
            t0 = System.Math.Max(t0, 0); t1 = System.Math.Min(t1, 1);
            if (t0 > t1) continue;
            // the segment's altitude is linear: lowest at one end of the span
            double alt0 = -(a.Z + (b.Z - a.Z) * t0), alt1 = -(a.Z + (b.Z - a.Z) * t1);
            if (System.Math.Min(alt0, alt1) >= o.Height) continue;
            if (o.Kind == ObstacleKind.Building) return Block.Building;
            result = Block.Tree;
        }
        return result;
    }

    /// <summary>The parameter interval where the line a + d t is inside the obstacle's footprint.</summary>
    private static bool Span(Obstacle o, Vec2 a, Vec2 d, out double t0, out double t1)
    {
        t0 = double.NegativeInfinity; t1 = double.PositiveInfinity;
        var rel = a - o.CentreNE;
        if (o.Kind == ObstacleKind.Tree)
        {
            double qa = d.LengthSquared, qb = 2 * Vec2.Dot(rel, d), qc = rel.LengthSquared - o.Radius * o.Radius;
            if (qa < 1e-12) return qc <= 0;
            double disc = qb * qb - 4 * qa * qc;
            if (disc < 0) return false;
            double sq = System.Math.Sqrt(disc);
            t0 = (-qb - sq) / (2 * qa); t1 = (-qb + sq) / (2 * qa);
            return true;
        }
        double c = System.Math.Cos(-o.YawRad), s = System.Math.Sin(-o.YawRad);
        var lp = new Vec2(c * rel.X - s * rel.Y, s * rel.X + c * rel.Y);
        var ld = new Vec2(c * d.X - s * d.Y, s * d.X + c * d.Y);
        return Slab(lp.X, ld.X, o.Size.X / 2, ref t0, ref t1) && Slab(lp.Y, ld.Y, o.Size.Y / 2, ref t0, ref t1);
    }

    private static bool Slab(double p, double d, double half, ref double t0, ref double t1)
    {
        if (System.Math.Abs(d) < 1e-12) return System.Math.Abs(p) <= half;
        double ta = (-half - p) / d, tb = (half - p) / d;
        if (ta > tb) (ta, tb) = (tb, ta);
        t0 = System.Math.Max(t0, ta); t1 = System.Math.Min(t1, tb);
        return t0 <= t1;
    }

    // ---- appearance: each subject has its own look; every detection sees it with some noise ----------------------

    private float[] Look(string id, double noise)
    {
        if (!_looks.TryGetValue(id, out var look))
        {
            // a stable look per subject (FNV-1a of the id): string.GetHashCode changes between runs
            uint h = 2166136261;
            foreach (char ch in id) { h ^= ch; h *= 16777619; }
            var g = new GaussianRandom((int)(h & 0x7fffffff));
            look = new float[EmbeddingSize];
            for (int i = 0; i < look.Length; i++) look[i] = (float)g.NextGaussian();
            Normalise(look);
            _looks[id] = look;
        }
        return Noisy(look, noise);
    }

    private float[] Random()
    {
        var v = new float[EmbeddingSize];
        for (int i = 0; i < v.Length; i++) v[i] = (float)_rng.NextGaussian();
        Normalise(v);
        return v;
    }

    private float[] Noisy(float[] look, double noise)
    {
        var v = new float[look.Length];
        for (int i = 0; i < v.Length; i++) v[i] = (float)(look[i] + _rng.NextGaussian() * noise);
        Normalise(v);
        return v;
    }

    private static void Normalise(float[] v)
    {
        double n = 0;
        foreach (var x in v) n += x * x;
        n = System.Math.Sqrt(n);
        if (n > 1e-9) for (int i = 0; i < v.Length; i++) v[i] = (float)(v[i] / n);
    }
}
