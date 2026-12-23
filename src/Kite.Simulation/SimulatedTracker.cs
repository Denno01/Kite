using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.Simulation;

/// <summary>Quality of the emulated AI tracker.</summary>
public sealed record TrackerSpec
{
    public double PositionNoiseM { get; init; } = 0.3;
    /// <summary>Extra position noise proportional to range (0.005 = 0.5 % of the distance).</summary>
    public double RangeNoiseFraction { get; init; } = 0.005;
    public double VelocityNoiseMps { get; init; } = 0.3;
    /// <summary>Delay between the camera frame and the track being available on the laptop (s).</summary>
    public double LatencyS { get; init; } = 0.1;
    public double DetectionProbability { get; init; } = 0.97;
    public double MaxRangeM { get; init; } = 250;
    /// <summary>The subject must be within this fraction of the image half-size to be detected.</summary>
    public double FrameMargin { get; init; } = 0.95;
    /// <summary>After losing the subject, predictions (Visible = false) are reported for this long.</summary>
    public double PredictionHorizonS { get; init; } = 2.0;
}

/// <summary>
/// Emulates the output of the AI tracker from simulator ground truth: the subject is only detected when it is inside
/// the camera frame and within range, with noise, latency and missed detections.
/// </summary>
public sealed class SimulatedTracker
{
    private readonly GaussianRandom _rng;
    private readonly Queue<SubjectTrack> _pending = new();
    private SubjectTrack? _lastDelivered;
    private double _lastDetectionTime = double.NegativeInfinity;

    public SimulatedTracker(TrackerSpec spec, int seed)
    {
        Spec = spec;
        _rng = new GaussianRandom(seed);
    }

    public TrackerSpec Spec { get; }

    /// <summary>True when the last observation was an actual detection.</summary>
    public bool Detecting { get; private set; }

    /// <summary>Fault injection: the subject is hidden from the camera (trees, a building, dust, sun glare).</summary>
    public bool Occluded { get; set; }

    /// <summary>
    /// The operator designates the subject (clicks it on the dashboard map/video): the tracker starts from this
    /// position even before the camera sees it.
    /// </summary>
    public void Designate(double time, SimSubject subject)
    {
        _pending.Clear();
        _lastDelivered = new SubjectTrack(time, subject.Id, subject.Position, subject.Velocity, 1.0, true);
        _lastDetectionTime = time;
    }

    /// <summary>Observes the subject with the camera at <paramref name="cameraPosition"/> / <paramref name="cameraAttitude"/>.</summary>
    public SubjectTrack? Observe(double time, SimSubject subject, Vec3 cameraPosition, Quat cameraAttitude, CameraSpec camera)
    {
        double range = (subject.Centre - cameraPosition).Length;
        bool inFrame = Frames.ProjectToImage(subject.Centre, cameraPosition, cameraAttitude, camera, out double x, out double y)
                       && System.Math.Abs(x) < Spec.FrameMargin && System.Math.Abs(y) < Spec.FrameMargin;
        Detecting = !Occluded && inFrame && range < Spec.MaxRangeM && _rng.NextDouble() < Spec.DetectionProbability;
        if (Detecting)
        {
            double sigma = Spec.PositionNoiseM + Spec.RangeNoiseFraction * range;
            var noise = new Vec3(_rng.NextGaussian(sigma), _rng.NextGaussian(sigma), 0);
            var vNoise = new Vec3(_rng.NextGaussian(Spec.VelocityNoiseMps), _rng.NextGaussian(Spec.VelocityNoiseMps), 0);
            double conf = MathUtil.Clamp(1.0 - range / Spec.MaxRangeM * 0.5, 0.3, 1.0);
            // image-space box, as a vision model reports it: box centre and height as a fraction of the frame height
            double? bx = null, by = null, bh = null;
            if (subject.ImageBox(cameraPosition, cameraAttitude, camera, out double ix, out double iy, out double ih))
            {
                const double px = 0.006;
                bx = ix + _rng.NextGaussian(px);
                by = iy + _rng.NextGaussian(px);
                bh = System.Math.Max(0, ih * (1 + _rng.NextGaussian(0.03)));
            }
            _pending.Enqueue(new SubjectTrack(time, subject.Id, subject.Position + noise, subject.Velocity + vNoise, conf, true, bx, by, bh));
        }

        while (_pending.Count > 0 && _pending.Peek().Time + Spec.LatencyS <= time + 1e-9)
        {
            _lastDelivered = _pending.Dequeue();
            _lastDetectionTime = _lastDelivered.Value.Time;
        }

        if (_lastDelivered is not SubjectTrack last) return null;
        double age = time - _lastDetectionTime;
        if (age <= Spec.LatencyS + 0.15) return last;
        if (age > Spec.PredictionHorizonS) return null;
        // prediction only
        double dtPred = time - last.Time;
        return last with { Position = last.Position + last.Velocity * dtPred, Confidence = last.Confidence * 0.5, Visible = false };
    }
}

/// <summary>Radio-link quality.</summary>
public sealed record LinkSpec
{
    public double LatencyS { get; init; } = 0.03;
    public double JitterS { get; init; } = 0.01;
    public double LossProbability { get; init; } = 0.01;
}

/// <summary>Delayed, lossy, in-order message channel. <see cref="Cut"/> drops everything (link-loss fault).</summary>
public sealed class SimulatedLink<T>
{
    private readonly Random _rng;
    private readonly Queue<(double Due, T Message, CancellationToken Cancellation)> _queue = new();
    private double _lastDue;

    public SimulatedLink(LinkSpec spec, int seed)
    {
        Spec = spec;
        _rng = new Random(seed);
    }

    public LinkSpec Spec { get; }
    public bool Cut { get; set; }
    public long Sent { get; private set; }
    public long Dropped { get; private set; }
    public long Cancelled { get; private set; }

    /// <summary>Simulator-only withdrawal before delivery. Nothing can recall a delivered command.</summary>
    public void Send(T message, double now, CancellationToken cancellation = default)
    {
        Sent++;
        if (Cut || _rng.NextDouble() < Spec.LossProbability) { Dropped++; return; }
        double due = now + Spec.LatencyS + Spec.JitterS * _rng.NextDouble();
        due = System.Math.Max(due, _lastDue);
        _lastDue = due;
        _queue.Enqueue((due, message, cancellation));
    }

    /// <summary>Moves messages due at or before <paramref name="now"/> into <paramref name="sink"/>. Messages in flight when the link is cut are lost.</summary>
    public int Receive(double now, List<T> sink)
    {
        int n = 0;
        if (Cut) { Dropped += _queue.Count; _queue.Clear(); return 0; }
        while (_queue.Count > 0 && _queue.Peek().Due <= now + 1e-12)
        {
            var packet = _queue.Dequeue();
            if (packet.Cancellation.IsCancellationRequested) { Cancelled++; continue; }
            sink.Add(packet.Message);
            n++;
        }
        return n;
    }
}
