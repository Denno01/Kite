using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Shots.Perception;
using Kite.Simulation;

namespace Kite.Testbed;

/// <summary>How the laptop learns where the subject is.</summary>
public enum PerceptionMode
{
    /// <summary>
    /// The vision model: an emulated detector sees every subject in the frame (no identities, no world positions) and
    /// the laptop's <see cref="SubjectPerception"/> works out which one is the subject and where it is.
    /// </summary>
    Vision,
    /// <summary>The old shortcut, kept for comparison: the tracker is told the subject's true position plus noise.</summary>
    Oracle,
}

/// <summary>The laptop's tracker, as the laptop station uses it.</summary>
public interface ISubjectTracker
{
    /// <summary>The subject was detected in the last frame.</summary>
    bool Detecting { get; }
    /// <summary>One line for the HUD.</summary>
    string Describe { get; }
    /// <summary>Range (m) within which a lost subject can be found by sweeping the camera.</summary>
    double SearchRangeM { get; }
    /// <summary>
    /// The operator designates <paramref name="subject"/>. This is the one place where the simulator's truth enters: it
    /// stands for what the operator sees in the field, with the operator's error (vision mode).
    /// </summary>
    void Designate(double time, SimSubject subject);
    /// <summary>The shot ended: forget the subject.</summary>
    void Clear();
    void OnTelemetry(Telemetry telemetry);
    /// <summary>One laptop step: what the tracker reports about the subject now.</summary>
    SubjectTrack? Tick(double time);
    /// <summary>Uninvolved people the camera has seen, conservatively placed towards <paramref name="drone"/> (null = none, or not known).</summary>
    Vec3[]? Bystanders(double time, Vec3? drone);
}

/// <summary>The old tracker: the subject's true position with noise, latency and missed detections.</summary>
public sealed class OracleTracker : ISubjectTracker
{
    private readonly SimulationHost _host;
    private SimSubject? _subject;

    public OracleTracker(SimulationHost host, SimulatedTracker tracker) { _host = host; Tracker = tracker; }

    public SimulatedTracker Tracker { get; }
    public bool Detecting => Tracker.Detecting;
    public string Describe => _subject is null ? "oracle: no subject" : $"oracle: {_subject.Id} {(Tracker.Detecting ? "DETECTED" : Tracker.Occluded ? "HIDDEN (occlusion fault)" : "not detected")}";
    public double SearchRangeM => 0.8 * Tracker.Spec.MaxRangeM;

    public void Designate(double time, SimSubject subject) { _subject = subject; Tracker.Designate(time, subject); }
    public void Clear() => _subject = null;
    public void OnTelemetry(Telemetry telemetry) { }

    public SubjectTrack? Tick(double time)
    {
        Tracker.Occluded = _host.World.Faults.TrackerOcclusion;
        if (_subject is null) return null;
        var w = _host.World;
        return Tracker.Observe(time, _subject, w.CameraPosition, w.CameraAttitude, w.Camera.Current);
    }

    public Vec3[]? Bystanders(double time, Vec3? drone) => null;
}

/// <summary>
/// The vision pipeline: <see cref="SimulatedDetector"/> (the simulator side: what the camera and detector produce)
/// feeding <see cref="SubjectPerception"/> (the laptop side: never sees the truth).
/// </summary>
public sealed class VisionTracker : ISubjectTracker
{
    private readonly SimulationHost _host;
    private readonly Random _operator;

    public VisionTracker(SimulationHost host, SimulatedDetector detector, SubjectPerception perception, int seed)
    {
        _host = host;
        Detector = detector;
        Perception = perception;
        _operator = new Random(seed);
    }

    public SimulatedDetector Detector { get; }
    public SubjectPerception Perception { get; }
    /// <summary>The operator's error when pointing out a subject (m, one standard deviation per axis).</summary>
    public double OperatorErrorM { get; init; } = 4.0;

    public bool Detecting => Perception.Detecting;
    public string Describe => Perception.Status + (Detector.Blind ? " · CAMERA BLIND (fault)" : "");

    /// <summary>
    /// 80 % of the farthest a person can be detected at all with the lens wide (the detector's minimum box height), as
    /// the oracle used 80 % of its range: beyond this a sweep would not find anyone.
    /// </summary>
    public double SearchRangeM
    {
        get
        {
            var cam = _host.FlightControlConfig.Camera;
            double tanV = System.Math.Tan(0.5 * cam.HorizontalFovDeg * MathUtil.Deg2Rad) / cam.AspectRatio;
            double farthest = Geolocator.TypicalHeightM(Core.Vision.ObjectClass.Person) * Detector.Spec.InputHeightPx / (Detector.Spec.MinPixels * 2 * tanV);
            return 0.8 * farthest;
        }
    }

    public void Designate(double time, SimSubject subject)
    {
        // the operator points at the subject on the map or the video: roughly where it is and which way it goes
        double G() { double u = 1 - _operator.NextDouble(), v = _operator.NextDouble(); return System.Math.Sqrt(-2 * System.Math.Log(u)) * System.Math.Cos(2 * System.Math.PI * v); }
        var pos = subject.Position + new Vec3(G() * OperatorErrorM, G() * OperatorErrorM, 0);
        double speed = subject.Velocity.HorizontalLength * System.Math.Max(0, 1 + 0.2 * G());
        double heading = System.Math.Atan2(subject.Velocity.Y, subject.Velocity.X) + G() * 15 * MathUtil.Deg2Rad;
        var vel = speed > 0.3 ? new Vec3(System.Math.Cos(heading) * speed, System.Math.Sin(heading) * speed, 0) : Vec3.Zero;
        Perception.Designate(new SubjectDesignation(subject.Id, SimulatedDetector.ClassOf(subject.Kind), pos, vel, 2 * OperatorErrorM, time));
    }

    public void Clear() => Perception.Clear();
    public void OnTelemetry(Telemetry telemetry) => Perception.AddTelemetry(telemetry);

    public SubjectTrack? Tick(double time)
    {
        var w = _host.World;
        Detector.Blind = w.Faults.TrackerOcclusion;
        foreach (var frame in Detector.Detect(time, w.Subjects, _host.Scene.Obstacles, w.CameraPosition, w.CameraAttitude, w.Camera.Current))
            Perception.Update(frame);
        return Perception.Output(time);
    }

    public Vec3[]? Bystanders(double time, Vec3? drone) => Perception.Bystanders(time, drone);
}
