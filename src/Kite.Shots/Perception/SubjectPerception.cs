using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.Core.Vision;

namespace Kite.Shots.Perception;

/// <summary>
/// The operator points out a subject: where they see it, roughly how it moves, and how sure they are. In the field
/// this is a click on the dashboard's map or video; it is never the subject's true position.
/// </summary>
public sealed record SubjectDesignation(string SubjectId, ObjectClass Class, Vec3 Position, Vec3 Velocity, double UncertaintyM, double Time);

/// <summary>
/// The vision model's eyes on the laptop: detections in, the designated subject's track and the bystanders out. It
/// knows only what a real system knows: the detector's boxes, the drone's telemetry, the camera's specification and the
/// operator's designation. It:
/// <list type="bullet">
/// <item>follows every object on the ground (<see cref="MultiObjectTracker"/>);</item>
/// <item>picks the designated subject among them: the confirmed track of the right class nearest the operator's point,
///   waiting while two are equally likely;</item>
/// <item>learns the subject's look, and when its track is lost recognises it by that look in a new track (trees, a
///   building, the subject leaving the frame);</item>
/// <item>reports every other person it sees as a bystander, so the drone keeps its distance from them.</item>
/// </list>
/// Its output has the same meaning as before: a <see cref="SubjectTrack"/> with Visible = true for a detection, a
/// short prediction after the subject is lost, then nothing.
/// </summary>
public sealed class SubjectPerception
{
    /// <summary>After the last detection, predictions are reported for this long.</summary>
    public double PredictionHorizonS { get; init; } = 2.0;
    /// <summary>A track whose last detection is older than this is not "visible" now.</summary>
    public double FreshS { get; init; } = 0.3;
    /// <summary>The locked track is called lost after this long without a detection.</summary>
    public double LostAfterS { get; init; } = 1.0;
    /// <summary>Look similarity needed to recognise a lost subject in a new track.</summary>
    public double ReidSimilarity { get; init; } = 0.8;
    /// <summary>How long to wait when two objects fit the designation equally before taking the nearer.</summary>
    public double AmbiguityWaitS { get; init; } = 3.0;
    /// <summary>
    /// People seen this recently are reported as bystanders. Long: a person does not vanish when the camera turns away
    /// (it is filming the subject), and the drone must not fly into them as soon as they leave the frame.
    /// </summary>
    public double BystanderMemoryS { get; init; } = 20;

    private readonly MultiObjectTracker _mot;
    private readonly CameraPoseHistory _poses;
    private SubjectDesignation? _designation;
    private bool _designationPending;
    private double _ambiguousSince = double.NaN;
    private int _locked = -1;
    private double _lastFrame = double.NegativeInfinity;
    /// <summary>What each subject looks like, learned while it was tracked (re-identification memory).</summary>
    private readonly Dictionary<string, float[]> _looks = new();
    /// <summary>Tracks that were ever a designated subject: never bystanders.</summary>
    private readonly HashSet<int> _subjectTracks = new();

    public SubjectPerception(CameraSpec camera, Vec3 mountOffsetBody = default)
    {
        _mot = new MultiObjectTracker(camera);
        _poses = new CameraPoseHistory { MountOffsetBody = mountOffsetBody };
    }

    public MultiObjectTracker Objects => _mot;
    public SubjectDesignation? Designation => _designation;
    /// <summary>The track the subject is locked to (null while looking for it).</summary>
    public ObjectTrack? Subject => _locked < 0 ? null : _mot.Tracks.FirstOrDefault(t => t.Id == _locked);
    /// <summary>The subject was detected in the last processed frame.</summary>
    public bool Detecting { get; private set; }
    /// <summary>What the perception is doing, for the HUD.</summary>
    public string Status { get; private set; } = "no subject designated";

    public void AddTelemetry(Telemetry t) => _poses.Add(t);

    /// <summary>The operator designates a subject (or the same one again, e.g. after it was lost).</summary>
    public void Designate(SubjectDesignation d)
    {
        bool same = _designation?.SubjectId == d.SubjectId;
        _designation = d;
        _ambiguousSince = double.NaN;
        // still locked on it and it is where the operator says: keep the lock (and the executor's estimate)
        if (same && Subject is { } s && d.Time - s.LastSeen < LostAfterS
            && (s.PositionAt(d.Time) - d.Position).HorizontalLength < 3 * d.UncertaintyM + 5)
        {
            _designationPending = false;
            return;
        }
        _locked = -1;
        _designationPending = true;
        Status = $"looking for {d.SubjectId}";
    }

    /// <summary>Forgets the subject (the shot ended).</summary>
    public void Clear()
    {
        _designation = null;
        _designationPending = false;
        _locked = -1;
        Detecting = false;
        Status = "no subject designated";
    }

    /// <summary>Processes the detections of one frame.</summary>
    public void Update(DetectionFrame frame)
    {
        _mot.Update(frame, _poses);
        _lastFrame = frame.Time;
        Detecting = false;
        if (_designation is not { } d) return;
        double t = frame.Time;

        var subject = Subject;
        if (subject is not null && t - subject.LastSeen <= LostAfterS)
        {
            Detecting = subject.LastSeen == t;
            if (Detecting && subject.Look is { } look)
                _looks[d.SubjectId] = _looks.TryGetValue(d.SubjectId, out var known) ? Appearance.Blend(known, look, 0.05)! : (float[])look.Clone();
            Status = Detecting ? $"{d.SubjectId}: track {subject.Id}" : $"{d.SubjectId}: track {subject.Id} (not in this frame)";
            return;
        }

        // not locked, or lost: look for it among the confirmed tracks
        _looks.TryGetValue(d.SubjectId, out var known2);
        Vec3 expect;
        double radius;
        if (subject is not null)
        {
            double since = t - subject.LastSeen;
            expect = subject.PositionAt(subject.LastSeen + System.Math.Min(since, 3));
            radius = 3 * subject.LastSigmaM + 5 + 0.5 * MultiObjectTracker.MaxSpeed(d.Class) * since;
        }
        else
        {
            double since = System.Math.Max(0, t - d.Time);
            expect = d.Position + d.Velocity * System.Math.Min(since, 10);
            radius = 3 * d.UncertaintyM + 5 + 0.3 * MultiObjectTracker.MaxSpeed(d.Class) * since;
        }
        var candidates = new List<(ObjectTrack T, double Score, double Sim)>();
        foreach (var tr in _mot.Tracks)
        {
            // seen just now (a candidate missed in this one frame still counts, or one miss would make the choice for us)
            if (!tr.Confirmed || tr.Class != d.Class || t - tr.LastSeen > FreshS || tr.Id == _locked) continue;
            if (_subjectTracks.Contains(tr.Id) && !LooksLike(tr, known2)) continue;   // another subject's track
            double dist = (tr.Position - expect).HorizontalLength;
            double sim = known2 is null ? double.NaN : Appearance.Similarity(known2, tr.Look);
            bool recognised = !double.IsNaN(sim) && sim >= ReidSimilarity;
            if (dist > radius && !(recognised && dist < 3 * radius)) continue;
            if (!double.IsNaN(sim) && sim < 0.5) continue;   // it does not look like the subject
            candidates.Add((tr, dist / radius + (double.IsNaN(sim) ? 0 : 2 * (1 - sim)), sim));
        }
        if (candidates.Count == 0)
        {
            Status = subject is not null ? $"{d.SubjectId}: lost, looking" : $"looking for {d.SubjectId}";
            return;
        }
        candidates.Sort((a, b) => a.Score.CompareTo(b.Score));
        var best = candidates[0];
        bool clear = candidates.Count == 1 || candidates[1].Score - best.Score > 0.35 || !double.IsNaN(best.Sim) && best.Sim >= ReidSimilarity;
        if (!clear)
        {
            if (double.IsNaN(_ambiguousSince)) _ambiguousSince = t;
            if (t - _ambiguousSince < AmbiguityWaitS)
            {
                Status = $"{d.SubjectId}: {candidates.Count} candidates, waiting (designate on the video)";
                return;
            }
        }
        _ambiguousSince = double.NaN;
        _locked = best.T.Id;
        _subjectTracks.Add(best.T.Id);
        Detecting = best.T.LastSeen == t;
        Status = $"{d.SubjectId}: track {best.T.Id}" + (subject is not null ? " (found again)" : "");
    }

    private bool LooksLike(ObjectTrack tr, float[]? look) => look is not null && Appearance.Similarity(look, tr.Look) >= ReidSimilarity;

    /// <summary>The subject's track for the executor and the camera operator at <paramref name="time"/>.</summary>
    public SubjectTrack? Output(double time)
    {
        if (_designation is not { } d) return null;
        if (_designationPending)
        {
            // the operator's point is the first estimate: where to look until the camera finds it
            _designationPending = false;
            return new SubjectTrack(d.Time, d.SubjectId, d.Position, d.Velocity, 0.2, true);
        }
        var s = Subject;
        if (s is null)
        {
            double since = time - d.Time;
            if (since > PredictionHorizonS) return null;
            return new SubjectTrack(time, d.SubjectId, d.Position + d.Velocity * since, d.Velocity, 0.1, false);
        }
        var det = s.LastDetection;
        double age = time - s.LastSeen;
        if (age <= FreshS)
            return new SubjectTrack(s.LastSeen, d.SubjectId, s.Position, s.Velocity, det.Confidence, true, det.X, det.Y, det.HalfHeight);
        if (age > PredictionHorizonS) return null;
        return new SubjectTrack(time, d.SubjectId, s.PositionAt(time), s.Velocity, det.Confidence * 0.5, false);
    }

    /// <summary>
    /// People the camera has seen who are not a designated subject: the drone keeps its distance from them (uninvolved
    /// persons). Each is placed where it should be now, then moved towards <paramref name="drone"/> by twice its position
    /// error: the closest it plausibly is, so the distance the drone keeps is a distance from the person, not from an
    /// estimate. Null when there are none.
    /// </summary>
    public Vec3[]? Bystanders(double time, Vec3? drone = null)
    {
        List<Vec3>? list = null;
        foreach (var tr in _mot.Tracks)
        {
            if (!tr.Confirmed || tr.Class != ObjectClass.Person || tr.Id == _locked || _subjectTracks.Contains(tr.Id)) continue;
            if (time - tr.LastSeen > BystanderMemoryS) continue;
            if (_looks.Values.Any(l => Appearance.Similarity(l, tr.Look) >= ReidSimilarity)) continue;   // a subject seen before
            var p = tr.PositionAt(System.Math.Min(time, tr.LastSeen + 2));
            if (drone is Vec3 d)
            {
                var to = new Vec3(d.X - p.X, d.Y - p.Y, 0);
                double dist = to.HorizontalLength, shift = System.Math.Min(2 * tr.SigmaAt(System.Math.Min(time, tr.LastSeen + 2), 0), 0.5 * dist);
                if (dist > 1e-6) p += to * (shift / dist);
            }
            (list ??= new()).Add(p);
        }
        return list?.ToArray();
    }
}
