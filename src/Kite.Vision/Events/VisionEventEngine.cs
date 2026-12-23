using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vision;
using Kite.Shots;
using Kite.Vision.Diagnostics;

namespace Kite.Vision.Events;

public record FramingRequest(string? SubjectId, ObjectClass? Class, double X, double Y, TriggerPoint? Zone,
    SubjectTrack? Anchor = null);
public record EventThresholds(double PersistS = .2, double LostS = .5, double MinConfidence = .55,
    double MaxSigmaM = 3, double FramingTolerance = .05, double StopMps = .35, double TurnDegrees = 18);

public record Observation(string Status, Prediction? Subject, double? Error, string[] Events);

/// <summary>Observes the current shot. All timing is in capture time. An ambiguous selection
/// is withheld, including during short gaps where another subject could take over.</summary>
public sealed class VisionEventEngine(EventThresholds limits)
{
    private readonly Dictionary<string, double> _since = new();
    private readonly Queue<(double Time, double Heading)> _headings = new();
    private int? _id;
    private float[]? _look;
    private double _seen;
    private bool _acquired, _lost;
    private TriggerPoint? _zone;

    public Observation Update(double time, FramingRequest plan, Prediction[] predictions)
    {
        List<string> events = new();
        void Rising(string name, bool condition)
        {
            if (!condition) { _since.Remove(name); return; }
            if (_since.TryAdd(name, time)) return;
            if (time - _since[name] < limits.PersistS) return;
            events.Add(name);
            _since[name] = double.PositiveInfinity;
        }
        double Error(Prediction p) => Math.Sqrt(Math.Pow(p.Box.X - plan.X, 2) + Math.Pow(p.Box.Y - plan.Y, 2)) / 2;
        // A framing goal describes composition, not identity. Associate against the laptop's
        // latest measured track, extrapolated to capture time. Never use evaluation labels here.
        if (string.IsNullOrWhiteSpace(plan.SubjectId) || plan.Class == null)
            return new("no designated subject", null, null, []);
        Prediction? match = null;
        bool unclear = true;
        if (plan.Anchor is { Visible: true, ImageX: not null, ImageY: not null } anchor &&
            anchor.SubjectId == plan.SubjectId && time - anchor.Time is >= 0 and <= .3)
        {
            var expected = anchor.Position + anchor.Velocity * (time - anchor.Time);
            var candidates = predictions.Where(p => p.Confirmed && p.TrackId.HasValue &&
                p.Box.Class == plan.Class && p.Position is Vec3 position &&
                (position - expected).HorizontalLength <= 2 * limits.MaxSigmaM).ToArray();
            // Even a stable ID can drift at a crossing. Fall back while two tracks fit.
            unclear = candidates.Length > 1;
            if (candidates.Length == 1)
            {
                var candidate = candidates[0];
                bool same = _id == null || candidate.TrackId == _id;
                bool recovered = _lost && _look != null &&
                    Appearance.Similarity(_look, candidate.Box.Appearance) >= .8;
                if ((same || recovered) && candidate.Box.Confidence >= limits.MinConfidence &&
                    candidate.SigmaM >= 0 && candidate.SigmaM <= limits.MaxSigmaM)
                    match = candidate;
                else unclear = true;
            }
        }
        Rising("IdentityUncertain", unclear);
        if (match != null)
        {
            if (_id != match.TrackId) _headings.Clear();
            _id = match.TrackId;
            _look = match.Box.Appearance;
            _seen = time;
            if (!_acquired || _lost)
            {
                events.Add(_acquired ? "SubjectReacquired" : "SubjectAcquired");
                _acquired = true;
                _lost = false;
            }
        }
        else if (_acquired && !_lost && time - _seen >= limits.LostS)
        {
            _lost = true;
            _headings.Clear();
            events.Add("SubjectLost");
        }

        double? error = match == null ? null : Error(match);
        Rising("FramingAchieved", error <= limits.FramingTolerance);
        Rising("SubjectStopped", match?.Velocity?.HorizontalLength <= limits.StopMps);
        if (_zone != plan.Zone) _since.Remove("SubjectReachedZone");
        _zone = plan.Zone;
        Rising("SubjectReachedZone", _zone != null && match?.Position is Vec3 p &&
            (p.Horizontal - new Vec2(_zone.North, _zone.East)).Length + match.SigmaM <= _zone.RadiusM);
        bool turning = false;
        if (match?.Velocity is Vec3 v && v.HorizontalLength > 1)
        {
            double heading = Math.Atan2(v.Y, v.X);
            _headings.Enqueue((time, heading));
            while (time - _headings.Peek().Time > .6) _headings.Dequeue();
            turning = Math.Abs(MathUtil.WrapPi(heading - _headings.Peek().Heading)) * MathUtil.Rad2Deg >= limits.TurnDegrees;
        }
        else _headings.Clear();
        Rising("SubjectTurning", turning);
        string state = unclear ? "uncertain" : match != null ? $"track #{_id}  sigma {match.SigmaM:F1} m"
            : _lost ? "lost" : _acquired ? "occluded" : "searching";
        return new(state, match, error, events.ToArray());
    }
}
