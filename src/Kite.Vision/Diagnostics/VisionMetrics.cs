using System.Diagnostics;
using Kite.Core.Math;
using Kite.Vision.Events;
using Box = Kite.Core.Vision.Detection;

namespace Kite.Vision.Diagnostics;

public record Label(string Id, Box Box, Vec3? Ground = null);
public record Prediction(Box Box, int? TrackId = null, double? SigmaM = null, Vec3? Position = null,
    Vec3? Velocity = null, bool Confirmed = false);
public record Distribution(double Mean, double Median, double P95, double P99)
{
    public static Distribution? Of(IEnumerable<double> values)
    {
        var a = values.Order().ToArray();
        if (a.Length == 0) return null;
        double At(double p)
        {
            double i = p * (a.Length - 1);
            return a[(int)i] + (i % 1) * (a[(int)Math.Ceiling(i)] - a[(int)i]);
        }
        return new(a.Average(), At(.5), At(.95), At(.99));
    }
}

public sealed class VisionMetrics
{
    private readonly List<double> _inference = new(), _total = new(), _recovery = new();
    private readonly List<double> _positionError = new(), _sigma = new();
    private readonly List<double> _framing = new();
    private readonly List<(double Time, string Name)> _events = new();
    private readonly Dictionary<string, int> _ids = new();
    private readonly Dictionary<string, double> _lost = new();
    private readonly Dictionary<string, (double X, double Y)> _lastResidual = new();
    private sealed class TargetScore
    {
        public int Visible, Correct, Wrong;
        public bool Acquired;
    }

    private readonly Dictionary<string, TargetScore> _targets = new();
    private int _tp, _fp, _fn, _switches, _pairs;
    private double _iou, _error, _jitter;
    private long _first, _end;

    public void Add(double time, long started, double inferenceMs, double totalMs, IReadOnlyList<Prediction> predictions,
        IReadOnlyList<Label>? truth, Observation? observation = null, string? requestedId = null)
    {
        if (observation?.Error is double error) _framing.Add(error);
        if (observation != null)
            foreach (var name in observation.Events) _events.Add((time, name));
        if (_first == 0) _first = started;
        _end = Stopwatch.GetTimestamp();
        _inference.Add(inferenceMs);
        _total.Add(totalMs);
        if (truth is null) return;
        var unmatched = truth.ToList();
        string? selectedId = null;
        foreach (var prediction in predictions.OrderByDescending(p => p.Box.Confidence))
        {
            var box = prediction.Box;
            var label = unmatched.Where(l => l.Box.Class == box.Class).MaxBy(l => Boxes.IoU(l.Box, box));
            if (label is null || Boxes.IoU(label.Box, box) < .5) { _fp++; continue; }
            unmatched.Remove(label);
            if (ReferenceEquals(observation?.Subject, prediction)) selectedId = label.Id;
            _tp++;
            _iou += Boxes.IoU(label.Box, box);
            if (prediction.Position is Vec3 p && label.Ground is Vec3 ground && prediction.SigmaM is double sigma)
            {
                _positionError.Add((p - ground).HorizontalLength);
                _sigma.Add(sigma);
            }
            string id = label.Id;
            if (prediction.TrackId is int track)
            {
                if (_ids.TryGetValue(id, out int old) && track != old) _switches++;
                _ids[id] = track;
            }
            if (_lost.Remove(id, out double since)) _recovery.Add((time - since) * 1000);
            double x = (box.X - label.Box.X) / 2, y = (box.Y - label.Box.Y) / 2;
            _error += Math.Sqrt(x * x + y * y);
            if (_lastResidual.TryGetValue(id, out var prev))
            {
                _pairs++;
                _jitter += Math.Sqrt(Math.Pow(x - prev.X, 2) + Math.Pow(y - prev.Y, 2));
            }
            _lastResidual[id] = (x, y);
        }
        // Score the chosen track against the very same one-to-one assignment as detection.
        // A missing label, duplicate box or matched bystander cannot qualify camera feedback.
        if (!string.IsNullOrWhiteSpace(requestedId))
        {
            if (!_targets.TryGetValue(requestedId, out var score))
                _targets.Add(requestedId, score = new());
            if (truth.Any(l => l.Id == requestedId)) score.Visible++;
            if (observation?.Subject != null)
            {
                if (selectedId != requestedId) score.Wrong++;
                else
                {
                    score.Correct++;
                    score.Acquired |= observation.Events.Contains("SubjectAcquired");
                }
            }
        }
        _fn += unmatched.Count;
        foreach (string id in _lastResidual.Keys.ToArray())
        {
            if (truth.Any(l => l.Id == id) && !unmatched.Any(l => l.Id == id)) continue;
            _lastResidual.Remove(id);
            _lost[id] = time;
        }
    }

    private static double? Ratio(double n, int d) => d == 0 ? null : n / d;

    public object Report(int dropped) => new
    {
        frames = _total.Count, dropped,
        targets = _targets.Select(t => new { id = t.Key, t.Value.Visible, t.Value.Correct, t.Value.Wrong, t.Value.Acquired }),
        fps = _total.Count == 0 ? 0 : _total.Count / Stopwatch.GetElapsedTime(_first, _end).TotalSeconds,
        inferenceMs = Distribution.Of(_inference), endToEndMs = Distribution.Of(_total),
        positionErrorM = Distribution.Of(_positionError), sigmaM = Distribution.Of(_sigma),
        framingError = Distribution.Of(_framing), events = _events.Select(e => new { e.Time, e.Name }),
        tp = _tp, fp = _fp, fn = _fn, precision = Ratio(_tp, _tp + _fp), recall = Ratio(_tp, _tp + _fn),
        iou = Ratio(_iou, _tp), idSwitches = _ids.Count == 0 ? (int?)null : _switches,
        reacquisitionMs = Distribution.Of(_recovery), centreError = Ratio(_error, _tp), jitter = Ratio(_jitter, _pairs)
    };
}
