using Kite.Core;
using Kite.Core.Camera;
using Kite.Core.Math;

namespace Kite.Testbed;

/// <summary>
/// "Is the recording what the director asked for?", measured from simulator truth while the camera records a subject:
/// where the subject is in the frame against where it was wanted, its size against the requested size, whether it is
/// sharp (blur circle from focal length, aperture and focus distance), whether the exposure is right, and how much it
/// smears during the shutter time. Fed by <see cref="SimulationHost"/> at the laptop rate.
/// </summary>
public sealed class ShotCompliance
{
    /// <summary>Blur (output pixels) still counted as sharp.</summary>
    public const double SharpPx = 2.0;
    public const double ExposureToleranceEv = 0.7;
    public const double SizeTolerance = 0.25;

    private double _prevX = double.NaN, _prevY = double.NaN, _prevT;
    // camera pose history at the flight-computer rate: motion blur is the subject's image shift during the exposure
    private readonly (double T, Vec3 P, Quat Q)[] _poses = new (double, Vec3, Quat)[128];
    private int _poseHead, _poseCount;
    private readonly List<double> _blurs = new();
    private double _sumFrame2, _sumDx, _sumDy;

    public int Samples { get; private set; }
    public int SizeSamples { get; private set; }
    public int SizeOk { get; private set; }
    public int Sharp { get; private set; }
    public int ExposureOk { get; private set; }

    // last sample, for the HUD
    public double FramingError { get; private set; } = double.NaN;
    public double SizeRatio { get; private set; } = double.NaN;
    public double BlurPx { get; private set; } = double.NaN;
    public double MotionBlurPx { get; private set; } = double.NaN;
    public double ExposureErrorEv { get; private set; } = double.NaN;
    public double SubjectHeight { get; private set; } = double.NaN;

    public double FramingRms => Samples > 0 ? System.Math.Sqrt(_sumFrame2 / Samples) : double.NaN;
    /// <summary>Average signed framing error (subject position minus wanted position): a steady offset rather than jitter.</summary>
    public double FramingBiasX => Samples > 0 ? _sumDx / Samples : double.NaN;
    public double FramingBiasY => Samples > 0 ? _sumDy / Samples : double.NaN;
    public double SizeOkFraction => SizeSamples > 0 ? (double)SizeOk / SizeSamples : double.NaN;
    public double SharpFraction => Samples > 0 ? (double)Sharp / Samples : double.NaN;
    public double ExposureOkFraction => Samples > 0 ? (double)ExposureOk / Samples : double.NaN;
    public double MotionBlurMedian => _blurs.Count == 0 ? double.NaN : _blurs.OrderBy(b => b).ElementAt(_blurs.Count / 2);
    public double MotionBlurP95 => _blurs.Count == 0 ? double.NaN : _blurs.OrderBy(b => b).ElementAt((int)System.Math.Min(_blurs.Count - 1, System.Math.Floor(0.95 * _blurs.Count)));

    public void Reset()
    {
        Samples = SizeSamples = SizeOk = Sharp = ExposureOk = 0;
        _sumFrame2 = _sumDx = _sumDy = 0;
        _blurs.Clear();
        _prevX = _prevY = double.NaN;
    }

    /// <summary>Records the camera pose (called at the flight-computer rate).</summary>
    internal void RecordPose(double t, Vec3 position, Quat attitude)
    {
        _poses[_poseHead] = (t, position, attitude);
        _poseHead = (_poseHead + 1) % _poses.Length;
        _poseCount = System.Math.Min(_poseCount + 1, _poses.Length);
    }

    /// <summary>The recorded camera pose closest to time <paramref name="t"/>.</summary>
    private (double T, Vec3 P, Quat Q)? PoseAt(double t)
    {
        (double T, Vec3 P, Quat Q)? best = null;
        for (int i = 0; i < _poseCount; i++)
        {
            var p = _poses[(_poseHead - 1 - i + _poses.Length) % _poses.Length];
            if (best is null || System.Math.Abs(p.T - t) < System.Math.Abs(best.Value.T - t)) best = p;
            if (p.T < t) break;
        }
        return best;
    }

    internal void Sample(SimulationHost h)
    {
        var laptop = h.Laptop;
        var op = laptop.CameraOp;
        var status = h.World.Camera.Status;
        if (op is null || !status.Recording || laptop.TrackedSubjectId is not string id || h.Fbw.Mode != Core.Messages.FlightMode.Shot)
        {
            _prevX = double.NaN;
            return;
        }
        // only while the subject is what the camera is filming (a route leg may be filming a place instead)
        if (laptop.Shot is { } shot && shot.CurrentSegment?.Preset == Kite.Shots.ShotPreset.Route && shot.ActiveTarget?.SubjectId != id)
        {
            _prevX = double.NaN;
            return;
        }
        var subject = h.World.Subjects.FirstOrDefault(s => s.Id == id);
        if (subject is null) return;
        var spec = h.World.Camera.Current;
        var camPos = h.World.CameraPosition;
        var camAtt = h.World.CameraAttitude;
        // the subject as the picture shows it: its bounding box (what the director frames and what the detector reports)
        if (!subject.ImageBox(camPos, camAtt, spec, out double x, out double y, out double boxH) || System.Math.Abs(x) > 1 || System.Math.Abs(y) > 1)
        {
            _prevX = double.NaN;
            return;
        }
        SubjectHeight = boxH;

        Samples++;
        FramingError = System.Math.Sqrt((x - op.DesiredX) * (x - op.DesiredX) + (y - op.DesiredY) * (y - op.DesiredY));
        _sumFrame2 += FramingError * FramingError;
        _sumDx += x - op.DesiredX;
        _sumDy += y - op.DesiredY;
        if (op.DesiredHeight is double want && want > 0)
        {
            SizeRatio = SubjectHeight / want;
            SizeSamples++;
            if (System.Math.Abs(SizeRatio - 1) <= SizeTolerance) SizeOk++;
        }
        else SizeRatio = double.NaN;

        int width = Optics.WidthPx(status.Resolution);
        double dist = (subject.Centre - camPos).Length;
        BlurPx = Optics.BlurPx(h.World.Camera.Spec, status.ZoomRatio, status.Aperture, status.FocusDistanceM, dist, width);
        if (BlurPx <= SharpPx) Sharp++;
        ExposureErrorEv = status.ExposureErrorEv;
        if (System.Math.Abs(ExposureErrorEv) <= ExposureToleranceEv) ExposureOk++;

        // smear: how far the subject's centre moves across the image during one exposure (camera and subject both moving)
        double t = h.Time;
        if (PoseAt(t - status.ShutterS) is { } old && t - old.T > 1e-4
            && Frames.ProjectToImage(subject.Centre, camPos, camAtt, spec, out double x1, out double y1)
            && Frames.ProjectToImage(subject.Centre - subject.Velocity * (t - old.T), old.P, old.Q, spec, out double x0, out double y0))
        {
            double scale = status.ShutterS / (t - old.T);            // the history is sampled: rescale to the exact shutter time
            MotionBlurPx = System.Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0)) / 2 * width * scale;
            _blurs.Add(MotionBlurPx);
        }
        _prevX = x; _prevY = y; _prevT = t;
    }
}
