using Kite.Core;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.Shots;

/// <summary>
/// Laptop-side reference shot executor ("mock AI"): turns a <see cref="ShotPlan"/> and the tracker's
/// <see cref="SubjectTrack"/> into a stream of <see cref="MotionObjective"/> (call at 10-20 Hz). It never commands
/// motors and never assumes the fly-by-wire will accept what it asks; the drone's verdicts say what was flown.
/// </summary>
public sealed class ShotExecutor
{
    private const double SubjectLostAfterS = 2.0;

    private readonly ShotPlan _plan;
    private readonly OperationalLimits _limits;
    private readonly CameraSpec _camera;
    private double _segStart;
    private bool _segInitialised;
    private double _orbitAngle0, _bearing0;
    private Vec3 _segStartDrone;
    private Vec3? _subject, _subjectVel;
    private double _pausedAt = double.NaN;
    private double _subjectHeading;
    private double _lastSeen = double.NegativeInfinity;
    private Vec3? _lostHold;
    private Vec3? _lastOutput;
    private Vec3 _transitionFrom;
    private bool _started;
    private double _moveStart = double.NaN;

    public ShotExecutor(ShotPlan plan, OperationalLimits limits, CameraSpec camera)
    {
        _plan = plan;
        _limits = limits;
        _camera = camera;
    }

    public ShotPlan Plan => _plan;
    public int SegmentIndex { get; private set; }
    public ShotSegment? CurrentSegment => SegmentIndex < _plan.Segments.Length ? _plan.Segments[SegmentIndex] : null;
    public bool IsFinished { get; private set; }
    public string Status { get; private set; } = "not started";
    /// <summary>Last subject estimate used (after prediction).</summary>
    public Vec3? SubjectEstimate => _subject;
    /// <summary>Seconds since the tracker last actually detected the subject (infinite if never).</summary>
    public double SinceSeen(double time) => time - _lastSeen;
    /// <summary>True while the subject is not detected and the executor is flying towards its predicted position.</summary>
    public bool Searching { get; private set; }
    /// <summary>True after the search time ran out: holding and waiting for the subject to be detected again.</summary>
    public bool WaitingForSubject { get; private set; }
    public bool IsPaused => !double.IsNaN(_pausedAt);

    /// <summary>
    /// The drone left Shot mode (failsafe, pilot, operator): stop producing objectives and freeze the shot's clocks.
    /// The tracker should still be fed through <see cref="Observe"/> so the subject estimate stays current.
    /// </summary>
    public void Pause(double time, string reason)
    {
        if (!IsPaused) _pausedAt = time;
        Status = "paused: " + reason;
    }

    /// <summary>Continues the plan where it was paused: same segment, its elapsed time not counting the pause.</summary>
    public void Resume(double time)
    {
        if (!IsPaused) return;
        double paused = System.Math.Max(0, time - _pausedAt);
        _segStart += paused;
        if (!double.IsNaN(_moveStart)) _moveStart += paused;
        _pausedAt = double.NaN;
        _lostHold = null;
        Status = "resumed";
    }

    /// <summary>
    /// Feeds one tracker output. Only real detections update the subject filter; while the subject is not visible its
    /// position is dead-reckoned from the last filtered position and velocity (see <see cref="Update"/>).
    /// </summary>
    public void Observe(double time, SubjectTrack? track)
    {
        if (track is not SubjectTrack tr || !tr.Visible || !tr.Position.IsFinite) return;
        var vel = FilterSubject(time, tr.Position, tr.Velocity.IsFinite ? tr.Velocity : Vec3.Zero, out _);
        if (vel.HorizontalLength > 0.5)
        {
            double h = System.Math.Atan2(vel.Y, vel.X);
            _subjectHeading = _lastSeen == double.NegativeInfinity ? h : _subjectHeading + 0.3 * MathUtil.WrapPi(h - _subjectHeading);
        }
        _lastSeen = time;
    }

    // Alpha-beta filter on the subject: detections are noisy (about 0.3 m), and every centimetre of noise would
    // become camera shake. Tuned for ~1 Hz bandwidth at 10-20 Hz updates.
    private Vec3 _fPos, _fVel;
    private double _fTime = double.NaN;
    private const double Alpha = 0.2, Beta = 0.02;

    private Vec3 FilterSubject(double time, Vec3 measured, Vec3 measuredVel, out Vec3 position)
    {
        double dt = time - _fTime;
        if (double.IsNaN(_fTime) || dt > 1.0 || (measured - (_fPos + _fVel * System.Math.Max(dt, 0))).Length > 15)
        {
            _fPos = measured; _fVel = measuredVel; _fTime = time;
            position = _fPos;
            return _fVel;
        }
        if (dt > 0)
        {
            _fPos += _fVel * dt;
            var r = measured - _fPos;
            _fPos += r * Alpha;
            _fVel += r * (Beta / dt);
            _fVel = Vec3.Lerp(_fVel, measuredVel, 0.05);
            _fTime = time;
        }
        position = _fPos;
        return _fVel;
    }

    private void StartMoveWhenInPosition(double time, double tSeg, Vec3 drone, Vec3 start)
    {
        if (double.IsNaN(_moveStart) && ((drone - start).Length < 4.0 || tSeg > 30 || SegmentIndex > 0)) _moveStart = time;
    }

    public void Start(double time)
    {
        _started = true;
        SegmentIndex = 0;
        _segStart = time;
        _segInitialised = false;
        IsFinished = _plan.Segments.Length == 0;
        Status = IsFinished ? "empty plan" : "started";
    }

    public MotionObjective? Update(double time, Telemetry telemetry, SubjectTrack? track)
    {
        if (!_started) Start(time);
        if (IsFinished || IsPaused) return null;
        var drone = telemetry.Position;

        // ---- segment sequencing ----------------------------------------------------------------------------
        var seg = _plan.Segments[SegmentIndex];
        // Dolly and Reveal durations count from the start of the move (after reaching the start point)
        double segClockStart = seg.Preset is ShotPreset.Dolly or ShotPreset.Reveal
            ? (double.IsNaN(_moveStart) || !_segInitialised ? double.PositiveInfinity : _moveStart)
            : _segStart;
        if (seg.DurationS > 0 && time - segClockStart >= seg.DurationS)
        {
            SegmentIndex++;
            if (SegmentIndex >= _plan.Segments.Length)
            {
                IsFinished = true;
                Status = "finished";
                return null;
            }
            seg = _plan.Segments[SegmentIndex];
            _segStart = time;
            _segInitialised = false;
        }
        var p = seg.Parameters;

        // ---- subject estimate --------------------------------------------------------------------------------
        // Lost subject (wind pushed the camera off it, occlusion, glare...): for LostSearchS seconds keep flying the shot
        // around where the subject should be by now, following its last known direction and speed, with the camera
        // aimed there so the tracker can pick it up again. Then stop extrapolating, hold, and keep looking.
        Observe(time, track);
        double sinceSeen = time - _lastSeen;
        double search = System.Math.Max(0, p.LostSearchS);
        bool needsSubject = seg.Preset != ShotPreset.Hold;
        Searching = needsSubject && !double.IsNaN(_fTime) && sinceSeen > SubjectLostAfterS && sinceSeen <= SubjectLostAfterS + search;
        WaitingForSubject = needsSubject && (double.IsNaN(_fTime) || sinceSeen > SubjectLostAfterS + search);
        if (!double.IsNaN(_fTime))
        {
            double coast = MathUtil.Clamp(time - _fTime, 0, SubjectLostAfterS + search);
            _subjectVel = WaitingForSubject ? Vec3.Zero : _fVel;
            _subject = _fPos + _fVel * (coast + (WaitingForSubject ? 0 : p.LeadTimeS));
        }
        if (WaitingForSubject)
        {
            _lostHold ??= drone;
            Status = _subject is null ? "no subject detected: holding" : "subject lost: holding, looking where it was expected";
            var lookAt = _subject ?? drone + Frames.HeadingVector(telemetry.Attitude.Yaw) * 20;
            return new MotionObjective
            {
                Position = _lostHold,
                Heading = HeadingTarget.Towards(lookAt),
                Gimbal = _subject is Vec3 s ? GimbalTarget.Aim(s + new Vec3(0, 0, -1)) : null,
                SpeedLimit = 3,
            };
        }
        _lostHold = null;

        var subj = _subject ?? drone;
        var subjVel = _subjectVel ?? Vec3.Zero;
        if (!_segInitialised)
        {
            _segInitialised = true;
            _segStartDrone = drone;
            var rel = (drone - subj).Horizontal;
            _bearing0 = rel.Length > 1 ? System.Math.Atan2(rel.Y, rel.X) : _subjectHeading + System.Math.PI;
            _orbitAngle0 = _bearing0;
            _transitionFrom = _lastOutput ?? drone;
            _moveStart = double.NaN;
        }
        double tSeg = time - _segStart;
        // Dolly and Reveal only start moving once the drone has reached the starting point of the move.
        double tMove = double.IsNaN(_moveStart) ? 0 : time - _moveStart;

        Vec3 pos, vel3;
        GimbalTarget gimbal = GimbalTarget.Aim(subj + new Vec3(0, 0, -1), p.FrameOffsetX, p.FrameOffsetY);
        var heading = HeadingTarget.Towards(subj);
        switch (seg.Preset)
        {
            case ShotPreset.Follow:
            {
                double b = _subjectHeading + p.AngleDeg * MathUtil.Deg2Rad;
                pos = (subj.Horizontal + new Vec2(System.Math.Cos(b), System.Math.Sin(b)) * p.DistanceM).ToVec3(-p.HeightM);
                vel3 = subjVel.WithZ(0);
                Status = "following";
                break;
            }
            case ShotPreset.Orbit:
            {
                double dir = p.Clockwise ? 1 : -1;
                double w = dir * p.OrbitSpeedDegPerSec * MathUtil.Deg2Rad;
                double th = _orbitAngle0 + w * tSeg;
                var r = new Vec2(System.Math.Cos(th), System.Math.Sin(th));
                pos = (subj.Horizontal + r * p.OrbitRadiusM).ToVec3(-p.HeightM);
                vel3 = subjVel.WithZ(0) + (new Vec2(-r.Y, r.X) * (w * p.OrbitRadiusM)).ToVec3(0);
                Status = "orbiting";
                break;
            }
            case ShotPreset.Dolly:
            {
                double total = p.DollyEndDistanceM - p.DollyStartDistanceM;
                double travelled = System.Math.Min(System.Math.Abs(total), p.DollySpeedMps * tMove);
                double d = p.DollyStartDistanceM + System.Math.Sign(total) * travelled;
                var r = new Vec2(System.Math.Cos(_bearing0), System.Math.Sin(_bearing0));
                pos = (subj.Horizontal + r * d).ToVec3(-p.HeightM);
                StartMoveWhenInPosition(time, tSeg, drone, pos);
                double radialSpeed = !double.IsNaN(_moveStart) && travelled < System.Math.Abs(total) ? System.Math.Sign(total) * p.DollySpeedMps : 0;
                vel3 = subjVel.WithZ(0) + (r * radialSpeed).ToVec3(0);
                Status = double.IsNaN(_moveStart) ? "moving to the start of the dolly" : "dolly";
                break;
            }
            case ShotPreset.Reveal:
            {
                double dur = seg.DurationS > 0 ? seg.DurationS : 25;
                double u = MathUtil.Clamp01(tMove / dur);
                double e = u * u * (3 - 2 * u);
                var r = new Vec2(System.Math.Cos(_bearing0), System.Math.Sin(_bearing0));
                double dist = p.DistanceM + e * p.RevealPullbackM;
                double height = MathUtil.Lerp(p.RevealStartHeightM, p.RevealEndHeightM, e);
                pos = (subj.Horizontal + r * dist).ToVec3(-height);
                StartMoveWhenInPosition(time, tSeg, drone, pos);
                double de = 6 * u * (1 - u) / dur;
                vel3 = subjVel.WithZ(0) * (1 - e) + (r * (p.RevealPullbackM * de)).ToVec3(-(p.RevealEndHeightM - p.RevealStartHeightM) * de);
                double pitch = MathUtil.Lerp(p.RevealStartPitchDeg, p.RevealEndPitchDeg, e) * MathUtil.Deg2Rad;
                gimbal = GimbalTarget.Angles(pitch, 0);
                Status = double.IsNaN(_moveStart) ? "moving to the start of the reveal" : $"reveal {u * 100:F0}%";
                break;
            }
            default:
                pos = _segStartDrone;
                vel3 = Vec3.Zero;
                Status = "holding";
                break;
        }

        if (seg.TransitionS > 0 && tSeg < seg.TransitionS && SegmentIndex > 0 && seg.Preset is not (ShotPreset.Dolly or ShotPreset.Reveal))
        {
            double w = MathUtil.Clamp01(tSeg / seg.TransitionS);
            w = w * w * (3 - 2 * w);
            pos = Vec3.Lerp(_transitionFrom, pos, w);
            vel3 *= w;
        }
        _lastOutput = pos;
        if (Searching) Status = $"subject lost: following its last direction ({SubjectLostAfterS + search - sinceSeen:F0} s left)";

        return new MotionObjective
        {
            Position = pos,
            Velocity = vel3,
            Heading = heading,
            Gimbal = gimbal,
            SubjectPosition = subj,
            SpeedLimit = p.MaxSpeedMps,
        };
    }
}
