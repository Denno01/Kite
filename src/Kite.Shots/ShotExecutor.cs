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
    /// <summary>Route legs filming a subject: seconds the camera keeps looking where the lost subject should be before
    /// it starts the radar sweep.</summary>
    public const double RadarAfterS = 3.0;
    /// <summary>Radar sweep: pan rate (deg/s) and the two tilts it alternates between, one per turn (far, then near).</summary>
    public const double RadarRateDegS = 25, RadarFarPitchDeg = -15, RadarNearPitchDeg = -35;
    private double _radarStart = double.NaN, _radarBearing0, _radarDir = 1;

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
    private bool _seenInFrame;
    private double _lastSeen = double.NegativeInfinity;
    private Vec3? _lostHold;
    private Vec3? _lastOutput;
    private Vec3 _transitionFrom;
    private bool _started;
    private double _moveStart = double.NaN;
    private int _wp;
    private double _wpArrivedAt = double.NaN;
    private bool _routeDone;
    private double _routeCourse = double.NaN;
    private RoutePath? _path;
    private double _climbTo = double.NaN;
    private double _stuckSince = double.NaN;
    /// <summary>Route waypoints given up because the drone could not reach them (stopped short, held by its envelope).</summary>
    public int UnreachableWaypoints { get; private set; }
    private double _pathS, _pathV, _pathT = double.NaN;
    private double _legStart = double.NaN;
    private int _legWp = -1, _legSeg = -1, _runFirst, _runLast;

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
    /// <summary>Route legs: true while the camera sweeps round like a radar looking for the subject to film.</summary>
    public bool RadarSearch { get; private set; }
    /// <summary>
    /// The radar sweeps only when the subject should be closer than this (m): farther away the tracker could not see it
    /// anyway, so the camera keeps looking where it should be. The laptop sets it from its tracker's range.
    /// </summary>
    public double RadarMaxRangeM { get; set; } = 200;
    public bool IsPaused => !double.IsNaN(_pausedAt);

    // ---- segment end conditions ("until") --------------------------------------------------------------------
    private int _trigPoint = -1;
    private double _lapTurn, _lapPrevHeading = double.NaN;
    private Vec2? _lapStart;
    /// <summary>The current segment's end condition, in words, with how far it is (null without one).</summary>
    public string? UntilStatus { get; private set; }
    /// <summary>The point the current "until" is waiting for (the next corner, once chosen); null without one.</summary>
    public TriggerPoint? UntilPoint => CurrentSegment?.Until is { Points: { } pts } && _trigPoint >= 0 && _trigPoint < pts.Length ? pts[_trigPoint] : null;
    /// <summary>How the last segment with an end condition ended: true = the event, false = its maxS ran out; null = none yet.</summary>
    public bool? LastUntilFired { get; private set; }
    /// <summary>Plan time when the last end condition fired or timed out.</summary>
    public double LastUntilAt { get; private set; } = double.NaN;
    /// <summary>Subject estimate the condition used when it fired.</summary>
    public Vec3? LastUntilSubject { get; private set; }

    /// <summary>
    /// The tracker's estimate of the subject for an end condition: the filtered position, dead-reckoned at most a few
    /// seconds after the last detection (a prediction never fires a condition on a subject lost for longer).
    /// </summary>
    private (Vec2 Pos, Vec2 Vel)? TriggerEstimate(double time)
    {
        if (double.IsNaN(_fTime) || time - _lastSeen > SubjectLostAfterS + 3) return null;
        double coast = MathUtil.Clamp(time - _fTime, 0, 3);
        return ((_fPos + _fVel * coast).Horizontal, _fVel.Horizontal);
    }

    /// <summary>True when the segment's end condition happened; keeps <see cref="UntilStatus"/> up to date.</summary>
    private bool UntilFired(double time, SegmentTrigger u)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        var est = TriggerEstimate(time);
        if (est is not var (pos, vel))
        {
            UntilStatus = $"{u.Describe()}: subject not seen";
            return false;
        }
        if (u.Laps is double laps)
        {
            if (vel.Length > 1)
            {
                double h = System.Math.Atan2(vel.Y, vel.X);
                if (!double.IsNaN(_lapPrevHeading)) _lapTurn += MathUtil.WrapPi(h - _lapPrevHeading);
                _lapPrevHeading = h;
                _lapStart ??= pos;
            }
            double done = System.Math.Abs(_lapTurn) / (2 * System.Math.PI);
            double back = _lapStart is Vec2 s0 ? (pos - s0).Length : double.PositiveInfinity;
            UntilStatus = $"{u.Describe()}: {done.ToString("0.0", inv)} laps";
            // a full turn of the direction per lap (20 deg of slack), and back near where it started
            return System.Math.Abs(_lapTurn) >= laps * 2 * System.Math.PI - 0.35 && back <= 25;
        }
        var pts = u.Points ?? [];
        if (pts.Length == 0) return false;
        if (u.Next && _trigPoint < 0)
        {
            if (vel.Length < 1) { UntilStatus = $"{u.Describe()}: waiting for the subject to move"; return false; }
            _trigPoint = NextPoint(pts, pos, vel);
        }
        for (int k = 0; k < pts.Length; k++)
        {
            if (u.Next && k != _trigPoint) continue;
            var c = new Vec2(pts[k].North, pts[k].East);
            if ((pos - c).Length <= pts[k].RadiusM) { _trigPoint = k; return true; }
        }
        int show = _trigPoint >= 0 ? _trigPoint : Enumerable.Range(0, pts.Length).MinBy(k => (pos - new Vec2(pts[k].North, pts[k].East)).Length);
        UntilStatus = $"{u.Describe()}: {(pos - new Vec2(pts[show].North, pts[show].East)).Length.ToString("0", inv)} m from {pts[show].Name}";
        return false;
    }

    /// <summary>The event happened (true, recorded) or its maxS ran out (true, recorded as not fired).</summary>
    private bool UntilEnds(double time, SegmentTrigger u)
    {
        if (UntilFired(time, u))
        {
            LastUntilFired = true;
            LastUntilAt = time;
            LastUntilSubject = TriggerEstimate(time) is var (p, _) ? p.ToVec3(0) : null;
            return true;
        }
        if (time - _segStart < u.MaxS) return false;
        LastUntilFired = false;
        LastUntilAt = time;
        return true;
    }

    /// <summary>
    /// The first point ahead of a subject moving with <paramref name="vel"/>: of those in front (within 60 deg of its
    /// direction), the nearest; else the nearest in front at all; the one it is at already does not count.
    /// </summary>
    public static int NextPoint(TriggerPoint[] pts, Vec2 pos, Vec2 vel)
    {
        var dir = vel / System.Math.Max(1e-6, vel.Length);
        int best = -1, any = -1;
        double bestD = double.PositiveInfinity, anyD = double.PositiveInfinity;
        for (int k = 0; k < pts.Length; k++)
        {
            var d = new Vec2(pts[k].North, pts[k].East) - pos;
            double dist = d.Length;
            if (dist <= pts[k].RadiusM) continue;
            double cos = (d.X * dir.X + d.Y * dir.Y) / dist;
            if (cos <= 0) continue;
            if (cos >= 0.5 && dist < bestD) { bestD = dist; best = k; }
            if (dist < anyD) { anyD = dist; any = k; }
        }
        if (best >= 0) return best;
        if (any >= 0) return any;
        return Enumerable.Range(0, pts.Length).MinBy(k => (new Vec2(pts[k].North, pts[k].East) - pos).Length);
    }

    /// <summary>Route segments: the path being flown (straight legs and curves), once the segment has started.</summary>
    public RoutePath? Path => _path;
    /// <summary>Route segments: how far along <see cref="Path"/> the objective is (m).</summary>
    public double PathDistance => _pathS;
    /// <summary>Route segments: index of the waypoint being flown to (0-based).</summary>
    public int WaypointIndex => _wp;
    /// <summary>Route segments: the target the camera should keep in frame now, if any.</summary>
    public RecordTarget? ActiveTarget
    {
        get
        {
            var seg = CurrentSegment;
            if (IsFinished || seg?.Preset != ShotPreset.Route || seg.Waypoints is not { } w || _wp >= w.Length) return null;
            return w[_wp].LookAt is string id ? _plan.Targets?.FirstOrDefault(t => t.Id == id) : null;
        }
    }
    /// <summary>Subject the tracker should follow now: the route's current subject target, else the plan's subject.</summary>
    public string? ActiveSubjectId => CurrentSegment?.Preset == ShotPreset.Route ? ActiveTarget?.SubjectId : _plan.SubjectId;
    /// <summary>True while the current route leg has recording enabled (and the plan is running).</summary>
    public bool Recording => !IsFinished && !IsPaused && CurrentSegment is { Preset: ShotPreset.Route, Waypoints: { } w } && _wp < w.Length && w[_wp].Record;

    /// <summary>True while the camera should record: the current route leg records, or any other preset is running.</summary>
    public bool RecordingNow => !IsFinished && !IsPaused && (CurrentSegment?.Preset == ShotPreset.Route ? Recording : CurrentSegment is not null);

    /// <summary>The director's camera setup in force now: the plan's, refined by the segment's and the current waypoint's.</summary>
    public CameraSetup? CurrentCameraSetup
    {
        get
        {
            var seg = CurrentSegment;
            var wp = seg is { Preset: ShotPreset.Route, Waypoints: { } w } && _wp < w.Length ? w[_wp] : null;
            return CameraSetup.Chain(_plan.CameraSetup, seg?.CameraSetup, wp?.CameraSetup);
        }
    }

    /// <summary>
    /// The clock of the camera setup in force, for zoom moves: when the segment began (Dolly and Reveal: when their move
    /// began; route legs: when the leg began, or when the drone arrived if the waypoint has a hover). NaN before it began.
    /// </summary>
    public double CameraClockStart { get; private set; } = double.NaN;
    /// <summary>Expected length of that clock's window (s): the segment's duration or the leg's estimate; NaN if unknown.</summary>
    public double CameraWindowS { get; private set; } = double.NaN;
    /// <summary>
    /// How far through the segment or leg the shot is (0..1); route legs count distance flown (or the hover, like a
    /// pan). NaN when unknown (a segment without an end).
    /// </summary>
    public double CameraProgress { get; private set; } = double.NaN;
    /// <summary>Changes every time the camera clock restarts (new segment, new route leg): moves start again.</summary>
    public int CameraClockId { get; private set; }

    /// <summary>Route segments: compass direction (deg, 0..360) the camera is asked to point, if any.</summary>
    public double? CameraBearingDeg { get; private set; }
    /// <summary>Route segments: true while hovering at the current waypoint.</summary>
    public bool HoldingAtWaypoint => !double.IsNaN(_wpArrivedAt);
    /// <summary>Route segments: compass heading (deg) asked for the vehicle's nose.</summary>
    public double? NoseBearingDeg { get; private set; }

    /// <summary>Forgets the subject estimate (the tracker switched to another subject).</summary>
    public void ResetSubject()
    {
        _fTime = double.NaN;
        _subject = _subjectVel = null;
        _seenInFrame = false;
        _lastSeen = double.NegativeInfinity;
        _radarStart = double.NaN;
    }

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
        if (!double.IsNaN(_legStart)) _legStart += paused;
        if (!double.IsNaN(_wpArrivedAt)) _wpArrivedAt += paused;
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
        _seenInFrame |= tr.ImageX.HasValue;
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

    private void UpdateCameraClock(double time, ShotSegment seg)
    {
        var p = seg.Parameters;
        if (seg.Preset == ShotPreset.Route && seg.Waypoints is { Length: > 0 } wps && _path is { } path && _wp < wps.Length)
        {
            // consecutive legs with the same camera setup (the legs of one "along the road" step, a route whose zoom is
            // set on the segment) share one clock: a move spans them all. A hover ends the run.
            bool Shares(int a, int b)
            {
                for (int k = a; k < b; k++)
                    if (wps[k].HoldS > 0 || !Equals(wps[k].CameraSetup, wps[k + 1].CameraSetup)) return false;
                return true;
            }
            if (_legSeg != SegmentIndex || _legWp != _wp)
            {
                bool continues = _legSeg == SegmentIndex && _legWp >= 0 && _wp > _legWp && Shares(_legWp, _wp);
                if (!continues)
                {
                    _legStart = time;
                    _runFirst = _wp;
                    CameraClockId++;
                }
                _legSeg = SegmentIndex;
                _legWp = _wp;
                _runLast = _wp;
                while (_runLast + 1 < wps.Length && Shares(_runLast, _runLast + 1)) _runLast++;
            }
            var w = wps[_wp];
            if (_runFirst == _runLast && w.HoldS > 0)
            {
                // a single waypoint with a hover: the move plays during the hover, like a pan
                CameraClockStart = _wpArrivedAt;
                CameraWindowS = w.HoldS;
                CameraProgress = double.IsNaN(_wpArrivedAt) ? 0 : MathUtil.Clamp01((time - _wpArrivedAt) / w.HoldS);
            }
            else
            {
                double from = _runFirst == 0 ? 0 : path.LegEnd[_runFirst - 1], to = path.LegEnd[_runLast], window = 0;
                for (int k = _runFirst; k <= _runLast; k++)
                    window += (path.LegEnd[k] - (k == 0 ? 0 : path.LegEnd[k - 1])) / System.Math.Max(0.5, wps[k].SpeedMps);
                CameraClockStart = _legStart;
                CameraWindowS = window;
                CameraProgress = to - from < 1 ? 1 : MathUtil.Clamp01((_pathS - from) / (to - from));
            }
            return;
        }
        if (_legSeg != SegmentIndex)
        {
            _legSeg = SegmentIndex;
            _legWp = -1;
            CameraClockId++;
        }
        CameraClockStart = seg.Preset is ShotPreset.Dolly or ShotPreset.Reveal ? _moveStart : _segStart;
        CameraWindowS = seg.DurationS > 0 ? seg.DurationS
            : seg.Preset == ShotPreset.Dolly ? System.Math.Abs(p.DollyEndDistanceM - p.DollyStartDistanceM) / System.Math.Max(0.1, p.DollySpeedMps)
            : seg.Preset == ShotPreset.Reveal ? 25 : double.NaN;
        CameraProgress = double.IsNaN(CameraClockStart) ? 0 : double.IsNaN(CameraWindowS) ? double.NaN : MathUtil.Clamp01((time - CameraClockStart) / CameraWindowS);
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
        bool ends = seg.Until is { } until
            ? UntilEnds(time, until)
            : (seg.DurationS > 0 && time - segClockStart >= seg.DurationS);
        if (ends || _routeDone)
        {
            if (seg.Until is not null && !ends) { LastUntilFired = false; LastUntilAt = time; }   // a wait's hover ran out
            _trigPoint = -1;
            _lapTurn = 0;
            _lapPrevHeading = double.NaN;
            _lapStart = null;
            UntilStatus = null;
            _routeDone = false;
            _wp = 0;
            _wpArrivedAt = double.NaN;
            _path = null;
            CameraBearingDeg = NoseBearingDeg = null;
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
        bool needsSubject = seg.Preset is not (ShotPreset.Hold or ShotPreset.Route);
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
        double speedLimit = p.MaxSpeedMps;
        Vec3? subjectForEnvelope = subj;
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
            case ShotPreset.Route when seg.Waypoints is { Length: > 0 } wps:
            {
                // The route is flown along a precomputed path (straight legs, curves at fly-by waypoints): a point moves
                // along it with the speed profile, and the objective is that point plus the path velocity. It never runs
                // more than a few metres ahead of the drone, so a drone held back by wind is not dragged across a corner.
                if (_path is null)
                {
                    // from an unknown start (after a subject shot): climb straight up to the transit height first, so the
                    // hop to the first waypoint is flown above every obstacle; the path then starts from up there
                    _climbTo = seg.TransitHeightM is double th && -_segStartDrone.Z < th - 2 ? System.Math.Min(th, _limits.EffectiveCeilingAgl) : double.NaN;
                    var pathStart = double.IsNaN(_climbTo) ? _segStartDrone : _segStartDrone.WithZ(-_climbTo);
                    _path = RoutePath.Build(pathStart, wps, _limits);
                    _pathS = 0; _pathV = 0; _pathT = double.NaN;
                }
                if (!double.IsNaN(_climbTo))
                {
                    if (-drone.Z >= _climbTo - 2) _climbTo = double.NaN;
                    else
                    {
                        pos = _segStartDrone.WithZ(-_climbTo);
                        vel3 = Vec3.Zero;
                        speedLimit = wps[0].SpeedMps;
                        subjectForEnvelope = null;
                        heading = HeadingTarget.Hold;
                        Status = $"climbing to {_climbTo:F0} m before the next leg";
                        break;
                    }
                }
                var path = _path;
                if (_wp >= wps.Length) _wp = wps.Length - 1;
                double dt = double.IsNaN(_pathT) ? 0 : MathUtil.Clamp(time - _pathT, 0, 0.5);
                _pathT = time;
                var w = wps[_wp];
                bool holding0 = !double.IsNaN(_wpArrivedAt);
                if (!holding0)
                {
                    double v = System.Math.Min(path.SpeedAt(_pathS), _pathV + RoutePath.SpeedUpAccel * dt);
                    double next = _pathS + v * dt;
                    if (path.Stop[_wp]) next = System.Math.Min(next, path.LegEnd[_wp]);
                    double sDrone = path.Project(drone, _pathS - 30, _pathS + 10);
                    double lead = System.Math.Max(6, 1.5 * v);
                    if (next > sDrone + lead) next = System.Math.Max(_pathS, sDrone + lead);
                    _pathV = dt > 0 ? (next - _pathS) / dt : 0;
                    _pathS = next;
                    // fly-by waypoints are passed in the middle of their curve
                    while (_wp + 1 < wps.Length && !path.Stop[_wp] && _pathS >= path.LegEnd[_wp]) { _wp++; w = wps[_wp]; }
                }
                var target = RoutePlanning.Pos(w);
                double dH = (target - drone).HorizontalLength;
                if (double.IsNaN(_wpArrivedAt) && path.Stop[_wp] && _pathS >= path.LegEnd[_wp] - 1e-6
                    && dH < 2.5 && System.Math.Abs(target.Z - drone.Z) < 2.0) _wpArrivedAt = time;
                // a waypoint the drone cannot reach (held back by a zone margin or the area edge): it stops short and
                // stays put. After 5 s of that, count it as reached and carry on rather than hover there for ever.
                bool stalled = double.IsNaN(_wpArrivedAt) && path.Stop[_wp] && _pathS >= path.LegEnd[_wp] - 1e-6
                               && dH < 15 && telemetry.Velocity.Length < 0.4;
                if (!stalled) _stuckSince = double.NaN;
                else if (double.IsNaN(_stuckSince)) _stuckSince = time;
                else if (time - _stuckSince > 5)
                {
                    _wpArrivedAt = time;
                    _stuckSince = double.NaN;
                    UnreachableWaypoints++;
                }
                if (!double.IsNaN(_wpArrivedAt) && time - _wpArrivedAt >= w.HoldS)
                {
                    if (_wp + 1 < wps.Length)
                    {
                        _wp++;
                        _wpArrivedAt = double.NaN;
                        _pathV = 0;
                        w = wps[_wp];
                        target = RoutePlanning.Pos(w);
                        dH = (target - drone).HorizontalLength;
                    }
                    else _routeDone = true;
                }
                var tangent = path.TangentAt(_pathS);
                pos = path.PositionAt(_pathS);
                vel3 = double.IsNaN(_wpArrivedAt) ? tangent * _pathV : Vec3.Zero;
                speedLimit = w.SpeedMps;
                subjectForEnvelope = null;
                if (double.IsNaN(_routeCourse)) _routeCourse = telemetry.Attitude.Yaw;
                if (tangent.HorizontalLength > 0.2) _routeCourse = System.Math.Atan2(tangent.Y, tangent.X);
                else if (dH > 4) _routeCourse = System.Math.Atan2(target.Y - drone.Y, target.X - drone.X);
                double course = _routeCourse;
                double legFrom = _wp == 0 ? 0 : path.LegEnd[_wp - 1], legTo = path.LegEnd[_wp];
                bool moving = double.IsNaN(_wpArrivedAt) && (!path.Stop[_wp] || legTo - _pathS > 4);

                // where the camera points: a target, a compass direction (with an optional pan), or ahead
                var look = ActiveTarget;
                Vec3? aim = null;
                double camBearing = course, camPitch = -15 * MathUtil.Deg2Rad;
                bool radar = false;
                if (look is { SubjectId: not null })
                {
                    // A map designation can be outside detection range. After a real detection,
                    // avoid suppressing reacquisition just because an extrapolated track drifts away.
                    bool inReach = _seenInFrame && (_fPos - drone).Length <= RadarMaxRangeM;
                    if (_subject is Vec3 sp && (time - _lastSeen <= SubjectLostAfterS + RadarAfterS
                        || (!inReach && (sp - drone).Length > RadarMaxRangeM)))
                    {
                        aim = sp + new Vec3(0, 0, -1);
                        subjectForEnvelope = sp;
                    }
                    else
                    {
                        // Not seen for a while (or never): sweep the camera round like a radar until the tracker finds
                        // it. Start where it should be, turn the way it was going, one turn far, the next one near.
                        radar = true;
                        if (double.IsNaN(_radarStart))
                        {
                            _radarStart = time;
                            _radarBearing0 = _subject is Vec3 est && (est - drone).HorizontalLength > 2
                                ? System.Math.Atan2(est.Y - drone.Y, est.X - drone.X)
                                : (CameraBearingDeg ?? course * MathUtil.Rad2Deg) * MathUtil.Deg2Rad;
                            _radarDir = 1;
                            if (_subject is Vec3 e2 && _subjectVel is Vec3 v && v.HorizontalLength > 0.3)
                            {
                                var rel = e2 - drone;
                                double cross = rel.X * v.Y - rel.Y * v.X;     // > 0: moving clockwise as seen from the drone
                                if (System.Math.Abs(cross) > 1e-3) _radarDir = System.Math.Sign(cross);
                            }
                        }
                        double swept = RadarRateDegS * (time - _radarStart);
                        double b = _radarBearing0 + _radarDir * swept * MathUtil.Deg2Rad;
                        double pitch = ((int)(swept / 360) % 2 == 0 ? RadarFarPitchDeg : RadarNearPitchDeg) * MathUtil.Deg2Rad;
                        aim = drone + new Vec3(System.Math.Cos(pitch) * System.Math.Cos(b), System.Math.Cos(pitch) * System.Math.Sin(b), -System.Math.Sin(pitch)) * 400;
                    }
                }
                else if (look is { SubjectId: null }) aim = new Vec3(look.North, look.East, -look.HeightM);
                else if (w.Camera is CameraAim cam)
                {
                    double progress;
                    if (w.HoldS > 0) progress = double.IsNaN(_wpArrivedAt) ? 0 : MathUtil.Clamp01((time - _wpArrivedAt) / w.HoldS);
                    else progress = legTo - legFrom < 1 ? 1 : MathUtil.Clamp01((_pathS - legFrom) / (legTo - legFrom));
                    camBearing = MathUtil.WrapPi((cam.BearingDeg + cam.SweepDeg * progress) * MathUtil.Deg2Rad);
                    camPitch = MathUtil.Clamp(cam.PitchDeg, -90, 30) * MathUtil.Deg2Rad;
                    // a far point in that direction: the gimbal solves pan and tilt in the world frame
                    aim = drone + new Vec3(System.Math.Cos(camPitch) * System.Math.Cos(camBearing), System.Math.Cos(camPitch) * System.Math.Sin(camBearing), -System.Math.Sin(camPitch)) * 400;
                }
                if (aim is Vec3 a && look is not null && (a - drone).HorizontalLength > 0.5) camBearing = System.Math.Atan2(a.Y - drone.Y, a.X - drone.X);
                CameraBearingDeg = MathUtil.Wrap2Pi(camBearing) * MathUtil.Rad2Deg;

                double nose;
                if (_plan.IndependentCamera)
                {
                    // the nose follows the route; turn only as much as the gimbal's pan range needs (+/-(range - 15 deg)
                    // around the camera direction). The two edges of that range are 150 deg apart, so when a pan passes
                    // behind the route the nose swings across through the camera's own direction: the gimbal keeps up.
                    double lim = System.Math.Max(10, _camera.MaxYawRelDeg - 15) * MathUtil.Deg2Rad;
                    double rel = MathUtil.WrapPi(camBearing - course);
                    nose = System.Math.Abs(rel) > lim ? MathUtil.WrapPi(camBearing - System.Math.Sign(rel) * lim) : course;
                    heading = HeadingTarget.Absolute(nose);
                    gimbal = aim is Vec3 ap ? GimbalTarget.Aim(ap) : GimbalTarget.Angles(camPitch, MathUtil.WrapPi(camBearing - telemetry.Attitude.Yaw));
                }
                else
                {
                    // the drone turns to point the camera; the gimbal tilts and trims
                    nose = camBearing;
                    heading = look is null && w.Camera is null ? (moving ? HeadingTarget.Absolute(course) : HeadingTarget.Hold) : HeadingTarget.Absolute(camBearing);
                    if (look is not null && aim is Vec3 at) heading = HeadingTarget.Towards(at);
                    gimbal = aim is Vec3 ap ? GimbalTarget.Aim(ap) : GimbalTarget.Angles(camPitch, 0);
                }
                NoseBearingDeg = MathUtil.Wrap2Pi(nose) * MathUtil.Rad2Deg;

                if (!radar) _radarStart = double.NaN;
                RadarSearch = radar;
                bool holding = !double.IsNaN(_wpArrivedAt);
                string what = radar ? $", looking for {look!.Name ?? look.Id} (radar sweep)"
                    : look is not null ? $", filming {look.Name ?? look.Id}"
                    : w.Camera is not null ? $", camera {CameraBearingDeg:000}" + (w.Camera.SweepDeg != 0 ? $" (pan {w.Camera.SweepDeg:+0;-0})" : "") : "";
                Status = _routeDone ? "route complete"
                    : holding ? $"WP {_wp + 1}/{wps.Length} reached, holding {System.Math.Max(0, w.HoldS - (time - _wpArrivedAt)):F0} s{what}"
                    : $"to WP {_wp + 1}/{wps.Length}: {dH:F0} m{what}";
                break;
            }
            default:
                pos = _segStartDrone;
                vel3 = Vec3.Zero;
                Status = "holding";
                break;
        }

        if (seg.Preset != ShotPreset.Route) RadarSearch = false;
        UpdateCameraClock(time, seg);

        if (seg.TransitionS > 0 && tSeg < seg.TransitionS && SegmentIndex > 0 && seg.Preset is not (ShotPreset.Dolly or ShotPreset.Reveal or ShotPreset.Route))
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
            SubjectPosition = subjectForEnvelope,
            SpeedLimit = speedLimit,
        };
    }
}
