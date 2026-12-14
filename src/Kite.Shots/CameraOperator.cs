using Kite.Core;
using Kite.Core.Camera;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.Shots;

/// <summary>
/// The camera operator: the job of the small vision model on the laptop. The flight path comes from the plan (the LLM);
/// this keeps the picture as the director asked while the drone flies it:
/// <list type="bullet">
/// <item>sends the director's camera settings when a segment or leg starts, and starts and stops recording;</item>
/// <item>keeps the subject at the requested place in the frame: the gimbal's frame offset, corrected by what the
/// detector actually sees (an integral of the image error), with optional lead room;</item>
/// <item>zooms so the subject has the requested height in the frame, plays the director's zoom moves (focal-length
/// moves, size moves, the dolly zoom) on the segment's clock, and holds a fixed focal length (back to it after the
/// subject was lost);</item>
/// <item>leaves the zoom alone while the operator holds it (<see cref="Telemetry.OperatorZoom"/>);</item>
/// <item>in "subject" focus, keeps sending the subject's distance so it stays sharp.</item>
/// </list>
/// It only uses what a real vision pipeline has: the detections (<see cref="SubjectTrack"/> with its image box) and
/// the drone's telemetry. Messages are rate-limited to 5 per second.
/// </summary>
/// <summary>The shot's clock for the camera setup in force (from <see cref="ShotExecutor"/>); see its CameraClock members.</summary>
public readonly record struct CameraClock(int Id, double Start, double WindowS, double Progress)
{
    public static CameraClock Of(ShotExecutor shot) => new(shot.CameraClockId, shot.CameraClockStart, shot.CameraWindowS, shot.CameraProgress);
}

public sealed class CameraOperator
{
    private const double MinSendIntervalS = 0.2;
    private readonly CameraSpec _cam;
    private CameraSetup? _setup;
    private bool _setupSent;
    private bool? _recordSent;
    private double _intX, _intY, _lead;
    private double _zoom = double.NaN, _zoomSent = double.NaN, _focusSent = double.NaN;
    private double _lastT = double.NaN, _lastTrackT = double.NaN, _lastSend = double.NegativeInfinity, _lostSince = double.NaN;
    // zoom moves: the move being played, its clock, and the values captured when it started
    private ZoomMove? _move;
    private int _clockId = int.MinValue;
    private double _moveFromZoom = double.NaN, _moveFromSize = double.NaN;
    // the subject's size at zoom 1 and 1 m (frame heights x metres): changes slowly, so the zoom for a size follows the distance at once
    private double _scale = double.NaN, _scaleT = double.NaN;
    /// <summary>Time ahead of the zoom curve that each zoom target is sent, and the time the camera is given to reach it (s).</summary>
    public const double ZoomLeadS = 0.4;
    /// <summary>Largest correction the operator adds to the geometric aim (deg): converted to frame units at the current zoom.</summary>
    public const double MaxCorrectionDeg = 8;
    /// <summary>After the subject has been lost this long, the operator zooms out to find it again (s).</summary>
    public const double LostZoomOutAfterS = 0.4;

    public CameraOperator(CameraSpec camera) => _cam = camera;

    /// <summary>Where the subject is wanted in the frame now (after lead room), -1..1.</summary>
    public double DesiredX { get; private set; }
    public double DesiredY { get; private set; }
    /// <summary>Requested subject height (fraction of the frame), if the framing asks for one.</summary>
    public double? DesiredHeight { get; private set; }
    /// <summary>Zoom the operator is asking for (1 = wide).</summary>
    public double ZoomCommand => _zoom;
    /// <summary>The setup the operator is working to.</summary>
    public CameraSetup? Setup => _setup;
    /// <summary>What drives the zoom now, for the operator's display ("move 24-120 mm 40 %", "size 30 %", "held by the operator"...).</summary>
    public string? ZoomState { get; private set; }

    /// <summary>
    /// Fraction (0..1) of <paramref name="m"/> done at <paramref name="t"/> plus <paramref name="lead"/> seconds: NaN
    /// before it starts. Timed moves count seconds from the clock's start plus <see cref="ZoomMove.StartS"/>; untimed
    /// ones follow the segment's or leg's progress (projected ahead at the window's average pace).
    /// </summary>
    public static double MoveFraction(ZoomMove m, CameraClock c, double t, double lead = 0)
    {
        if (double.IsNaN(c.Start) || t < c.Start + m.StartS) return double.NaN;
        double te = t + lead - c.Start - m.StartS;
        if (m.DurationS is double d) return System.Math.Clamp(te / d, 0, 1);
        if (!double.IsNaN(c.Progress) && double.IsFinite(c.WindowS) && c.WindowS > 0)
        {
            double s0 = System.Math.Clamp(m.StartS / c.WindowS, 0, 0.95);
            double p = c.Progress + lead / c.WindowS;
            return System.Math.Clamp((p - s0) / (1 - s0), 0, 1);
        }
        return System.Math.Clamp(te / ZoomMove.DefaultDurationS, 0, 1);
    }

    /// <summary>Distance from the drone to the subject's centre (m), or NaN.</summary>
    private static double SubjectDistance(SubjectTrack? track, Telemetry telemetry)
    {
        if (track is not SubjectTrack tr || !tr.Position.IsFinite) return double.NaN;
        return System.Math.Max(1, (tr.Position + new Vec3(0, 0, -0.9) - telemetry.Position).Length);
    }

    private static double LogLerp(double a, double b, double e) => System.Math.Exp(System.Math.Log(a) + e * (System.Math.Log(b) - System.Math.Log(a)));

    /// <summary>
    /// The zoom: decides what drives it (the operator's hold, a lost subject, a move, a size, a fixed focal length),
    /// updates the command and adds it to <paramref name="msg"/> when it should be sent.
    /// </summary>
    private CameraSettings? Zoom(double t, double dt, CameraSetup? setup, Framing? framing, Telemetry telemetry, SubjectTrack? track,
                                 bool fresh, bool lost, double zoomNow, double tanV, CameraClock clock, bool canSend, CameraSettings? msg)
    {
        double wide = _cam.WideFocal35Mm, maxZ = System.Math.Max(1, _cam.MaxZoom);
        double Ratio(double mm) => System.Math.Clamp(mm / wide, 1, maxZ);
        var move = setup?.Zoom;
        if (clock.Id != _clockId || !Equals(move, _move))
        {
            _clockId = clock.Id;
            _move = move;
            _moveFromZoom = _moveFromSize = double.NaN;
        }
        DesiredHeight = framing?.SubjectHeight;

        // the subject's scale, from what the detector measures: size x distance / zoom
        double dist = SubjectDistance(track, telemetry);
        if (fresh && track!.Value.ImageHeight is double m && m > 0.004 && !double.IsNaN(dist))
        {
            double sNew = m * dist / System.Math.Max(1, zoomNow);
            double a = double.IsNaN(_scale) ? 1 : System.Math.Min(1, (t - _scaleT) / 1.0);
            _scale = double.IsNaN(_scale) ? sNew : LogLerp(_scale, sNew, a);
            _scaleT = t;
        }
        double sizeNow = fresh && track!.Value.ImageHeight is double mh ? mh : double.NaN;

        // the operator holds the zoom: follow what the camera does, send nothing
        if (telemetry.OperatorZoom)
        {
            _zoom = zoomNow;
            _zoomSent = double.NaN;
            ZoomState = "held by the operator";
            return msg;
        }
        if (lost)
        {
            // the subject is gone: widen (halving the zoom every half second) so the detector can find it again
            if (dt > 0) _zoom = System.Math.Max(1, _zoom * System.Math.Pow(0.5, dt / 0.5));
            ZoomState = "subject lost: widening";
            return Send(zoomNow, canSend, msg, null);
        }

        // what the director asked for now: a focal length (a zoom ratio), or a subject size
        double focal = double.NaN, focalAhead = double.NaN, size = double.NaN;
        if (move is not null)
        {
            double u = MoveFraction(move, clock, t), uA = MoveFraction(move, clock, t, ZoomLeadS);
            string pct = double.IsNaN(u) ? "waiting" : $"{u * 100:0} %";
            if (move.IsFocal)
            {
                double z1 = Ratio(move.ToMm!.Value);
                if (double.IsNaN(u))
                {
                    // before the move: stand at its first focal length if it has one
                    if (move.FromMm is double f0) focal = focalAhead = Ratio(f0);
                }
                else
                {
                    if (double.IsNaN(_moveFromZoom)) _moveFromZoom = move.FromMm is double f0 ? Ratio(f0) : zoomNow;
                    focal = LogLerp(_moveFromZoom, z1, move.Shape(u));
                    focalAhead = LogLerp(_moveFromZoom, z1, move.Shape(uA));
                }
                ZoomState = double.IsNaN(_moveFromZoom) ? $"move to {z1 * wide:0} mm {pct}" : $"move {_moveFromZoom * wide:0}-{z1 * wide:0} mm {pct}";
            }
            else if (move.KeepSize)
            {
                if (!double.IsNaN(u) && double.IsNaN(_moveFromSize) && !double.IsNaN(sizeNow)) _moveFromSize = sizeNow;
                size = double.IsNaN(u) ? framing?.SubjectHeight ?? double.NaN : _moveFromSize;
                ZoomState = double.IsNaN(_moveFromSize) ? $"dolly zoom {pct}" : $"dolly zoom: subject {_moveFromSize * 100:0} % {pct}";
            }
            else if (move.ToSubjectHeight is double h1)
            {
                if (double.IsNaN(u)) size = move.FromSubjectHeight ?? framing?.SubjectHeight ?? double.NaN;
                else
                {
                    if (double.IsNaN(_moveFromSize)) _moveFromSize = move.FromSubjectHeight ?? (double.IsNaN(sizeNow) ? framing?.SubjectHeight ?? double.NaN : sizeNow);
                    size = double.IsNaN(_moveFromSize) ? h1 : LogLerp(_moveFromSize, h1, move.Shape(u));
                }
                ZoomState = $"size move to {h1 * 100:0} % {pct}";
            }
        }
        if (double.IsNaN(focal) && double.IsNaN(size))
        {
            if (framing?.SubjectHeight is double h) { size = h; ZoomState = $"size {h * 100:0} %"; }
            else if (setup?.Settings?.FocalLengthMm is double fl) { focal = focalAhead = Ratio(fl); ZoomState = $"{Ratio(fl) * wide:0} mm"; }
            else { ZoomState = null; return msg; }
        }
        if (!double.IsNaN(focal))
        {
            _zoom = focal;
            return Send(zoomNow, canSend, msg, focalAhead);
        }
        if (double.IsNaN(size) || double.IsNaN(_scale) || double.IsNaN(dist)) return msg;

        // a size: zoom = size x distance / scale (the distance changes at once, the scale slowly)
        double target = System.Math.Clamp(size * dist / _scale, 1, maxZ);
        if (track is SubjectTrack tr)
        {
            // a subject sweeping across the view (passing close, crossing fast) cannot be held on a long lens: limit the zoom
            // so that what the gimbal cannot anticipate (about a quarter of a second of motion) stays inside the frame
            target = System.Math.Min(target, ZoomLimitForMotion(tr, telemetry, tanV));
            // close to the edge of the frame: widen before it escapes
            if (fresh && tr.ImageX is double ex && tr.ImageY is double ey && System.Math.Max(System.Math.Abs(ex), System.Math.Abs(ey)) > 0.75)
                target = System.Math.Min(target, zoomNow * 0.7);
        }
        if (double.IsNaN(_zoom)) _zoom = zoomNow;
        // in gently (noise in the measured size), out quickly (the subject must not escape)
        if (dt > 0) _zoom = LogLerp(_zoom, target, System.Math.Min(1, dt / (target > _zoom ? 0.8 : 0.3)));
        return Send(zoomNow, canSend, msg, null);
    }

    /// <summary>Adds the zoom command to <paramref name="msg"/> when it moved enough since the last one sent.</summary>
    private CameraSettings? Send(double zoomNow, bool canSend, CameraSettings? msg, double? ahead)
    {
        if (!canSend || double.IsNaN(_zoom)) return msg;
        double z = ahead is double a && !double.IsNaN(a) ? a : _zoom;
        // nothing sent yet: compare with where the camera is
        double last = double.IsNaN(_zoomSent) ? zoomNow : _zoomSent;
        if (System.Math.Abs(System.Math.Log(z / last)) < 0.005) return msg;
        // a big jump (a new fixed focal length, back from a lost subject) is made in a second and a half; a stream of
        // small steps each gets the time to the next one, so the zoom moves continuously
        double time = System.Math.Abs(System.Math.Log(z / last)) > 0.3 ? 1.5 : ZoomLeadS;
        _zoomSent = z;
        return (msg ?? new CameraSettings()) with { FocalLengthMm = _cam.WideFocal35Mm * z, ZoomTimeS = time };
    }

    /// <summary>Highest zoom at which a quarter of a second of the subject's angular motion stays within half of the half-frame.</summary>
    private double ZoomLimitForMotion(SubjectTrack track, Telemetry telemetry, double tanV)
    {
        var rel = track.Position + new Vec3(0, 0, -0.9) - telemetry.Position;
        double dist = System.Math.Max(rel.Length, 1);
        var vrel = track.Velocity - telemetry.Velocity;
        var across = vrel - rel * (Vec3.Dot(vrel, rel) / (dist * dist));
        double omega = across.Length / dist;                         // rad/s across the line of sight
        double sweep = System.Math.Min(omega * 0.25, 1.2);
        return sweep < 1e-3 ? double.PositiveInfinity : System.Math.Max(1, 0.5 * tanV / System.Math.Tan(sweep));
    }

    /// <summary>
    /// One tick. Adjusts <paramref name="gimbal"/> (the objective's gimbal target) for the framing and returns the camera
    /// settings to send now, or null.
    /// </summary>
    public CameraSettings? Update(double t, CameraSetup? setup, Telemetry telemetry, SubjectTrack? track, bool recording, ref GimbalTarget? gimbal, CameraClock clock = default)
    {
        double dt = double.IsNaN(_lastT) ? 0 : System.Math.Clamp(t - _lastT, 0, 0.5);
        _lastT = t;
        CameraSettings? msg = null;

        // a new segment or leg: send the director's settings once
        if (!Equals(setup, _setup))
        {
            _setup = setup;
            _setupSent = false;
            _intX = _intY = 0;
        }
        if (!_setupSent)
        {
            _setupSent = true;
            if (setup?.Settings is { } s0)
            {
                // the zoom is the operator's job (below): fixed focal lengths, moves and sizes alike
                msg = s0 with { FocalLengthMm = null, ZoomTimeS = null };
                if (msg == new CameraSettings()) msg = null;
            }
        }
        if (_recordSent != recording)
        {
            _recordSent = recording;
            msg = (msg ?? new CameraSettings()) with { Record = recording };
        }

        var framing = setup?.Framing;
        double zoomNow = telemetry.Camera?.ZoomRatio ?? 1;
        if (double.IsNaN(_zoom)) _zoom = zoomNow;
        bool fresh = track is { Visible: true } tr && tr.Time != _lastTrackT;
        if (fresh) _lastTrackT = track!.Value.Time;
        bool visible = track is { Visible: true };
        // lost: a designated subject the detector does not see (no subject designated: nothing to look for)
        if (visible || track is null) _lostSince = double.NaN;
        else if (double.IsNaN(_lostSince)) _lostSince = t;
        bool lost = !double.IsNaN(_lostSince) && t - _lostSince > LostZoomOutAfterS;
        // the correction limit is an angle: in frame units it grows with the zoom
        double tanH = System.Math.Tan(0.5 * _cam.HorizontalFovDeg * MathUtil.Deg2Rad), tanV = System.Math.Tan(0.5 * _cam.VerticalFovDeg * MathUtil.Deg2Rad);
        double corr = System.Math.Tan(MaxCorrectionDeg * MathUtil.Deg2Rad) * System.Math.Max(1, zoomNow);
        double limX = System.Math.Min(0.9, corr / tanH), limY = System.Math.Min(0.9, corr / tanV);

        // ---- framing: where in the frame ----
        if (framing is not null && gimbal is { Mode: GimbalMode.LookAt } g)
        {
            double dx = framing.SubjectX ?? g.FrameOffsetX, dy = framing.SubjectY ?? g.FrameOffsetY;
            if (framing.LeadRoom == true && track is SubjectTrack mv)
            {
                // the subject's motion across the frame: its velocity along the camera's right-hand direction
                double camYaw = telemetry.Attitude.Yaw + telemetry.Gimbal.YawRelRad;
                double across = -System.Math.Sin(camYaw) * mv.Velocity.X + System.Math.Cos(camYaw) * mv.Velocity.Y;
                if (System.Math.Abs(across) > 0.7) _lead = System.Math.Sign(across);
                if (_lead != 0) dx = -_lead * System.Math.Max(System.Math.Abs(dx), 0.33);
            }
            DesiredX = dx;
            DesiredY = dy;
            if (fresh && track!.Value.ImageX is double ox && track.Value.ImageY is double oy && dt > 0)
            {
                // what the camera actually shows: correct slowly for whatever the geometry gets wrong
                const double ki = 1.5;
                _intX = System.Math.Clamp(_intX + ki * (dx - ox) * dt, -limX, limX);
                _intY = System.Math.Clamp(_intY + ki * (dy - oy) * dt, -limY, limY);
            }
            else if (lost)
            {
                // nothing to correct against: let the correction fade instead of holding a stale one
                double k = System.Math.Exp(-dt / 1.0);
                _intX *= k; _intY *= k;
            }
            gimbal = g with
            {
                FrameOffsetX = System.Math.Clamp(dx + _intX, -0.95, 0.95),
                FrameOffsetY = System.Math.Clamp(dy + _intY, -0.95, 0.95),
            };
        }
        else
        {
            DesiredX = gimbal?.FrameOffsetX ?? 0;
            DesiredY = gimbal?.FrameOffsetY ?? 0;
        }

        // ---- the zoom ----
        bool canSend = t - _lastSend >= MinSendIntervalS;
        msg = Zoom(t, dt, setup, framing, telemetry, track, fresh, lost, zoomNow, tanV, clock, canSend, msg);

        // ---- focus on the subject ----
        if (canSend && setup?.Settings?.Focus == FocusMode.Subject && track is SubjectTrack ft)
        {
            // the subject's centre a moment ahead (the time the message and the focus motor take)
            var centre = ft.Position + new Vec3(0, 0, -0.9) + ft.Velocity * 0.15;
            double d = (centre - telemetry.Position).Length;
            if (double.IsNaN(_focusSent) || System.Math.Abs(d - _focusSent) > 0.03 * d)
            {
                msg = (msg ?? new CameraSettings()) with { FocusDistanceM = d };
                _focusSent = d;
            }
        }

        if (msg is not null) _lastSend = t;
        return msg;
    }
}
