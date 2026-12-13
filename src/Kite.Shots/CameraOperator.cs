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
/// <item>zooms so the subject has the requested height in the frame;</item>
/// <item>in "subject" focus, keeps sending the subject's distance so it stays sharp.</item>
/// </list>
/// It only uses what a real vision pipeline has: the detections (<see cref="SubjectTrack"/> with its image box) and
/// the drone's telemetry. Messages are rate-limited to 5 per second.
/// </summary>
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
    public CameraSettings? Update(double t, CameraSetup? setup, Telemetry telemetry, SubjectTrack? track, bool recording, ref GimbalTarget? gimbal)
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
                // when the framing drives the zoom, the operator sets the focal length itself
                msg = setup.Framing?.SubjectHeight is not null ? s0 with { FocalLengthMm = null } : s0;
                if (s0.FocalLengthMm is double fl) _zoom = System.Math.Clamp(fl / _cam.WideFocal35Mm, 1, _cam.MaxZoom);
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
        if (visible) _lostSince = double.NaN;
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

        // ---- framing: how big (zoom) ----
        DesiredHeight = framing?.SubjectHeight;
        if (lost && dt > 0)
        {
            // the subject is gone: widen (halving the zoom every half second) so the detector can find it again
            _zoom = System.Math.Max(1, _zoom * System.Math.Pow(0.5, dt / 0.5));
        }
        else if (framing?.SubjectHeight is double h && fresh && track!.Value.ImageHeight is double m && m > 0.004 && dt > 0)
        {
            double target = System.Math.Clamp(zoomNow * h / m, 1, System.Math.Max(1, _cam.MaxZoom));
            // a subject sweeping across the view (passing close, crossing fast) cannot be held on a long lens: limit the zoom
            // so that what the gimbal cannot anticipate (about a quarter of a second of motion) stays inside the frame
            target = System.Math.Min(target, ZoomLimitForMotion(track.Value, telemetry, tanV));
            // close to the edge of the frame: widen before it escapes
            if (track.Value.ImageX is double ex && track.Value.ImageY is double ey && System.Math.Max(System.Math.Abs(ex), System.Math.Abs(ey)) > 0.75)
                target = System.Math.Min(target, zoomNow * 0.7);
            double a = System.Math.Min(1, dt / 1.0);
            _zoom = System.Math.Exp(System.Math.Log(_zoom) + a * (System.Math.Log(target) - System.Math.Log(_zoom)));
        }
        bool canSend = t - _lastSend >= MinSendIntervalS;
        if (canSend && (framing?.SubjectHeight is not null || lost) && (double.IsNaN(_zoomSent) || System.Math.Abs(System.Math.Log(_zoom / _zoomSent)) > 0.02))
        {
            msg = (msg ?? new CameraSettings()) with { FocalLengthMm = _cam.WideFocal35Mm * _zoom };
            _zoomSent = _zoom;
        }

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
