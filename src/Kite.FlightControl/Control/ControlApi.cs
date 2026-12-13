using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.FlightControl.Control;

// Cascade:  PositionController (outer, 50 Hz) -> AttitudeController -> RateController -> ControlAllocator (500 Hz)

/// <summary>
/// Smooth reference produced by the guidance layer for the position controller. NED.
/// When <see cref="HorizontalPositionActive"/> is false the horizontal position error is ignored and only
/// horizontal velocity (+ acceleration feed-forward) is tracked; likewise for the vertical axis.
/// </summary>
public readonly record struct PositionReference(
    Vec3 Position,
    Vec3 Velocity,
    Vec3 Acceleration,
    double Yaw,
    double YawRate,
    bool HorizontalPositionActive = true,
    bool VerticalPositionActive = true);

/// <summary>Output of the position controller: desired attitude (body to NED), collective thrust (N) and yaw-rate feed-forward.</summary>
public readonly record struct AttitudeThrustSetpoint(Quat Attitude, double ThrustN, double YawRateFeedForward);

/// <summary>
/// Quaternion attitude controller (PX4 structure): the tilt (thrust direction) error is corrected first and the yaw
/// error is blended in with <see cref="ControlGains.YawWeight"/>. Output: body-rate setpoint (rad/s).
/// </summary>
public sealed class AttitudeController
{
    private readonly Vec3 _gain;
    private readonly double _yawWeight;
    private readonly double _maxRp, _maxYaw;

    public AttitudeController(ControlGains gains, OperationalLimits limits)
    {
        _yawWeight = MathUtil.Clamp(gains.YawWeight, 0.01, 1.0);
        _gain = new Vec3(gains.AttitudePRoll, gains.AttitudePPitch, gains.AttitudePYaw / _yawWeight);
        _maxRp = gains.MaxRollPitchRateDegPerSec * MathUtil.Deg2Rad;
        _maxYaw = System.Math.Max(limits.MaxYawRateDeg, gains.MinYawRateLimitDegPerSec) * gains.YawRateLimitFactor * MathUtil.Deg2Rad;
    }

    public Vec3 Update(Quat attitudeSetpoint, Quat attitude, double yawRateFeedForward)
    {
        var q = attitude.Normalized();
        var qd = attitudeSetpoint.Normalized();
        var ez = q.Rotate(Vec3.UnitZ);
        var ezd = qd.Rotate(Vec3.UnitZ);
        var qdRed = Quat.FromTwoVectors(ez, ezd) * q;

        if (System.Math.Abs(qdRed.X) > 1 - 1e-5 || System.Math.Abs(qdRed.Y) > 1 - 1e-5)
        {
            qdRed = qd; // full flip: no tilt priority possible
        }
        else
        {
            var mix = (qdRed.Inverse() * qd).Canonical();
            double w = MathUtil.Clamp(mix.W, -1, 1), z = MathUtil.Clamp(mix.Z, -1, 1);
            qd = qdRed * new Quat(System.Math.Cos(_yawWeight * System.Math.Acos(w)), 0, 0, System.Math.Sin(_yawWeight * System.Math.Asin(z)));
        }

        var qe = (q.Inverse() * qd).Canonical();
        var eq = 2.0 * new Vec3(qe.X, qe.Y, qe.Z);
        var rate = Vec3.Mul(eq, _gain);
        if (double.IsFinite(yawRateFeedForward)) rate += q.InverseRotate(Vec3.UnitZ) * yawRateFeedForward;
        return new Vec3(
            MathUtil.Clamp(rate.X, -_maxRp, _maxRp),
            MathUtil.Clamp(rate.Y, -_maxRp, _maxRp),
            MathUtil.Clamp(rate.Z, -_maxYaw, _maxYaw));
    }
}

/// <summary>Body-rate PID in angular-acceleration units (D on measurement, filtered) producing a torque command in N m.</summary>
public sealed class RateController
{
    private readonly ControlGains _g;
    private readonly Vec3 _inertia;
    private readonly LowPass2pVec3 _dFilter;
    private readonly double _iErrScale;
    private Vec3 _integral;
    private Vec3 _prevRate;
    private bool _hasPrev;

    public RateController(ControlGains gains, AirframeSpec model, double sampleRateHz)
    {
        _g = gains;
        _inertia = model.Inertia;
        _dFilter = new LowPass2pVec3(sampleRateHz, gains.RateDTermCutoffHz);
        _iErrScale = gains.RateIntegratorErrorScaleDegPerSec * MathUtil.Deg2Rad;
    }

    public Vec3 Integral => _integral;

    /// <param name="freezeIntegrator">True on the ground or when the allocator saturated, to avoid wind-up.</param>
    public Vec3 Update(Vec3 rateSetpoint, Vec3 measuredRate, double dt, bool freezeIntegrator)
    {
        if (!(dt > 0) || !rateSetpoint.IsFinite || !measuredRate.IsFinite) return Vec3.Zero;
        var e = rateSetpoint - measuredRate;
        Vec3 rateDot = Vec3.Zero;
        if (_hasPrev) rateDot = _dFilter.Update((measuredRate - _prevRate) / dt);
        _prevRate = measuredRate;
        _hasPrev = true;

        if (!freezeIntegrator)
        {
            Vec3 Scale(Vec3 err) => new(IFactor(err.X), IFactor(err.Y), IFactor(err.Z));
            var inc = Vec3.Mul(Vec3.Mul(_g.RateI, e), Scale(e)) * dt;
            var lim = _g.RateIntegratorLimit;
            _integral = new Vec3(
                MathUtil.Clamp(_integral.X + inc.X, -lim.X, lim.X),
                MathUtil.Clamp(_integral.Y + inc.Y, -lim.Y, lim.Y),
                MathUtil.Clamp(_integral.Z + inc.Z, -lim.Z, lim.Z));
        }

        var alpha = Vec3.Mul(_g.RateP, e) + _integral - Vec3.Mul(_g.RateD, rateDot);
        var torque = Vec3.Mul(_inertia, alpha) + Vec3.Cross(measuredRate, Vec3.Mul(_inertia, measuredRate));
        return torque;
    }

    private double IFactor(double err)
    {
        double r = err / _iErrScale;
        return System.Math.Max(0.0, 1.0 - r * r);
    }

    public void Reset()
    {
        _integral = Vec3.Zero;
        _hasPrev = false;
        _dFilter.Reset(Vec3.Zero);
    }
}

/// <summary>Result of one allocation.</summary>
public readonly record struct AllocationResult(bool Saturated, Vec3 AchievedTorqueNm, double AchievedThrustN);

/// <summary>
/// Maps a desired body torque (N m) and collective thrust (N) to normalised motor commands using the airframe's
/// motor geometry (pseudo-inverse of the effectiveness matrix). Saturation priority: roll/pitch first, then
/// collective thrust, then yaw (yaw only uses the remaining headroom).
/// </summary>
public sealed class ControlAllocator
{
    private readonly int _n;
    private readonly double[,] _b;      // 4 x n effectiveness: [roll, pitch, yaw, thrust] = B u
    private readonly double[,] _pinv;   // n x 4
    private readonly double[] _uRp, _uT, _uY, _u;

    public ControlAllocator(AirframeSpec model)
    {
        _n = System.Math.Min(model.Motors.Length, MotorOutputs.Count);
        _b = new double[4, _n];
        for (int i = 0; i < _n; i++)
        {
            var m = model.Motors[i];
            double f = m.MaxThrustN;
            _b[0, i] = -m.PositionBody.Y * f;
            _b[1, i] = m.PositionBody.X * f;
            _b[2, i] = m.YawTorqueSign * model.TorqueToThrust * f;
            _b[3, i] = f;
        }
        // pinv = B^T (B B^T)^-1
        var bbt = new double[4, 4];
        for (int r = 0; r < 4; r++)
            for (int c = 0; c < 4; c++)
            {
                double s = 0;
                for (int k = 0; k < _n; k++) s += _b[r, k] * _b[c, k];
                bbt[r, c] = s;
            }
        if (!MathUtil.TryInvert(bbt, out var inv)) throw new ArgumentException("motor layout cannot control roll, pitch, yaw and thrust", nameof(model));
        _pinv = new double[_n, 4];
        for (int i = 0; i < _n; i++)
            for (int c = 0; c < 4; c++)
            {
                double s = 0;
                for (int k = 0; k < 4; k++) s += _b[k, i] * inv[k, c];
                _pinv[i, c] = s;
            }
        _uRp = new double[_n]; _uT = new double[_n]; _uY = new double[_n]; _u = new double[_n];
    }

    /// <param name="minCommand">Lowest normalised command per motor (idle while armed in flight).</param>
    public MotorOutputs Allocate(Vec3 torqueNm, double thrustN, double minCommand, out AllocationResult result)
    {
        bool saturated = false;
        if (!torqueNm.IsFinite) torqueNm = Vec3.Zero;
        if (!double.IsFinite(thrustN)) thrustN = 0;
        double lo = MathUtil.Clamp(minCommand, 0, 0.5), hi = 1.0;

        for (int i = 0; i < _n; i++)
        {
            _uRp[i] = _pinv[i, 0] * torqueNm.X + _pinv[i, 1] * torqueNm.Y;
            _uT[i] = _pinv[i, 3] * thrustN;
            _uY[i] = _pinv[i, 2] * torqueNm.Z;
        }

        // 1. roll/pitch must fit in the available span; scale them if not.
        double rpMin = double.MaxValue, rpMax = double.MinValue;
        for (int i = 0; i < _n; i++) { rpMin = System.Math.Min(rpMin, _uRp[i]); rpMax = System.Math.Max(rpMax, _uRp[i]); }
        double span = rpMax - rpMin;
        if (span > hi - lo)
        {
            double s = (hi - lo) / span;
            for (int i = 0; i < _n; i++) _uRp[i] *= s;
            rpMin *= s; rpMax *= s;
            saturated = true;
        }

        // 2. collective: shift (uniform for identical motors) so everything fits.
        double shift = 0;
        double uMin = double.MaxValue, uMax = double.MinValue;
        for (int i = 0; i < _n; i++)
        {
            _u[i] = _uRp[i] + _uT[i];
            uMin = System.Math.Min(uMin, _u[i]);
            uMax = System.Math.Max(uMax, _u[i]);
        }
        if (uMax > hi) { shift = hi - uMax; saturated = true; }
        else if (uMin < lo) { shift = lo - uMin; saturated = true; }
        for (int i = 0; i < _n; i++) _u[i] += shift;

        // 3. yaw with the remaining headroom.
        double k = 1.0;
        for (int i = 0; i < _n; i++)
        {
            double y = _uY[i];
            if (y > 1e-12) k = System.Math.Min(k, System.Math.Max(0, (hi - _u[i]) / y));
            else if (y < -1e-12) k = System.Math.Min(k, System.Math.Max(0, (lo - _u[i]) / y));
        }
        if (k < 1.0) saturated = true;

        var outp = new MotorOutputs();
        double tx = 0, ty = 0, tz = 0, t = 0;
        for (int i = 0; i < _n; i++)
        {
            double u = MathUtil.Clamp(_u[i] + k * _uY[i], lo, hi);
            outp[i] = u;
            tx += _b[0, i] * u; ty += _b[1, i] * u; tz += _b[2, i] * u; t += _b[3, i] * u;
        }
        result = new AllocationResult(saturated, new Vec3(tx, ty, tz), t);
        return outp;
    }

    /// <summary>Effectiveness of motor command <paramref name="motor"/> on axis <paramref name="axis"/> (0 roll, 1 pitch, 2 yaw, 3 thrust).</summary>
    public double Effectiveness(int axis, int motor) => _b[axis, motor];
}

/// <summary>
/// Computes gimbal angle commands from a <see cref="GimbalTarget"/> and the vehicle state: resolves LookAt with
/// frame offsets, clamps to <see cref="CameraSpec"/> limits and applies a rate limit for smooth footage.
/// </summary>
public sealed class GimbalController
{
    private readonly CameraSpec _cam;
    private readonly double _tanH, _tanV;
    private double _pitch, _yaw, _pitchRate, _yawRate;
    // pan is shaped in WORLD yaw, so the drone turning does not swing the picture; the target's own rate is fed forward
    private double _yawWorld = double.NaN;
    private double _pitchTarget = double.NaN, _yawTarget = double.NaN, _pitchTargetRate, _yawTargetRate;
    /// <summary>Bandwidth of the command shaping (Hz): smooth, film-like camera moves without steps.</summary>
    public double SmoothingHz { get; init; } = 1.5;
    private GimbalTarget? _last;

    public GimbalController(CameraSpec camera)
    {
        _cam = camera;
        _tanH = System.Math.Tan(0.5 * camera.HorizontalFovDeg * MathUtil.Deg2Rad);
        _tanV = System.Math.Tan(0.5 * camera.VerticalFovDeg * MathUtil.Deg2Rad);
    }

    public GimbalCommand Current => new(_pitch, _yaw);

    /// <summary>Current zoom (1 = wide): a frame offset is a fraction of the field of view, which zoom narrows.</summary>
    public double ZoomRatio { get; set; } = 1;

    /// <param name="target">Null = keep the last target.</param>
    /// <param name="limited">True if the request had to be clamped by a mechanical limit.</param>
    public GimbalCommand Update(GimbalTarget? target, in VehicleState state, double dt, out bool limited)
    {
        limited = false;
        var t = target ?? _last;
        _last = t;
        if (t is null) return Current;

        double pitchDes, yawRelDes;
        if (t.Mode == GimbalMode.LookAt && t.LookAt.IsFinite)
        {
            double fx = MathUtil.Clamp(t.FrameOffsetX, -1, 1), fy = MathUtil.Clamp(t.FrameOffsetY, -1, 1);
            double z = System.Math.Max(1, double.IsFinite(ZoomRatio) ? ZoomRatio : 1);
            (pitchDes, double camYaw) = SolveAim(t.LookAt - state.Position, fx * _tanH / z, fy * _tanV / z);
            yawRelDes = MathUtil.WrapPi(camYaw - state.Yaw);
            if ((t.LookAt - state.Position).HorizontalLength < 0.5) yawRelDes = _yaw;
        }
        else
        {
            pitchDes = t.PitchRad;
            yawRelDes = MathUtil.WrapPi(t.YawRelRad);
        }
        if (!double.IsFinite(pitchDes)) pitchDes = _pitch;
        if (!double.IsFinite(yawRelDes)) yawRelDes = _yaw;

        double pMin = _cam.MinPitchDeg * MathUtil.Deg2Rad, pMax = _cam.MaxPitchDeg * MathUtil.Deg2Rad;
        double yMax = _cam.MaxYawRelDeg * MathUtil.Deg2Rad;
        if (pitchDes < pMin || pitchDes > pMax || System.Math.Abs(yawRelDes) > yMax) limited = true;
        pitchDes = MathUtil.Clamp(pitchDes, pMin, pMax);
        yawRelDes = MathUtil.Clamp(yawRelDes, -yMax, yMax);

        // Critically damped 2nd-order shaping with a rate limit: a jump in the target is followed smoothly, without
        // overshoot. The target's own rate is fed forward, so a steadily turning line of sight (a subject crossing,
        // a car cornering) is tracked without lag, which matters once the camera is zoomed in. Pan is shaped in world
        // yaw: when the drone turns, the picture does not swing with it.
        double maxRate = _cam.MaxRateDegPerSec * MathUtil.Deg2Rad, h = System.Math.Max(dt, 0), wn = MathUtil.TwoPi * SmoothingHz;
        if (double.IsNaN(_yawWorld)) _yawWorld = MathUtil.WrapPi(state.Yaw + _yaw);
        double yawWorldDes = MathUtil.WrapPi(state.Yaw + yawRelDes);
        TargetRate(ref _pitchTarget, ref _pitchTargetRate, pitchDes, h, maxRate);
        TargetRate(ref _yawTarget, ref _yawTargetRate, yawWorldDes, h, maxRate);
        void Shape(ref double x, ref double v, double target, double targetRate)
        {
            v += (MathUtil.WrapPi(target - x) * wn * wn + 2 * wn * (targetRate - v)) * h;
            v = MathUtil.Clamp(v, -maxRate, maxRate);
            x += v * h;
        }
        Shape(ref _pitch, ref _pitchRate, pitchDes, _pitchTargetRate);
        Shape(ref _yawWorld, ref _yawRate, yawWorldDes, _yawTargetRate);
        _yawWorld = MathUtil.WrapPi(_yawWorld);
        _pitch = MathUtil.Clamp(_pitch, pMin, pMax);
        double rel = MathUtil.WrapPi(_yawWorld - state.Yaw);
        if (System.Math.Abs(rel) > yMax) { rel = MathUtil.Clamp(rel, -yMax, yMax); _yawWorld = MathUtil.WrapPi(state.Yaw + rel); }
        _yaw = rel;
        return Current;
    }

    /// <summary>Smoothed rate of a target angle (rad/s) for feed-forward; jumps (a new target) are not counted as motion.</summary>
    private static void TargetRate(ref double prev, ref double rate, double target, double h, double maxRate)
    {
        if (double.IsNaN(prev) || !(h > 0)) { prev = target; rate = 0; return; }
        double d = MathUtil.WrapPi(target - prev);
        prev = target;
        if (System.Math.Abs(d) > 5 * MathUtil.Deg2Rad) { rate = 0; return; }
        double raw = MathUtil.Clamp(d / h, -maxRate, maxRate);
        // targets arrive in steps (objectives at 10-20 Hz): average over 0.4 s so the steps do not shake the camera
        rate += (raw - rate) * System.Math.Min(1, h / 0.4);
    }

    /// <summary>
    /// Exact pitch and world yaw of a roll-free camera (attitude Rz(yaw) Ry(pitch)) so that the world direction
    /// <paramref name="toPoint"/> appears at image tangents (a, b) = (x tan(HFOV/2), y tan(VFOV/2)).
    /// </summary>
    public static (double Pitch, double Yaw) SolveAim(Vec3 toPoint, double a, double b)
    {
        var u = toPoint.Normalized();
        var d = new Vec3(1, a, b).Normalized();
        // vertical: u_z = -dx sin(p) + dz cos(p) = R cos(p + phi)
        double r = System.Math.Sqrt(d.X * d.X + d.Z * d.Z);
        double phi = System.Math.Atan2(d.X, d.Z);
        double c = System.Math.Acos(MathUtil.Clamp(u.Z / r, -1, 1));
        double approx = System.Math.Atan2(-u.Z, u.HorizontalLength) + System.Math.Atan(b);
        double best = double.NaN;
        foreach (double p in new[] { c - phi, -c - phi })
        {
            double pw = MathUtil.WrapPi(p);
            double vx = d.X * System.Math.Cos(pw) + d.Z * System.Math.Sin(pw);
            if (vx <= 0) continue;
            if (double.IsNaN(best) || System.Math.Abs(pw - approx) < System.Math.Abs(best - approx)) best = pw;
        }
        if (double.IsNaN(best)) best = approx;
        double hx = d.X * System.Math.Cos(best) + d.Z * System.Math.Sin(best);
        double yaw = System.Math.Atan2(u.Y, u.X) - System.Math.Atan2(d.Y, hx);
        return (best, MathUtil.WrapPi(yaw));
    }

    /// <summary>Forgets the target and returns the camera towards a neutral forward view.</summary>
    public void SetNeutral(double pitchRad = -0.2)
    {
        _last = GimbalTarget.Angles(pitchRad, 0);
        _yawWorld = _pitchTarget = _yawTarget = double.NaN;
    }
}
