using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Simulation;

/// <summary>
/// Mechanical 3-axis gimbal: yaw joint on the airframe, then roll, then pitch (the usual camera-drone order).
/// Its own controller keeps the camera level and pointed as commanded, but with finite motor bandwidth, joint rate
/// and travel limits, so fast airframe rotations and vibration partly reach the picture, as on a real gimbal.
/// </summary>
public sealed record GimbalSpec
{
    /// <summary>When true the camera follows the command perfectly (no dynamics, no vibration).</summary>
    public bool Ideal { get; init; }
    /// <summary>Closed-loop bandwidth of each joint's stabilisation loop (Hz). Brushless gimbals: 10-30 Hz.</summary>
    public double BandwidthHz { get; init; } = 15;
    public double DampingRatio { get; init; } = 0.8;
    /// <summary>Maximum joint speed (deg/s) available to fight airframe motion.</summary>
    public double MaxJointRateDegPerSec { get; init; } = 400;
    public double YawTravelDeg { get; init; } = 160;
    public double RollTravelDeg { get; init; } = 40;
    public double PitchMinDeg { get; init; } = -110;
    public double PitchMaxDeg { get; init; } = 35;
    /// <summary>Angular jitter of the camera at full motor thrust after the rubber dampers (deg, 1 sigma per axis).</summary>
    public double VibrationStdDeg { get; init; } = 0.06;
    /// <summary>Correlation time of the vibration (s); about 1/(2 pi f) for the dominant frequency.</summary>
    public double VibrationTimeConstantS { get; init; } = 0.006;
    /// <summary>Camera optical centre in the body frame (m).</summary>
    public Vec3 MountOffsetBody { get; init; } = new(0.06, 0, 0.11);

    public static GimbalSpec Default { get; } = new();
    public static GimbalSpec Perfect { get; } = new() { Ideal = true };
}

/// <summary>Simulated gimbal: command slewing, inverse kinematics, joint dynamics with rate feed-forward, limits, vibration.</summary>
public sealed class GimbalSim
{
    private readonly GimbalSpec _spec;
    private readonly CameraSpec _cam;
    private readonly GaussianRandom _rng;
    private double _cmdPitch, _cmdYawRel;
    private Vec3 _j, _jRate;          // joints (yaw, roll, pitch)
    private Vec3 _prevTarget;
    private bool _init;
    private Vec3 _vib;

    public GimbalSim(GimbalSpec spec, CameraSpec camera, int seed)
    {
        _spec = spec;
        _cam = camera;
        _rng = new GaussianRandom(seed);
    }

    /// <summary>True camera attitude (camera FRD to NED), including residual motion and vibration.</summary>
    public Quat CameraAttitude { get; private set; } = Quat.Identity;
    /// <summary>Joint angles (yaw, roll, pitch) in rad.</summary>
    public Vec3 Joints => _j;
    /// <summary>True when a joint is at its travel limit (stabilisation lost on that axis).</summary>
    public bool AtLimit { get; private set; }

    /// <summary>Stabilised angles as reported by the gimbal: camera pitch and roll in the world, pan relative to the nose.</summary>
    public GimbalState State(Quat body)
    {
        var e = CameraAttitude.ToEuler();
        return new GimbalState(e.Y, MathUtil.WrapPi(e.Z - body.Yaw), e.X);
    }

    /// <summary>Joint angles (yaw, roll, pitch) that give camera attitude <paramref name="relative"/> = body^-1 * camera.</summary>
    public static Vec3 InverseKinematics(Quat relative)
    {
        var r = relative.ToMatrix();
        double roll = System.Math.Asin(MathUtil.Clamp(r.M21, -1, 1));
        double yaw = System.Math.Atan2(-r.M01, r.M11);
        double pitch = System.Math.Atan2(-r.M20, r.M22);
        return new Vec3(yaw, roll, pitch);
    }

    public static Quat ForwardKinematics(Vec3 joints) =>
        Quat.FromAxisAngle(Vec3.UnitZ, joints.X) * Quat.FromAxisAngle(Vec3.UnitX, joints.Y) * Quat.FromAxisAngle(Vec3.UnitY, joints.Z);

    public void Step(double h, Quat body, GimbalCommand cmd, double thrustFraction)
    {
        // 1. the commanded (stabilised) angles slew at the camera's pan/tilt rate limit, within the camera limits
        double slew = _cam.MaxRateDegPerSec * MathUtil.Deg2Rad * h;
        double pc = MathUtil.Clamp(cmd.PitchRad, _cam.MinPitchDeg * MathUtil.Deg2Rad, _cam.MaxPitchDeg * MathUtil.Deg2Rad);
        double yc = MathUtil.Clamp(MathUtil.WrapPi(cmd.YawRelRad), -_cam.MaxYawRelDeg * MathUtil.Deg2Rad, _cam.MaxYawRelDeg * MathUtil.Deg2Rad);
        if (double.IsFinite(pc)) _cmdPitch = MathUtil.MoveTowards(_cmdPitch, pc, slew);
        if (double.IsFinite(yc)) _cmdYawRel = MathUtil.MoveTowards(_cmdYawRel, yc, slew);

        // 2. desired camera attitude: level horizon, pitch in the world, pan relative to the nose (follow mode)
        var desired = Frames.CameraAttitude(body.Yaw, _cmdPitch, _cmdYawRel);
        var target = InverseKinematics(body.Inverse() * desired);
        if (!_init) { _j = target; _prevTarget = target; _init = true; }
        // unwrap the yaw target next to the current joint value
        target = target.WithX(_j.X + MathUtil.WrapPi(target.X - _j.X));

        if (_spec.Ideal)
        {
            _j = target;
            _jRate = Vec3.Zero;
        }
        else
        {
            // 3. each joint: 2nd-order loop with rate feed-forward (the gimbal IMU measures the airframe motion)
            var targetRate = h > 0 ? new Vec3(MathUtil.WrapPi(target.X - _prevTarget.X), target.Y - _prevTarget.Y, target.Z - _prevTarget.Z) / h : Vec3.Zero;
            double wn = MathUtil.TwoPi * _spec.BandwidthHz, z = _spec.DampingRatio;
            var acc = (target - _j) * (wn * wn) + (targetRate - _jRate) * (2 * z * wn);
            _jRate += acc * h;
            double maxRate = _spec.MaxJointRateDegPerSec * MathUtil.Deg2Rad;
            _jRate = new Vec3(MathUtil.Clamp(_jRate.X, -maxRate, maxRate), MathUtil.Clamp(_jRate.Y, -maxRate, maxRate), MathUtil.Clamp(_jRate.Z, -maxRate, maxRate));
            _j += _jRate * h;
        }
        _prevTarget = target;

        // 4. travel limits
        double yl = _spec.YawTravelDeg * MathUtil.Deg2Rad, rl = _spec.RollTravelDeg * MathUtil.Deg2Rad;
        double pmin = _spec.PitchMinDeg * MathUtil.Deg2Rad, pmax = _spec.PitchMaxDeg * MathUtil.Deg2Rad;
        var lim = new Vec3(MathUtil.Clamp(_j.X, -yl, yl), MathUtil.Clamp(_j.Y, -rl, rl), MathUtil.Clamp(_j.Z, pmin, pmax));
        AtLimit = lim != _j;
        if (AtLimit) { _j = lim; _jRate = Vec3.Zero; }

        // 5. vibration through the dampers (band-limited noise, grows with motor thrust)
        if (!_spec.Ideal && _spec.VibrationStdDeg > 0)
        {
            double phi = System.Math.Exp(-h / _spec.VibrationTimeConstantS);
            double k = System.Math.Sqrt(1 - phi * phi) * _spec.VibrationStdDeg * MathUtil.Deg2Rad * MathUtil.Clamp01(thrustFraction);
            _vib = _vib * phi + _rng.NextGaussianVec3(k);
        }
        else _vib = Vec3.Zero;

        CameraAttitude = (body * ForwardKinematics(_j) * Quat.FromRotationVector(_vib)).Normalized();
    }
}

/// <summary>
/// Gyro-based electronic image stabilisation (EIS), as done by the camera or the video pipeline: the output is a crop
/// of the sensor image, re-pointed along a smoothed, horizon-levelled version of the camera attitude. The crop margin
/// bounds how much residual motion can be removed.
/// </summary>
public sealed class ElectronicStabilizer
{
    private readonly AttitudeTracker _smooth;
    private readonly double _budgetH, _budgetV, _budgetRoll;

    /// <param name="cropFraction">Fraction of the image width/height given up to stabilisation (0.1 = 10 %).</param>
    /// <param name="cutoffHz">Motions slower than this are kept (they are camera moves); faster ones are removed.</param>
    public ElectronicStabilizer(CameraSpec camera, double cropFraction = 0.1, double cutoffHz = 1.0, double rollBudgetDeg = 3)
    {
        Camera = camera;
        CropFraction = cropFraction;
        _smooth = new AttitudeTracker(cutoffHz);
        double th = System.Math.Tan(0.5 * camera.HorizontalFovDeg * MathUtil.Deg2Rad), tv = th / camera.AspectRatio;
        _budgetH = System.Math.Atan(th) - System.Math.Atan(th * (1 - cropFraction));
        _budgetV = System.Math.Atan(tv) - System.Math.Atan(tv * (1 - cropFraction));
        _budgetRoll = rollBudgetDeg * MathUtil.Deg2Rad;
    }

    public CameraSpec Camera { get; }
    public double CropFraction { get; }
    public bool Enabled { get; set; } = true;
    /// <summary>Attitude of the stabilised (virtual) camera.</summary>
    public Quat Output { get; private set; } = Quat.Identity;
    /// <summary>Horizontal field of view of the stabilised output (deg).</summary>
    public double OutputHorizontalFovDeg => 2 * System.Math.Atan(System.Math.Tan(0.5 * Camera.HorizontalFovDeg * MathUtil.Deg2Rad) * (1 - CropFraction)) * MathUtil.Rad2Deg;
    public double OutputVerticalFovDeg => 2 * System.Math.Atan(System.Math.Tan(0.5 * Camera.VerticalFovDeg * MathUtil.Deg2Rad) * (1 - CropFraction)) * MathUtil.Rad2Deg;
    /// <summary>True when the residual exceeded the crop margin on the last update.</summary>
    public bool Saturated { get; private set; }

    public Quat Update(Quat actual, double dt)
    {
        var smooth = _smooth.Update(actual, dt);
        if (!Enabled) { Output = actual; Saturated = false; return actual; }

        // horizon lock: the virtual camera keeps zero roll
        var e = smooth.ToEuler();
        var target = Quat.FromEuler(0, e.Y, e.Z);

        // correction in the camera frame, limited by the crop margin
        var r = (actual.Inverse() * target).ToRotationVector();
        var rc = new Vec3(MathUtil.Clamp(r.X, -_budgetRoll, _budgetRoll), MathUtil.Clamp(r.Y, -_budgetV, _budgetV), MathUtil.Clamp(r.Z, -_budgetH, _budgetH));
        Saturated = rc != r;
        Output = (actual * Quat.FromRotationVector(rc)).Normalized();
        if (Saturated) _smooth.Reset(Output, keepRate: true); // the crop window hit the border: follow the camera
        return Output;
    }
}

/// <summary>
/// Footage-quality statistics of a camera attitude stream: jitter (angle between the camera and a 3 Hz tracking filter
/// that follows intentional pans without lag, i.e. the shake you would see) and horizon tilt.
/// </summary>
public sealed class FootageQuality
{
    /// <summary>Motion faster than this counts as shake (slower motion is camera work).</summary>
    public const double ShakeBandHz = 3.0;
    private readonly AttitudeTracker _ref = new(ShakeBandHz);
    private double _sumJ2, _sumR2, _maxJ;
    private long _n;

    public void Reset() { _sumJ2 = _sumR2 = _maxJ = 0; _n = 0; }

    public void Add(Quat camera, double dt)
    {
        if (!_ref.Initialised) { _ref.Update(camera, dt); return; }
        var reference = _ref.Update(camera, dt);
        double j = Quat.AngleBetween(reference, camera) * MathUtil.Rad2Deg;
        double roll = camera.ToEuler().X * MathUtil.Rad2Deg;
        _sumJ2 += j * j; _sumR2 += roll * roll; _maxJ = System.Math.Max(_maxJ, j); _n++;
    }

    public double JitterRmsDeg => _n > 0 ? System.Math.Sqrt(_sumJ2 / _n) : 0;
    public double JitterMaxDeg => _maxJ;
    public double HorizonRmsDeg => _n > 0 ? System.Math.Sqrt(_sumR2 / _n) : 0;
}

/// <summary>
/// Critically damped second-order attitude tracking filter: follows constant-rate rotations (pans) without lag and
/// removes motion faster than <c>cutoffHz</c>.
/// </summary>
public sealed class AttitudeTracker
{
    private readonly double _wn;
    private Quat _q;
    private Vec3 _w;

    public AttitudeTracker(double cutoffHz) => _wn = MathUtil.TwoPi * cutoffHz;

    public bool Initialised { get; private set; }
    public Quat Value => _q;

    public void Reset(Quat q, bool keepRate = false)
    {
        _q = q;
        if (!keepRate) _w = Vec3.Zero;
        Initialised = true;
    }

    public Quat Update(Quat measured, double dt)
    {
        if (!Initialised) { Reset(measured); return _q; }
        _q = (Quat.FromRotationVector(_w * dt) * _q).Normalized();
        var e = (measured * _q.Inverse()).ToRotationVector(); // world-frame error
        _w += e * (_wn * _wn * dt);
        _q = (Quat.FromRotationVector(e * System.Math.Min(1.0, 2 * _wn * dt)) * _q).Normalized();
        return _q;
    }
}
