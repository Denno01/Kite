using Kite.Core.Math;

namespace Kite.Core.Vehicle;

/// <summary>
/// One rotor. <see cref="YawTorqueSign"/> is the sign of the reaction torque the motor produces on the body about
/// the body +Z (down) axis: a propeller spinning COUNTER-clockwise seen from above pushes the body clockwise,
/// i.e. +1. Yaw reaction torque of motor i = YawTorqueSign_i * TorqueToThrust * thrust_i.
/// </summary>
public sealed record MotorSpec(Vec3 PositionBody, int YawTorqueSign, double MaxThrustN);

/// <summary>
/// Physical description of the multicopter. The SIMULATOR uses one instance as ground truth; the FLY-BY-WIRE
/// receives its own (possibly imperfect) copy as its internal model. Validation can perturb the truth to test
/// robustness (e.g. +20% mass).
/// </summary>
public sealed record AirframeSpec
{
    public double MassKg { get; init; } = 1.6;
    /// <summary>Principal moments of inertia (Ixx, Iyy, Izz) in body FRD, kg m^2.</summary>
    public Vec3 Inertia { get; init; } = new(0.015, 0.015, 0.027);
    public MotorSpec[] Motors { get; init; } = QuadX(0.25, 12.0);
    /// <summary>Ratio of propeller reaction torque to thrust (m). Typical 0.01-0.02.</summary>
    public double TorqueToThrust { get; init; } = 0.016;
    /// <summary>First-order time constant of motor thrust response (s).</summary>
    public double MotorTimeConstant { get; init; } = 0.03;
    /// <summary>Normalised command that keeps the motors spinning at idle while armed.</summary>
    public double IdleCommand { get; init; } = 0.05;
    /// <summary>Linear (rotor) drag coefficients in body frame, N per (m/s).</summary>
    public Vec3 LinearDrag { get; init; } = new(0.25, 0.25, 0.35);
    /// <summary>Quadratic drag as Cd*A (m^2) per body axis.</summary>
    public Vec3 QuadraticDragArea { get; init; } = new(0.035, 0.035, 0.09);
    /// <summary>Rotational damping, N m per (rad/s).</summary>
    public Vec3 AngularDamping { get; init; } = new(0.004, 0.004, 0.006);

    public double TotalMaxThrustN => Motors.Sum(m => m.MaxThrustN);
    public double HoverThrustN => MassKg * Frames.Gravity;
    public double ThrustToWeight => TotalMaxThrustN / HoverThrustN;

    /// <summary>
    /// Standard quad-X layout (PX4 order): 0 front-right CCW, 1 rear-left CCW, 2 front-left CW, 3 rear-right CW.
    /// </summary>
    public static MotorSpec[] QuadX(double armLengthM, double maxThrustPerMotorN)
    {
        double d = armLengthM / System.Math.Sqrt(2.0);
        return
        [
            new MotorSpec(new Vec3(+d, +d, 0), +1, maxThrustPerMotorN), // front-right, CCW
            new MotorSpec(new Vec3(-d, -d, 0), +1, maxThrustPerMotorN), // rear-left,   CCW
            new MotorSpec(new Vec3(+d, -d, 0), -1, maxThrustPerMotorN), // front-left,  CW
            new MotorSpec(new Vec3(-d, +d, 0), -1, maxThrustPerMotorN), // rear-right,  CW
        ];
    }

    public static AirframeSpec Default { get; } = new();
}

/// <summary>Camera and 2-axis stabilised gimbal (pitch + pan relative to the nose). Roll is always levelled.</summary>
public sealed record CameraSpec
{
    public double HorizontalFovDeg { get; init; } = 84.0;
    public double AspectRatio { get; init; } = 16.0 / 9.0;
    public int ImageWidth { get; init; } = 1920;
    public int ImageHeight { get; init; } = 1080;
    public double MinPitchDeg { get; init; } = -90.0;
    public double MaxPitchDeg { get; init; } = 20.0;
    /// <summary>Pan range relative to the vehicle nose.</summary>
    public double MaxYawRelDeg { get; init; } = 90.0;
    public double MaxRateDegPerSec { get; init; } = 120.0;

    public double VerticalFovDeg =>
        2.0 * System.Math.Atan(System.Math.Tan(0.5 * HorizontalFovDeg * MathUtil.Deg2Rad) / AspectRatio) * MathUtil.Rad2Deg;

    public static CameraSpec Default { get; } = new();
}
