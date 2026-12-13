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

/// <summary>
/// Camera and 2-axis stabilised gimbal (pitch + pan relative to the nose). Roll is always levelled. The second half
/// describes what the camera can do (lens, exposure, focus, formats): the drone clips every camera request to it and the
/// pre-flight check refuses a "look" the camera cannot deliver. <see cref="Default"/> is a zoom gimbal camera with a
/// variable aperture and autofocus; <see cref="FixedLens"/> is a typical small fixed-lens gimbal camera.
/// </summary>
public sealed record CameraSpec
{
    /// <summary>Horizontal field of view at the wide end of the zoom.</summary>
    public double HorizontalFovDeg { get; init; } = 84.0;
    public double AspectRatio { get; init; } = 16.0 / 9.0;
    public int ImageWidth { get; init; } = 1920;
    public int ImageHeight { get; init; } = 1080;
    public double MinPitchDeg { get; init; } = -90.0;
    public double MaxPitchDeg { get; init; } = 20.0;
    /// <summary>Pan range relative to the vehicle nose.</summary>
    public double MaxYawRelDeg { get; init; } = 90.0;
    public double MaxRateDegPerSec { get; init; } = 120.0;

    // ---- lens, exposure, focus and formats -------------------------------------------------------------------
    /// <summary>Sensor width (mm): 13.2 = 1-inch type, 7.4 = 1/1.7-inch. With the focal length it sets the depth of field.</summary>
    public double SensorWidthMm { get; init; } = 13.2;
    /// <summary>Optical zoom range (1 = prime lens).</summary>
    public double OpticalZoomMax { get; init; } = 3.0;
    /// <summary>Further digital zoom (crop) on top of the optical zoom (1 = none).</summary>
    public double DigitalZoomMax { get; init; } = 2.0;
    /// <summary>Widest aperture (smallest f-number). Equal to <see cref="ApertureMax"/> for a fixed-aperture lens.</summary>
    public double ApertureMin { get; init; } = 2.8;
    public double ApertureMax { get; init; } = 11.0;
    public double IsoMin { get; init; } = 100;
    public double IsoMax { get; init; } = 6400;
    public double ShutterMinS { get; init; } = 1.0 / 8000;
    public double ShutterMaxS { get; init; } = 1.0 / 30;
    /// <summary>ND filters available (light reduction factors, 1 = none). Fitted on the ground unless <see cref="VariableNd"/>.</summary>
    public double[] NdFilters { get; init; } = [1, 4, 8, 16, 32, 64];
    /// <summary>Electronic variable ND: the filter can change in flight.</summary>
    public bool VariableNd { get; init; }
    public bool Autofocus { get; init; } = true;
    public double MinFocusM { get; init; } = 1.0;
    /// <summary>Fixed-focus lens: the distance it is focused at (0 = the hyperfocal distance).</summary>
    public double FixedFocusM { get; init; }
    /// <summary>Time for the focus to travel from the closest distance to infinity (s).</summary>
    public double FocusTravelS { get; init; } = 0.6;
    /// <summary>Time for the zoom to travel from wide to full tele (s).</summary>
    public double ZoomTravelS { get; init; } = 2.5;
    public string[] Resolutions { get; init; } = ["3840x2160", "1920x1080"];
    public double[] FrameRates { get; init; } = [24, 25, 30, 48, 50, 60];
    public bool LogProfile { get; init; } = true;

    public double VerticalFovDeg =>
        2.0 * System.Math.Atan(System.Math.Tan(0.5 * HorizontalFovDeg * MathUtil.Deg2Rad) / AspectRatio) * MathUtil.Rad2Deg;

    /// <summary>35 mm-equivalent focal length at the wide end (from the field of view).</summary>
    public double WideFocal35Mm => 18.0 / System.Math.Tan(0.5 * HorizontalFovDeg * MathUtil.Deg2Rad);
    /// <summary>35 mm-equivalent focal length at full zoom (optical and digital).</summary>
    public double TeleFocal35Mm => WideFocal35Mm * OpticalZoomMax * DigitalZoomMax;
    public double MaxZoom => OpticalZoomMax * DigitalZoomMax;
    public bool FixedAperture => ApertureMax - ApertureMin < 1e-6;

    /// <summary>The same camera with the field of view at <paramref name="zoom"/> (for projections and the viewer).</summary>
    public CameraSpec Zoomed(double zoom)
    {
        double z = System.Math.Clamp(double.IsFinite(zoom) ? zoom : 1, 1, System.Math.Max(1, MaxZoom));
        if (z <= 1.0001) return this;
        double fov = 2 * System.Math.Atan(System.Math.Tan(0.5 * HorizontalFovDeg * MathUtil.Deg2Rad) / z) * MathUtil.Rad2Deg;
        return this with { HorizontalFovDeg = fov };
    }

    public static CameraSpec Default { get; } = new();

    /// <summary>A small fixed-lens gimbal camera: fixed f/2.0 aperture, fixed focus, digital zoom only, no log profile.</summary>
    public static CameraSpec FixedLens { get; } = new()
    {
        HorizontalFovDeg = 81, SensorWidthMm = 7.4, OpticalZoomMax = 1, DigitalZoomMax = 4,
        ApertureMin = 2.0, ApertureMax = 2.0, IsoMax = 3200, Autofocus = false, NdFilters = [1, 4, 8, 16, 32],
        FrameRates = [24, 25, 30, 50, 60], LogProfile = false,
    };
}
