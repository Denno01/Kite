using Kite.Core.Math;

namespace Kite.Core.Hal;

// Hardware abstraction layer: the ONLY data the fly-by-wire receives from, and sends to, the hardware.
// The simulator produces/consumes exactly these types, and a future real-hardware driver must do the same.
// Time stamps are seconds on the flight computer's monotonic clock.

/// <summary>Inertial sample. Gyro in rad/s, accelerometer = specific force in m/s^2, both in body FRD.</summary>
public readonly record struct ImuSample(double Time, Vec3 Gyro, Vec3 Accel);

/// <summary>Barometric altitude in metres above the take-off point (positive up). Contains noise and drift.</summary>
public readonly record struct BaroSample(double Time, double Altitude);

public enum GnssFixType { NoFix = 0, Fix2D = 2, Fix3D = 3, RtkFloat = 4, RtkFixed = 5 }

/// <summary>
/// GNSS solution already converted to the local NED frame by the driver. <see cref="Time"/> is the time of
/// VALIDITY of the measurement (receivers report with latency; the sample arrives later than Time).
/// </summary>
public readonly record struct GnssSample(
    double Time,
    Vec3 Position,
    Vec3 Velocity,
    GnssFixType Fix,
    int Satellites,
    double HorizontalAccuracy,
    double VerticalAccuracy,
    double SpeedAccuracy)
{
    public bool HasFix => Fix >= GnssFixType.Fix3D;
}

/// <summary>Magnetic field in body FRD (any consistent unit, e.g. gauss).</summary>
public readonly record struct MagSample(double Time, Vec3 Field);

/// <summary>Battery measurement. RemainingFraction is the fuel-gauge estimate in [0, 1].</summary>
public readonly record struct BatterySample(double Time, double Voltage, double Current, double RemainingFraction);

/// <summary>Measured gimbal angles (stabilised: pitch and pan relative to the nose; roll levelled).</summary>
public readonly record struct GimbalState(double PitchRad, double YawRelRad, double RollRad);

/// <summary>
/// Everything the sensors produced since the previous flight-computer step. The IMU sample is always present;
/// slower sensors are non-null only on the step in which a new sample arrived.
/// </summary>
public struct SensorFrame
{
    public ImuSample Imu;
    public BaroSample? Baro;
    public GnssSample? Gnss;
    public MagSample? Mag;
    public BatterySample Battery;
    public GimbalState Gimbal;
    /// <summary>Camera status as the camera reports it (settings in use, zoom, focus, metered exposure); null without a camera.</summary>
    public Camera.CameraStatus? Camera;
}

/// <summary>
/// Normalised per-motor thrust commands in [0, 1]: 1 = the motor's MaxThrustN. Order follows
/// <see cref="Vehicle.AirframeSpec.Motors"/>. ESCs are assumed thrust-linearised.
/// </summary>
public struct MotorOutputs
{
    public double M0, M1, M2, M3;
    public const int Count = 4;

    public double this[int i]
    {
        readonly get => i switch { 0 => M0, 1 => M1, 2 => M2, 3 => M3, _ => throw new ArgumentOutOfRangeException(nameof(i)) };
        set
        {
            switch (i)
            {
                case 0: M0 = value; break;
                case 1: M1 = value; break;
                case 2: M2 = value; break;
                case 3: M3 = value; break;
                default: throw new ArgumentOutOfRangeException(nameof(i));
            }
        }
    }

    public static MotorOutputs Uniform(double v) => new() { M0 = v, M1 = v, M2 = v, M3 = v };
    public static MotorOutputs Off => default;
    public override readonly string ToString() => FormattableString.Invariant($"[{M0:F3} {M1:F3} {M2:F3} {M3:F3}]");
}

/// <summary>Gimbal angle command (stabilised pitch and pan relative to the nose).</summary>
public readonly record struct GimbalCommand(double PitchRad, double YawRelRad);

/// <summary>Output of one flight-computer step.</summary>
/// <remarks><c>Camera</c>: settings to send to the camera on this step (already checked against what it can do), or null.</remarks>
public readonly record struct FlightOutputs(MotorOutputs Motors, GimbalCommand Gimbal, bool Armed, Camera.CameraSettings? Camera = null);

/// <summary>Position of the 3-position mode switch on the pilot's transmitter.</summary>
public enum RcModeSwitch { Manual = 0, Hold = 1, Shot = 2 }

/// <summary>
/// One frame from the pilot's RC transmitter (a link independent of the laptop link).
/// Sticks in [-1, 1]: Roll +1 = right, Pitch +1 = FORWARD, Yaw +1 = clockwise, Throttle +1 = climb (centre = hold altitude).
/// Valid = false when the receiver reports signal loss.
/// LowSpeedSwitch: pilot-selectable low-speed mode (ground speed capped to OperationalLimits.LowSpeedLimit in every
/// mode, AI objectives included; design target from EASA class C2 / STS-01 / PDRA-S01).
/// </summary>
public readonly record struct RcInput(
    double Time,
    bool Valid,
    double Roll,
    double Pitch,
    double Yaw,
    double Throttle,
    RcModeSwitch ModeSwitch,
    bool ArmSwitch,
    bool ReturnSwitch,
    bool KillSwitch,
    bool LowSpeedSwitch = false)
{
    public static RcInput Lost(double time) => new(time, false, 0, 0, 0, 0, RcModeSwitch.Hold, false, false, false);
    public static RcInput Centered(double time, RcModeSwitch mode, bool armed) => new(time, true, 0, 0, 0, 0, mode, armed, false, false);
    public double MaxStickDeflection => System.Math.Max(System.Math.Max(System.Math.Abs(Roll), System.Math.Abs(Pitch)), System.Math.Max(System.Math.Abs(Yaw), System.Math.Abs(Throttle)));
}
