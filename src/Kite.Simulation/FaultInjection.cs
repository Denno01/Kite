using Kite.Core.Math;

namespace Kite.Simulation;

/// <summary>
/// Faults that the validation harness or the sandbox operator can inject at any time while the simulation runs.
/// All faults default to "healthy". The object is read by <see cref="SimWorld"/> on every physics step, so changes take
/// effect immediately. Not thread-safe: modify it from the thread that calls <see cref="SimWorld.Step"/>.
/// </summary>
public sealed class FaultInjection
{
    /// <summary>Number of motors whose efficiency can be degraded.</summary>
    public const int MotorCount = 4;

    /// <summary>When true the GNSS receiver keeps reporting at its rate but with <c>NoFix</c> (position/velocity zeroed).</summary>
    public bool GnssOutage { get; set; }

    /// <summary>Position jump added to every GNSS solution (NED metres): multipath, spoofing, or a datum error.</summary>
    public Vec3 GnssOffset { get; set; }

    /// <summary>
    /// Per-motor thrust efficiency (1 = healthy, 0.7 = damaged propeller, 0 = motor out), in airframe motor order.
    /// Values are clamped to [0, 1.5]; non-finite values count as 0.
    /// </summary>
    public double[] MotorEfficiency { get; } = [1.0, 1.0, 1.0, 1.0];

    /// <summary>Multiplies the charge drawn from the battery (e.g. 5 = a cell five times weaker than expected).</summary>
    public double BatteryDrainMultiplier { get; set; } = 1.0;

    /// <summary>Wind added on top of the modelled wind field (NED m/s, the direction the air moves towards).</summary>
    public Vec3 ExtraWind { get; set; }

    /// <summary>Magnetic disturbance added to the magnetometer reading, body frame, gauss (e.g. steel structure, power line).</summary>
    public Vec3 MagDisturbance { get; set; }

    /// <summary>Gyro bias step added to the IMU rate reading, body frame, rad/s.</summary>
    public Vec3 ImuGyroBias { get; set; }

    /// <summary>When true the barometer keeps reporting the last value it measured before the fault (stuck sensor).</summary>
    public bool BaroFrozen { get; set; }

    /// <summary>
    /// The camera sees nothing useful (dust, sun glare, a dirty lens): the detector finds nobody. With the oracle tracker:
    /// the tracked subject is hidden. Trees and buildings hide subjects by themselves (<see cref="DetectorSpec.Occlusion"/>).
    /// </summary>
    public bool TrackerOcclusion { get; set; }

    /// <summary>True when no fault is active.</summary>
    public bool IsHealthy =>
        !GnssOutage && GnssOffset == Vec3.Zero && BatteryDrainMultiplier == 1.0 && ExtraWind == Vec3.Zero &&
        MagDisturbance == Vec3.Zero && ImuGyroBias == Vec3.Zero && !BaroFrozen && !TrackerOcclusion &&
        MotorEfficiency[0] == 1.0 && MotorEfficiency[1] == 1.0 && MotorEfficiency[2] == 1.0 && MotorEfficiency[3] == 1.0;

    /// <summary>Removes every fault.</summary>
    public void Clear()
    {
        GnssOutage = false;
        GnssOffset = Vec3.Zero;
        for (int i = 0; i < MotorEfficiency.Length; i++) MotorEfficiency[i] = 1.0;
        BatteryDrainMultiplier = 1.0;
        ExtraWind = Vec3.Zero;
        MagDisturbance = Vec3.Zero;
        ImuGyroBias = Vec3.Zero;
        BaroFrozen = false;
        TrackerOcclusion = false;
    }

    /// <summary>Sanitised efficiency of motor <paramref name="index"/>, in [0, 1.5].</summary>
    internal double EfficiencyOf(int index)
    {
        double e = MotorEfficiency[index];
        return double.IsFinite(e) ? MathUtil.Clamp(e, 0.0, 1.5) : 0.0;
    }

    /// <summary>Sanitised drain multiplier (&gt;= 0).</summary>
    internal double SafeDrainMultiplier => double.IsFinite(BatteryDrainMultiplier) && BatteryDrainMultiplier > 0 ? BatteryDrainMultiplier : 0.0;
}
