using Kite.Core.Math;

namespace Kite.Simulation;

/// <summary>
/// Sensor error models. Defaults are typical of consumer flight-controller hardware after factory and level
/// calibration, slightly pessimistic to cover mounting and integration effects:
/// <list type="bullet">
/// <item>IMU (ICM-42688-P class, soft-mounted): gyro noise 2.8 mdps/sqrt(Hz) gives about 0.0015 rad/s at 1 kHz, doubled
/// here; residual gyro bias 0.17 deg/s; accel noise 70 ug/sqrt(Hz) gives about 0.02 m/s^2 at 1 kHz; residual accel bias
/// 50 mg-class after calibration (0.05 m/s^2). Vibration noise grows with motor thrust (values given at full thrust).
/// Ranges +/-2000 deg/s and +/-16 g.</item>
/// <item>Barometer (BMP388 / MS5611 class): 0.15 m noise at 50 Hz plus a slow random-walk drift (weather, temperature).</item>
/// <item>GNSS (u-blox M9N class, open sky, no RTK): 10 Hz, about 0.6 m horizontal / 1.0 m vertical correlated error
/// (Gauss-Markov, 30 s), 0.08 m/s velocity noise, 120 ms latency.</item>
/// <item>Magnetometer (IST8310 / QMC5883 class): 50 Hz, 5 mG noise, Earth field of a mid-European site
/// (0.23, 0.01, 0.40) G NED (declination about 2.5 deg east, inclination about 60 deg), plus a small interference
/// proportional to battery current.</item>
/// </list>
/// The IMU always runs at <see cref="SimulationConfig.PhysicsRateHz"/>.
/// </summary>
public sealed record SensorSpec
{
    // ---- Gyroscope (body FRD, rad/s) ---------------------------------------------------------------------

    /// <summary>White noise standard deviation per sample at the physics rate (rad/s).</summary>
    public double GyroNoiseStdRadS { get; init; } = 0.003;
    /// <summary>Standard deviation of the constant bias drawn at start-up, per axis (rad/s).</summary>
    public double GyroInitialBiasStdRadS { get; init; } = 0.003;
    /// <summary>Bias random walk (rad/s per sqrt(s)).</summary>
    public double GyroBiasRandomWalk { get; init; } = 3e-5;
    /// <summary>Vibration-induced noise standard deviation at full thrust (rad/s); scales linearly with thrust.</summary>
    public double GyroVibrationStdRadS { get; init; } = 0.04;
    /// <summary>Saturation of the reading (rad/s). 2000 deg/s.</summary>
    public double GyroRangeRadS { get; init; } = 2000.0 * MathUtil.Deg2Rad;

    // ---- Accelerometer (body FRD specific force, m/s^2) -------------------------------------------------

    /// <summary>White noise standard deviation per sample at the physics rate (m/s^2).</summary>
    public double AccelNoiseStdMps2 { get; init; } = 0.03;
    /// <summary>Standard deviation of the constant bias drawn at start-up, per axis (m/s^2).</summary>
    public double AccelInitialBiasStdMps2 { get; init; } = 0.05;
    /// <summary>Bias random walk (m/s^2 per sqrt(s)).</summary>
    public double AccelBiasRandomWalk { get; init; } = 3e-4;
    /// <summary>Vibration-induced noise standard deviation at full thrust (m/s^2); scales linearly with thrust.</summary>
    public double AccelVibrationStdMps2 { get; init; } = 1.2;
    /// <summary>Saturation of the reading (m/s^2). 16 g.</summary>
    public double AccelRangeMps2 { get; init; } = 16.0 * 9.80665;

    // ---- Barometer ---------------------------------------------------------------------------------------

    /// <summary>Output rate (Hz).</summary>
    public double BaroRateHz { get; init; } = 50.0;
    /// <summary>White noise of the altitude (m).</summary>
    public double BaroNoiseStdM { get; init; } = 0.15;
    /// <summary>Random-walk drift of the altitude (m per sqrt(s)).</summary>
    public double BaroDriftRandomWalk { get; init; } = 0.01;

    // ---- GNSS --------------------------------------------------------------------------------------------

    /// <summary>Output rate (Hz).</summary>
    public double GnssRateHz { get; init; } = 10.0;
    /// <summary>Delay between the validity time of a solution and its delivery to the flight computer (s).</summary>
    public double GnssLatencyS { get; init; } = 0.12;
    /// <summary>Correlated (Gauss-Markov) position error per horizontal axis (m).</summary>
    public double GnssHorizontalErrorStdM { get; init; } = 0.6;
    /// <summary>Correlated (Gauss-Markov) vertical position error (m).</summary>
    public double GnssVerticalErrorStdM { get; init; } = 1.0;
    /// <summary>Correlation time of the position error (s).</summary>
    public double GnssErrorTimeConstantS { get; init; } = 30.0;
    /// <summary>Additional white position noise per horizontal axis (m).</summary>
    public double GnssHorizontalWhiteNoiseM { get; init; } = 0.1;
    /// <summary>Additional white vertical position noise (m).</summary>
    public double GnssVerticalWhiteNoiseM { get; init; } = 0.2;
    /// <summary>White velocity noise per horizontal axis (m/s).</summary>
    public double GnssVelocityNoiseMps { get; init; } = 0.08;
    /// <summary>White vertical velocity noise (m/s).</summary>
    public double GnssVerticalVelocityNoiseMps { get; init; } = 0.12;
    /// <summary>Typical number of satellites used in the solution.</summary>
    public int GnssSatellites { get; init; } = 16;

    // ---- Magnetometer (body FRD, gauss) ------------------------------------------------------------------

    /// <summary>Output rate (Hz).</summary>
    public double MagRateHz { get; init; } = 50.0;
    /// <summary>Earth magnetic field in the world NED frame (gauss). Share it with the FBW estimator.</summary>
    public Vec3 EarthFieldNedGauss { get; init; } = new(0.23, 0.01, 0.40);
    /// <summary>White noise per axis (gauss).</summary>
    public double MagNoiseStdGauss { get; init; } = 0.005;
    /// <summary>Residual interference from the power wiring, body frame (gauss per ampere of battery current).</summary>
    public Vec3 MagCurrentCouplingGaussPerA { get; init; } = new(0.0003, 0.0, 0.0005);

    // ---- Battery monitor ---------------------------------------------------------------------------------

    /// <summary>Voltage measurement noise (V).</summary>
    public double BatteryVoltageNoiseStdV { get; init; } = 0.01;
    /// <summary>Current measurement noise (A).</summary>
    public double BatteryCurrentNoiseStdA { get; init; } = 0.05;

    /// <summary>Default consumer-grade sensors.</summary>
    public static SensorSpec Default { get; } = new();

    /// <summary>
    /// Noise-free, bias-free sensors (rates and GNSS latency unchanged). For tests that pin conventions and for
    /// separating controller behaviour from estimator behaviour.
    /// </summary>
    public static SensorSpec Ideal { get; } = new()
    {
        GyroNoiseStdRadS = 0, GyroInitialBiasStdRadS = 0, GyroBiasRandomWalk = 0, GyroVibrationStdRadS = 0,
        AccelNoiseStdMps2 = 0, AccelInitialBiasStdMps2 = 0, AccelBiasRandomWalk = 0, AccelVibrationStdMps2 = 0,
        BaroNoiseStdM = 0, BaroDriftRandomWalk = 0,
        GnssHorizontalErrorStdM = 0, GnssVerticalErrorStdM = 0, GnssHorizontalWhiteNoiseM = 0, GnssVerticalWhiteNoiseM = 0,
        GnssVelocityNoiseMps = 0, GnssVerticalVelocityNoiseMps = 0,
        MagNoiseStdGauss = 0, MagCurrentCouplingGaussPerA = Vec3.Zero,
        BatteryVoltageNoiseStdV = 0, BatteryCurrentNoiseStdA = 0,
    };
}
