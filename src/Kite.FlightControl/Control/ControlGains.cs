using Kite.Core.Math;

namespace Kite.FlightControl.Control;

/// <summary>
/// Controller gains and filter settings for the whole control cascade.
/// Position and velocity gains are expressed in ACCELERATION units (PX4 "_ACC" style: the velocity loop outputs m/s^2),
/// attitude gains in 1/s (rad/s of body rate per rad of attitude error) and rate gains in ANGULAR-ACCELERATION units
/// (rad/s^2 per rad/s), so they are independent of mass and inertia; the controllers multiply by the internal model.
/// Defaults are tuned for <see cref="Kite.Core.Vehicle.AirframeSpec.Default"/> (1.6 kg, 0.03 s motor time constant).
/// </summary>
public sealed record ControlGains
{
    // ---- Position loop (outer, 50 Hz) ------------------------------------------------------------------------

    /// <summary>Horizontal position P gain (1/s): velocity correction per metre of horizontal position error.</summary>
    public double PositionPXy { get; init; } = 0.95;

    /// <summary>Vertical position P gain (1/s).</summary>
    public double PositionPZ { get; init; } = 1.0;

    /// <summary>Maximum horizontal velocity correction produced by the position error (m/s).</summary>
    public double PositionCorrectionMaxSpeedXy { get; init; } = 3.0;

    /// <summary>Maximum vertical velocity correction produced by the position error (m/s).</summary>
    public double PositionCorrectionMaxSpeedZ { get; init; } = 2.0;

    // ---- Velocity loop (outer, 50 Hz) ------------------------------------------------------------------------

    /// <summary>Horizontal velocity P gain (1/s): m/s^2 of acceleration per m/s of velocity error.</summary>
    public double VelocityPXy { get; init; } = 1.8;

    /// <summary>Horizontal velocity I gain (1/s^2).</summary>
    public double VelocityIXy { get; init; } = 0.4;

    /// <summary>Horizontal velocity D gain (dimensionless, applied to the filtered measured acceleration).</summary>
    public double VelocityDXy { get; init; } = 0.2;

    /// <summary>Vertical velocity P gain (1/s).</summary>
    public double VelocityPZ { get; init; } = 4.0;

    /// <summary>Vertical velocity I gain (1/s^2). The vertical integrator absorbs mass and hover-thrust errors.</summary>
    public double VelocityIZ { get; init; } = 2.0;

    /// <summary>Vertical velocity D gain (dimensionless).</summary>
    public double VelocityDZ { get; init; } = 0.0;

    /// <summary>Cut-off of the first-order filter on the differentiated velocity used by the D term (Hz).</summary>
    public double VelocityDerivativeCutoffHz { get; init; } = 5.0;

    /// <summary>
    /// Magnitude limit of the horizontal velocity integrator (m/s^2). It must cover the steady drag in the strongest
    /// wind to be held (about 5.4 m/s^2 at 15 m/s for the default airframe); g*tan(35 deg) = 6.9 is the physical ceiling.
    /// </summary>
    public double VelocityIntegratorLimitXy { get; init; } = 6.0;

    /// <summary>Magnitude limit of the vertical velocity integrator (m/s^2). 4 m/s^2 covers about +40 % mass error.</summary>
    public double VelocityIntegratorLimitZ { get; init; } = 4.0;

    // ---- Thrust vector -----------------------------------------------------------------------------------------

    /// <summary>Lowest collective thrust the position controller commands, as a fraction of the model's total maximum thrust.</summary>
    public double MinThrustFraction { get; init; } = 0.1;

    /// <summary>Highest collective thrust the position controller commands, as a fraction of the model's total maximum thrust.</summary>
    public double MaxThrustFraction { get; init; } = 0.9;

    /// <summary>
    /// Horizontal thrust kept available while the vertical axis is prioritised, as a fraction of the maximum
    /// collective thrust (PX4 MPC_THR_XY_MARG). Prevents a saturated climb from removing all horizontal authority.
    /// </summary>
    public double HorizontalThrustMarginFraction { get; init; } = 0.3;

    // ---- Attitude loop (500 Hz) --------------------------------------------------------------------------------

    /// <summary>Roll attitude P gain (1/s).</summary>
    public double AttitudePRoll { get; init; } = 6.5;

    /// <summary>Pitch attitude P gain (1/s).</summary>
    public double AttitudePPitch { get; init; } = 6.5;

    /// <summary>Yaw attitude P gain (1/s), as seen for small yaw errors.</summary>
    public double AttitudePYaw { get; init; } = 2.8;

    /// <summary>
    /// Weight of the yaw part of the attitude error in [0, 1] (PX4 yaw weight). Lower values give tilt (thrust direction)
    /// priority: during a combined large error the vehicle first rights its thrust vector, then turns.
    /// </summary>
    public double YawWeight { get; init; } = 0.4;

    /// <summary>Roll and pitch body-rate setpoint limit (deg/s).</summary>
    public double MaxRollPitchRateDegPerSec { get; init; } = 220.0;

    /// <summary>Floor of the yaw rate used to derive the yaw body-rate limit (deg/s).</summary>
    public double MinYawRateLimitDegPerSec { get; init; } = 60.0;

    /// <summary>
    /// Yaw body-rate setpoint limit = max(OperationalLimits.MaxYawRateDeg, MinYawRateLimitDegPerSec) * this factor,
    /// leaving the attitude loop some authority above the guidance yaw-rate limit.
    /// </summary>
    public double YawRateLimitFactor { get; init; } = 1.5;

    // ---- Rate loop (500 Hz) ------------------------------------------------------------------------------------

    /// <summary>Body-rate P gains (roll, pitch, yaw) in 1/s: rad/s^2 per rad/s of rate error.</summary>
    public Vec3 RateP { get; init; } = new(18.0, 18.0, 6.0);

    /// <summary>Body-rate I gains (roll, pitch, yaw) in 1/s^2.</summary>
    public Vec3 RateI { get; init; } = new(20.0, 20.0, 5.0);

    /// <summary>Body-rate D gains (roll, pitch, yaw), dimensionless (applied to the filtered measured angular acceleration).</summary>
    public Vec3 RateD { get; init; } = new(0.15, 0.15, 0.0);

    /// <summary>Per-axis limit of the rate integrators, rad/s^2 of angular acceleration.</summary>
    public Vec3 RateIntegratorLimit { get; init; } = new(30.0, 30.0, 10.0);

    /// <summary>
    /// Rate error at which integration stops completely (deg/s). The integration rate is scaled by
    /// 1 - (error / this)^2 so large transients (flips, upsets, saturation) do not wind the integrator up (as PX4).
    /// </summary>
    public double RateIntegratorErrorScaleDegPerSec { get; init; } = 400.0;

    /// <summary>Cut-off of the second-order low-pass on the D-term (angular acceleration) of the rate loop (Hz).</summary>
    public double RateDTermCutoffHz { get; init; } = 30.0;
}
