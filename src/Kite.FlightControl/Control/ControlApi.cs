using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.FlightControl.Control;

// ------------------------------------------------------------------------------------------------------------
// PUBLIC API IS FIXED (consumed by FlightComputer). Implementations to be filled in.
// Cascade:  PositionController (outer, 50 Hz) -> AttitudeController -> RateController -> ControlAllocator (500 Hz)
// ------------------------------------------------------------------------------------------------------------

/// <summary>Controller gains and filter settings. Add properties with sensible defaults as needed.</summary>
public sealed record ControlGains
{
}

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
/// Position/velocity controller: P on position, PID on velocity producing an acceleration setpoint (plus feed-forward),
/// converted to a thrust vector and then to an attitude + collective thrust. Enforces the tilt limit and keeps
/// vertical control prioritised when the thrust vector saturates.
/// </summary>
public sealed class PositionController
{
    public PositionController(ControlGains gains, AirframeSpec model, OperationalLimits limits) => throw new NotImplementedException();

    /// <summary>Tracks a full position reference.</summary>
    public AttitudeThrustSetpoint Update(in PositionReference reference, in VehicleState state, double dt) => throw new NotImplementedException();

    /// <summary>
    /// Altitude-assist control for when horizontal position is unavailable (no GNSS): roll and pitch setpoints come
    /// from the pilot (or are zero), the vertical axis tracks <paramref name="verticalVelocity"/> (NED, + down)
    /// and, if <paramref name="holdAltitude"/> is set, also <paramref name="verticalPosition"/> (NED Z).
    /// </summary>
    public AttitudeThrustSetpoint UpdateAltitudeOnly(double rollSp, double pitchSp, double yawSp, double yawRateFeedForward,
        double verticalPosition, double verticalVelocity, bool holdAltitude, in VehicleState state, double dt) => throw new NotImplementedException();

    /// <summary>Clears integrators (call on takeoff/arming and on large mode changes).</summary>
    public void Reset() => throw new NotImplementedException();

    /// <summary>Current estimate of hover thrust in newtons (model value corrected by the vertical integrator).</summary>
    public double HoverThrustEstimateN => throw new NotImplementedException();
}

/// <summary>Quaternion attitude controller (P on attitude error, roll/pitch prioritised over yaw). Output: body-rate setpoint rad/s.</summary>
public sealed class AttitudeController
{
    public AttitudeController(ControlGains gains, OperationalLimits limits) => throw new NotImplementedException();

    public Vec3 Update(Quat attitudeSetpoint, Quat attitude, double yawRateFeedForward) => throw new NotImplementedException();
}

/// <summary>Body-rate PID (D on measurement, filtered) producing a torque command in N m.</summary>
public sealed class RateController
{
    public RateController(ControlGains gains, AirframeSpec model, double sampleRateHz) => throw new NotImplementedException();

    /// <param name="freezeIntegrator">True on the ground or when the allocator saturated, to avoid wind-up.</param>
    public Vec3 Update(Vec3 rateSetpoint, Vec3 measuredRate, double dt, bool freezeIntegrator) => throw new NotImplementedException();

    public void Reset() => throw new NotImplementedException();
}

/// <summary>Result of one allocation.</summary>
public readonly record struct AllocationResult(bool Saturated, Vec3 AchievedTorqueNm, double AchievedThrustN);

/// <summary>
/// Maps a desired body torque (N m) and collective thrust (N) to normalised motor commands using the airframe's
/// motor geometry. Handles saturation by keeping roll/pitch authority first, then thrust, then yaw.
/// </summary>
public sealed class ControlAllocator
{
    public ControlAllocator(AirframeSpec model) => throw new NotImplementedException();

    /// <param name="minCommand">Lowest normalised command per motor (idle while armed in flight).</param>
    public MotorOutputs Allocate(Vec3 torqueNm, double thrustN, double minCommand, out AllocationResult result) => throw new NotImplementedException();
}

/// <summary>
/// Computes gimbal angle commands from a <see cref="GimbalTarget"/> and the vehicle state: resolves LookAt with
/// frame offsets, clamps to <see cref="CameraSpec"/> limits and applies a rate limit for smooth footage.
/// </summary>
public sealed class GimbalController
{
    public GimbalController(CameraSpec camera) => throw new NotImplementedException();

    /// <param name="target">Null = keep the last command.</param>
    /// <param name="limited">True if the request had to be clamped by a mechanical limit.</param>
    public GimbalCommand Update(GimbalTarget? target, in VehicleState state, double dt, out bool limited) => throw new NotImplementedException();
}
