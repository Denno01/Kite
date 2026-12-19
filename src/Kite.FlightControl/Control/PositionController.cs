using Kite.Core;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.FlightControl.Control;

/// <summary>
/// Position/velocity controller: P on position, PID on velocity producing an acceleration setpoint (plus feed-forward),
/// converted to a thrust vector and then to an attitude + collective thrust. Enforces the tilt limit and keeps
/// vertical control prioritised when the thrust vector saturates.
/// </summary>
/// <remarks>
/// <para>Structure (PX4 style, all gains in acceleration units, world NED):</para>
/// <code>
/// vel_sp = vel_ff + clamp(Kp_pos * (pos_ref - p))           (only on axes whose position is active)
/// acc_sp = acc_ff + Kp_vel * (vel_sp - v) + I - Kd * filtered(dv/dt)
/// t      = acc_sp - g_ned                                    (specific thrust, points UP for hover: (0, 0, -g))
/// </code>
/// <para>Saturation: the vertical component of <c>t</c> is satisfied first (within the collective limits, keeping a
/// horizontal margin), then the horizontal component is shortened so the tilt stays within
/// <see cref="OperationalLimits.MaxTiltRad"/> and the collective within the configured thrust fractions.
/// Integrators use anti-windup: the vertical one stops integrating in a saturated direction, the horizontal one uses
/// back-calculation (tracking) against the part of the acceleration that could not be produced.</para>
/// <para>Collective thrust is <c>model mass * |t|</c>; the vertical integrator absorbs mass and hover-thrust errors.
/// Not thread-safe; call from the guidance thread at a fixed rate (50 Hz nominal). No heap allocations per call.</para>
/// </remarks>
public sealed class PositionController
{
    /// <summary>Largest time step used for integration and differentiation (s); longer gaps are clipped.</summary>
    private const double MaxIntegrationDtS = 0.1;

    private readonly ControlGains _gains;
    private readonly double _massKg;
    private readonly double _minThrustN;
    private readonly double _maxThrustN;
    private readonly double _minSpecificThrust;
    private readonly double _maxSpecificThrust;
    private readonly double _horizontalMarginSpecific;
    private readonly double _maxTiltRad;
    private readonly double _tanMaxTilt;
    private readonly double _cosMaxTilt;
    private readonly double _maxHorizontalSpeed;
    private readonly double _maxClimbRate;
    private readonly double _maxDescentRate;
    private readonly double _antiWindupGainXy;
    private readonly LowPass1Vec3 _velocityDerivativeFilter;

    private Vec3 _velocityIntegral;
    private Vec3 _previousVelocity;
    private bool _hasPreviousVelocity;

    /// <summary>Creates the controller for the FBW's internal airframe <paramref name="model"/> and envelope <paramref name="limits"/>.</summary>
    /// <exception cref="ArgumentNullException">Any argument is null.</exception>
    /// <exception cref="ArgumentException">The model has no mass or no thrust, or the thrust fractions are inconsistent.</exception>
    public PositionController(ControlGains gains, AirframeSpec model, OperationalLimits limits)
    {
        ArgumentNullException.ThrowIfNull(gains);
        ArgumentNullException.ThrowIfNull(model);
        ArgumentNullException.ThrowIfNull(limits);
        if (!(model.MassKg > 0) || !double.IsFinite(model.MassKg))
            throw new ArgumentException("Model mass must be positive and finite.", nameof(model));
        double totalMaxThrustN = model.TotalMaxThrustN;
        if (!(totalMaxThrustN > 0) || !double.IsFinite(totalMaxThrustN))
            throw new ArgumentException("Model total thrust must be positive and finite.", nameof(model));
        double minFraction = MathUtil.Clamp(gains.MinThrustFraction, 0.0, 1.0);
        double maxFraction = MathUtil.Clamp(gains.MaxThrustFraction, 0.0, 1.0);
        if (!(maxFraction > minFraction) || !(minFraction > 0))
            throw new ArgumentException("Require 0 < MinThrustFraction < MaxThrustFraction <= 1.", nameof(gains));

        _gains = gains;
        _massKg = model.MassKg;
        _minThrustN = minFraction * totalMaxThrustN;
        _maxThrustN = maxFraction * totalMaxThrustN;
        _minSpecificThrust = _minThrustN / _massKg;
        _maxSpecificThrust = _maxThrustN / _massKg;
        _horizontalMarginSpecific = MathUtil.Clamp(gains.HorizontalThrustMarginFraction, 0.0, 0.9) * _maxSpecificThrust;

        _maxTiltRad = MathUtil.Clamp(limits.MaxTiltRad, 1.0 * MathUtil.Deg2Rad, 85.0 * MathUtil.Deg2Rad);
        _tanMaxTilt = System.Math.Tan(_maxTiltRad);
        _cosMaxTilt = System.Math.Cos(_maxTiltRad);
        _maxHorizontalSpeed = System.Math.Max(0.0, limits.MaxHorizontalSpeed);
        _maxClimbRate = System.Math.Max(0.0, limits.MaxClimbRate);
        _maxDescentRate = System.Math.Max(0.0, limits.MaxDescentRate);
        _antiWindupGainXy = gains.VelocityPXy > 1e-9 ? 2.0 / gains.VelocityPXy : 0.0;

        _velocityDerivativeFilter = new LowPass1Vec3(gains.VelocityDerivativeCutoffHz);
        Reset();
    }

    /// <summary>Current estimate of hover thrust in newtons (model value corrected by the vertical integrator).</summary>
    public double HoverThrustEstimateN => _massKg * System.Math.Max(0.0, Frames.Gravity - _velocityIntegral.Z);

    /// <summary>Velocity-loop integrator, NED, in m/s^2 (negative Z = extra upward acceleration, e.g. vehicle heavier than modelled).</summary>
    public Vec3 VelocityIntegral => _velocityIntegral;

    /// <summary>Velocity setpoint (NED, m/s) of the last update, after the envelope clamps.</summary>
    public Vec3 LastVelocitySetpoint { get; private set; }

    /// <summary>Acceleration (NED, m/s^2) the last setpoint will produce if the inner loops track it, i.e. after thrust and tilt limiting.</summary>
    public Vec3 LastAccelerationSetpoint { get; private set; }

    /// <summary>True when the last update had to shorten the thrust vector (vertical limit, tilt limit or collective limit).</summary>
    public bool LastThrustLimited { get; private set; }

    /// <summary>Tilt limit actually enforced (rad): <see cref="OperationalLimits.MaxTiltRad"/> clamped to [1, 85] deg.</summary>
    public double MaxTiltRad => _maxTiltRad;

    /// <summary>Tracks a full position reference.</summary>
    /// <param name="reference">Smoothed reference from guidance (NED). Non-finite fields are ignored (treated as inactive / zero).</param>
    /// <param name="state">Current vehicle state estimate.</param>
    /// <param name="dt">Time since the previous call (s).</param>
    /// <param name="holding">Reserve tilt in a settled position hold.</param>
    public AttitudeThrustSetpoint Update(in PositionReference reference, in VehicleState state, double dt, bool holding = false)
    {
        if (!state.Position.IsFinite || !state.Velocity.IsFinite)
            return LevelFallback(reference.Yaw, state);

        double h = SanitizeDt(dt);
        Vec3 position = state.Position;
        Vec3 velocity = state.Velocity;
        Vec3 referencePosition = reference.Position;
        bool horizontalActive = reference.HorizontalPositionActive && double.IsFinite(referencePosition.X) && double.IsFinite(referencePosition.Y);
        bool verticalActive = reference.VerticalPositionActive && double.IsFinite(referencePosition.Z);
        Vec3 velocityFf = reference.Velocity.IsFinite ? reference.Velocity : Vec3.Zero;
        Vec3 accelerationFf = reference.Acceleration.IsFinite ? reference.Acceleration : Vec3.Zero;
        double yaw = double.IsFinite(reference.Yaw) ? reference.Yaw : FallbackYaw(state);
        double yawRate = double.IsFinite(reference.YawRate) ? reference.YawRate : 0.0;

        // ---- position P -> velocity setpoint --------------------------------------------------------------------
        double cx = 0, cy = 0, cz = 0;
        if (horizontalActive)
        {
            cx = _gains.PositionPXy * (referencePosition.X - position.X);
            cy = _gains.PositionPXy * (referencePosition.Y - position.Y);
            double cxy = System.Math.Sqrt(cx * cx + cy * cy);
            double maxXy = System.Math.Max(0.0, _gains.PositionCorrectionMaxSpeedXy);
            if (cxy > maxXy && cxy > 1e-12)
            {
                double s = maxXy / cxy;
                cx *= s;
                cy *= s;
            }
        }
        if (verticalActive)
        {
            double maxZ = System.Math.Max(0.0, _gains.PositionCorrectionMaxSpeedZ);
            cz = MathUtil.Clamp(_gains.PositionPZ * (referencePosition.Z - position.Z), -maxZ, maxZ);
        }
        Vec3 velocitySp = new Vec3(velocityFf.X + cx, velocityFf.Y + cy, velocityFf.Z + cz).ClampHorizontal(_maxHorizontalSpeed);
        velocitySp = velocitySp.WithZ(MathUtil.Clamp(velocitySp.Z, -_maxClimbRate, _maxDescentRate));

        // ---- velocity PID -> acceleration setpoint ---------------------------------------------------------------
        Vec3 velocityDot = UpdateVelocityDerivative(velocity, h);
        Vec3 velocityError = velocitySp - velocity;
        Vec3 accelerationSp = accelerationFf
            + new Vec3(_gains.VelocityPXy * velocityError.X, _gains.VelocityPXy * velocityError.Y, _gains.VelocityPZ * velocityError.Z)
            + _velocityIntegral
            - new Vec3(_gains.VelocityDXy * velocityDot.X, _gains.VelocityDXy * velocityDot.Y, _gains.VelocityDZ * velocityDot.Z);
        if (!accelerationSp.IsFinite) accelerationSp = Vec3.Zero;

        // ---- thrust vector with vertical priority and tilt limit --------------------------------------------------
        // In a settled hover keep some tilt in reserve. Release it smoothly when drift
        // or position error grows, and keep the full envelope for braking and landing.
        double tilt = _tanMaxTilt;
        if (holding && horizontalActive)
        {
            double drift = System.Math.Max(velocity.HorizontalLength, (referencePosition - position).HorizontalLength);
            tilt = System.Math.Tan(_maxTiltRad * (1 - 0.15 * MathUtil.Clamp01(1 - drift)));
        }
        Vec3 thrust = LimitThrustVector(accelerationSp, tilt, out bool saturatedUp, out bool saturatedDown, out bool horizontalLimited);
        Vec3 achievedAcceleration = thrust + Frames.GravityNed;

        // ---- integrators with anti-windup -------------------------------------------------------------------------
        if (h > 0)
        {
            double ex = velocityError.X - _antiWindupGainXy * (accelerationSp.X - achievedAcceleration.X);
            double ey = velocityError.Y - _antiWindupGainXy * (accelerationSp.Y - achievedAcceleration.Y);
            IntegrateHorizontal(ex, ey, h);
            IntegrateVertical(velocityError.Z, saturatedUp, saturatedDown, h);
        }

        LastVelocitySetpoint = velocitySp;
        LastAccelerationSetpoint = achievedAcceleration;
        LastThrustLimited = saturatedUp || saturatedDown || horizontalLimited;

        Quat attitude = AttitudeFromThrust(thrust, yaw, state.Attitude);
        return new AttitudeThrustSetpoint(attitude, _massKg * thrust.Length, yawRate);
    }

    /// <summary>
    /// Altitude-assist control for when horizontal position is unavailable (no GNSS): roll and pitch setpoints come
    /// from the pilot (or are zero), the vertical axis tracks <paramref name="verticalVelocity"/> (NED, + down)
    /// and, if <paramref name="holdAltitude"/> is set, also <paramref name="verticalPosition"/> (NED Z).
    /// </summary>
    /// <remarks>Roll and pitch are scaled down together if their combined tilt exceeds the tilt limit. The thrust is
    /// <c>mass * (g - az_sp) / (cos roll cos pitch)</c>, clamped to the collective limits. The horizontal integrator is frozen.</remarks>
    public AttitudeThrustSetpoint UpdateAltitudeOnly(double rollSp, double pitchSp, double yawSp, double yawRateFeedForward,
        double verticalPosition, double verticalVelocity, bool holdAltitude, in VehicleState state, double dt)
    {
        if (!state.Position.IsFinite || !state.Velocity.IsFinite)
            return LevelFallback(yawSp, state);

        double h = SanitizeDt(dt);
        double roll = double.IsFinite(rollSp) ? rollSp : 0.0;
        double pitch = double.IsFinite(pitchSp) ? pitchSp : 0.0;
        double yaw = double.IsFinite(yawSp) ? yawSp : FallbackYaw(state);
        double yawRate = double.IsFinite(yawRateFeedForward) ? yawRateFeedForward : 0.0;
        LimitTilt(ref roll, ref pitch);

        double vzSp = double.IsFinite(verticalVelocity) ? verticalVelocity : 0.0;
        if (holdAltitude && double.IsFinite(verticalPosition))
        {
            double maxZ = System.Math.Max(0.0, _gains.PositionCorrectionMaxSpeedZ);
            vzSp += MathUtil.Clamp(_gains.PositionPZ * (verticalPosition - state.Position.Z), -maxZ, maxZ);
        }
        vzSp = MathUtil.Clamp(vzSp, -_maxClimbRate, _maxDescentRate);

        Vec3 velocityDot = UpdateVelocityDerivative(state.Velocity, h);
        double ez = vzSp - state.Velocity.Z;
        double azSp = _gains.VelocityPZ * ez + _velocityIntegral.Z - _gains.VelocityDZ * velocityDot.Z;
        if (!double.IsFinite(azSp)) azSp = 0.0;

        double cosTilt = System.Math.Max(System.Math.Cos(roll) * System.Math.Cos(pitch), _cosMaxTilt);
        double thrustN = _massKg * (Frames.Gravity - azSp) / cosTilt;
        bool saturatedUp = false, saturatedDown = false;
        if (thrustN >= _maxThrustN) { thrustN = _maxThrustN; saturatedUp = true; }
        else if (thrustN <= _minThrustN) { thrustN = _minThrustN; saturatedDown = true; }

        if (h > 0) IntegrateVertical(ez, saturatedUp, saturatedDown, h);

        Quat attitude = Quat.FromEuler(roll, pitch, yaw);
        LastVelocitySetpoint = new Vec3(state.Velocity.X, state.Velocity.Y, vzSp);
        LastAccelerationSetpoint = attitude.Rotate(new Vec3(0, 0, -thrustN / _massKg)) + Frames.GravityNed;
        LastThrustLimited = saturatedUp || saturatedDown;
        return new AttitudeThrustSetpoint(attitude, thrustN, yawRate);
    }

    /// <summary>Clears integrators (call on takeoff/arming and on large mode changes).</summary>
    public void Reset()
    {
        _velocityIntegral = Vec3.Zero;
        _previousVelocity = Vec3.Zero;
        _hasPreviousVelocity = false;
        _velocityDerivativeFilter.Reset(Vec3.Zero);
        LastVelocitySetpoint = Vec3.Zero;
        LastAccelerationSetpoint = Vec3.Zero;
        LastThrustLimited = false;
    }

    // ---- internals ------------------------------------------------------------------------------------------------

    private static double SanitizeDt(double dt) => double.IsFinite(dt) && dt > 0 ? System.Math.Min(dt, MaxIntegrationDtS) : 0.0;

    private static double FallbackYaw(in VehicleState state) => state.Attitude.IsFinite ? state.Attitude.Yaw : 0.0;

    private AttitudeThrustSetpoint LevelFallback(double yaw, in VehicleState state)
    {
        double y = double.IsFinite(yaw) ? yaw : FallbackYaw(state);
        LastThrustLimited = false;
        return new AttitudeThrustSetpoint(Quat.FromYaw(y), MathUtil.Clamp(HoverThrustEstimateN, _minThrustN, _maxThrustN), 0.0);
    }

    /// <summary>Filtered derivative of the measured velocity (m/s^2). With h = 0 the filter output is held.</summary>
    private Vec3 UpdateVelocityDerivative(Vec3 velocity, double h)
    {
        if (!_hasPreviousVelocity)
        {
            _previousVelocity = velocity;
            _hasPreviousVelocity = true;
            return _velocityDerivativeFilter.Value;
        }
        if (h <= 0) return _velocityDerivativeFilter.Value;
        Vec3 raw = (velocity - _previousVelocity) / h;
        _previousVelocity = velocity;
        return _velocityDerivativeFilter.Update(raw, h);
    }

    private void IntegrateHorizontal(double ex, double ey, double h)
    {
        double ix = _velocityIntegral.X + _gains.VelocityIXy * ex * h;
        double iy = _velocityIntegral.Y + _gains.VelocityIXy * ey * h;
        double limit = System.Math.Max(0.0, _gains.VelocityIntegratorLimitXy);
        double n = System.Math.Sqrt(ix * ix + iy * iy);
        if (n > limit && n > 1e-12)
        {
            double s = limit / n;
            ix *= s;
            iy *= s;
        }
        if (double.IsFinite(ix) && double.IsFinite(iy))
            _velocityIntegral = new Vec3(ix, iy, _velocityIntegral.Z);
    }

    private void IntegrateVertical(double ez, bool saturatedUp, bool saturatedDown, double h)
    {
        // NED: ez < 0 asks for more upward acceleration (more thrust), ez > 0 for less.
        if ((saturatedUp && ez < 0) || (saturatedDown && ez > 0)) return;
        double limit = System.Math.Max(0.0, _gains.VelocityIntegratorLimitZ);
        double iz = MathUtil.Clamp(_velocityIntegral.Z + _gains.VelocityIZ * ez * h, -limit, limit);
        if (double.IsFinite(iz))
            _velocityIntegral = _velocityIntegral.WithZ(iz);
    }

    /// <summary>
    /// Converts an acceleration setpoint into the achievable specific-thrust vector t (NED, m/s^2, pointing up for hover),
    /// satisfying the vertical component first, then shortening the horizontal part to respect tilt and collective limits.
    /// </summary>
    private Vec3 LimitThrustVector(Vec3 accelerationSp, double tanTilt, out bool saturatedUp, out bool saturatedDown, out bool horizontalLimited)
    {
        double tx = accelerationSp.X;
        double ty = accelerationSp.Y;
        double up = Frames.Gravity - accelerationSp.Z; // upward specific thrust demanded
        double xyNorm = System.Math.Sqrt(tx * tx + ty * ty);

        // Vertical priority, but keep a horizontal margin so a saturated climb keeps some position authority.
        double reservedXy = System.Math.Min(xyNorm, _horizontalMarginSpecific);
        double upMax = System.Math.Max(_minSpecificThrust, MathUtil.SafeSqrt(_maxSpecificThrust * _maxSpecificThrust - reservedXy * reservedXy));
        saturatedUp = false;
        saturatedDown = false;
        if (up >= upMax) { up = upMax; saturatedUp = true; }
        else if (up <= _minSpecificThrust) { up = _minSpecificThrust; saturatedDown = true; }

        // Horizontal: within the tilt cone and within what is left of the collective.
        double xyMax = System.Math.Min(up * tanTilt, MathUtil.SafeSqrt(_maxSpecificThrust * _maxSpecificThrust - up * up));
        horizontalLimited = false;
        if (xyNorm > xyMax)
        {
            double s = xyNorm > 1e-12 ? xyMax / xyNorm : 0.0;
            tx *= s;
            ty *= s;
            horizontalLimited = true;
        }
        return new Vec3(tx, ty, -up);
    }

    /// <summary>
    /// Attitude whose body Z axis is opposite to the thrust vector and whose heading follows <paramref name="yaw"/>:
    /// body_z = -t/|t|, x_c = (cos yaw, sin yaw, 0), body_y = normalize(body_z x x_c), body_x = body_y x body_z.
    /// </summary>
    private static Quat AttitudeFromThrust(Vec3 thrust, double yaw, Quat fallback)
    {
        Vec3 bodyZ = (-thrust).Normalized();
        if (bodyZ.LengthSquared < 0.5) bodyZ = Vec3.UnitZ;
        Vec3 headingX = new(System.Math.Cos(yaw), System.Math.Sin(yaw), 0.0);
        Vec3 bodyY = Vec3.Cross(bodyZ, headingX);
        double l = bodyY.Length;
        if (l < 1e-6)
        {
            // Thrust (nearly) horizontal along the heading: impossible within the tilt limit; keep the current attitude.
            return fallback.IsFinite && fallback.Norm > 0.5 ? fallback.Normalized() : Quat.FromYaw(yaw);
        }
        bodyY /= l;
        Vec3 bodyX = Vec3.Cross(bodyY, bodyZ);
        return Quat.FromMatrix(Mat3.FromColumns(bodyX, bodyY, bodyZ));
    }

    /// <summary>Scales roll and pitch together so the combined tilt (acos(cos roll cos pitch)) is within the limit.</summary>
    private void LimitTilt(ref double roll, ref double pitch)
    {
        roll = MathUtil.Clamp(roll, -_maxTiltRad, _maxTiltRad);
        pitch = MathUtil.Clamp(pitch, -_maxTiltRad, _maxTiltRad);
        if (System.Math.Cos(roll) * System.Math.Cos(pitch) >= _cosMaxTilt) return;
        double lo = 0.0, hi = 1.0;
        for (int i = 0; i < 40; i++)
        {
            double mid = 0.5 * (lo + hi);
            if (System.Math.Cos(mid * roll) * System.Math.Cos(mid * pitch) >= _cosMaxTilt) lo = mid;
            else hi = mid;
        }
        roll *= lo;
        pitch *= lo;
    }
}
