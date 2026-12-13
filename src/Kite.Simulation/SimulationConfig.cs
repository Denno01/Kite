using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Simulation;

/// <summary>
/// Everything that defines one simulated flight: the ground-truth airframe, camera, battery, wind, sensor models,
/// physics rate, random seed and initial pose. Two <see cref="SimWorld"/> instances built from equal configs (and equal
/// scenes) and driven with the same inputs produce bit-identical results.
/// </summary>
public sealed record SimulationConfig
{
    /// <summary>Ground-truth airframe. The fly-by-wire gets its own (possibly deliberately wrong) copy.</summary>
    public AirframeSpec Airframe { get; init; } = new();

    /// <summary>Camera and gimbal used for the gimbal actuator limits and by the simulated tracker.</summary>
    public CameraSpec Camera { get; init; } = new();

    /// <summary>Scene brightness for the camera's exposure (EV at ISO 100): 15 full sun, 14 bright day, 12 overcast, 9 dusk.</summary>
    public double LightEv100 { get; init; } = 14;

    /// <summary>Flight battery and propulsion power model.</summary>
    public BatterySpec Battery { get; init; } = new();

    /// <summary>Wind field (calm by default).</summary>
    public WindSpec Wind { get; init; } = new();

    /// <summary>Sensor error models (typical consumer hardware by default).</summary>
    public SensorSpec Sensors { get; init; } = new();

    /// <summary>Rigid-body integration and IMU rate (Hz). Host step sizes should be multiples of 1/PhysicsRateHz.</summary>
    public double PhysicsRateHz { get; init; } = 1000.0;

    /// <summary>Master seed. Every random stream (wind, each sensor) is derived from it.</summary>
    public int Seed { get; init; } = 1;

    /// <summary>Initial centre-of-mass position, NED metres. Down &gt;= 0 means resting on the ground.</summary>
    public Vec3 InitialPosition { get; init; } = Vec3.Zero;

    /// <summary>Initial heading (rad, 0 = north, +pi/2 = east). The vehicle always starts level and at rest.</summary>
    public double InitialYaw { get; init; }

    // ---- Contact and damage model ------------------------------------------------------------------------

    /// <summary>Touching the ground faster than this (m/s, downwards) destroys the vehicle.</summary>
    public double CrashVerticalSpeedMps { get; init; } = 2.5;

    /// <summary>Touching the ground with more tilt than this (deg) destroys the vehicle (it tips over).</summary>
    public double CrashTiltDeg { get; init; } = 45.0;

    /// <summary>
    /// Touching the ground with more horizontal speed than this (m/s) tips the vehicle over. Set to
    /// <see cref="double.PositiveInfinity"/> to disable.
    /// </summary>
    public double CrashHorizontalSpeedMps { get; init; } = 4.0;

    /// <summary>Radius of the sphere used for obstacle collisions (m). Covers props and arms of a 10-inch quad.</summary>
    public double CollisionRadiusM { get; init; } = 0.35;

    /// <summary>Coulomb friction coefficient between landing gear and ground.</summary>
    public double GroundFriction { get; init; } = 0.8;

    /// <summary>3-axis gimbal model (realistic by default; <see cref="GimbalSpec.Perfect"/> for an ideal one).</summary>
    public GimbalSpec Gimbal { get; init; } = GimbalSpec.Default;

    /// <summary>Default configuration: 1.6 kg quad on the home pad, calm air, consumer-grade sensors.</summary>
    public static SimulationConfig Default { get; } = new();

    /// <summary>Physics step (s).</summary>
    public double PhysicsDt => 1.0 / PhysicsRateHz;
}
