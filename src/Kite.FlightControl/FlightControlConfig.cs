using Kite.Core.Vehicle;
using Kite.FlightControl.Control;
using Kite.FlightControl.Estimation;

namespace Kite.FlightControl;

/// <summary>Complete configuration of the fly-by-wire.</summary>
public sealed record FlightControlConfig
{
    public OperationalLimits Limits { get; init; } = OperationalLimits.Default;
    public SiteConfig Site { get; init; } = new();
    /// <summary>The FBW's internal model of the airframe (mass, inertia, motor layout). Need not match reality exactly.</summary>
    public AirframeSpec Model { get; init; } = AirframeSpec.Default;
    public CameraSpec Camera { get; init; } = CameraSpec.Default;
    public ControlGains Gains { get; init; } = new();
    public EstimatorConfig Estimator { get; init; } = new();
    /// <summary>Rate of <see cref="Kite.Core.IFlightComputer.Step"/> calls: estimator, attitude and rate loops.</summary>
    public double BaseRateHz { get; init; } = 500.0;
    /// <summary>Rate of the guidance layer: mode logic, failsafes, objective processing, trajectory shaping, position control.</summary>
    public double OuterRateHz { get; init; } = 50.0;
    /// <summary>Rate at which the telemetry snapshot is refreshed.</summary>
    public double TelemetryRateHz { get; init; } = 20.0;

    /// <summary>
    /// EU operator registration string including the 3 secret characters ("ITAxxxxxxxxxxxxc-sss"), as loaded into the
    /// remote-ID module. See <see cref="Kite.Core.Compliance.OperatorRegistration"/>.
    /// </summary>
    public string? OperatorRegistration { get; init; }
    /// <summary>
    /// When true the vehicle refuses to arm unless <see cref="OperatorRegistration"/> passes the consistency check
    /// (interlock proposed for privately built drones by EASA Opinion 06/2026).
    /// </summary>
    public bool RequireOperatorRegistration { get; init; }
    /// <summary>Seconds armed on the ground without taking off before automatic disarm.</summary>
    public double AutoDisarmDelayS { get; init; } = 10.0;
}
