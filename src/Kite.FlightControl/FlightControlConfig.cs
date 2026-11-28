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
}
