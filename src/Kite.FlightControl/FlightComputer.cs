using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.FlightControl.Control;

namespace Kite.FlightControl;

// ------------------------------------------------------------------------------------------------------------
// PUBLIC API IS FIXED (consumed by the simulation host and the sandbox). Implementation to be filled in.
// ------------------------------------------------------------------------------------------------------------

/// <summary>
/// The Kite fly-by-wire. Composes the state estimator, the guidance/supervision layer (mode manager, failsafes,
/// objective validation, envelope protection, trajectory shaping) and the control cascade.
/// Priority of authority: pilot (RC) &gt; failsafes &gt; operator &gt; AI.
/// </summary>
public sealed class FlightComputer : IFlightComputer
{
    public FlightComputer(FlightControlConfig config) => throw new NotImplementedException();

    public FlightControlConfig Config => throw new NotImplementedException();
    public double BaseRateHz => throw new NotImplementedException();

    public FlightOutputs Step(double time, in SensorFrame sensors, in RcInput rc) => throw new NotImplementedException();
    public ObjectiveVerdict OnObjective(ObjectiveMessage message, double receivedAt) => throw new NotImplementedException();
    public ObjectiveVerdict OnCommand(CommandMessage message, double receivedAt) => throw new NotImplementedException();
    public void OnHeartbeat(HeartbeatMessage message, double receivedAt) => throw new NotImplementedException();
    public Telemetry Telemetry => throw new NotImplementedException();
    public VehicleState EstimatedState => throw new NotImplementedException();
    public int DrainEvents(List<FlightEvent> sink) => throw new NotImplementedException();

    /// <summary>Current flight mode.</summary>
    public FlightMode Mode => throw new NotImplementedException();
    public bool Armed => throw new NotImplementedException();
    /// <summary>Reference currently given to the position controller (for visualisation and logs).</summary>
    public PositionReference CurrentReference => throw new NotImplementedException();

    /// <summary>
    /// DEBUG/VALIDATION ONLY: when set, replaces the estimator output with this state (e.g. simulator ground truth)
    /// so controller behaviour can be separated from estimation errors. Must be null in real flight.
    /// </summary>
    public VehicleState? ExternalStateOverride { get; set; }
}
