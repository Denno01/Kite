using Kite.Core.Hal;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.Core;

/// <summary>
/// The onboard fly-by-wire as seen by its host (the simulator today, a hardware runtime later).
/// The host calls <see cref="Step"/> at a fixed base rate (500 Hz by default) from a SINGLE thread and delivers
/// link messages between steps from that same thread. Implementations are not thread-safe.
/// </summary>
public interface IFlightComputer
{
    /// <summary>Base loop rate the implementation expects <see cref="Step"/> to be called at.</summary>
    double BaseRateHz { get; }

    /// <summary>
    /// Runs one control cycle. <paramref name="sensors"/> holds the newest samples; <paramref name="rc"/> the newest
    /// pilot frame (Valid = false if the receiver reports loss). Returns motor and gimbal commands.
    /// </summary>
    FlightOutputs Step(double time, in SensorFrame sensors, in RcInput rc);

    /// <summary>Delivers a motion objective received from the laptop at local time <paramref name="receivedAt"/>.</summary>
    ObjectiveVerdict OnObjective(ObjectiveMessage message, double receivedAt);

    /// <summary>Delivers a discrete command received from the laptop.</summary>
    ObjectiveVerdict OnCommand(CommandMessage message, double receivedAt);

    /// <summary>Delivers a heartbeat received from the laptop.</summary>
    void OnHeartbeat(HeartbeatMessage message, double receivedAt);

    /// <summary>Latest telemetry snapshot (refreshed by <see cref="Step"/>).</summary>
    Telemetry Telemetry { get; }

    /// <summary>Latest onboard state estimate.</summary>
    VehicleState EstimatedState { get; }

    /// <summary>Moves events produced since the last call into <paramref name="sink"/>. Returns how many were added.</summary>
    int DrainEvents(List<FlightEvent> sink);
}
