using Kite.Core.Hal;
using Kite.Core.Vehicle;

namespace Kite.FlightControl.Estimation;

// ------------------------------------------------------------------------------------------------------------
// PUBLIC API IS FIXED (consumed by FlightComputer). Implementation to be filled in.
// ------------------------------------------------------------------------------------------------------------

/// <summary>Tuning and noise parameters of the state estimator. Add properties with sensible defaults as needed.</summary>
public sealed record EstimatorConfig
{
}

/// <summary>
/// Onboard navigation filter: fuses IMU, barometer, GNSS and magnetometer into a <see cref="VehicleState"/>
/// (NED position/velocity/acceleration, body-to-NED attitude, body rates) plus a health status.
/// </summary>
public sealed class StateEstimator
{
    public StateEstimator(EstimatorConfig config, double baseRateHz)
    {
        throw new NotImplementedException();
    }

    /// <summary>Processes one sensor frame. Called once per base-rate step, before the controllers.</summary>
    public void Update(double time, in SensorFrame sensors) => throw new NotImplementedException();

    /// <summary>Latest estimate.</summary>
    public VehicleState State => throw new NotImplementedException();

    /// <summary>Latest health status.</summary>
    public EstimatorStatus Status => throw new NotImplementedException();

    /// <summary>Set by the land detector: the vehicle is resting on the ground (allows zero-velocity updates).</summary>
    public bool LandedHint { get; set; }

    /// <summary>Called when the vehicle arms on the ground: re-zero the barometer offset and similar.</summary>
    public void OnArm() => throw new NotImplementedException();
}
