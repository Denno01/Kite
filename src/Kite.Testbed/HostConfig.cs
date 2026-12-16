using Kite.Core.Math;
using Kite.FlightControl;
using Kite.Simulation;

namespace Kite.Testbed;

/// <summary>Configuration of one simulated flight session (world, vehicle truth, FBW config, links, rates).</summary>
public sealed record HostConfig
{
    public int Seed { get; init; } = 1;

    /// <summary>World to fly in. Null = <see cref="WorldScene.CreateDefault"/>.</summary>
    public WorldScene? Scene { get; init; }

    /// <summary>Simulator (ground truth) configuration. Null = defaults, seeded with <see cref="Seed"/>.</summary>
    public SimulationConfig? Simulation { get; init; }

    /// <summary>Fly-by-wire configuration. Null = defaults with the scene's suggested site (geofence, pilot position).</summary>
    public FlightControlConfig? FlightControl { get; init; }

    /// <summary>Laptop to drone radio link (objectives, commands, heartbeats).</summary>
    public LinkSpec Uplink { get; init; } = new();
    /// <summary>Drone to laptop radio link (telemetry, verdicts, events).</summary>
    public LinkSpec Downlink { get; init; } = new();
    /// <summary>Pilot RC link (independent radio).</summary>
    public LinkSpec RcLink { get; init; } = new() { LatencyS = 0.015, JitterS = 0.003, LossProbability = 0.005 };

    /// <summary>
    /// How the laptop finds the subject: the vision pipeline (an emulated detector and the laptop's own tracking, the
    /// default) or the old oracle tracker (the subject's true position with noise), kept for comparison.
    /// </summary>
    public PerceptionMode Perception { get; init; } = PerceptionMode.Vision;

    /// <summary>Emulated detector (vision mode). Null = defaults.</summary>
    public DetectorSpec? Detector { get; init; }

    /// <summary>Oracle tracker quality (oracle mode only). Null = defaults.</summary>
    public TrackerSpec? Tracker { get; init; }

    /// <summary>The operator's error when pointing out a subject on the map or video (m, per axis; vision mode).</summary>
    public double OperatorDesignationErrorM { get; init; } = 4.0;

    /// <summary>The laptop reports the people it sees who are not the subject, and the drone keeps its distance (vision mode).</summary>
    public bool ReportBystanders { get; init; } = true;

    public double RcFrameRateHz { get; init; } = 50.0;
    /// <summary>The RC receiver declares failsafe (frames with Valid = false) after this long without packets.</summary>
    public double RcReceiverFailsafeS { get; init; } = 0.2;
    public double LaptopRateHz { get; init; } = 20.0;
    public double HeartbeatRateHz { get; init; } = 5.0;
    public double TelemetryRateHz { get; init; } = 10.0;
    public double SafetySampleRateHz { get; init; } = 50.0;
    public double RecordRateHz { get; init; } = 25.0;

    /// <summary>Feed simulator ground truth to the FBW instead of its own estimate (controller debugging only).</summary>
    public bool UseTruthState { get; init; }

    /// <summary>Where the vehicle starts (NED). Default: the home pad.</summary>
    public Vec3 StartPosition { get; init; } = Vec3.Zero;
    public double StartYawRad { get; init; }
}
