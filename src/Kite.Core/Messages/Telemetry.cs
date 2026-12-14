using System.Text.Json.Serialization;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Core.Messages;

/// <summary>High-level flight mode of the fly-by-wire.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<FlightMode>))]
public enum FlightMode
{
    /// <summary>On the ground (disarmed, or armed with motors idling).</summary>
    Idle,
    Takeoff,
    /// <summary>Position hold (loiter).</summary>
    Hold,
    /// <summary>Executing AI objectives.</summary>
    Shot,
    /// <summary>Pilot flies with position assistance (sticks = velocity, centred = hold).</summary>
    Manual,
    /// <summary>Pilot flies with altitude assistance only (sticks = attitude). Used when GNSS is unavailable.</summary>
    ManualAltitude,
    ReturnHome,
    Land,
    /// <summary>Descend in place, used when position or battery can no longer be trusted.</summary>
    EmergencyLand,
    /// <summary>Motors stopped in flight (pilot kill switch) or after a detected crash.</summary>
    Terminated,
}

/// <summary>Currently active failsafe conditions.</summary>
[Flags]
[JsonConverter(typeof(JsonStringEnumConverter<FailsafeFlags>))]
public enum FailsafeFlags
{
    None = 0,
    LaptopLinkLost = 1 << 0,
    RcLinkLost = 1 << 1,
    BatteryLow = 1 << 2,
    BatteryCritical = 1 << 3,
    GeofenceBreach = 1 << 4,
    PilotDistanceExceeded = 1 << 5,
    AltitudeCeilingBreach = 1 << 6,
    GnssLost = 1 << 7,
    EstimatorFailure = 1 << 8,
    ObjectiveTimeout = 1 << 9,
    PositionTrackingLost = 1 << 10,
    AttitudeUpset = 1 << 11,
    /// <summary>Battery below <c>OperationalLimits.BatteryReserveFraction</c>: lands in place at once.</summary>
    BatteryReserve = 1 << 12,
}

[JsonConverter(typeof(JsonStringEnumConverter<VerdictKind>))]
public enum VerdictKind
{
    /// <summary>Executed as requested.</summary>
    Accepted,
    /// <summary>Executed after being clipped to the envelope (see <see cref="ObjectiveVerdict.Constraints"/>).</summary>
    Modified,
    /// <summary>Not executed (see <see cref="ObjectiveVerdict.Reject"/>).</summary>
    Rejected,
}

/// <summary>Which envelope constraints modified an objective.</summary>
[Flags]
[JsonConverter(typeof(JsonStringEnumConverter<ConstraintFlags>))]
public enum ConstraintFlags
{
    None = 0,
    AltitudeCeiling = 1 << 0,
    AltitudeFloor = 1 << 1,
    GeofenceKeepIn = 1 << 2,
    NoFlyZone = 1 << 3,
    PilotDistance = 1 << 4,
    HorizontalSpeed = 1 << 5,
    VerticalSpeed = 1 << 6,
    SubjectStandoff = 1 << 7,
    YawRate = 1 << 8,
    GimbalLimit = 1 << 9,
    BrakingDistance = 1 << 10,
    /// <summary>Kept away from an uninvolved person reported in <see cref="MotionObjective.Bystanders"/>.</summary>
    Bystander = 1 << 11,
    /// <summary>Speed capped because the pilot selected low-speed mode.</summary>
    LowSpeedMode = 1 << 12,
    /// <summary>A camera request was clipped to what the camera can do (see the verdict's detail).</summary>
    CameraLimit = 1 << 13,
}

[JsonConverter(typeof(JsonStringEnumConverter<RejectReason>))]
public enum RejectReason
{
    None,
    /// <summary>NaN, infinity or absurd magnitude in a field.</summary>
    InvalidNumber,
    /// <summary>Neither position nor velocity given, or other structural problem.</summary>
    Malformed,
    /// <summary>Sequence number not newer than the last accepted one from this source.</summary>
    OutOfSequence,
    /// <summary>TTL is zero/negative or already expired at reception.</summary>
    Expired,
    /// <summary>The current flight mode does not execute objectives (e.g. Manual, ReturnHome).</summary>
    WrongMode,
    /// <summary>The source is not allowed to issue this message.</summary>
    NotAuthorized,
    /// <summary>Messages are arriving faster than OperationalLimits.MaxObjectiveRateHz.</summary>
    RateLimited,
    /// <summary>The objective cannot be made safe by clipping (e.g. no position estimate).</summary>
    Unsafe,
}

/// <summary>The FBW's decision about one objective or command.</summary>
public readonly record struct ObjectiveVerdict(
    double Time,
    MessageSource Source,
    uint Sequence,
    VerdictKind Kind,
    ConstraintFlags Constraints,
    RejectReason Reject,
    string? Detail);

[JsonConverter(typeof(JsonStringEnumConverter<EventSeverity>))]
public enum EventSeverity { Info, Notice, Warning, Critical }

/// <summary>Something worth logging or showing to the pilot (mode change, failsafe, rejected command...).</summary>
public readonly record struct FlightEvent(double Time, EventSeverity Severity, string Category, string Message);

/// <summary>Snapshot of the drone's status, sent to the laptop at ~10-20 Hz.</summary>
public sealed record Telemetry
{
    /// <summary>What the camera is doing (settings actually in use, zoom, focus, recording); null without a camera.</summary>
    public Kite.Core.Camera.CameraStatus? Camera { get; init; }
    /// <summary>The operator holds the zoom: the AI's zoom requests are ignored until the operator gives it back.</summary>
    public bool OperatorZoom { get; init; }

    public double Time { get; init; }
    public FlightMode Mode { get; init; }
    public bool Armed { get; init; }
    public bool Landed { get; init; }

    public Vec3 Position { get; init; }
    public Vec3 Velocity { get; init; }
    public Quat Attitude { get; init; } = Quat.Identity;
    public double AltitudeAgl { get; init; }
    public Vec3 Home { get; init; }
    public double DistanceFromHome { get; init; }
    public double DistanceFromPilot { get; init; }

    public GimbalState Gimbal { get; init; }
    public double BatteryVoltage { get; init; }
    public double BatteryRemaining { get; init; }
    /// <summary>
    /// Seconds until the battery forces a landing: the critical-battery countdown while it runs, otherwise an estimate
    /// from the drain rate (shown when under 5 minutes). Null when not flying, already landing, or no estimate.
    /// </summary>
    public double? ForcedLandingInS { get; init; }

    public bool LaptopLinkOk { get; init; }
    public bool RcLinkOk { get; init; }
    public FailsafeFlags Failsafes { get; init; }
    public EstimatorStatus Estimator { get; init; }

    /// <summary>Smoothed reference the position controller is tracking.</summary>
    public Vec3 ReferencePosition { get; init; }
    public Vec3 ReferenceVelocity { get; init; }
    /// <summary>The (clipped) objective target currently being flown to, if any.</summary>
    public Vec3? ActiveTarget { get; init; }

    public ObjectiveVerdict? LastVerdict { get; init; }
    public string[] PreArmFailures { get; init; } = [];
    public string? StatusText { get; init; }
    /// <summary>True while the pilot's low-speed switch is on.</summary>
    public bool LowSpeedMode { get; init; }
    /// <summary>Ground speed limit currently enforced (m/s).</summary>
    public double SpeedLimit { get; init; }
    /// <summary>Wind estimated on board from tilt, thrust and GNSS velocity (NED m/s, direction the air moves towards). Zero on the ground.</summary>
    public Vec3 WindEstimate { get; init; }
}
