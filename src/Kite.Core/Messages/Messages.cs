using System.Text.Json.Serialization;
using Kite.Core.Camera;
using Kite.Core.Math;

namespace Kite.Core.Messages;

// ============================================================================================================
// Contract between the field laptop (operator dashboard + AI tracker/shot executor) and the drone.
// The laptop sends MOTION OBJECTIVES and COMMANDS; it never sends motor or attitude commands.
// The drone answers with TELEMETRY and an OBJECTIVE VERDICT for each objective. See docs/PROTOCOL.md.
// ============================================================================================================

/// <summary>Who produced a message on the laptop side.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<MessageSource>))]
public enum MessageSource
{
    /// <summary>A human action on the dashboard (button press).</summary>
    Operator,
    /// <summary>The AI (tracker / shot executor). Has the least authority.</summary>
    Ai,
}

/// <summary>
/// Common header. <see cref="Sequence"/> must increase for each source; <see cref="TimeToLive"/> is how long
/// (seconds after reception) the content may be acted on; the FBW clamps it to OperationalLimits.MaxObjectiveTtl.
/// <see cref="SentTime"/> is the sender's clock and is used only for latency statistics.
/// </summary>
public readonly record struct MessageHeader(MessageSource Source, uint Sequence, double SentTime, double TimeToLive);

[JsonConverter(typeof(JsonStringEnumConverter<HeadingMode>))]
public enum HeadingMode
{
    /// <summary>Keep the current heading.</summary>
    Hold,
    /// <summary>Fly with the nose at <see cref="HeadingTarget.YawRad"/>.</summary>
    Absolute,
    /// <summary>Point the nose at <see cref="HeadingTarget.LookAt"/> (typically the subject).</summary>
    LookAt,
    /// <summary>Point the nose along the direction of travel.</summary>
    AlongVelocity,
}

public sealed record HeadingTarget
{
    public HeadingMode Mode { get; init; } = HeadingMode.Hold;
    public double YawRad { get; init; }
    public Vec3 LookAt { get; init; }

    public static HeadingTarget Hold { get; } = new();
    public static HeadingTarget Absolute(double yawRad) => new() { Mode = HeadingMode.Absolute, YawRad = yawRad };
    public static HeadingTarget Towards(Vec3 point) => new() { Mode = HeadingMode.LookAt, LookAt = point };
}

[JsonConverter(typeof(JsonStringEnumConverter<GimbalMode>))]
public enum GimbalMode
{
    /// <summary>Use <see cref="GimbalTarget.PitchRad"/> and <see cref="GimbalTarget.YawRelRad"/> directly.</summary>
    Angles,
    /// <summary>Aim so that <see cref="GimbalTarget.LookAt"/> appears at (FrameOffsetX, FrameOffsetY) in the image.</summary>
    LookAt,
}

public sealed record GimbalTarget
{
    public GimbalMode Mode { get; init; } = GimbalMode.Angles;
    public double PitchRad { get; init; }
    public double YawRelRad { get; init; }
    public Vec3 LookAt { get; init; }
    /// <summary>Desired horizontal image position of the look-at point, -1 (left edge) .. +1 (right edge).</summary>
    public double FrameOffsetX { get; init; }
    /// <summary>Desired vertical image position of the look-at point, -1 (top) .. +1 (bottom).</summary>
    public double FrameOffsetY { get; init; }

    public static GimbalTarget Angles(double pitchRad, double yawRelRad = 0) => new() { Mode = GimbalMode.Angles, PitchRad = pitchRad, YawRelRad = yawRelRad };
    public static GimbalTarget Aim(Vec3 point, double frameX = 0, double frameY = 0) => new() { Mode = GimbalMode.LookAt, LookAt = point, FrameOffsetX = frameX, FrameOffsetY = frameY };
}

/// <summary>
/// A motion objective: where the drone should be (and how fast it should be moving there), where the nose and
/// the camera should point. All positions NED in metres relative to home, velocities NED in m/s.
/// The FBW decides IF and HOW to execute it (it may clip it, slow it down, or reject it).
/// </summary>
public sealed record MotionObjective
{
    /// <summary>Target position. Null = velocity-only objective (the drone flies <see cref="Velocity"/>).</summary>
    public Vec3? Position { get; init; }
    /// <summary>Feed-forward velocity (how the target point is moving). Null = 0.</summary>
    public Vec3? Velocity { get; init; }
    public HeadingTarget Heading { get; init; } = HeadingTarget.Hold;
    public GimbalTarget? Gimbal { get; init; }
    /// <summary>Where the AI believes the subject is; lets the FBW enforce the minimum stand-off distance.</summary>
    public Vec3? SubjectPosition { get; init; }
    /// <summary>Optional additional speed cap (m/s). Can only lower the FBW limits, never raise them.</summary>
    public double? SpeedLimit { get; init; }
    /// <summary>
    /// Positions (NED, on the ground) of UNINVOLVED people detected by the AI. The FBW keeps at least
    /// max(MinBystanderDistance, altitude, BystanderTimeHorizonS x max speed) horizontally from each of them
    /// (EASA AMC1 UAS.OPEN.040(1)). Null or empty = none detected; this never replaces the pilot's own lookout.
    /// </summary>
    public Vec3[]? Bystanders { get; init; }
}

[JsonConverter(typeof(JsonStringEnumConverter<CommandType>))]
public enum CommandType
{
    Arm,
    Disarm,
    Takeoff,
    Land,
    ReturnHome,
    Hold,
    /// <summary>Enter Shot mode: from now on AI objectives are executed.</summary>
    StartShot,
    /// <summary>Leave Shot mode and hold position.</summary>
    StopShot,
    /// <summary>
    /// Flight termination: motors off at once, the drone falls. From the operator's dashboard (emergency kill) when
    /// OperationalLimits.AllowOperatorTerminate is on (the default); never from the AI. The pilot's RC kill switch always works.
    /// </summary>
    Terminate,
    /// <summary>
    /// Manned traffic seen: abort the shot and descend quickly to OperationalLimits.TrafficAvoidAltitudeAgl, then hold
    /// (EASA GM1 UAS.OPEN.060(2)(b)). Accepted from the operator and from the AI.
    /// </summary>
    TrafficAvoid,
    /// <summary>
    /// Operator only: acknowledge the warnings that stopped the shot and go back to Shot mode, so the laptop can resume
    /// its last plan. Accepted in flight from Hold (or from a return home the operator or the laptop link caused), with
    /// the pilot's switch in SHOT and no blocking failsafe still active.
    /// </summary>
    ResumeShot,
    /// <summary>
    /// Operator only: forced landing in place (FlightMode.EmergencyLand). The drone descends at its normal landing rates
    /// whatever the wind, brakes against the drift but never flies back to a spot, and accepts no further mode change
    /// from the operator or the AI: only the pilot (sticks, mode switch, kill switch) can take over.
    /// </summary>
    ForceLand,
    /// <summary>
    /// Operator only: stop a landing before touchdown and hold (at least <c>FlightComputer.AbortLandingMinHeightM</c>
    /// above the ground). Accepted only for a landing the operator or the AI asked for (a land command, or the end of a
    /// return home they asked for) while nothing that requires the landing is still active; never for a failsafe or
    /// forced landing, which only the pilot can take over.
    /// </summary>
    AbortLanding,
}

/// <summary>Discrete command. Param meaning depends on the type (Takeoff: altitude AGL in m, 0 = default).</summary>
public sealed record VehicleCommand(CommandType Type, double Param = 0);

/// <summary>Objective as received over the link.</summary>
public sealed record ObjectiveMessage(MessageHeader Header, MotionObjective Objective);
/// <summary>Command as received over the link.</summary>
public sealed record CommandMessage(MessageHeader Header, VehicleCommand Command);
/// <summary>Keep-alive from the laptop (send at 5 Hz or more even when idle).</summary>
public sealed record HeartbeatMessage(MessageHeader Header);
/// <summary>Camera settings as received over the link (only the fields that are set change). See docs/PROTOCOL.md.</summary>
public sealed record CameraMessage(MessageHeader Header, CameraSettings Settings);

/// <summary>
/// Subject estimate produced by the tracker on the laptop (or by the simulated tracker in the sandbox).
/// Confidence in [0,1]; Visible = false when the subject is currently not detected (prediction only).
/// </summary>
/// <remarks>Image-space detection (what a vision model reports): ImageX and ImageY in -1..1 like
/// <see cref="GimbalTarget.FrameOffsetX"/>, ImageHeight the subject's height as a fraction of the frame height.</remarks>
public readonly record struct SubjectTrack(double Time, string SubjectId, Vec3 Position, Vec3 Velocity, double Confidence, bool Visible,
    double? ImageX = null, double? ImageY = null, double? ImageHeight = null);
