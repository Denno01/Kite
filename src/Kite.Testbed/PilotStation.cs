using Kite.Core.Hal;
using Kite.Core.Math;

namespace Kite.Testbed;

/// <summary>
/// The remote pilot's RC transmitter. Scenarios script it; the 3D sandbox maps keyboard/gamepad onto it.
/// It is a separate radio link from the laptop: the pilot keeps control even if the laptop or the AI misbehave.
/// </summary>
public sealed class PilotStation
{
    /// <summary>Stick positions in [-1, 1] (see <see cref="RcInput"/> for conventions).</summary>
    public double Roll { get; set; }
    public double Pitch { get; set; }
    public double Yaw { get; set; }
    public double Throttle { get; set; }

    public RcModeSwitch ModeSwitch { get; set; } = RcModeSwitch.Hold;
    public bool ArmSwitch { get; set; }
    public bool ReturnSwitch { get; set; }
    public bool KillSwitch { get; set; }
    /// <summary>Low-speed mode switch (ground speed capped to OperationalLimits.LowSpeedLimit).</summary>
    public bool LowSpeed { get; set; }

    /// <summary>Fault injection: when true no RC packets reach the drone.</summary>
    public bool LinkCut { get; set; }

    /// <summary>When false the transmitter is switched off (no frames sent).</summary>
    public bool TransmitterOn { get; set; } = true;

    public void CenterSticks()
    {
        Roll = Pitch = Yaw = Throttle = 0;
    }

    public void SetSticks(double roll, double pitch, double yaw, double throttle)
    {
        Roll = MathUtil.Clamp(roll, -1, 1);
        Pitch = MathUtil.Clamp(pitch, -1, 1);
        Yaw = MathUtil.Clamp(yaw, -1, 1);
        Throttle = MathUtil.Clamp(throttle, -1, 1);
    }

    /// <summary>Builds the frame transmitted at <paramref name="time"/>.</summary>
    public RcInput Frame(double time) =>
        new(time, true, Roll, Pitch, Yaw, Throttle, ModeSwitch, ArmSwitch, ReturnSwitch, KillSwitch, LowSpeed);
}
