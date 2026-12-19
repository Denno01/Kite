using Kite.Core.Hal;
using Kite.Core.Messages;
using Kite.Shots;
using Kite.Testbed;

namespace Kite.Sandbox;

/// <summary>One simulated crew launch, shared by the planner and the dashboard take-off button.</summary>
internal sealed class MissionLaunch(SimulationHost host, ShotPlan? plan, double altitude)
{
    private readonly double _started = host.Time;
    private double? _switchLowSince;
    private bool _armRequested;
    private bool _sawArmed = host.Fbw.Armed;
    private double _nextTakeoff;
    private int _takeoffAttempts;

    public string Status { get; private set; } = "launching...";

    public void Cancel()
    {
        // Withdraw an unconfirmed request. Never switch off a pilot-armed or flying vehicle.
        if (_armRequested && !host.Fbw.Armed && host.World.OnGround) host.Pilot.ArmSwitch = false;
    }

    /// <summary>Called once per render frame. A message ends the sequence, null means still pending.</summary>
    public string? Update()
    {
        var fbw = host.Fbw;
        var pilot = host.Pilot;
        var rc = host.LastRcFrameSeen;
        string what = plan is null ? "Take-off" : "Mission launch";
        if (fbw.Mode is FlightMode.ReturnHome or FlightMode.Land or FlightMode.EmergencyLand or FlightMode.Terminated
            || host.World.Crashed || pilot.KillSwitch || pilot.ReturnSwitch)
            return $"{what} cancelled by pilot or flight mode ({fbw.Mode})";

        if (!fbw.Armed)
        {
            if (_sawArmed) return $"{what} cancelled: drone disarmed";
            var reason = fbw.PreArmChecks().FirstOrDefault();
            if (host.Time - _started >= 10)
                return $"{what} stopped after 10 s: {reason ?? "arming not confirmed"}";
            if (reason != null)
            {
                Status = $"waiting for pre-arm checks: {reason}";
                return null;
            }

            Status = "pilot arming...";
            if (_armRequested) return null; // Keep the rising edge asserted until the FBW responds.
            pilot.ModeSwitch = RcModeSwitch.Hold;
            pilot.ArmSwitch = false;
            // An auto-disarm can leave the transmitter high. Wait for a fresh low frame
            // and a guidance tick before raising the switch, independent of render FPS.
            if (!rc.Valid || rc.Time < _started || rc.ArmSwitch || rc.ModeSwitch != RcModeSwitch.Hold)
            {
                _switchLowSince = null;
                return null;
            }
            _switchLowSince ??= host.Time;
            if (host.Time - _switchLowSince < 2 / fbw.Config.OuterRateHz) return null;
            pilot.ArmSwitch = true;
            _armRequested = true;
            return null;
        }

        _sawArmed = true;
        if (fbw.Mode == FlightMode.Idle)
        {
            Status = "taking off...";
            // A dropped command leaves the FBW in armed Idle. Retry only after the
            // previous one-second command has expired, without ever re-arming.
            if (host.Time < _nextTakeoff) return null;
            if (_takeoffAttempts >= 3 || !rc.Valid || !rc.ArmSwitch || !pilot.ArmSwitch)
                return $"{what} stopped: take-off not confirmed";
            host.Laptop.SendCommand(CommandType.Takeoff, altitude);
            _takeoffAttempts++;
            _nextTakeoff = host.Time + 1.1;
            return null;
        }
        if (fbw.Mode is FlightMode.Manual or FlightMode.ManualAltitude)
        {
            pilot.ModeSwitch = RcModeSwitch.Hold;
            Status = "pilot hands over (HOLD)...";
            return null;
        }
        if (fbw.Mode == FlightMode.Takeoff) { Status = "climbing..."; return null; }
        if (plan is null) return $"Take-off complete: holding at {host.World.Truth.AltitudeAgl:F0} m";

        pilot.ModeSwitch = RcModeSwitch.Shot;
        Status = "pilot enables AI authority (SHOT)...";
        if (!rc.Valid || rc.ModeSwitch != RcModeSwitch.Shot) return null;
        host.Laptop.StartShot(plan);
        return $"Mission started: {plan.Segments.Sum(s => s.Waypoints?.Length ?? 0)} waypoints, then {plan.EndAction}";
    }
}
