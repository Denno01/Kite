using Kite.Core.Hal;
using Kite.Core.Messages;
using Kite.Shots;
using Kite.Testbed;

namespace Kite.Sandbox;

/// <summary>One simulated crew launch, shared by the planner and the dashboard take-off button.</summary>
internal sealed class MissionLaunch(SimulationHost host, ShotPlan? plan, double altitude)
{
    private enum ArmPhase { CheckExistingHigh, PrepareLow, AwaitArm, Armed }

    private readonly double _started = host.Time;
    private ArmPhase _phase = host.Fbw.Armed ? ArmPhase.Armed :
        host.Pilot.ArmSwitch ? ArmPhase.CheckExistingHigh : ArmPhase.PrepareLow;
    private double? _switchSince;
    private double? _armedAt;
    private double _nextTakeoff;
    private int _takeoffAttempts;
    private readonly CancellationTokenSource _queuedTakeoff = new();

    public string Status { get; private set; } = "launching...";

    public void Cancel()
    {
        // Only a simulator request still in the queue can be withdrawn. Never disarm a flying vehicle.
        _queuedTakeoff.Cancel();
        if (_phase == ArmPhase.AwaitArm && !host.Fbw.Armed && host.World.OnGround)
            host.Pilot.ArmSwitch = false;
    }

    private string? Arm(string what, RcInput rc)
    {
        if (_phase == ArmPhase.Armed) return $"{what} cancelled: drone disarmed";
        var pilot = host.Pilot;
        if ((_phase is ArmPhase.CheckExistingHigh or ArmPhase.AwaitArm) && !pilot.ArmSwitch)
            return $"{what} cancelled: arm switch off";
        var reason = host.Fbw.PreArmChecks().FirstOrDefault();
        if (host.Time - _started >= 10)
            return $"{what} stopped after 10 s: {reason ?? "arming not confirmed"}";
        if (reason != null)
        {
            Status = $"waiting for pre-arm checks: {reason}";
            _switchSince = null;
            return null;
        }

        // Leave an outstanding pilot request high until it has reached the receiver and
        // crossed a guidance tick. Only a stale high (e.g. after auto-disarm) needs resetting.
        if (_phase == ArmPhase.AwaitArm) return null;
        bool high = _phase == ArmPhase.CheckExistingHigh;
        Status = high ? "ARM: checking pilot request..." : "ARM: waiting for RC ready...";
        if (!high) pilot.ModeSwitch = RcModeSwitch.Hold;
        if (!rc.Valid || rc.Time < _started || rc.ArmSwitch != high || (!high && rc.ModeSwitch != RcModeSwitch.Hold))
        {
            _switchSince = null;
            return null;
        }
        _switchSince ??= host.Time;
        if (host.Time - _switchSince < 2 / host.Fbw.Config.OuterRateHz) return null;
        _switchSince = null;
        if (high)
        {
            pilot.ArmSwitch = false;
            _phase = ArmPhase.PrepareLow;
            return null;
        }

        pilot.ArmSwitch = true;
        _phase = ArmPhase.AwaitArm;
        Status = "ARM requested: waiting for flight controller...";
        return null;
    }

    private string? Takeoff(string what, RcInput rc)
    {
        if (!host.Pilot.ArmSwitch || !rc.Valid || !rc.ArmSwitch || !host.World.OnGround)
            return $"{what} cancelled: check RC and ground state";
        _armedAt ??= host.Time;
        if (host.Time < _nextTakeoff) return null;
        if (_takeoffAttempts >= 3) return $"{what} stopped: take-off not confirmed";

        // Require an armed Idle report for this attempt, including before any retry.
        if (!host.ArmedOutput || !host.Laptop.ConfirmsArmedIdle(_armedAt.Value))
        {
            Status = "ARM: waiting for telemetry confirmation...";
            if (host.Time - _armedAt.Value >= 3) return $"{what} stopped: no ARM confirmation";
            return null;
        }
        host.Laptop.SendCommand(CommandType.Takeoff, altitude, cancellation: _queuedTakeoff.Token);
        _takeoffAttempts++;
        _nextTakeoff = host.Time + 1.1; // previous one-second TTL must expire first
        Status = $"ARM confirmed: TAKEOFF requested ({_takeoffAttempts}/3)";
        return null;
    }

    /// <summary>Called once per render frame. A message ends the sequence, null means still pending.</summary>
    public string? Update()
    {
        var fbw = host.Fbw;
        var pilot = host.Pilot;
        var rc = host.LastRcFrameSeen;
        string what = plan is null ? "Take-off" : "Mission launch";
        if (_queuedTakeoff.IsCancellationRequested || host.World.Crashed || pilot.KillSwitch || pilot.ReturnSwitch ||
            fbw.Mode is FlightMode.ReturnHome or FlightMode.Land or FlightMode.EmergencyLand or FlightMode.Terminated)
            return $"{what} cancelled by pilot or flight mode ({fbw.Mode})";

        if (!fbw.Armed) return Arm(what, rc);
        _phase = ArmPhase.Armed;
        if (fbw.Mode == FlightMode.Idle) return Takeoff(what, rc);
        if (fbw.Mode is FlightMode.Manual or FlightMode.ManualAltitude)
        {
            if (_takeoffAttempts > 0) return $"{what} cancelled: pilot took control";
            pilot.ModeSwitch = RcModeSwitch.Hold;
            Status = "pilot hands over (HOLD)...";
            return null;
        }
        if (fbw.Mode == FlightMode.Takeoff) { Status = "TAKEOFF: climbing to HOLD..."; return null; }
        if (!host.Airborne || fbw.Mode is not (FlightMode.Hold or FlightMode.Shot))
            return $"{what} stopped: not holding in flight";
        if (plan is null) return $"Take-off complete: holding at {host.World.Truth.AltitudeAgl:F0} m";

        pilot.ModeSwitch = RcModeSwitch.Shot;
        Status = "pilot enables AI authority (SHOT)...";
        if (!rc.Valid || rc.ModeSwitch != RcModeSwitch.Shot) return null;
        host.Laptop.StartShot(plan);
        return $"Mission started: {plan.Segments.Sum(s => s.Waypoints?.Length ?? 0)} waypoints, then {plan.EndAction}";
    }
}
