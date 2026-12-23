using Kite.Core.Messages;
using Kite.Sandbox;
using Kite.Shots;

namespace Kite.Testbed.Tests;

public sealed class MissionLaunchTests
{
    private static MissionLaunch Plan(SimulationHost h)
    {
        var check = MissionFlight.Preflight(h, ShotLibrary.Follow("red-car"));
        Assert.DoesNotContain(check.Issues, i => i.Level == RouteIssueLevel.Error);
        return new MissionLaunch(h, check.Plan, MissionFlight.TakeoffHeight(check.Plan));
    }

    private static string Run(SimulationHost h, MissionLaunch launch, int fps = 60)
    {
        double deadline = h.Time + 30;
        while (h.Time < deadline)
        {
            if (launch.Update() is string result) return result;
            h.Advance(1.0 / fps);
        }
        throw new TimeoutException(launch.Status);
    }

    [Theory]
    [InlineData(30, 0)]
    [InlineData(60, 3)]
    [InlineData(144, 3)]
    [InlineData(240, 3)]
    public void GroundLaunchRaisesArmSwitchOnceThenTakesOffAndStartsPlan(int fps, int start)
    {
        var h = new SimulationHost();
        h.Advance(start);
        var launch = Plan(h);
        Assert.StartsWith("Mission started", Run(h, launch, fps));
        Assert.True(h.RunUntil(x => x.Fbw.Mode == FlightMode.Shot, 3));
        Assert.True(h.Airborne && h.Pilot.ArmSwitch);
        Assert.Single(h.Recorder.Events, e => e.Message.StartsWith("ARMED by"));
        Assert.DoesNotContain(h.Recorder.Events, e => e.Message.StartsWith("DISARMED"));
        Assert.Single(h.Recorder.Events, e => e.Message.Contains("Takeoff accepted"));
    }

    [Fact]
    public void RelaunchAfterAutoDisarmWaitsForLowFrameOnSlowRadio()
    {
        var h = new SimulationHost(new HostConfig { RcLink = new() { LatencyS = .25, LossProbability = 0 } });
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        Assert.True(h.RunUntil(x => x.Fbw.Armed, 1));
        Assert.True(h.RunUntil(x => !x.Fbw.Armed, 12));
        Assert.True(h.Pilot.ArmSwitch);
        Assert.StartsWith("Mission started", Run(h, Plan(h), 144));
        Assert.True(h.RunUntil(x => x.Fbw.Mode == FlightMode.Shot, 3));
    }

    [Fact]
    public void DashboardTakeoffThenAirborneLaunchDoesNotTakeOffTwice()
    {
        var h = new SimulationHost();
        h.Advance(3);
        Assert.StartsWith("Take-off complete", Run(h, new MissionLaunch(h, null, 12), 144));
        Assert.Equal(FlightMode.Hold, h.Fbw.Mode);
        Assert.True(h.Airborne);
        Assert.StartsWith("Mission started", Run(h, Plan(h)));
        Assert.True(h.RunUntil(x => x.Fbw.Mode == FlightMode.Shot, 3));
        Assert.Single(h.Recorder.Events, e => e.Message.Contains("Takeoff accepted"));
    }

    [Fact]
    public void DroppedTakeoffRetriesWhileArmed()
    {
        var h = new SimulationHost();
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        h.Advance(.5);
        var launch = Plan(h);
        h.Uplink.Cut = true;
        Assert.Null(launch.Update());
        h.Advance(.3);
        h.Uplink.Cut = false;
        Assert.StartsWith("Mission started", Run(h, launch));
        Assert.True(h.Airborne);

        Assert.Single(h.Recorder.Events, e => e.Message.Contains("Takeoff accepted"));
    }

    [Fact]
    public void DisarmingCancelsAPendingTakeoff()
    {
        var h = new SimulationHost();
        h.Advance(3);
        h.Pilot.ArmSwitch = true;
        h.Advance(.5);
        var launch = Plan(h);
        h.Uplink.Cut = true;
        Assert.Null(launch.Update());
        h.Pilot.ArmSwitch = false;
        h.Advance(.3);
        Assert.Contains("disarmed", launch.Update());
        Assert.False(h.Pilot.ArmSwitch);
    }

    [Fact]
    public void CancellationWithdrawsAnUnconfirmedArmRequest()
    {
        var h = new SimulationHost();
        h.Advance(3);
        var launch = Plan(h);
        while (!h.Pilot.ArmSwitch && h.Time < 4)
        {
            h.Advance(.005);
            Assert.Null(launch.Update());
        }
        Assert.True(h.Pilot.ArmSwitch);
        launch.Cancel();
        h.Advance(1);
        Assert.False(h.Pilot.ArmSwitch || h.Fbw.Armed);
        Assert.Null(h.Laptop.Shot);
    }

    [Fact]
    public void PrearmFailureTimesOutWithoutArming()
    {
        var h = new SimulationHost();
        h.Pilot.LinkCut = true;
        Assert.Contains("RC link", Run(h, Plan(h)));
        Assert.False(h.Pilot.ArmSwitch || h.Fbw.Armed);
        Assert.Null(h.Laptop.Shot);
    }
}
