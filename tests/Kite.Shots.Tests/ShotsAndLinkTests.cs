using System.Net;
using System.Text;
using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.Link;
using Kite.Shots;

namespace Kite.Shots.Tests;

public class WireTests
{
    private static readonly LinkSecurity Key = LinkSecurity.FromHex("00112233445566778899aabbccddeeff");

    [Fact]
    public void Objective_RoundTripsWithMac()
    {
        var o = new MotionObjective
        {
            Position = new Vec3(10, -5, -20), Velocity = new Vec3(1, 2, 0),
            Heading = HeadingTarget.Towards(new Vec3(3, 4, 0)), Gimbal = GimbalTarget.Aim(new Vec3(3, 4, -1), 0.33, 0),
            SpeedLimit = 6, Bystanders = [new Vec3(50, 50, 0)],
        };
        var bytes = WireCodec.Encode(new ObjectiveMessage(new MessageHeader(MessageSource.Ai, 7, 1.5, 0.5), o), Key);
        Assert.True(WireCodec.TryDecode(bytes, Key, out var m, out var err), err);
        var back = m!.Objective!;
        Assert.Equal(7u, back.Header.Sequence);
        Assert.Equal(MessageSource.Ai, back.Header.Source);
        Assert.Equal(o.Position, back.Objective.Position);
        Assert.Equal(HeadingMode.LookAt, back.Objective.Heading.Mode);
        Assert.Equal(0.33, back.Objective.Gimbal!.FrameOffsetX);
        Assert.Single(back.Objective.Bystanders!);
    }

    [Fact]
    public void TamperedDatagram_IsRejected()
    {
        var bytes = WireCodec.Encode(new CommandMessage(new MessageHeader(MessageSource.Operator, 1, 0, 1), new VehicleCommand(CommandType.Land)), Key);
        var text = Encoding.UTF8.GetString(bytes).Replace("\"land\"", "\"hold\"");
        Assert.False(WireCodec.TryDecode(Encoding.UTF8.GetBytes(text), Key, out _, out var err));
        Assert.Contains("MAC", err);
        Assert.False(WireCodec.TryDecode(bytes, LinkSecurity.FromHex("ffeeddccbbaa99887766554433221100"), out _, out _));
    }

    [Fact]
    public void DownlinkMessages_RoundTrip()
    {
        var tel = new Telemetry { Time = 3, Mode = FlightMode.Shot, Armed = true, Position = new Vec3(1, 2, -3), Failsafes = FailsafeFlags.LaptopLinkLost | FailsafeFlags.BatteryLow };
        Assert.True(WireCodec.TryDecode(WireCodec.EncodeTelemetry(tel, 1, 3), null, out var m, out var err), err);
        Assert.Equal(FlightMode.Shot, m!.Telemetry!.Mode);
        Assert.Equal(tel.Failsafes, m.Telemetry.Failsafes);
        var v = new ObjectiveVerdict(1, MessageSource.Ai, 9, VerdictKind.Modified, ConstraintFlags.AltitudeCeiling | ConstraintFlags.NoFlyZone, RejectReason.None, null);
        Assert.True(WireCodec.TryDecode(WireCodec.EncodeVerdict(v, 2, 1), null, out m, out err), err);
        Assert.Equal(v, m!.Verdict);
        var e = new FlightEvent(2, EventSeverity.Critical, "mode", "x");
        Assert.True(WireCodec.TryDecode(WireCodec.EncodeEvent(e, 3, 2), null, out m, out err), err);
        Assert.Equal(e, m!.Event);
    }

    [Theory]
    [InlineData("")]
    [InlineData("not json")]
    [InlineData("{\"v\":2,\"type\":\"heartbeat\",\"src\":\"ai\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{}}")]
    [InlineData("{\"v\":1,\"type\":\"objective\",\"src\":\"ai\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{\"position\":[NaN,0,0]}}")]
    [InlineData("{\"v\":1,\"type\":\"objective\",\"src\":\"ai\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{\"position\":[1,2]}}")]
    [InlineData("{\"v\":1,\"type\":\"objective\",\"src\":\"martian\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{}}")]
    [InlineData("{\"v\":1,\"type\":\"launch\",\"src\":\"ai\",\"seq\":1,\"t\":0,\"ttl\":1,\"body\":{}}")]
    public void Garbage_IsRejected(string text)
    {
        Assert.False(WireCodec.TryDecode(Encoding.UTF8.GetBytes(text), null, out _, out _));
    }

    [Fact]
    public void Oversized_IsRejected()
    {
        Assert.False(WireCodec.TryDecode(new byte[WireCodec.MaxDatagramBytes + 1], null, out _, out _));
    }

    [Fact]
    public void Udp_LoopbackDelivers()
    {
        using var a = new UdpLink(0, null, Key, () => 0);
        using var b = new UdpLink(0, new IPEndPoint(IPAddress.Loopback, a.LocalPort), Key, () => 0);
        b.Send(WireCodec.Encode(new HeartbeatMessage(new MessageHeader(MessageSource.Operator, 1, 0, 1)), Key));
        ReceivedMessage? got = null;
        for (int i = 0; i < 200 && got is null; i++) { if (!a.TryReceive(out got)) Thread.Sleep(10); }
        Assert.NotNull(got);
        Assert.Equal(WireType.Heartbeat, got!.Message.Type);
    }
}

public class ExecutorTests
{
    private static Telemetry At(Vec3 p) => new() { Position = p, Mode = FlightMode.Shot };

    [Fact]
    public void Follow_StaysBehindTheSubject()
    {
        var ex = new ShotExecutor(ShotLibrary.Follow("car", 15, 12, 180), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        MotionObjective? o = null;
        for (int i = 0; i < 20; i++)
        {
            double t = i * 0.1;
            var subj = new Vec3(10 * t, 0, 0); // driving north at 10 m/s
            o = ex.Update(t, At(new Vec3(-15, 0, -12)), new SubjectTrack(t, "car", subj, new Vec3(10, 0, 0), 1, true));
        }
        var subjNow = new Vec3(19 + 10 * ex.Plan.Segments[0].Parameters.LeadTimeS, 0, 0);
        Assert.NotNull(o?.Position);
        Assert.True(o!.Position!.Value.X < subjNow.X - 14, "drone target must be south of (behind) a north-bound subject");
        Assert.Equal(-12, o.Position.Value.Z, 6);
        Assert.Equal(10, o.Velocity!.Value.X, 6);
    }

    [Fact]
    public void Orbit_ClockwiseIncreasesBearing()
    {
        var ex = new ShotExecutor(ShotLibrary.Orbit("p", 20, 12, 20, clockwise: true), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var subj = new SubjectTrack(0, "p", Vec3.Zero, Vec3.Zero, 1, true);
        var o1 = ex.Update(0, At(new Vec3(20, 0, -12)), subj)!;
        var o2 = ex.Update(1, At(new Vec3(20, 0, -12)), subj with { Time = 1 })!;
        double b1 = System.Math.Atan2(o1.Position!.Value.Y, o1.Position.Value.X);
        double b2 = System.Math.Atan2(o2.Position!.Value.Y, o2.Position.Value.X);
        Assert.True(MathUtil.WrapPi(b2 - b1) > 0);
        Assert.Equal(20, o2.Position.Value.HorizontalLength, 6);
    }

    /// <summary>Car seen driving north at 10 m/s for 1 s, then lost.</summary>
    private static ShotExecutor SeenThenLost(out Vec3 lastSeen)
    {
        var ex = new ShotExecutor(ShotLibrary.Follow("car"), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        lastSeen = Vec3.Zero;
        for (int i = 0; i <= 10; i++)
        {
            double t = i * 0.1;
            lastSeen = new Vec3(10 * t, 0, 0);
            ex.Update(t, At(new Vec3(lastSeen.X - 15, 0, -12)), new SubjectTrack(t, "car", lastSeen, new Vec3(10, 0, 0), 1, true));
        }
        return ex;
    }

    [Fact]
    public void LostSubject_FollowsItsLastKnownDirection()
    {
        var ex = SeenThenLost(out var last);
        var o = ex.Update(6, At(new Vec3(20, 0, -12)), null)!;
        Assert.True(ex.Searching);
        Assert.Contains("last direction", ex.Status);
        // 5 s after the last detection the car should be about 50 m further north: the drone follows 15 m behind that
        double predicted = last.X + 10 * (5 + ex.Plan.Segments[0].Parameters.LeadTimeS);
        Assert.Equal(predicted - 15, o.Position!.Value.X, 0);
        Assert.Equal(10, o.Velocity!.Value.X, 1);
        Assert.Equal(predicted, o.Gimbal!.LookAt.X, 0);
    }

    [Fact]
    public void LostSubject_HoldsAfterTheSearchTime()
    {
        var ex = SeenThenLost(out _);
        double end = 1 + 2 + ex.Plan.Segments[0].Parameters.LostSearchS;
        var o = ex.Update(end + 1, At(new Vec3(5, 5, -12)), null)!;
        Assert.False(ex.Searching);
        Assert.True(ex.WaitingForSubject);
        Assert.Equal(new Vec3(5, 5, -12), o.Position);
        Assert.Contains("lost", ex.Status);
    }

    [Fact]
    public void LostSubject_ReacquiredResumesTheShot()
    {
        var ex = SeenThenLost(out _);
        ex.Update(20, At(new Vec3(5, 5, -12)), null);
        Assert.True(ex.WaitingForSubject);
        ex.Update(20.1, At(new Vec3(5, 5, -12)), new SubjectTrack(20.1, "car", new Vec3(120, 0, 0), new Vec3(10, 0, 0), 1, true));
        Assert.False(ex.WaitingForSubject);
        Assert.Equal("following", ex.Status);
    }

    [Fact]
    public void Pause_FreezesTheSegmentClock()
    {
        var plan = new ShotPlan { Name = "hold", Segments = [new ShotSegment { Preset = ShotPreset.Hold, DurationS = 10 }] };
        var ex = new ShotExecutor(plan, OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        Assert.NotNull(ex.Update(1, At(Vec3.Zero), null));
        ex.Pause(5, "test");
        Assert.Null(ex.Update(6, At(Vec3.Zero), null));
        ex.Resume(20);                                   // 15 s paused: 5 s of the segment remain
        Assert.NotNull(ex.Update(24, At(Vec3.Zero), null));
        Assert.False(ex.IsFinished);
        Assert.Null(ex.Update(25.5, At(Vec3.Zero), null));
        Assert.True(ex.IsFinished);
    }

    [Fact]
    public void FrameOffset_ReachesGimbalTarget()
    {
        var plan = ShotLibrary.ExampleFromBrief();
        var ex = new ShotExecutor(plan, OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var o = ex.Update(0, At(new Vec3(0, 0, -12)), new SubjectTrack(0, "red-car", new Vec3(40, 0, 0), new Vec3(5, 0, 0), 1, true))!;
        Assert.Equal(0.33, o.Gimbal!.FrameOffsetX);
    }

    private static ShotPlan TwoWaypoints(string? look = null, RecordTarget[]? targets = null) => new()
    {
        Name = "route",
        Targets = targets,
        Segments =
        [
            new ShotSegment
            {
                Preset = ShotPreset.Route, TransitionS = 0,
                Waypoints = [new Waypoint { North = 50, East = 0, HeightM = 20, HoldS = 2, SpeedMps = 5, LookAt = look }, new Waypoint { North = 50, East = 40, HeightM = 30, SpeedMps = 8 }],
            },
        ],
    };

    [Fact]
    public void Route_FliesTheWaypointsInOrder_HoldsThenFinishes()
    {
        var ex = new ShotExecutor(TwoWaypoints(), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var o = ex.Update(0, At(new Vec3(0, 0, -20)), null)!;
        Assert.Equal(new Vec3(50, 0, -20), o.Position);
        Assert.Equal(5, o.SpeedLimit);
        Assert.Null(o.SubjectPosition);
        ex.Update(1, At(new Vec3(49, 0.5, -20)), null);           // arrived: hold 2 s
        Assert.Equal(new Vec3(50, 0, -20), ex.Update(2.5, At(new Vec3(50, 0, -20)), null)!.Position);
        o = ex.Update(3.1, At(new Vec3(50, 0, -20)), null)!;
        Assert.Equal(new Vec3(50, 40, -30), o.Position);
        Assert.Equal(8, o.SpeedLimit);
        ex.Update(10, At(new Vec3(50, 39, -29.5)), null);        // last waypoint, no hold
        Assert.Null(ex.Update(10.1, At(new Vec3(50, 40, -30)), null));
        Assert.True(ex.IsFinished);
    }

    [Fact]
    public void Route_KeepsAFixedTargetInFrame()
    {
        var poi = new RecordTarget { Id = "tower", North = 100, East = 100, HeightM = 120 };
        var ex = new ShotExecutor(TwoWaypoints("tower", [poi]), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var o = ex.Update(0, At(new Vec3(0, 0, -20)), null)!;
        Assert.Equal(HeadingMode.LookAt, o.Heading!.Mode);
        Assert.Equal(new Vec3(100, 100, -120), o.Heading.LookAt);
        Assert.Equal(new Vec3(100, 100, -120), o.Gimbal!.LookAt);
        Assert.True(ex.Recording);
        Assert.Equal("tower", ex.ActiveTarget!.Id);
    }

    private static ShotPlan CameraPlan(bool independent, CameraAim cam, double hold = 0) => new()
    {
        IndependentCamera = independent,
        Segments = [new ShotSegment { Preset = ShotPreset.Route, TransitionS = 0, Waypoints = [new Waypoint { North = 100, East = 0, HeightM = 20, HoldS = hold, Camera = cam }] }],
    };

    private static double BearingDeg(Vec3 from, Vec3 to) => MathUtil.Wrap2Pi(System.Math.Atan2(to.Y - from.Y, to.X - from.X)) * MathUtil.Rad2Deg;

    [Fact]
    public void IndependentCamera_NoseFollowsTheRoute_GimbalHoldsTheBearing()
    {
        var ex = new ShotExecutor(CameraPlan(true, new CameraAim { BearingDeg = 60, PitchDeg = -10 }), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var drone = new Vec3(0, 0, -20);
        var o = ex.Update(0, At(drone), null)!;
        Assert.Equal(HeadingMode.Absolute, o.Heading!.Mode);
        Assert.Equal(0, o.Heading.YawRad, 3);                       // flying north: nose north
        Assert.Equal(GimbalMode.LookAt, o.Gimbal!.Mode);
        Assert.Equal(60, BearingDeg(drone, o.Gimbal.LookAt), 3);    // camera at 60 deg
        Assert.True(o.Gimbal.LookAt.Z > drone.Z, "pitch -10 deg looks slightly down");
        Assert.Equal(60, ex.CameraBearingDeg!.Value, 3);
    }

    [Fact]
    public void IndependentCamera_TurnsTheNoseOnlyAsMuchAsTheGimbalNeeds()
    {
        // camera 150 deg off the course; the gimbal pans +/-90: the nose turns to 150 - (90 - 15) = 75 deg
        var ex = new ShotExecutor(CameraPlan(true, new CameraAim { BearingDeg = 150 }), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var o = ex.Update(0, At(new Vec3(0, 0, -20)), null)!;
        Assert.Equal(75, o.Heading!.YawRad * MathUtil.Rad2Deg, 3);
    }

    [Fact]
    public void CoupledCamera_TurnsTheWholeDrone()
    {
        var ex = new ShotExecutor(CameraPlan(false, new CameraAim { BearingDeg = 60 }), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var o = ex.Update(0, At(new Vec3(0, 0, -20)), null)!;
        Assert.Equal(HeadingMode.Absolute, o.Heading!.Mode);
        Assert.Equal(60, o.Heading.YawRad * MathUtil.Rad2Deg, 3);
    }

    [Fact]
    public void CameraPan_RunsDuringTheHover()
    {
        var ex = new ShotExecutor(CameraPlan(true, new CameraAim { BearingDeg = 0, SweepDeg = 360 }, hold: 10), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var at = new Vec3(100, 0, -20);
        ex.Update(0, At(at), null);                                  // arrives: hover starts
        Assert.True(ex.HoldingAtWaypoint);
        ex.Update(5, At(at), null);
        Assert.Equal(180, ex.CameraBearingDeg!.Value, 1);            // half of the hover = half a turn
        ex.Update(7.5, At(at), null);
        Assert.Equal(270, ex.CameraBearingDeg!.Value, 1);
    }

    [Fact]
    public void Route_AsksTheTrackerForTheTargetSubject()
    {
        var car = new RecordTarget { Id = "car", SubjectId = "red-car" };
        var ex = new ShotExecutor(TwoWaypoints("car", [car]), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        Assert.Equal("red-car", ex.ActiveSubjectId);
        var o = ex.Update(0, At(new Vec3(0, 0, -20)), new SubjectTrack(0, "red-car", new Vec3(80, 10, 0), Vec3.Zero, 1, true))!;
        Assert.Equal(HeadingMode.LookAt, o.Heading!.Mode);
        Assert.Equal(80, o.Gimbal!.LookAt.X, 0);
        Assert.NotNull(o.SubjectPosition);
    }
}

public class RoutePlanningTests
{
    private static readonly SiteConfig Site = new()
    {
        PilotPosition = Vec3.Zero,
        Geofence = new Geofence
        {
            KeepIn = Polygon2.Rectangle(-200, -200, 200, 200),
            NoFlyZones = [new NoFlyZone { Name = "tower", Centre = new Vec2(100, 0), Radius = 30 }, new NoFlyZone { Name = "low roof", Centre = new Vec2(-100, 0), Radius = 30, CeilingAgl = 40 }],
        },
    };

    private static Waypoint W(double n, double e, double h = 30) => new() { North = n, East = e, HeightM = h };

    [Fact]
    public void CleanRoute_HasNoErrors()
    {
        var issues = RoutePlanning.Check([W(50, 50), W(-50, 50), W(-100, 0, 60)], null, Site, OperationalLimits.Default, new Vec3(0, 0, -30));
        Assert.DoesNotContain(issues, i => i.Level == RouteIssueLevel.Error);
    }

    [Fact]
    public void LegThroughANoFlyZone_AndWaypointInsideOne_AreErrors()
    {
        var issues = RoutePlanning.Check([W(50, -60), W(150, 0), W(-100, 0, 30)], null, Site, OperationalLimits.Default, new Vec3(0, 0, -30));
        Assert.Contains(issues, i => i.Level == RouteIssueLevel.Error && i.IsLeg && i.Message.Contains("tower"));
        Assert.Contains(issues, i => i.Level == RouteIssueLevel.Error && i.Waypoint == 2 && i.Message.Contains("low roof"));
    }

    [Fact]
    public void BeyondVlos_UnknownTarget_AndObstacles_AreReported()
    {
        var far = new Waypoint { North = 0, East = 190, HeightM = 30, LookAt = "ghost" };
        var lim = OperationalLimits.Default with { MaxDistanceFromPilot = 150 };
        var issues = RoutePlanning.Check([W(0, 50), far], [], Site, lim, new Vec3(0, 0, -30), p => p.Y > 120 && p.Y < 130 ? "a building" : null);
        Assert.Contains(issues, i => i.Message.Contains("VLOS"));
        Assert.Contains(issues, i => i.Message.Contains("ghost"));
        Assert.Contains(issues, i => i.IsLeg && i.Message.Contains("a building"));
    }

    [Fact]
    public void Estimate_AddsLegsHoldsAndReturn()
    {
        var est = RoutePlanning.Estimate([W(60, 0) with { SpeedMps = 6, HoldS = 10 }], OperationalLimits.Default, new Vec3(0, 0, -30), PlanEndAction.ReturnHome);
        Assert.Equal(120, est.DistanceM, 6);
        Assert.InRange(est.DurationS, 30, 60);
        Assert.True(est.BatteryFraction > 0);
    }

}

public class PlanJsonTests
{
    [Fact]
    public void LibraryPlans_RoundTripAndValidate()
    {
        foreach (var plan in new[] { ShotLibrary.Follow("a"), ShotLibrary.Orbit("a"), ShotLibrary.Dolly("a"), ShotLibrary.Reveal("a"), ShotLibrary.ExampleFromBrief() })
        {
            var json = ShotPlanJson.Serialize(plan);
            var back = ShotPlanJson.Deserialize(json);
            Assert.Empty(ShotPlanJson.Validate(back));
            Assert.Equal(plan.Segments.Length, back.Segments.Length);
            Assert.Equal(plan.Segments[0].Preset, back.Segments[0].Preset);
        }
    }

    [Fact]
    public void Validation_CatchesBadPlans()
    {
        var bad = ShotLibrary.Follow("a") with { Segments = [new ShotSegment { Preset = ShotPreset.Follow, Parameters = new ShotParameters { HeightM = 300, DistanceM = -1, FrameOffsetX = 2 } }] };
        var errors = ShotPlanJson.Validate(bad);
        Assert.True(errors.Count >= 3);
        Assert.NotEmpty(ShotPlanJson.Validate(new ShotPlan()));
    }

    [Fact]
    public void SamplePlans_ParseAndValidate()
    {
        var dir = FindSamples();
        var files = Directory.GetFiles(dir, "*.json").Where(f => !f.EndsWith(".schema.json")).ToList();
        Assert.NotEmpty(files);
        foreach (var f in files)
        {
            var plan = ShotPlanJson.Deserialize(File.ReadAllText(f));
            Assert.True(ShotPlanJson.Validate(plan).Count == 0, $"{Path.GetFileName(f)}: {string.Join("; ", ShotPlanJson.Validate(plan))}");
        }
    }

    [Fact]
    public void RoutePlan_Validation()
    {
        var ok = new ShotPlan { Segments = [new ShotSegment { Preset = ShotPreset.Route, Waypoints = [new Waypoint { North = 10, HeightM = 20 }] }] };
        Assert.Empty(ShotPlanJson.Validate(ok)); // no subjectId needed
        Assert.Contains(ShotPlanJson.Validate(ok with { Segments = [new ShotSegment { Preset = ShotPreset.Route }] }), e => e.Contains("at least one waypoint"));
        var badLook = ok with { Segments = [new ShotSegment { Preset = ShotPreset.Route, Waypoints = [new Waypoint { North = 10, HeightM = 20, LookAt = "x" }] }] };
        Assert.Contains(ShotPlanJson.Validate(badLook), e => e.Contains("not in targets"));
        var tooHigh = ok with { Segments = [new ShotSegment { Preset = ShotPreset.Route, Waypoints = [new Waypoint { North = 10, HeightM = 300 }] }] };
        Assert.Contains(ShotPlanJson.Validate(tooHigh), e => e.Contains("heightM"));
        var both = ok with { Targets = [new RecordTarget { Id = "t", HeightM = 1 }], Segments = [new ShotSegment { Preset = ShotPreset.Route, Waypoints = [new Waypoint { North = 10, HeightM = 20, LookAt = "t", Camera = new CameraAim() }] }] };
        Assert.Contains(ShotPlanJson.Validate(both), e => e.Contains("either lookAt or camera"));
        var badPitch = ok with { Segments = [new ShotSegment { Preset = ShotPreset.Route, Waypoints = [new Waypoint { North = 10, HeightM = 20, Camera = new CameraAim { PitchDeg = 60 } }] }] };
        Assert.Contains(ShotPlanJson.Validate(badPitch), e => e.Contains("pitchDeg"));
        var cam = ShotPlanJson.Deserialize(ShotPlanJson.Serialize(ok with { IndependentCamera = true }));
        Assert.True(cam.IndependentCamera);
        var roundTrip = ShotPlanJson.Deserialize(ShotPlanJson.Serialize(ok with { EndAction = PlanEndAction.ReturnHome }));
        Assert.Equal(PlanEndAction.ReturnHome, roundTrip.EndAction);
        Assert.Contains("\"route\"", ShotPlanJson.Serialize(ok));
    }

    private static string FindSamples()
    {
        var d = new DirectoryInfo(AppContext.BaseDirectory);
        while (d is not null && !Directory.Exists(Path.Combine(d.FullName, "samples", "plans"))) d = d.Parent;
        return Path.Combine(d?.FullName ?? ".", "samples", "plans");
    }
}
