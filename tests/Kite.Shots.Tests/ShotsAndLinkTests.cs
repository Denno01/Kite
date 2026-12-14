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

    /// <summary>Flies a route with a drone that is exactly where the objective says; returns the objectives.</summary>
    private static List<(double T, MotionObjective O, int Wp)> FlyPerfectly(ShotExecutor ex, Vec3 start, double until, double dt = 0.1)
    {
        var log = new List<(double, MotionObjective, int)>();
        var drone = start;
        ex.Start(0);
        for (double t = 0; t < until && !ex.IsFinished; t += dt)
        {
            var o = ex.Update(t, At(drone), null);
            if (o is null) break;
            log.Add((t, o, ex.WaypointIndex));
            drone = o.Position!.Value;
        }
        return log;
    }

    [Fact]
    public void Route_FliesTheWaypointsInOrder_HoldsThenFinishes()
    {
        var ex = new ShotExecutor(TwoWaypoints(), OperationalLimits.Default, CameraSpec.Default);
        var log = FlyPerfectly(ex, new Vec3(0, 0, -20), 120);
        Assert.True(ex.IsFinished);
        Assert.Equal(5, log[0].O.SpeedLimit);
        Assert.Null(log[0].O.SubjectPosition);
        // stops at WP1 (it has a 2 s hover) and holds there, then flies to WP2 at up to 8 m/s
        var atWp1 = log.Where(l => (l.O.Position!.Value - new Vec3(50, 0, -20)).Length < 1e-6).ToList();
        Assert.True(atWp1.Count >= 20, $"held at WP1 for {atWp1.Count} ticks");
        Assert.All(atWp1.Skip(1), l => Assert.Equal(0, l.O.Velocity!.Value.Length, 6));
        Assert.Contains(log, l => l.Wp == 1 && l.O.SpeedLimit == 8);
        Assert.True((log[^1].O.Position!.Value - new Vec3(50, 40, -30)).Length < 1e-6);
        Assert.InRange(log.Max(l => l.O.Velocity!.Value.HorizontalLength), 4.5, 8.0001);
    }

    [Fact]
    public void Route_SubjectNotSeen_LooksWhereItShouldBe_ThenSweepsLikeARadar_UntilFound()
    {
        var plan = TwoWaypoints("jogger", [new RecordTarget { Id = "jogger", Name = "jogger", SubjectId = "hiker" }]);
        var ex = new ShotExecutor(plan, OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var drone = new Vec3(0, 0, -20);
        // designated north-east of the drone, then out of the tracker's sight
        ex.Update(0, At(drone), new SubjectTrack(0, "hiker", new Vec3(30, 30, 0), Vec3.Zero, 1, true));
        var bearing = new Dictionary<int, double>();
        var radar = new Dictionary<int, bool>();
        for (int k = 1; k <= 100; k++)
        {
            ex.Update(k * 0.1, At(drone), null);
            bearing[k] = ex.CameraBearingDeg!.Value;
            radar[k] = ex.RadarSearch;
        }
        // for 2 + 3 s the camera stays where the subject should be
        Assert.False(radar[45]);
        Assert.Equal(45, bearing[45], 1);
        // then it turns at the radar rate, still turning
        Assert.True(radar[60] && radar[100]);
        double turned = MathUtil.WrapPi((bearing[100] - bearing[60]) * MathUtil.Deg2Rad) * MathUtil.Rad2Deg;
        Assert.Equal(ShotExecutor.RadarRateDegS * 4, turned, 1);
        Assert.Contains("radar sweep", ex.Status);
        // the tracker finds it (south of the drone): the sweep stops and the camera films it
        ex.Update(10.1, At(drone), new SubjectTrack(10.1, "hiker", new Vec3(-40, 0, 0), Vec3.Zero, 1, true));
        ex.Update(10.2, At(drone), null);
        Assert.False(ex.RadarSearch);
        Assert.Equal(180, ex.CameraBearingDeg!.Value, 1);
    }

    // the default field's loop corners
    private static readonly TriggerPoint[] Corners =
    [
        new() { Name = "loop north-west corner", North = 192, East = 28 },
        new() { Name = "loop north-east corner", North = 192, East = 132 },
        new() { Name = "loop south-west corner", North = 8, East = 28 },
        new() { Name = "loop south-east corner", North = 8, East = 132 },
    ];

    private static ShotPlan FollowUntil(SegmentTrigger until) => new()
    {
        SubjectId = "red-car",
        Segments =
        [
            new ShotSegment { Preset = ShotPreset.Follow, Until = until, TransitionS = 0 },
            new ShotSegment { Preset = ShotPreset.Hold, DurationS = 30, TransitionS = 0 },
        ],
    };

    private static SubjectTrack Car(double t, Vec2 p, Vec2 v) => new(t, "red-car", p.ToVec3(0), v.ToVec3(0), 1, true);

    [Fact]
    public void TheNextCorner_IsTheOneAheadOfTheSubject_NotTheNearest()
    {
        // on the west straight going north, the south-west corner is nearer but behind
        Assert.Equal(0, ShotExecutor.NextPoint(Corners, new Vec2(60, 20), new Vec2(8, 0)));
        // going south on the same spot: the south-west one
        Assert.Equal(2, ShotExecutor.NextPoint(Corners, new Vec2(60, 20), new Vec2(-8, 0)));
        // at a corner already, turning east: the next one along, not the one it is at
        Assert.Equal(1, ShotExecutor.NextPoint(Corners, new Vec2(195, 35), new Vec2(0, 8)));
    }

    [Fact]
    public void AFollowUntilTheNextCorner_EndsWhenTheCarGetsThere_NotBefore()
    {
        var ex = new ShotExecutor(FollowUntil(new SegmentTrigger { SubjectId = "red-car", Points = Corners, Next = true, MaxS = 120 }), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var drone = new Vec3(40, 5, -12);
        double t = 0;
        for (; t < 60; t += 0.1)
        {
            var car = new Vec2(50 + 8 * t, 20);                     // up the west straight at 8 m/s
            ex.Update(t, At(drone), Car(t, car, new Vec2(8, 0)));
            if (ex.SegmentIndex == 1) break;
        }
        Assert.Equal(1, ex.SegmentIndex);
        Assert.True(ex.LastUntilFired);
        // within its 15 m of the north-west corner (192, 28): about (177..192 - 50) / 8 s
        Assert.InRange(t, (177 - 50) / 8.0 - 0.5, (192 - 50) / 8.0 + 0.5);
    }

    [Fact]
    public void AnEventThatNeverComes_EndsTheStepAtItsMaximum()
    {
        var ex = new ShotExecutor(FollowUntil(new SegmentTrigger { SubjectId = "red-car", Points = Corners, Next = true, MaxS = 20 }), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var drone = new Vec3(40, 5, -12);
        // the car drives a little, then parks on the straight
        for (double t = 0; t < 25; t += 0.1)
        {
            double n = 50 + 8 * System.Math.Min(t, 3);
            ex.Update(t, At(drone), Car(t, new Vec2(n, 20), t < 3 ? new Vec2(8, 0) : Vec2.Zero));
        }
        Assert.Equal(1, ex.SegmentIndex);
        Assert.False(ex.LastUntilFired);
        Assert.Equal(20, ex.LastUntilAt, 0.2);
    }

    [Fact]
    public void LapsOfTheSubject_CountItsTurns_AndEndBackWhereItStarted()
    {
        var ex = new ShotExecutor(FollowUntil(new SegmentTrigger { SubjectId = "red-car", Laps = 2, MaxS = 600 }), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        // round a circle of 60 m radius at 10 m/s: a lap is 37.7 s
        const double r = 60, w = 10 / r;
        double t = 0;
        for (; t < 120; t += 0.1)
        {
            double a = w * t;
            var p = new Vec2(100 + r * System.Math.Cos(a), 80 + r * System.Math.Sin(a));
            var v = new Vec2(-r * w * System.Math.Sin(a), r * w * System.Math.Cos(a));
            ex.Update(t, At(new Vec3(100, 80, -20)), Car(t, p, v));
            if (ex.SegmentIndex == 1) break;
        }
        Assert.True(ex.LastUntilFired);
        Assert.InRange(t, 2 * 2 * System.Math.PI / w - 4, 2 * 2 * System.Math.PI / w + 3);
    }

    private static ShotPlan Square(double speed, double? turnRadius = null, double hold = 0) => new()
    {
        Name = "square",
        Segments =
        [
            new ShotSegment
            {
                Preset = ShotPreset.Route, TransitionS = 0,
                Waypoints =
                [
                    new Waypoint { North = 100, East = 0, HeightM = 20, SpeedMps = speed, TurnRadiusM = turnRadius, HoldS = hold },
                    new Waypoint { North = 100, East = 100, HeightM = 20, SpeedMps = speed, TurnRadiusM = turnRadius },
                    new Waypoint { North = 0, East = 100, HeightM = 20, SpeedMps = speed },
                ],
            },
        ],
    };

    [Fact]
    public void Route_FlyByWaypoint_KeepsTheSpeedThroughTheCorner()
    {
        var ex = new ShotExecutor(Square(8), OperationalLimits.Default, CameraSpec.Default);
        var log = FlyPerfectly(ex, new Vec3(0, 0, -20), 200);
        Assert.True(ex.IsFinished);
        // between the first cruise and the final braking the speed stays at 8 m/s: R = 8^2 / 2 = 32 m, sqrt(2 * 32) = 8
        var cruise = log.Where(l => l.T > 8 && (l.O.Position!.Value - new Vec3(0, 100, -20)).Length > 30).ToList();
        Assert.InRange(cruise.Min(l => l.O.Velocity!.Value.HorizontalLength), 7.5, 8.0001);
        // the curve passes inside the corner by R (1 / cos 45 - 1) = 13.3 m, never through the waypoint
        double closest = log.Min(l => (l.O.Position!.Value - new Vec3(100, 0, -20)).Length);
        Assert.InRange(closest, 12.5, 14);
        // and the waypoint counts as passed half way round the curve
        Assert.Contains(log, l => l.Wp == 1);
    }

    [Fact]
    public void Route_StopsWhereAsked_HoverOrRadiusZero()
    {
        foreach (var plan in new[] { Square(8, turnRadius: 0), Square(8, hold: 3) })
        {
            var ex = new ShotExecutor(plan, OperationalLimits.Default, CameraSpec.Default);
            var log = FlyPerfectly(ex, new Vec3(0, 0, -20), 200);
            Assert.True(ex.IsFinished);
            Assert.Contains(log, l => (l.O.Position!.Value - new Vec3(100, 0, -20)).Length < 1e-6 && l.O.Velocity!.Value.Length < 1e-6);
        }
    }

    [Fact]
    public void Route_ObjectiveWaitsForADroneHeldBack()
    {
        // the drone does not move (strong headwind): the objective may not run more than a few metres ahead
        var ex = new ShotExecutor(Square(10), OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var drone = new Vec3(0, 0, -20);
        MotionObjective? o = null;
        for (double t = 0; t < 30; t += 0.1) o = ex.Update(t, At(drone), null);
        Assert.InRange(o!.Position!.Value.X, 5, 16);
        Assert.Equal(0, ex.WaypointIndex);
    }

    [Fact]
    public void RoutePath_SizesTheCurveForTheSpeed_AndFitsItInShortLegs()
    {
        var lim = OperationalLimits.Default;
        var fast = RoutePath.Build(new Vec3(0, 0, -20), Square(8).Segments[0].Waypoints!, lim);
        Assert.Equal(32, fast.Radius[0], 6);
        Assert.False(fast.Stop[0]);
        Assert.True(fast.Stop[2]);
        // a 30 m leg leaves room for 13.5 m of turn: radius 13.5 at 90 deg
        var shortLegs = new[] { new Waypoint { North = 30, HeightM = 20, SpeedMps = 8 }, new Waypoint { North = 30, East = 30, HeightM = 20, SpeedMps = 8 } };
        var p = RoutePath.Build(new Vec3(0, 0, -20), shortLegs, lim);
        Assert.Equal(13.5, p.Radius[0], 6);
        Assert.InRange(p.SpeedAt(p.LegEnd[0]), 5.1, 5.3);              // sqrt(2 * 13.5) = 5.2 m/s round the turn
        // a hairpin is a stop
        var hairpin = new[] { new Waypoint { North = 50, HeightM = 20 }, new Waypoint { North = 0, East = 5, HeightM = 20 } };
        Assert.True(RoutePath.Build(new Vec3(0, 0, -20), hairpin, lim).Stop[0]);
        // the path is continuous
        var prev = fast.PositionAt(0);
        for (double sd = 0.5; sd <= fast.Length; sd += 0.5)
        {
            var q = fast.PositionAt(sd);
            Assert.True((q - prev).Length < 0.51, $"gap at {sd}");
            prev = q;
        }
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
        // the last waypoint is above a roof zone that ends at 40 m: climb before reaching it (WP2 at 60 m)
        var issues = RoutePlanning.Check([W(50, 50), W(-50, 50, 60), W(-100, 0, 60)], null, Site, OperationalLimits.Default, new Vec3(0, 0, -30));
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

public class CornerFittingTests
{
    private static readonly SiteConfig Site = new()
    {
        PilotPosition = Vec3.Zero,
        Geofence = new Geofence { KeepIn = Polygon2.Rectangle(-300, -300, 300, 300) },
    };

    private static Waypoint[] Square() =>
    [
        new Waypoint { North = 100, East = 0, HeightM = 20, SpeedMps = 8 },
        new Waypoint { North = 100, East = 100, HeightM = 20, SpeedMps = 8 },
        new Waypoint { North = 0, East = 100, HeightM = 20, SpeedMps = 8 },
    ];

    [Fact]
    public void ObstacleInsideTheCorner_TightensTheCurve()
    {
        // a building just inside the first corner, clear of both straight legs
        static string? Building(Vec3 p) => (p.Horizontal - new Vec2(88, 12)).Length < 7 ? "the building" : null;
        var start = new Vec3(0, 0, -20);
        var fitted = RoutePlanning.FitCorners(Square(), Site, OperationalLimits.Default, start, Building, out var notes);
        Assert.Single(notes);
        Assert.Equal(0, notes[0].Waypoint);
        Assert.InRange(notes[0].RadiusM, RoutePath.MinRadiusM, 31);
        var path = RoutePath.Build(start, fitted, OperationalLimits.Default);
        Assert.DoesNotContain(path.Samples(0.5), q => Building(q.Point) is not null);
        Assert.Equal(32, path.Radius[1], 6);                             // the other corner keeps its curve
        var issues = RoutePlanning.Check(Square(), null, Site, OperationalLimits.Default, start, Building);
        Assert.Contains(issues, i => i.Level == RouteIssueLevel.Warning && i.Waypoint == 0 && i.Message.Contains("the building"));
        Assert.DoesNotContain(issues, i => i.Level == RouteIssueLevel.Error);
    }

    [Fact]
    public void ObstacleRightAtTheCorner_MakesItAStop()
    {
        // something everywhere inside the corner except on the straight legs: no curve fits, the drone stops and turns
        static string? Wall(Vec3 p) => p.X < 99.5 && p.Y > 0.5 && p.X > 60 && p.Y < 40 ? "the wall" : null;
        var fitted = RoutePlanning.FitCorners(Square(), Site, OperationalLimits.Default, new Vec3(0, 0, -20), Wall, out var notes);
        Assert.Equal(0, fitted[0].TurnRadiusM);
        Assert.Equal(0, notes.Single().RadiusM);
    }

    [Fact]
    public void Estimate_FlyByIsFasterThanStopping()
    {
        var lim = OperationalLimits.Default;
        var flyBy = RoutePlanning.Estimate(Square(), lim, new Vec3(0, 0, -20));
        var stops = RoutePlanning.Estimate(Square().Select(w => w with { TurnRadiusM = 0 }).ToArray(), lim, new Vec3(0, 0, -20));
        Assert.True(flyBy.DurationS < stops.DurationS - 5, $"{flyBy.DurationS:F1} s vs {stops.DurationS:F1} s");
        Assert.True(flyBy.DistanceM < stops.DistanceM);
    }
}

public class ComplianceCheckTests
{
    private static readonly SiteConfig Site = new()
    {
        PilotPosition = Vec3.Zero,
        Geofence = new Geofence { KeepIn = Polygon2.Rectangle(-500, -500, 500, 500) },
    };

    private static readonly LandUseArea Houses = new(LandUseKind.Residential, "houses", Polygon2.Rectangle(200, -20, 240, 20));

    private static Waypoint[] Route(double north) => [new Waypoint { North = north, East = 0, HeightM = 30 }];

    [Fact]
    public void OpenA3_RouteWithin150mOfAResidentialArea_IsAnError()
    {
        var near = RoutePlanning.Check(Route(100), null, Site, OperationalLimits.Default, new Vec3(0, 0, -30), landUse: [Houses]);
        Assert.Contains(near, i => i.Level == RouteIssueLevel.Error && i.Message.Contains("Open A3") && i.Message.Contains("100 m from residential area 'houses'"));
        var far = RoutePlanning.Check(Route(40), null, Site, OperationalLimits.Default, new Vec3(0, 0, -30), landUse: [Houses]);
        Assert.DoesNotContain(far, i => i.Message.Contains("Open A3"));
    }

    [Fact]
    public void Specific_DoesNotApplyTheA3Distance()
    {
        var issues = RoutePlanning.Check(Route(100), null, Site, OperationalLimits.Default, new Vec3(0, 0, -30), landUse: [Houses], category: OperatingCategory.Specific);
        Assert.DoesNotContain(issues, i => i.Message.Contains("Open A3"));
    }

    [Fact]
    public void FilmingATrackedSubject_NeedsTheirAgreement()
    {
        var wp = new[] { new Waypoint { North = 40, HeightM = 30, LookAt = "jogger" } };
        var notBriefed = new RecordTarget { Id = "jogger", SubjectId = "hiker" };
        var issues = RoutePlanning.Check(wp, [notBriefed], Site, OperationalLimits.Default, new Vec3(0, 0, -30));
        Assert.Contains(issues, i => i.Level == RouteIssueLevel.Error && i.Message.Contains("briefed"));
        issues = RoutePlanning.Check(wp, [notBriefed with { Briefed = true }], Site, OperationalLimits.Default, new Vec3(0, 0, -30));
        Assert.DoesNotContain(issues, i => i.Message.Contains("briefed"));
        // fixed points (a building) need no agreement
        var tower = new RecordTarget { Id = "jogger", North = 80, HeightM = 50 };
        Assert.DoesNotContain(RoutePlanning.Check(wp, [tower], Site, OperationalLimits.Default, new Vec3(0, 0, -30)), i => i.Message.Contains("briefed"));
    }

    [Fact]
    public void CategoryAndBriefed_RoundTripThroughJson()
    {
        var plan = new ShotPlan
        {
            Category = OperatingCategory.Specific,
            Targets = [new RecordTarget { Id = "j", SubjectId = "hiker", Briefed = true }],
            Segments = [new ShotSegment { Preset = ShotPreset.Route, Waypoints = [new Waypoint { North = 10, HeightM = 20, LookAt = "j" }] }],
        };
        string json = ShotPlanJson.Serialize(plan);
        Assert.Contains("\"category\": \"specific\"", json);
        Assert.Contains("\"briefed\": true", json);
        var back = ShotPlanJson.Deserialize(json);
        Assert.Equal(OperatingCategory.Specific, back.Category);
        Assert.True(back.Targets![0].Briefed);
        Assert.Equal(OperatingCategory.OpenA3, ShotPlanJson.Deserialize("{\"segments\":[{\"preset\":\"hold\"}]}").Category);
    }
}

public class CameraTests
{
    [Fact]
    public void Optics_ExposureAndFocusArithmetic()
    {
        // f/2.8, 1/100 s, ISO 100: log2(7.84 x 100) = 9.6 EV; ND16 adds 4 stops
        Assert.Equal(9.615, Kite.Core.Camera.Optics.SettingsEv(2.8, 0.01, 100), 3);
        Assert.Equal(13.615, Kite.Core.Camera.Optics.SettingsEv(2.8, 0.01, 100, 16), 3);
        Assert.Equal(0.385, Kite.Core.Camera.Optics.ExposureErrorEv(14, 2.8, 0.01, 100, 16), 3);
        var cam = CameraSpec.Default;
        Assert.Equal(0, Kite.Core.Camera.Optics.BlurPx(cam, 3, 2.8, 20, 20, 3840), 6);           // focused on it: sharp
        Assert.InRange(Kite.Core.Camera.Optics.BlurPx(cam, 3, 2.8, 20, 10, 3840), 2, 3.5);       // half the distance: 2.5 px (1-inch sensor: deep focus)
        Assert.True(Kite.Core.Camera.Optics.BlurPx(cam, 3, 11, 20, 10, 3840) < Kite.Core.Camera.Optics.BlurPx(cam, 3, 2.8, 20, 10, 3840));
        Assert.Equal(1920, Kite.Core.Camera.Optics.WidthPx("1920x1080"));
        Assert.Equal(3840, Kite.Core.Camera.Optics.WidthPx("3840x2160"));
    }

    [Fact]
    public void Settings_MergeReplacesOnlyWhatIsSet_AndShutterEitherWay()
    {
        var a = new Kite.Core.Camera.CameraSettings { FrameRate = 50, ShutterAngleDeg = 180, Aperture = 4 };
        var b = a.Merge(new Kite.Core.Camera.CameraSettings { ShutterS = 0.002 });
        Assert.Equal(50, b.FrameRate);
        Assert.Equal(4, b.Aperture);
        Assert.Null(b.ShutterAngleDeg);
        Assert.Equal(0.002, b.ShutterTime(50));
        Assert.Equal(0.01, a.ShutterTime(50)!.Value, 9);
    }

    [Fact]
    public void PreFlight_DirectorsLookFitsTheZoomCamera_NotTheFixedLens()
    {
        var plan = ShotLibrary.DirectorsLook();
        Assert.DoesNotContain(CameraPlanning.Check(plan, CameraSpec.Default, 14), i => i.Level == RouteIssueLevel.Error);
        var fixedLens = CameraPlanning.Check(plan, CameraSpec.FixedLens, 14);
        Assert.Contains(fixedLens, i => i.Level == RouteIssueLevel.Error && i.Message.Contains("fixed focus"));
        Assert.Contains(fixedLens, i => i.Message.Contains("log"));
        var aperture = plan with { CameraSetup = plan.CameraSetup! with { Settings = plan.CameraSetup.Settings! with { Exposure = Kite.Core.Camera.ExposureMode.Manual, Aperture = 4, Focus = null } } };
        Assert.Contains(CameraPlanning.Check(aperture, CameraSpec.FixedLens, 14), i => i.Message.Contains("fixed f/2"));
    }

    [Fact]
    public void PreFlight_TooMuchLight_AsksForTheRightNd()
    {
        // full sun, 180 degrees at 25 fps (1/50), f/2.8 to f/11, no ND: too bright; ND16 would do
        var plan = ShotLibrary.Follow("car") with
        {
            CameraSetup = new CameraSetup { Settings = new Kite.Core.Camera.CameraSettings { FrameRate = 25, Exposure = Kite.Core.Camera.ExposureMode.ShutterPriority, ShutterAngleDeg = 180 } },
        };
        var issues = CameraPlanning.Check(plan, CameraSpec.Default, 15);
        Assert.Contains(issues, i => i.Level == RouteIssueLevel.Error && i.Message.Contains("too bright") && i.Message.Contains("ND"));
        var withNd = plan with { CameraSetup = plan.CameraSetup with { Settings = plan.CameraSetup.Settings! with { Nd = 16 } } };
        Assert.DoesNotContain(CameraPlanning.Check(withNd, CameraSpec.Default, 15), i => i.Level == RouteIssueLevel.Error);
        // and a shutter longer than a frame is impossible
        var slow = plan with { CameraSetup = plan.CameraSetup with { Settings = plan.CameraSetup.Settings! with { ShutterAngleDeg = null, ShutterS = 0.05 } } };
        Assert.Contains(CameraPlanning.Check(slow, CameraSpec.Default, 15), i => i.Message.Contains("longer than a frame"));
    }

    [Fact]
    public void PlanValidation_RejectsNonsenseCameraValues()
    {
        var bad = ShotLibrary.DirectorsLook() with
        {
            CameraSetup = new CameraSetup { Settings = new Kite.Core.Camera.CameraSettings { Aperture = 0.2, FrameRate = 1000 }, Framing = new Framing { SubjectX = 3 } },
        };
        var errors = ShotPlanJson.Validate(bad);
        Assert.Contains(errors, e => e.Contains("aperture"));
        Assert.Contains(errors, e => e.Contains("frameRate"));
        Assert.Contains(errors, e => e.Contains("subjectX"));
    }

    private static Telemetry Tel(double zoom) => new()
    {
        Position = new Vec3(0, 0, -12), Mode = FlightMode.Shot,
        Camera = new Kite.Core.Camera.CameraStatus { ZoomRatio = zoom, Recording = true },
    };

    [Fact]
    public void Operator_ZoomsUntilTheSubjectHasTheRequestedSize()
    {
        var op = new CameraOperator(CameraSpec.Default);
        var setup = new CameraSetup { Framing = new Framing { SubjectHeight = 0.25 } };
        double zoom = 1;
        for (int i = 0; i < 400; i++)
        {
            double t = i * 0.05;
            // a subject 20 m away, standing still: its height in the frame is proportional to the zoom
            var track = new SubjectTrack(t, "s", new Vec3(20, 0, 0), Vec3.Zero, 1, true, 0, 0, 0.07 * zoom);
            GimbalTarget? g = GimbalTarget.Aim(new Vec3(20, 0, -1));
            var msg = op.Update(t, setup, Tel(zoom), track, true, ref g);
            if (msg?.FocalLengthMm is double fl) zoom = fl / CameraSpec.Default.WideFocal35Mm;     // an instant zoom motor
        }
        Assert.InRange(zoom, 0.25 / 0.07 * 0.95, 0.25 / 0.07 * 1.05);
    }

    [Fact]
    public void Operator_ZoomsOutWhenTheSubjectIsLost()
    {
        var op = new CameraOperator(CameraSpec.Default);
        var setup = new CameraSetup { Settings = new Kite.Core.Camera.CameraSettings { FocalLengthMm = 100 }, Framing = new Framing { SubjectX = 0.33 } };
        GimbalTarget? g = GimbalTarget.Aim(new Vec3(20, 0, -1));
        op.Update(0, setup, Tel(5), new SubjectTrack(0, "s", new Vec3(20, 0, 0), Vec3.Zero, 1, true, 0.3, 0, 0.2), true, ref g);
        Kite.Core.Camera.CameraSettings? last = null;
        for (int i = 1; i < 60; i++)
        {
            GimbalTarget? gg = GimbalTarget.Aim(new Vec3(20, 0, -1));
            last = op.Update(i * 0.05, setup, Tel(5), new SubjectTrack(0, "s", new Vec3(20, 0, 0), Vec3.Zero, 0.5, false), true, ref gg) ?? last;
        }
        Assert.True(op.ZoomCommand < 1.2, $"zoom {op.ZoomCommand:F2}");
        Assert.NotNull(last?.FocalLengthMm);
    }

    [Fact]
    public void Operator_SendsTheSetupOnce_AndRecordingChanges()
    {
        var op = new CameraOperator(CameraSpec.Default);
        var setup = ShotLibrary.DirectorsLook().CameraSetup;
        GimbalTarget? g = null;
        var first = op.Update(0, setup, Tel(1), null, true, ref g);
        Assert.Equal("3840x2160", first!.Resolution);
        Assert.True(first.Record);
        Assert.Null(op.Update(1, setup, Tel(1), null, true, ref g));
        Assert.False(op.Update(2, setup, Tel(1), null, false, ref g)!.Record);
    }

    [Fact]
    public void CameraMessage_RoundTripsOnTheWire()
    {
        var key = LinkSecurity.FromHex("00112233445566778899aabbccddeeff");
        var s = new Kite.Core.Camera.CameraSettings { Aperture = 4, Focus = Kite.Core.Camera.FocusMode.Subject, FocusDistanceM = 21.5, Record = true };
        var bytes = WireCodec.Encode(new CameraMessage(new MessageHeader(MessageSource.Ai, 3, 1, 1), s), key);
        Assert.Contains("\"focus\":\"subject\"", System.Text.Encoding.UTF8.GetString(bytes));
        Assert.True(WireCodec.TryDecode(bytes, key, out var m, out var err), err);
        Assert.Equal(WireType.Camera, m!.Type);
        Assert.Equal(s, m.Camera!.Settings);
    }
}


public class HeightBandTests
{
    private static readonly SiteConfig Site = new()
    {
        PilotPosition = Vec3.Zero,
        Geofence = new Geofence
        {
            KeepIn = Polygon2.Rectangle(-300, -300, 300, 300),
            NoFlyZones = [new NoFlyZone { Name = "low roof", Centre = new Vec2(100, 0), Radius = 30, CeilingAgl = 35 }],
        },
    };

    private static Waypoint[] Over(double h) => [new Waypoint { North = 200, East = 0, HeightM = h }];

    [Fact]
    public void PassingJustAboveAHeightLimitedZone_IsAnError_AndRaisingFixesIt()
    {
        var start = new Vec3(0, 0, -h0);
        Assert.Contains(RoutePlanning.Check(Over(40), null, Site, OperationalLimits.Default, start),
            i => i.Level == RouteIssueLevel.Error && i.Message.Contains("passes over 'low roof'") && i.Message.Contains("43 m"));
        var raised = RoutePlanning.ClearHeightBands(Over(40), Site, OperationalLimits.Default, new Vec3(0, 0, -43), out var notes);
        Assert.Equal(43, raised[0].HeightM);
        Assert.NotEmpty(notes);
        Assert.DoesNotContain(RoutePlanning.Check(raised, null, Site, OperationalLimits.Default, new Vec3(0, 0, -43)), i => i.Message.Contains("passes over"));
    }

    private const double h0 = 40;
}

public class ZoomMoveTests
{
    private static readonly CameraSpec Cam = CameraSpec.Default;

    private static Telemetry Tel(double zoom, Vec3? at = null, bool operatorZoom = false) => new()
    {
        Position = at ?? new Vec3(0, 0, -10), Mode = FlightMode.Shot, OperatorZoom = operatorZoom,
        Camera = new Kite.Core.Camera.CameraStatus { ZoomRatio = zoom, FocalLengthMm = Cam.WideFocal35Mm * zoom },
    };

    private static SubjectTrack Seen(double t, Vec3 subject, double? imageHeight) =>
        new(t, "hiker", subject, Vec3.Zero, 1, true, 0, 0, imageHeight);

    [Fact]
    public void MoveFraction_Timed_Progress_AndDefault()
    {
        var timed = new ZoomMove { ToMm = 100, StartS = 2, DurationS = 10 };
        var clock = new CameraClock(1, 10, 20, 0.5);
        Assert.True(double.IsNaN(CameraOperator.MoveFraction(timed, clock, 11)));   // not started yet
        Assert.Equal(0.5, CameraOperator.MoveFraction(timed, clock, 17), 9);
        Assert.Equal(1, CameraOperator.MoveFraction(timed, clock, 40), 9);
        // untimed: the segment's progress, after the start delay (2 s of a 20 s window = 10 %)
        var untimed = new ZoomMove { ToMm = 100, StartS = 2 };
        Assert.Equal((0.5 - 0.1) / 0.9, CameraOperator.MoveFraction(untimed, clock, 20), 9);
        // no window known: the default duration
        Assert.Equal(4.0 / ZoomMove.DefaultDurationS, CameraOperator.MoveFraction(untimed, new CameraClock(1, 10, double.NaN, double.NaN), 16), 9);
        Assert.Equal(0.5, new ZoomMove { ToMm = 50 }.Shape(0.5), 9);
        Assert.Equal(0.25, new ZoomMove { ToMm = 50, Ease = ZoomEase.Linear }.Shape(0.25), 9);
    }

    [Fact]
    public void FocalMove_IsSentAheadOfItsCurve_AsAContinuousStream()
    {
        var op = new CameraOperator(Cam);
        var setup = new CameraSetup { Zoom = new ZoomMove { ToMm = Cam.WideFocal35Mm * 4, DurationS = 10, Ease = ZoomEase.Linear } };
        var clock = new CameraClock(1, 0, 20, double.NaN);
        GimbalTarget? g = null;
        var sent = new List<(double T, Kite.Core.Camera.CameraSettings S)>();
        double zoom = 1;
        for (double t = 0; t <= 12; t += 0.05)
        {
            var m = op.Update(t, setup, Tel(zoom), null, false, ref g, clock);
            if (m?.FocalLengthMm is double fl) { sent.Add((t, m)); zoom = fl / Cam.WideFocal35Mm; }
        }
        // mid-move: the target is the curve 0.4 s ahead (linear in log: 4^(u))
        var mid = sent.First(x => x.T >= 5);
        Assert.Equal(System.Math.Pow(4, (mid.T + CameraOperator.ZoomLeadS) / 10), mid.S.FocalLengthMm!.Value / Cam.WideFocal35Mm, 3);
        Assert.Equal(CameraOperator.ZoomLeadS, mid.S.ZoomTimeS);
        // a stream, at most five a second, never a gap of more than half a second while moving
        var during = sent.Where(x => x.T > 0.5 && x.T < 9.5).Select(x => x.T).ToList();
        Assert.True(during.Zip(during.Skip(1), (a, b) => b - a).All(d => d >= 0.199 && d <= 0.5));
        Assert.Equal(4, sent[^1].S.FocalLengthMm!.Value / Cam.WideFocal35Mm, 3);
    }

    [Fact]
    public void OperatorHoldingTheZoom_GetsNoZoomFromTheAi()
    {
        var op = new CameraOperator(Cam);
        var setup = new CameraSetup { Settings = new Kite.Core.Camera.CameraSettings { FocalLengthMm = 70 }, Zoom = new ZoomMove { ToMm = 100, DurationS = 5 } };
        GimbalTarget? g = null;
        for (double t = 0; t <= 6; t += 0.1)
            Assert.Null(op.Update(t, setup, Tel(2, operatorZoom: true), null, false, ref g, new CameraClock(1, 0, 10, double.NaN))?.FocalLengthMm);
        Assert.Equal("held by the operator", op.ZoomState);
    }

    [Fact]
    public void FixedFocalLength_IsSetByTheOperator_AndRestoredAfterTheSubjectWasLost()
    {
        var op = new CameraOperator(Cam);
        var setup = new CameraSetup { Settings = new Kite.Core.Camera.CameraSettings { FocalLengthMm = 60, Aperture = 4 } };
        GimbalTarget? g = null;
        var subject = new Vec3(30, 0, 0);
        var first = op.Update(0, setup, Tel(1), Seen(0, subject, 0.1), false, ref g);
        Assert.Equal(4, first!.Aperture);
        Assert.Equal(60, first.FocalLengthMm!.Value, 6);
        Assert.Equal(1.5, first.ZoomTimeS);                     // a big jump, made smoothly
        double zoom = 60 / Cam.WideFocal35Mm;
        double last = double.NaN;
        // hidden for two seconds: widen to find it
        for (double t = 0.1; t < 2.1; t += 0.1)
            if (op.Update(t, setup, Tel(zoom), new SubjectTrack(t, "hiker", subject, Vec3.Zero, 0, false), false, ref g)?.FocalLengthMm is double f) { last = f; zoom = f / Cam.WideFocal35Mm; }
        Assert.True(last < 40, $"widened to {last:0} mm");
        // seen again: back to the director's 60 mm
        for (double t = 2.1; t < 3; t += 0.1)
            if (op.Update(t, setup, Tel(zoom), Seen(t, subject, 0.05), false, ref g)?.FocalLengthMm is double f) last = f;
        Assert.Equal(60, last, 3);
    }

    [Fact]
    public void KeepSize_HoldsTheSizeAtTheStart_ZoomFollowsTheDistance()
    {
        var op = new CameraOperator(Cam);
        var setup = new CameraSetup { Zoom = new ZoomMove { KeepSize = true } };
        GimbalTarget? g = null;
        var subject = new Vec3(0, 0, 0);
        double zoom = 4, k = 1.78;                              // image height = k * zoom / distance
        double D(double north) => (subject + new Vec3(0, 0, -0.9) - new Vec3(north, 0, -0.9)).Length;
        double commanded = double.NaN;
        for (double t = 0; t <= 17; t += 0.05)
        {
            double north = t < 1 ? 40 : System.Math.Max(12, 40 - 2 * (t - 1));     // the dolly: 40 m to 12 m at 2 m/s
            var at = new Vec3(north, 0, -0.9);
            var m = op.Update(t, setup, Tel(zoom, at), Seen(t, subject, k * zoom / D(north)), false, ref g, new CameraClock(1, 0.5, 15, double.NaN));
            if (m?.FocalLengthMm is double f) commanded = f / Cam.WideFocal35Mm;
            if (!double.IsNaN(commanded)) zoom = commanded;     // an ideal camera
        }
        // the size captured at the start (k * 4 / 40 = 0.178) is kept: at 12 m that takes 0.178 * 12 / k = 1.2x
        Assert.Equal(1.2, zoom, 1);
    }

    [Fact]
    public void ZoomMoves_AreValidated()
    {
        ShotPlan Plan(ZoomMove z) => ShotLibrary.Follow("hiker") with { CameraSetup = new CameraSetup { Zoom = z } };
        Assert.Empty(ShotPlanJson.Validate(Plan(new ZoomMove { ToMm = 80, DurationS = 6 })));
        Assert.Contains(ShotPlanJson.Validate(Plan(new ZoomMove { ToMm = 80, KeepSize = true })), e => e.Contains("exactly one"));
        Assert.Contains(ShotPlanJson.Validate(Plan(new ZoomMove())), e => e.Contains("exactly one"));
        Assert.Contains(ShotPlanJson.Validate(Plan(new ZoomMove { ToSubjectHeight = 1.5 })), e => e.Contains("subject heights"));
        Assert.Contains(ShotPlanJson.Validate(Plan(new ZoomMove { ToMm = 80, DurationS = 0 })), e => e.Contains("durationS"));
        // JSON round trip
        var json = ShotPlanJson.Serialize(Plan(new ZoomMove { FromMm = 24, ToMm = 80, StartS = 2, DurationS = 6, Ease = ZoomEase.Linear }));
        var back = ShotPlanJson.Deserialize(json).CameraSetup!.Zoom!;
        Assert.Equal(80, back.ToMm);
        Assert.Equal(ZoomEase.Linear, back.Ease);
    }
}
