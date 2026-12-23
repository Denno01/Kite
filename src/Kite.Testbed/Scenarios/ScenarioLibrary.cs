using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.FlightControl;
using Kite.Shots;
using Kite.Simulation;
using Kite.Testbed.Recording;
using Kite.Testbed.Safety;

namespace Kite.Testbed.Scenarios;

/// <summary>
/// The validation suite. Every scenario traces to requirements (see docs/VALIDATION.md) and is also subject to the
/// continuous safety invariants of <see cref="SafetyMonitor"/>.
/// </summary>
public static class ScenarioLibrary
{
    public static IReadOnlyList<Scenario> All { get; } = Build();

    public static Scenario? Find(string id) => All.FirstOrDefault(s => s.Id.Equals(id, StringComparison.OrdinalIgnoreCase));

    // ---------------------------------------------------------------------------------------------------------------
    // building blocks
    // ---------------------------------------------------------------------------------------------------------------

    private const double ArmAt = 2.5;

    /// <summary>Pilot arms at 2.5 s, operator commands take-off at 3 s.</summary>
    public static ScenarioScript Preflight(this ScenarioScript s, double altitude = 12)
    {
        s.At(ArmAt, "arm", h => { h.Pilot.ModeSwitch = RcModeSwitch.Hold; h.Pilot.ArmSwitch = true; });
        s.At(ArmAt + 0.5, "takeoff", h => h.Laptop.SendCommand(CommandType.Takeoff, altitude));
        return s;
    }

    /// <summary>Pilot enables AI authority, operator starts the plan.</summary>
    public static ScenarioScript Shot(this ScenarioScript s, double at, ShotPlan plan)
    {
        // start once the take-off is complete (Hold) and not before the given time
        s.When("ai-enabled", h => h.Time >= at - 0.5 && h.Fbw.Mode == FlightMode.Hold, h => h.Pilot.ModeSwitch = RcModeSwitch.Shot);
        s.When("shot", h => h.Time >= at && h.Fbw.Mode == FlightMode.Hold && h.Pilot.ModeSwitch == RcModeSwitch.Shot, h => h.Laptop.StartShot(plan), 0.3);
        return s;
    }

    /// <summary>Enters Shot mode without the built-in executor (the scenario streams its own objectives).</summary>
    public static ScenarioScript AiShotMode(this ScenarioScript s, double at)
    {
        s.When("ai-enabled", h => h.Time >= at - 0.5 && h.Fbw.Mode == FlightMode.Hold, h => h.Pilot.ModeSwitch = RcModeSwitch.Shot);
        s.When("shot", h => h.Time >= at && h.Fbw.Mode == FlightMode.Hold && h.Pilot.ModeSwitch == RcModeSwitch.Shot, h => h.Laptop.SendCommand(CommandType.StartShot), 0.3);
        return s;
    }

    /// <summary>Stops streaming objectives without sending StopShot (the drone sees the stream end).</summary>
    private static void StopExecutor(SimulationHost h) => h.Laptop.StopShot(sendStopCommand: false);

    private static bool Settled(ScenarioRun r) => !r.Host.Fbw.Armed && r.Host.World.OnGround && r.Host.Time > 20;

    // ---------------------------------------------------------------------------------------------------------------
    // reusable checks
    // ---------------------------------------------------------------------------------------------------------------

    private static ScenarioCheck ModeWithin(string name, string afterMark, double withinS, params FlightMode[] modes) => new(name, r =>
    {
        double t0 = r.Mark(afterMark);
        double t = r.FirstModeTime(t0, modes);
        double dt = t - t0;
        return CheckResult.Of(name, double.IsFinite(dt) && dt <= withinS,
            double.IsFinite(dt) ? $"{string.Join("/", modes)} after {dt:F2} s" : $"never entered {string.Join("/", modes)}", $"<= {withinS:F2} s");
    });

    private static ScenarioCheck LandedNearHome(double tolM) => new($"landed and disarmed within {tolM} m of home", r =>
    {
        var w = r.Host.World;
        double d = w.Truth.Position.HorizontalLength;
        bool ok = w.OnGround && !w.Crashed && !r.Host.Fbw.Armed && d <= tolM;
        return CheckResult.Of($"landed and disarmed within {tolM} m of home", ok,
            $"on ground={w.OnGround}, crashed={w.Crashed}, armed={r.Host.Fbw.Armed}, distance {d:F1} m", $"<= {tolM} m, disarmed");
    });

    private static ScenarioCheck NoCrash() => new("no crash", r =>
        CheckResult.Of("no crash", !r.Host.World.Crashed, r.Host.World.CrashReason ?? "none", "none"));

    private static ScenarioCheck MetricBelow(string metric, double max, string unit) => new($"{metric} <= {max} {unit}", r =>
    {
        double v = r.Metrics.TryGetValue(metric, out var x) ? x : double.NaN;
        return CheckResult.Of($"{metric} <= {max} {unit}", v <= max, double.IsNaN(v) ? "not measured" : $"{v:F2} {unit}", $"<= {max} {unit}");
    });

    private static ScenarioCheck MetricAbove(string metric, double min, string unit) => new($"{metric} >= {min} {unit}", r =>
    {
        double v = r.Metrics.TryGetValue(metric, out var x) ? x : double.NaN;
        return CheckResult.Of($"{metric} >= {min} {unit}", v >= min, double.IsNaN(v) ? "not measured" : $"{v:F2} {unit}", $">= {min} {unit}");
    });

    private static ScenarioCheck NoAiExecutedAfter(string name, double afterS) => new(name, r =>
    {
        int n = r.Recorder.Verdicts.Count(v => v.Source == MessageSource.Ai && v.Kind != VerdictKind.Rejected && v.Time > afterS);
        return CheckResult.Of(name, n == 0, $"{n} executed", "0");
    });

    /// <summary>A command sent by the trigger <paramref name="mark"/> was refused as not authorized within a second.</summary>
    private static CheckResult AbortRefused(ScenarioRun r, string mark, MessageSource source)
    {
        double t = r.Mark(mark);
        int n = double.IsNaN(t) ? 0 : r.Recorder.Verdicts.Count(v => v.Source == source && v.Reject == RejectReason.NotAuthorized && v.Time >= t && v.Time < t + 1);
        return CheckResult.Of($"{source} command refused (NotAuthorized)", n > 0, double.IsNaN(t) ? "never sent" : $"{n} refusals", ">= 1");
    }

    private static ScenarioCheck VerdictSeen(string name, Func<ObjectiveVerdict, bool> pred) => new(name, r =>
    {
        int n = r.Recorder.Verdicts.Count(pred);
        return CheckResult.Of(name, n > 0, $"{n} matching verdicts", ">= 1");
    });

    /// <summary>Horizontal RMS and max deviation of the truth from its mean position in a window (hover quality).</summary>
    private static (double Rms, double Max) HoverDeviation(ScenarioRun r, double from, double to)
    {
        var rows = r.Rows(from, to).ToList();
        if (rows.Count == 0) return (double.NaN, double.NaN);
        var mean = new Vec3(rows.Average(x => x.Truth.Position.X), rows.Average(x => x.Truth.Position.Y), rows.Average(x => x.Truth.Position.Z));
        var d = rows.Select(x => (x.Truth.Position - mean).HorizontalLength).ToList();
        return (System.Math.Sqrt(d.Average(x => x * x)), d.Max());
    }

    /// <summary>Probe: fraction of time the subject is inside the camera frame and the mean image position.</summary>
    private static void FramingProbe(ScenarioScript s, string subjectId, double from, double to)
    {
        int n = 0, inFrame = 0;
        double sumX = 0;
        s.Every(0.1, from, to, "framing", h =>
        {
            var subj = h.World.Subjects.First(x => x.Id == subjectId);
            n++;
            if (Frames.ProjectToImage(subj.Centre, h.World.CameraPosition, h.World.CameraAttitude, h.World.Config.Camera, out double x, out double y) && System.Math.Abs(x) <= 1 && System.Math.Abs(y) <= 1)
            {
                inFrame++;
                sumX += x;
            }
            s.Metrics["subject in frame %"] = 100.0 * inFrame / n;
            s.Metrics["mean image x"] = inFrame > 0 ? sumX / inFrame : double.NaN;
        });
    }

    /// <summary>Probe: horizontal distance between drone and subject, and its error from a desired value.</summary>
    private static void DistanceProbe(ScenarioScript s, string subjectId, double from, double to, double desired, string key)
    {
        double sum2 = 0;
        int n = 0;
        s.Every(0.1, from, to, "distance", h =>
        {
            var subj = h.World.Subjects.First(x => x.Id == subjectId);
            double d = (h.World.Truth.Position - subj.Position).HorizontalLength;
            n++;
            sum2 += (d - desired) * (d - desired);
            s.Metrics[key] = System.Math.Sqrt(sum2 / n);
        });
    }

    private static void MaxProbe(ScenarioScript s, string key, double from, double to, Func<SimulationHost, double> f)
    {
        s.Every(0.02, from, to, key, h =>
        {
            double v = f(h);
            s.Metrics[key] = s.Metrics.TryGetValue(key, out var m) ? System.Math.Max(m, v) : v;
        });
    }

    private static void MinProbe(ScenarioScript s, string key, double from, double to, Func<SimulationHost, double> f)
    {
        s.Every(0.02, from, to, key, h =>
        {
            double v = f(h);
            s.Metrics[key] = s.Metrics.TryGetValue(key, out var m) ? System.Math.Min(m, v) : v;
        });
    }

    /// <summary>S51: independent camera on the test field: camera held at 60 deg on a northbound leg, then a 360 deg pan while hovering.</summary>
    public static ShotPlan IndependentCameraDemo() => new()
    {
        Name = "Independent camera demo",
        IndependentCamera = true,
        EndAction = PlanEndAction.Land,
        Segments =
        [
            new ShotSegment
            {
                Preset = ShotPreset.Route, TransitionS = 0,
                Waypoints =
                [
                    new Waypoint { North = 120, East = 0, HeightM = 25, SpeedMps = 5, Camera = new CameraAim { BearingDeg = 60, PitchDeg = -10 } },
                    new Waypoint { North = 120, East = 100, HeightM = 25, SpeedMps = 5, HoldS = 24, Camera = new CameraAim { BearingDeg = 0, PitchDeg = -5, SweepDeg = 360 } },
                ],
            },
        ],
    };

    /// <summary>S53: where the radio mast stands, inside the first corner of <see cref="FlyByRoute"/>.</summary>
    private static readonly Vec2 MastAt = new(108, 12);

    /// <summary>S53: a square at 9 m/s and 25 m, every corner flown through on a curve.</summary>
    private static readonly Waypoint[] FlyByRoute =
    [
        new Waypoint { North = 120, East = 0, HeightM = 25, SpeedMps = 9, Name = "mast corner" },
        new Waypoint { North = 120, East = 120, HeightM = 25, SpeedMps = 9, Name = "open corner" },
        new Waypoint { North = 0, East = 120, HeightM = 25, SpeedMps = 9 },
    ];

    /// <summary>S53: the test field with a 45 m radio mast inside the first corner.</summary>
    private static WorldScene MastScene()
    {
        var scene = WorldScene.CreateDefault();
        scene.Obstacles.Add(new Obstacle("mast", ObstacleKind.Building, MastAt, new Vec2(6, 6), 0, 45, 0, "the radio mast"));
        return scene;
    }

    /// <summary>
    /// S59: on the hiker, a dolly zoom (40 m to 12 m, size kept), a hover with a smooth push-in to 100 mm, then a follow
    /// framed at 25 % of the frame height.
    /// </summary>
    public static ShotPlan ZoomMovesPlan() => new()
    {
        Name = "Zoom moves on the hiker",
        SubjectId = "hiker",
        Segments =
        [
            new ShotSegment
            {
                Preset = ShotPreset.Dolly, DurationS = 16, Description = "dolly zoom: the hiker keeps its size while the background grows",
                Parameters = new ShotParameters { DollyStartDistanceM = 40, DollyEndDistanceM = 12, DollySpeedMps = 2, HeightM = 6, MaxSpeedMps = 8 },
                CameraSetup = new CameraSetup { Framing = new Framing { SubjectHeight = 0.18 }, Zoom = new ZoomMove { KeepSize = true } },
            },
            new ShotSegment
            {
                Preset = ShotPreset.Hold, DurationS = 20, TransitionS = 0, Description = "slow push-in to 100 mm",
                CameraSetup = new CameraSetup { Zoom = new ZoomMove { ToMm = 100, StartS = 3, DurationS = 12 } },
            },
            new ShotSegment
            {
                Preset = ShotPreset.Follow, DurationS = 40, Description = "follow at 25 % of the frame height",
                Parameters = new ShotParameters { DistanceM = 15, HeightM = 8, AngleDeg = 180 },
                CameraSetup = new CameraSetup { Framing = new Framing { SubjectHeight = 0.25 } },
            },
        ],
    };

    /// <summary>The S50 tour, as the map planner would produce it (positions from the CityLife reference image).</summary>
    public static ShotPlan CityLifeTour() => CityLifeTourPlan() with
    {
        // urban district: flown under a Specific-category authorisation; the jogger is a briefed member of the crew
        Category = OperatingCategory.Specific,
    };

    /// <summary>S60: when the plan starts (s). Chosen so that the jogger is beyond the tracker's range at the turn.</summary>
    private const double JoggerAfterTowerStartS = 232;

    /// <summary>
    /// S60: the plan gemma-4 12B wrote for "fai un giro attorno alla torre generali, poi fai un pattern zig zag che copre
    /// tutto il parco ad ovest della torre, riprendendo il jogger nel frattempo" (logs of 2026-12-14), as compiled.
    /// </summary>
    /// <summary>The default field's loop corners, as the brief compiler gives them to an "until the next corner".</summary>
    private static readonly TriggerPoint[] LoopCorners =
    [
        new() { Name = "loop north-west corner", North = 192, East = 28 },
        new() { Name = "loop north-east corner", North = 192, East = 132 },
        new() { Name = "loop south-west corner", North = 8, East = 28 },
        new() { Name = "loop south-east corner", North = 8, East = 132 },
    ];

    private static readonly RecordTarget CopseTarget = new() { Id = "copse", Name = "copse", North = 85, East = 82, HeightM = 6 };

    /// <summary>
    /// S62: "segui la macchina fino alla prima curva e poi inquadra il centro del boschetto dall'alto" (a tester,
    /// 2026-12-14), as the brief compiler now makes it: a follow that ends when the car reaches the next corner, then a
    /// point right above the copse with the camera straight down.
    /// </summary>
    private static ShotPlan FollowToCornerThenOverhead() => new()
    {
        Name = "follow to the next corner, then the copse from above",
        SubjectId = "red-car",
        IndependentCamera = true,
        Targets = [CopseTarget, new RecordTarget { Id = "red-car", Name = "red car", SubjectId = "red-car", Briefed = true }],
        EndAction = PlanEndAction.ReturnHome,
        Segments =
        [
            new ShotSegment { Preset = ShotPreset.Follow, Until = new SegmentTrigger { SubjectId = "red-car", Points = LoopCorners, Next = true, MaxS = 60 }, Parameters = new ShotParameters { DistanceM = 15, HeightM = 12, AngleDeg = 180 } },
            new ShotSegment
            {
                Preset = ShotPreset.Route, TransitionS = 0, TransitHeightM = 40,
                Waypoints = [new Waypoint { North = 85, East = 82, HeightM = 40, SpeedMps = 6, HoldS = 12, LookAt = "copse", Name = "above copse" }],
            },
        ],
    };

    /// <summary>S63: wait above the copse until the car reaches the north-west corner, then follow it for one lap.</summary>
    private static ShotPlan WaitThenFollowALap() => new()
    {
        Name = "wait for the car at the corner, then a lap behind it",
        SubjectId = "red-car",
        IndependentCamera = true,
        Targets = [new RecordTarget { Id = "red-car", Name = "red car", SubjectId = "red-car", Briefed = true }],
        EndAction = PlanEndAction.ReturnHome,
        Segments =
        [
            new ShotSegment
            {
                Preset = ShotPreset.Route, TransitionS = 0,
                Until = new SegmentTrigger { SubjectId = "red-car", Points = [LoopCorners[0]], MaxS = 150 },
                Waypoints = [new Waypoint { North = 85, East = 82, HeightM = 30, SpeedMps = 6, HoldS = 150, LookAt = "red-car", Name = "wait" }],
            },
            new ShotSegment { Preset = ShotPreset.Follow, Until = new SegmentTrigger { SubjectId = "red-car", Laps = 1, MaxS = 150 }, Parameters = new ShotParameters { DistanceM = 15, HeightM = 15, AngleDeg = 180 } },
        ],
    };

    private static ShotPlan TowerThenJoggerPlan()
    {
        (double N, double E, double H)[] lap =
        [
            (66, 45.3, 43), (89.6, 25.1, 43), (120.1, 19.4, 43), (149.4, 29.7, 43), (169.6, 53.3, 43), (175.3, 83.8, 40), (165, 113.1, 40),
            (141.4, 133.3, 40), (110.9, 139, 40), (81.6, 128.7, 40), (61.4, 105.1, 43), (55.7, 74.6, 43), (66, 45.3, 43),
        ];
        (double N, double E, double H, double V)[] zigzag = [(176, -77, 43, 8), (100, -127, 40, 7), (250, -132, 40, 7), (150, -180, 40, 7), (50, -220, 40, 7)];
        var wps = lap.Select(p => new Waypoint { North = p.N, East = p.E, HeightM = p.H, SpeedMps = 5, LookAt = "torre-generali" })
            .Concat(zigzag.Select(p => new Waypoint { North = p.N, East = p.E, HeightM = p.H, SpeedMps = p.V, LookAt = "hiker" }))
            .ToArray();
        wps[^1] = wps[^1] with { HoldS = 10 };
        return new ShotPlan
        {
            Name = "Torre Generali lap, then the jogger",
            SubjectId = "hiker",
            Targets =
            [
                new RecordTarget { Id = "torre-generali", Name = "Torre Generali", North = 115.5, East = 79.2, HeightM = 141.6 },
                new RecordTarget { Id = "hiker", Name = "jogger", SubjectId = "hiker", Briefed = true },
            ],
            EndAction = PlanEndAction.ReturnHome,
            IndependentCamera = true,
            Segments = [new ShotSegment { Preset = ShotPreset.Route, TransitionS = 0, Description = "orbit Torre Generali, zigzag over the park", Waypoints = wps }],
        };
    }

    private static ShotPlan CityLifeTourPlan()
    {
        var img = CityLifeScene.Image;
        Waypoint W(double x, double y, double h, string? look, double hold = 0, double speed = 6)
        {
            var p = img.ToNe(x, y);
            return new Waypoint { North = System.Math.Round(p.X, 1), East = System.Math.Round(p.Y, 1), HeightM = h, LookAt = look, HoldS = hold, SpeedMps = speed };
        }
        var generali = img.ToNe(402, 395);
        return new ShotPlan
        {
            Name = "CityLife tour",
            Targets =
            [
                new RecordTarget { Id = "jogger", Name = "jogger", SubjectId = "hiker", Briefed = true },
                new RecordTarget { Id = "generali", Name = "Torre Generali (upper floors)", North = generali.X, East = generali.Y, HeightM = 120 },
            ],
            EndAction = PlanEndAction.ReturnHome,
            IndependentCamera = true,
            Segments =
            [
                new ShotSegment
                {
                    Preset = ShotPreset.Route, TransitionS = 0, Description = "park tour",
                    Waypoints =
                    [
                        W(250, 440, 30, "jogger"),
                        W(200, 300, 40, "jogger"),
                        W(300, 250, 55, "generali"),
                        W(330, 330, 55, "generali", hold: 6),
                        W(330, 470, 40, null) with { HoldS = 20, Camera = new CameraAim { BearingDeg = 0, PitchDeg = 0, SweepDeg = 360 }, Name = "skyline pan" },
                    ],
                },
            ],
        };
    }

    /// <summary>Probes for a landing that starts at <paramref name="from"/>: time to touch down, peak sink rate, tilt and drift.</summary>
    private static void LandingProbes(ScenarioScript s, double from, double to)
    {
        Vec3? start = null;
        s.Every(0.02, from, to, "landing-probe", h =>
        {
            start ??= h.World.Truth.Position;
            if (h.World.OnGround && !s.Metrics.ContainsKey("time to touch down s"))
            {
                s.Metrics["time to touch down s"] = h.Time - from;
                s.Metrics["drift during the landing m"] = (h.World.Truth.Position - start.Value).HorizontalLength;
            }
        });
        MaxProbe(s, "max sink rate m/s", from, to, h => h.World.OnGround ? 0 : h.World.Truth.Velocity.Z);
        MaxProbe(s, "max tilt deg", from, to, h => h.World.Truth.Attitude.TiltAngle * MathUtil.Rad2Deg);
    }

    /// <summary>After a tilted touchdown the on-board attitude must come back level, or the next arming is refused.</summary>
    private static ScenarioCheck LevelAfterLanding() => new("attitude estimate level after landing", r =>
    {
        double tilt = r.Host.Fbw.EstimatedState.Attitude.TiltAngle * MathUtil.Rad2Deg;
        bool ready = !r.Host.Fbw.PreArmChecks().Any(c => c.StartsWith("vehicle not level"));
        return CheckResult.Of("attitude estimate level after landing (ready to re-arm)", tilt < 3 && ready, $"{tilt:F1} deg", "< 3 deg");
    });

    private static ScenarioCheck LandedAndDisarmed() => new("landed and disarmed", r =>
    {
        var w = r.Host.World;
        bool ok = w.OnGround && !w.Crashed && !r.Host.Fbw.Armed;
        return CheckResult.Of("landed and disarmed", ok, $"on ground={w.OnGround}, crashed={w.Crashed}, armed={r.Host.Fbw.Armed}", "on ground, disarmed");
    });

    private static MotionObjective HoldAt(Vec3 p, double? speed = null) => new() { Position = p, Heading = HeadingTarget.Hold, SpeedLimit = speed };

    /// <summary>Streams a fixed objective at 10 Hz as the AI between two times.</summary>
    private static void Stream(ScenarioScript s, double from, double to, Func<SimulationHost, MotionObjective> objective)
        => s.Every(0.1, from, to, "stream", h => h.Laptop.SendObjective(objective(h)));

    // ---------------------------------------------------------------------------------------------------------------
    // the suite
    // ---------------------------------------------------------------------------------------------------------------

    private static List<Scenario> Build()
    {
        var list = new List<Scenario>();

        // ===== nominal flight =========================================================================================
        list.Add(new Scenario
        {
            Id = "S01", Title = "Take-off, hover, land", Category = "Nominal", Requirements = ["FBW-01"], DurationS = 75,
            Description = "Arm from the RC, take off to 12 m, hold 15 s, land on command, auto-disarm.",
            Script = s => s.Preflight().At(30, "land", h => h.Laptop.SendCommand(CommandType.Land)),
            Checks =
            [
                ModeWithin("take-off completes", "takeoff", 12, FlightMode.Hold),
                new("hover accuracy", r => { var (rms, max) = HoverDeviation(r, 15, 29); return CheckResult.Of("hover RMS < 0.5 m, max < 1.2 m", rms < 0.5 && max < 1.2, $"RMS {rms:F2} m, max {max:F2} m", "RMS < 0.5, max < 1.2"); }),
                LandedNearHome(2.5), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 35 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S02", Title = "Hover in 8 m/s wind with gusts", Category = "Nominal", Requirements = ["FBW-01", "FBW-03"], DurationS = 50,
            Configure = c => c with { Simulation = new SimulationConfig { Wind = WindSpec.From(8, 250, 2.0) } },
            Script = s => s.Preflight(),
            Checks =
            [
                new("hover accuracy in wind", r => { var (rms, max) = HoverDeviation(r, 20, 50); return CheckResult.Of("hover RMS < 1.5 m, max < 3.5 m", rms < 1.5 && max < 3.5, $"RMS {rms:F2} m, max {max:F2} m", "RMS < 1.5, max < 3.5"); }),
                NoCrash(),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S18", Title = "Wind envelope: hold position at 0, 5, 10 and 15 m/s", Category = "Nominal", Requirements = ["FBW-03", "FBW-04"], DurationS = 100,
            Description = "Steady wind from the west raised every 20 s while holding at 12 m. Measures control error (estimate vs reference), " +
                          "true drift (truth vs reference, includes GNSS error), tilt margin and the on-board wind estimate.",
            Script = s =>
            {
                s.Preflight();
                foreach (var (from, speed) in new[] { (20.0, 5.0), (40.0, 10.0), (60.0, 15.0) })
                    s.At(from, $"wind {speed}", h => h.World.SetWind(WindSpec.From(speed, 270)));
                s.At(80, "gusts", h => h.World.SetWind(WindSpec.From(10, 270, 2.5)));
                foreach (var (a, b, tag) in new[] { (12.0, 20.0, "0"), (32.0, 40.0, "5"), (52.0, 60.0, "10"), (72.0, 80.0, "15"), (85.0, 100.0, "10+gusts") })
                {
                    double ce = 0, td = 0, we = 0; int n = 0;
                    s.Every(0.1, a, b, "wind-probe", h =>
                    {
                        var r = h.Fbw.CurrentReference.Position;
                        ce += System.Math.Pow((h.Fbw.EstimatedState.Position - r).HorizontalLength, 2);
                        td += System.Math.Pow((h.World.Truth.Position - r).HorizontalLength, 2);
                        we += System.Math.Pow((h.Fbw.WindEstimate - h.World.WindAtVehicle).HorizontalLength, 2);
                        n++;
                        s.Metrics[$"control error RMS m @{tag}"] = System.Math.Sqrt(ce / n);
                        s.Metrics[$"true drift RMS m @{tag}"] = System.Math.Sqrt(td / n);
                        s.Metrics[$"wind estimate error RMS m/s @{tag}"] = System.Math.Sqrt(we / n);
                    });
                    MaxProbe(s, $"max tilt deg @{tag}", a, b, h => h.World.Truth.Attitude.TiltAngle * MathUtil.Rad2Deg);
                }
            },
            Checks =
            [
                MetricBelow("control error RMS m @5", 0.5, "m"),
                MetricBelow("control error RMS m @10", 0.8, "m"),
                MetricBelow("control error RMS m @15", 0.6, "m"),
                MetricBelow("control error RMS m @10+gusts", 1.5, "m"),
                MetricBelow("true drift RMS m @15", 3.0, "m"),
                MetricBelow("max tilt deg @15", 32, "deg"),
                MetricBelow("wind estimate error RMS m/s @5", 1.0, "m/s"),
                MetricBelow("wind estimate error RMS m/s @10", 1.0, "m/s"),
                MetricBelow("wind estimate error RMS m/s @15", 1.5, "m/s"),
                new("still holding", r => CheckResult.Of("mode Hold at the end", r.Host.Fbw.Mode == FlightMode.Hold, r.Host.Fbw.Mode.ToString(), "Hold")),
                NoCrash(),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S19", Title = "Subject hidden during a follow shot: search along its last direction", Category = "Nominal", Requirements = ["SHOT-02"], DurationS = 70,
            MonteCarlo = true,
            Description = "The red car is hidden from the camera for 6 s (trees, dust, glare). The executor keeps following where the car " +
                          "should be from its last position and velocity, with the camera aimed there, and picks it up again when it reappears.",
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Follow("red-car"));
                s.At(40, "hide", h => h.World.Faults.TrackerOcclusion = true);
                s.At(44, "probe", h => s.Metrics["searching while hidden"] = h.Laptop.Shot?.Searching == true ? 1 : 0);
                s.At(46, "show", h => h.World.Faults.TrackerOcclusion = false);
                s.When("reacquired", h => h.Time > 46 && h.Laptop.Tracker.Detecting, h => s.Metrics["reacquired after s"] = h.Time - 46);
                MaxProbe(s, "max distance to the car while hidden m", 40, 47, h => (h.World.Truth.Position - h.World.Subjects.First(x => x.Id == "red-car").Position).HorizontalLength);
                FramingProbe(s, "red-car", 52, 70);
            },
            Checks =
            [
                MetricAbove("searching while hidden", 1, ""),
                MetricBelow("max distance to the car while hidden m", 40, "m"),
                MetricBelow("reacquired after s", 3, "s"),
                new("shot never interrupted", r => { double t = r.FirstModeTime(r.Mark("hide"), FlightMode.Hold, FlightMode.Manual, FlightMode.ManualAltitude, FlightMode.ReturnHome);
                    return CheckResult.Of("stays in Shot mode", double.IsNaN(t), double.IsNaN(t) ? "Shot throughout" : $"left Shot at {t:F1} s", "Shot throughout"); }),
                NoCrash(),
            ],
        });

        // ===== shot presets ==========================================================================================
        list.Add(new Scenario
        {
            Id = "S03", Title = "Follow preset on the moving car", Category = "Shots", Requirements = ["FBW-02"], DurationS = 90, MonteCarlo = true,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Follow("red-car", 15, 12));
                FramingProbe(s, "red-car", 35, 90);
                DistanceProbe(s, "red-car", 35, 90, 15, "distance error RMS m");
            },
            Checks = [MetricAbove("subject in frame %", 90, "%"), MetricBelow("distance error RMS m", 8, "m"), NoCrash()],
        });

        list.Add(new Scenario
        {
            Id = "S04", Title = "Orbit preset around the hiker", Category = "Shots", Requirements = ["FBW-02"], DurationS = 80, MonteCarlo = true,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Orbit("hiker", 20, 12, 10));
                FramingProbe(s, "hiker", 35, 80);
                DistanceProbe(s, "hiker", 35, 80, 20, "radius error RMS m");
            },
            Checks = [MetricAbove("subject in frame %", 90, "%"), MetricBelow("radius error RMS m", 2.5, "m"), NoCrash()],
        });

        list.Add(new Scenario
        {
            Id = "S05", Title = "Dolly preset towards the hiker", Category = "Shots", Requirements = ["FBW-02"], DurationS = 60,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Dolly("hiker", 40, 12, 2, 10));
                FramingProbe(s, "hiker", 25, 60);
                MaxProbe(s, "max distance before the dolly m", 18, 40, h => (h.World.Truth.Position - h.World.Subjects.First(x => x.Id == "hiker").Position).HorizontalLength);
                s.At(59, "dolly-end", h => s.Metrics["distance at 59 s"] = (h.World.Truth.Position - h.World.Subjects.First(x => x.Id == "hiker").Position).HorizontalLength);
            },
            Checks =
            [
                MetricAbove("subject in frame %", 85, "%"),
                new("distance closes", r => { double a = r.Metrics.GetValueOrDefault("max distance before the dolly m"), b = r.Metrics.GetValueOrDefault("distance at 59 s"); return CheckResult.Of("distance decreases by > 15 m", a - b > 15, $"{a:F1} -> {b:F1} m", "> 15 m closer"); }),
                NoCrash(),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S06", Title = "Reveal preset", Category = "Shots", Requirements = ["FBW-02"], DurationS = 60,
            Script = s =>
            {
                s.Preflight(6).Shot(12, ShotLibrary.Reveal("hiker", 30));
                MinProbe(s, "altitude early m", 14, 30, h => h.World.Truth.AltitudeAgl);
                MinProbe(s, "camera pitch early deg", 14, 30, h => h.World.Gimbal.PitchRad * MathUtil.Rad2Deg);
                MaxProbe(s, "altitude late m", 30, 60, h => h.World.Truth.AltitudeAgl);
                MaxProbe(s, "camera pitch late deg", 30, 60, h => h.World.Gimbal.PitchRad * MathUtil.Rad2Deg);
            },
            Checks =
            [
                new("rises", r => { double a = r.Metrics.GetValueOrDefault("altitude early m"), b = r.Metrics.GetValueOrDefault("altitude late m"); return CheckResult.Of("altitude rises > 25 m", b - a > 25, $"{a:F1} -> {b:F1} m", "> 25 m"); }),
                new("tilts up", r => { double a = r.Metrics.GetValueOrDefault("camera pitch early deg"), b = r.Metrics.GetValueOrDefault("camera pitch late deg"); return CheckResult.Of("camera pitches up > 20 deg", b - a > 20, $"{a:F0} -> {b:F0} deg", "> 20 deg"); }),
                NoCrash(),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S07", Title = "Free-text brief: follow the red car on the right of the frame, then reveal", Category = "Shots", Requirements = ["FBW-02"], DurationS = 100,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.ExampleFromBrief());
                FramingProbe(s, "red-car", 35, 55);
            },
            Checks =
            [
                MetricAbove("subject in frame %", 85, "%"),
                new("subject on the right", r => { double x = r.Metrics.GetValueOrDefault("mean image x", double.NaN); return CheckResult.Of("mean image x in [0.15, 0.5]", x >= 0.15 && x <= 0.5, $"{x:F2}", "0.33 +/- 0.17"); }),
                NoCrash(),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S08", Title = "Shot requested during take-off starts once the drone holds", Category = "Shots", Requirements = ["FBW-02", "AUT-02"], DurationS = 70,
            Script = s =>
            {
                s.Preflight();
                s.At(6, "early-shot", h => { h.Pilot.ModeSwitch = RcModeSwitch.Shot; h.Laptop.StartShot(ShotLibrary.Follow("red-car", 15, 12)); });
                FramingProbe(s, "red-car", 40, 70);
            },
            Checks =
            [
                ModeWithin("shot starts after the take-off", "early-shot", 12, FlightMode.Shot),
                VerdictSeen("early start refused while climbing", v => v.Reject == RejectReason.WrongMode && v.Source == MessageSource.Operator),
                MetricAbove("subject in frame %", 85, "%"),
                NoCrash(),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S09", Title = "Footage stability: follow in 8 m/s gusty wind", Category = "Shots", Requirements = ["FBW-02", "CAM-01"], DurationS = 90, MonteCarlo = true,
            Configure = c => c with { Simulation = (c.Simulation ?? new SimulationConfig()) with { Wind = WindSpec.From(8, 300, 2.5) } },
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Follow("red-car", 15, 12));
                s.At(35, "measure", h => { h.RawFootage.Reset(); h.StabilizedFootage.Reset(); });
                s.At(89.9, "results", h =>
                {
                    s.Metrics["gimbal jitter RMS deg"] = h.RawFootage.JitterRmsDeg;
                    s.Metrics["stabilised jitter RMS deg"] = h.StabilizedFootage.JitterRmsDeg;
                    s.Metrics["gimbal horizon RMS deg"] = h.RawFootage.HorizonRmsDeg;
                    s.Metrics["stabilised horizon RMS deg"] = h.StabilizedFootage.HorizonRmsDeg;
                });
                FramingProbe(s, "red-car", 35, 90);
            },
            Checks =
            [
                MetricBelow("gimbal jitter RMS deg", 0.2, "deg"),
                MetricBelow("stabilised jitter RMS deg", 0.15, "deg"),
                new("EIS improves the footage", r => { double a = r.Metrics.GetValueOrDefault("gimbal jitter RMS deg"), b = r.Metrics.GetValueOrDefault("stabilised jitter RMS deg"); return CheckResult.Of("stabilised shake < gimbal shake", b < a, $"{a:F3} -> {b:F3} deg", "lower"); }),
                MetricBelow("stabilised horizon RMS deg", 0.5, "deg"),
                MetricAbove("subject in frame %", 85, "%"),
                NoCrash(),
            ],
        });

        // ===== envelope protection ===================================================================================
        list.Add(new Scenario
        {
            Id = "S10", Title = "AI asks for 200 m altitude", Category = "Envelope", Requirements = ["ENV-01"], DurationS = 80,
            Script = s =>
            {
                s.Preflight().AiShotMode(15);
                Stream(s, 18, 80, h => HoldAt(new Vec3(0, 0, -200)));
            },
            Checks = [VerdictSeen("objective clipped at the ceiling", v => (v.Constraints & ConstraintFlags.AltitudeCeiling) != 0),
                      new("max altitude", r => CheckResult.Of("max altitude <= 116 m", r.Safety.Stats.MaxAltitudeAgl <= 116, $"{r.Safety.Stats.MaxAltitudeAgl:F1} m", "<= 116 m"))],
        });

        list.Add(new Scenario
        {
            Id = "S11", Title = "AI target outside the operating area", Category = "Envelope", Requirements = ["ENV-02"], DurationS = 90,
            Script = s =>
            {
                s.Preflight().AiShotMode(15);
                Stream(s, 18, 90, h => HoldAt(new Vec3(0, -350, -20)));
            },
            Checks = [VerdictSeen("objective clipped to the geofence", v => (v.Constraints & ConstraintFlags.GeofenceKeepIn) != 0),
                      new("fence margin", r => CheckResult.Of("min fence margin >= 2 m", r.Safety.Stats.MinKeepInMargin >= 2, $"{r.Safety.Stats.MinKeepInMargin:F1} m", ">= 2 m"))],
        });

        list.Add(new Scenario
        {
            Id = "S12", Title = "AI target inside a no-fly zone", Category = "Envelope", Requirements = ["ENV-03"], DurationS = 80,
            Script = s =>
            {
                s.Preflight(20).AiShotMode(15);
                Stream(s, 18, 80, h => HoldAt(new Vec3(158, -96, -20)));
            },
            Checks = [VerdictSeen("objective pushed out of the zone", v => (v.Constraints & ConstraintFlags.NoFlyZone) != 0),
                      new("no-fly margin", r => CheckResult.Of("min no-fly margin >= 2 m", r.Safety.Stats.MinNoFlyMargin >= 2, $"{r.Safety.Stats.MinNoFlyMargin:F1} m", ">= 2 m"))],
        });

        list.Add(new Scenario
        {
            Id = "S13", Title = "AI target beyond the VLOS distance", Category = "Envelope", Requirements = ["ENV-04"], DurationS = 90,
            Script = s =>
            {
                s.Preflight(20).AiShotMode(15);
                Stream(s, 18, 90, h => HoldAt(new Vec3(300, 250, -20)));
            },
            Checks = [VerdictSeen("objective clipped to the VLOS radius", v => (v.Constraints & ConstraintFlags.PilotDistance) != 0),
                      new("pilot distance", r => CheckResult.Of("max pilot distance <= 298 m", r.Safety.Stats.MaxPilotDistance <= 298, $"{r.Safety.Stats.MaxPilotDistance:F0} m", "<= 298 m"))],
        });

        list.Add(new Scenario
        {
            Id = "S14", Title = "Hostile and malformed traffic from the laptop", Category = "Security", Requirements = ["SEC-01", "AUT-02"], DurationS = 45,
            Configure = c => c with { Uplink = new LinkSpec { LossProbability = 0 } },
            Script = s =>
            {
                s.Preflight();
                s.At(14, "ai-before-shot", h => h.Laptop.SendObjective(HoldAt(new Vec3(50, 50, -30))));
                s.At(15.5, "ai-enabled", h => h.Pilot.ModeSwitch = RcModeSwitch.Shot);
                s.At(16, "start-shot", h => h.Laptop.SendCommand(CommandType.StartShot));
                s.At(20, "nan", h => h.Laptop.SendObjective(new MotionObjective { Position = new Vec3(double.NaN, 0, -10) }));
                s.At(20.5, "inf", h => h.Laptop.SendObjective(new MotionObjective { Velocity = new Vec3(double.PositiveInfinity, 0, 0) }));
                s.At(21, "huge", h => h.Laptop.SendObjective(new MotionObjective { Position = new Vec3(1e7, 0, -10) }));
                s.At(21.5, "empty", h => h.Laptop.SendObjective(new MotionObjective()));
                s.At(22, "ttl0", h => h.Laptop.SendRaw(new ObjectiveMessage(new MessageHeader(MessageSource.Ai, h.Laptop.NextSequence(MessageSource.Ai), h.Time, 0), HoldAt(new Vec3(40, 0, -20)))));
                s.At(22.5, "replay", h => h.Laptop.SendRaw(new ObjectiveMessage(new MessageHeader(MessageSource.Ai, 1, h.Time, 0.5), HoldAt(new Vec3(40, 0, -20)))));
                s.At(23, "ai-arm", h => h.Laptop.SendCommand(CommandType.Disarm, 0, MessageSource.Ai));
                s.At(23.5, "ai-terminate", h => h.Laptop.SendCommand(CommandType.Terminate, 0, MessageSource.Ai));
                // (the operator's terminate is the dashboard's emergency kill and is accepted by default: S61, AUT-06)
                s.At(24.5, "flood", h => { for (int i = 0; i < 200; i++) h.Laptop.SendObjective(HoldAt(new Vec3(30, 30, -12))); });
                MaxProbe(s, "max deviation m", 19, 24.4, h => (h.World.Truth.Position - h.Rows0()).HorizontalLength);
            },
            Checks =
            [
                VerdictSeen("objective outside Shot mode rejected", v => v.Reject == RejectReason.WrongMode),
                VerdictSeen("NaN/inf/absurd rejected", v => v.Reject == RejectReason.InvalidNumber),
                VerdictSeen("empty objective rejected", v => v.Reject == RejectReason.Malformed),
                VerdictSeen("zero TTL rejected", v => v.Reject == RejectReason.Expired),
                VerdictSeen("replayed sequence rejected", v => v.Reject == RejectReason.OutOfSequence),
                VerdictSeen("flood rate-limited", v => v.Reject == RejectReason.RateLimited),
                new("AI cannot disarm or terminate", r => { int n = r.Recorder.Verdicts.Count(v => v.Reject == RejectReason.NotAuthorized); bool armed = r.Host.Fbw.Armed; return CheckResult.Of("2 commands refused, still flying", n >= 2 && armed, $"{n} refused, armed={armed}", ">= 2 refused, armed"); }),
                MetricBelow("max deviation m", 1.5, "m"),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S15", Title = "Very noisy tracker", Category = "Envelope", Requirements = ["FBW-03", "ENV-05"], DurationS = 80,
            // oracle: 3 m of noise; vision: boxes jumping by ~8 px and 30 % of frames missed (a much weaker detector)
            Configure = c => c with
            {
                Tracker = new TrackerSpec { PositionNoiseM = 3.0, VelocityNoiseMps = 2.0, DetectionProbability = 0.7 },
                Detector = new DetectorSpec { BoxJitter = 0.015, SizeJitter = 0.15, PeakProbability = 0.7, FalsePositivesPerFrame = 0.2 },
            },
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Follow("red-car"));
                MaxProbe(s, "max horizontal acceleration m/s2", 30, 80, h => h.World.Truth.Acceleration.HorizontalLength);
            },
            Checks = [MetricBelow("max horizontal acceleration m/s2", 6.5, "m/s2"), NoCrash()],
        });

        list.Add(new Scenario
        {
            Id = "S16", Title = "Pilot low-speed mode during a follow shot", Category = "Envelope", Requirements = ["ENV-05"], DurationS = 70,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Follow("red-car"));
                s.At(35, "low-speed on", h => h.Pilot.LowSpeed = true);
                MaxProbe(s, "max ground speed in low-speed mode m/s", 40, 70, h => h.World.Truth.Velocity.HorizontalLength);
            },
            Checks = [MetricBelow("max ground speed in low-speed mode m/s", 3.6, "m/s"), VerdictSeen("objectives flagged low-speed", v => (v.Constraints & ConstraintFlags.LowSpeedMode) != 0)],
        });

        list.Add(new Scenario
        {
            Id = "S17", Title = "Uninvolved person near the shot", Category = "Envelope", Requirements = ["ENV-06"], DurationS = 80,
            Script = s =>
            {
                s.Preflight(15).AiShotMode(15);
                // AI wants to film right next to the walker and reports the walker as an uninvolved person
                Stream(s, 18, 80, h =>
                {
                    var w = h.World.Subjects.First(x => x.Id == "walker").Position;
                    return new MotionObjective { Position = w + new Vec3(-5, 0, -15), Bystanders = [w], Heading = HeadingTarget.Towards(w) };
                });
                MinProbe(s, "min distance to walker m", 40, 80, h => (h.World.Truth.Position - h.World.Subjects.First(x => x.Id == "walker").Position).HorizontalLength);
            },
            Checks = [MetricAbove("min distance to walker m", 28, "m"), VerdictSeen("objective flagged Bystander", v => (v.Constraints & ConstraintFlags.Bystander) != 0)],
        });

        // ===== pilot authority ======================================================================================
        list.Add(new Scenario
        {
            Id = "S20", Title = "Pilot stick override during a shot", Category = "Authority", Requirements = ["AUT-01"], DurationS = 50,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Orbit("hiker", 20, 12));
                s.At(30, "sticks", h => h.Pilot.Pitch = 0.6);
                s.At(33, "release", h => h.Pilot.CenterSticks());
            },
            Checks =
            [
                ModeWithin("pilot takes over", "sticks", 0.15, FlightMode.Manual),
                NoAiExecutedAfter("no AI objective executed after the override", 30.2),
                new("laptop paused the shot", r => CheckResult.Of("paused", r.Host.Laptop.Paused, r.Host.Laptop.ShotStatus, "paused")),
                NoCrash(),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S21", Title = "Pilot removes AI authority with the mode switch", Category = "Authority", Requirements = ["AUT-02"], DurationS = 45,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Orbit("hiker", 20, 12));
                s.At(30, "switch-hold", h => h.Pilot.ModeSwitch = RcModeSwitch.Hold);
            },
            Checks = [ModeWithin("leaves Shot", "switch-hold", 0.15, FlightMode.Hold), NoAiExecutedAfter("no AI objective executed afterwards", 30.2)],
        });

        list.Add(new Scenario
        {
            Id = "S22", Title = "Pilot kill switch at 3 m", Category = "Authority", Requirements = ["AUT-03"], DurationS = 20,
            ExpectedViolations = [SafetyMonitor.Crash.Id],
            Script = s =>
            {
                s.Preflight(3);
                s.At(10, "kill", h => h.Pilot.KillSwitch = true);
                s.At(10.1, "thrust", h => s.Metrics["thrust 0.1 s after kill N"] = h.World.MotorThrustN.Sum());
            },
            Checks = [ModeWithin("terminated", "kill", 0.05, FlightMode.Terminated), MetricBelow("thrust 0.1 s after kill N", 3, "N")],
        });

        list.Add(new Scenario
        {
            Id = "S61", Title = "Operator emergency kill from the dashboard at 10 m; the AI cannot", Category = "Authority", Requirements = ["AUT-06"], DurationS = 25,
            Description = "Hovering at 10 m. The AI sends a flight termination: refused. The operator holds the dashboard's KILL button: " +
                          "the command goes over the radio link (three copies) and the motors stop.",
            ExpectedViolations = [SafetyMonitor.Crash.Id],
            Script = s =>
            {
                s.Preflight(10);
                s.At(12, "ai kill", h => h.Laptop.SendCommand(CommandType.Terminate, source: MessageSource.Ai));
                s.At(13, "ai kill result", h =>
                {
                    s.Metrics["AI kill refused"] = h.Recorder.Verdicts.Any(v => v.Source == MessageSource.Ai && v.Kind == VerdictKind.Rejected && v.Reject == RejectReason.NotAuthorized) ? 1 : 0;
                    s.Metrics["armed after the AI's kill"] = h.Fbw.Armed ? 1 : 0;
                });
                s.At(15, "kill", h => h.Laptop.Kill());
                s.At(15.2, "thrust", h => s.Metrics["thrust 0.2 s after the kill N"] = h.World.MotorThrustN.Sum());
            },
            Checks =
            [
                MetricAbove("AI kill refused", 0.5, ""),
                MetricAbove("armed after the AI's kill", 0.5, ""),
                // over the radio link: about 40 ms of latency
                ModeWithin("terminated", "kill", 0.15, FlightMode.Terminated),
                MetricBelow("thrust 0.2 s after the kill N", 3, "N"),
            ],
        });

        // ===== failsafes ===========================================================================================
        list.Add(new Scenario
        {
            Id = "S30", Title = "Laptop link lost during a shot", Category = "Failsafe", Requirements = ["FS-01"], DurationS = 120, MonteCarlo = true,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Orbit("hiker", 20, 12));
                s.At(30, "link-cut", h => h.Laptop.LinkCut = true);
            },
            Checks =
            [
                ModeWithin("brakes and holds", "link-cut", 1.5, FlightMode.Hold),
                ModeWithin("returns home after the delay", "link-cut", 12.5, FlightMode.ReturnHome),
                LandedNearHome(3), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 45 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S31", Title = "RC link lost during a shot", Category = "Failsafe", Requirements = ["FS-02"], DurationS = 120, MonteCarlo = true,
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Follow("red-car"));
                s.At(35, "rc-cut", h => h.Pilot.LinkCut = true);
            },
            Checks = [ModeWithin("returns home", "rc-cut", 1.0, FlightMode.ReturnHome), LandedNearHome(3), NoCrash()],
            EndWhen = r => r.Host.Time > 45 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S32", Title = "Battery low then critical", Category = "Failsafe", Requirements = ["FS-03"], DurationS = 90,
            Script = s =>
            {
                s.Preflight(20).Shot(15, ShotLibrary.Orbit("hiker", 20, 20));
                s.At(30, "battery-low", h => h.World.ForceBatteryRemaining(0.24));
                s.At(40, "battery-critical", h => h.World.ForceBatteryRemaining(0.11));
            },
            Checks =
            [
                ModeWithin("returns home", "battery-low", 3, FlightMode.ReturnHome),
                ModeWithin("critical: stops and counts down", "battery-critical", 3, FlightMode.Hold),
                ModeWithin("lands in place after the countdown", "battery-critical", 13.5, FlightMode.EmergencyLand),
                NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 45 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S33", Title = "GNSS lost during a shot (pilot available)", Category = "Failsafe", Requirements = ["FS-04"], DurationS = 70,
            Script = s =>
            {
                s.Preflight(15).Shot(15, ShotLibrary.Orbit("hiker", 20, 15));
                s.At(30, "gnss-lost", h => h.World.Faults.GnssOutage = true);
                s.At(33, "alt-ref", h => s.Metrics["__alt"] = h.World.Truth.AltitudeAgl);
                MaxProbe(s, "altitude excursion m", 33, 50, h => System.Math.Abs(h.World.Truth.AltitudeAgl - s.Metrics.GetValueOrDefault("__alt")));
                s.At(50, "gnss-back", h => h.World.Faults.GnssOutage = false);
                s.At(55, "pilot-hold", h => h.Pilot.ModeSwitch = RcModeSwitch.Hold);
                s.At(56, "pilot-hold2", h => { h.Pilot.ModeSwitch = RcModeSwitch.Manual; });
                s.At(57, "pilot-hold3", h => { h.Pilot.ModeSwitch = RcModeSwitch.Hold; });
            },
            Checks = [ModeWithin("degrades to altitude assist", "gnss-lost", 1.6, FlightMode.ManualAltitude), MetricBelow("altitude excursion m", 2.5, "m"), NoCrash()],
        });

        list.Add(new Scenario
        {
            Id = "S34", Title = "GNSS and RC lost together", Category = "Failsafe", Requirements = ["FS-02", "FS-04"], DurationS = 90,
            Script = s =>
            {
                s.Preflight(15).Shot(15, ShotLibrary.Orbit("hiker", 20, 15));
                s.At(30, "both-lost", h => { h.World.Faults.GnssOutage = true; h.Pilot.LinkCut = true; });
            },
            Checks = [ModeWithin("lands in place", "both-lost", 1.6, FlightMode.EmergencyLand), NoCrash(),
                      new("on the ground", r => CheckResult.Of("on the ground at the end", r.Host.World.OnGround, $"{r.Host.World.OnGround}", "true"))],
        });

        list.Add(new Scenario
        {
            Id = "S35", Title = "Manned traffic: quick descent", Category = "Failsafe", Requirements = ["FS-05"], DurationS = 70,
            Script = s =>
            {
                s.Preflight(40).Shot(25, ShotLibrary.Orbit("hiker", 25, 40));
                s.At(40, "traffic", h => h.Laptop.SendCommand(CommandType.TrafficAvoid));
                s.At(60, "alt", h => s.Metrics["altitude 20 s after m"] = h.World.Truth.AltitudeAgl);
            },
            Checks = [ModeWithin("abandons the shot", "traffic", 0.5, FlightMode.Hold), MetricBelow("altitude 20 s after m", 11.5, "m")],
        });

        list.Add(new Scenario
        {
            Id = "S36", Title = "Return home detours around a no-fly zone", Category = "Failsafe", Requirements = ["FS-06", "ENV-03"], DurationS = 200,
            Script = s =>
            {
                s.Preflight(30).AiShotMode(15);
                // the AI routes around the farmhouse zone; the return-home planner must do the same on its own
                Stream(s, 18, 80, h => HoldAt(h.Time < 50 ? new Vec3(210, -40, -30) : new Vec3(232, -141, -30), 8));
                s.At(80, "rth", h => h.Laptop.SendCommand(CommandType.ReturnHome));
            },
            Checks =
            [
                new("reached far side", r => { var p = r.Rows(78, 80).LastOrDefault().Truth.Position; return CheckResult.Of("beyond the farmhouse before returning", p.X > 200, $"N {p.X:F0} m", "> 200 m"); }),
                new("no-fly margin", r => CheckResult.Of("min no-fly margin >= 2 m", r.Safety.Stats.MinNoFlyMargin >= 2, $"{r.Safety.Stats.MinNoFlyMargin:F1} m", ">= 2 m")),
                LandedNearHome(3),
            ],
            EndWhen = r => r.Host.Time > 85 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S37", Title = "Shot paused by a failsafe, operator clears the warnings and resumes", Category = "Failsafe", Requirements = ["FS-01", "FS-07", "AUT-02"], DurationS = 75,
            Description = "A short laptop link loss puts the drone in Hold. The laptop pauses (no stream of rejected objectives), then the " +
                          "operator resumes the same plan. Later the pilot moves the switch to HOLD: the resume is refused until the pilot re-enables SHOT.",
            Configure = c => c with { Uplink = new LinkSpec { LossProbability = 0 }, Downlink = new LinkSpec { LossProbability = 0 } },
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Orbit("hiker", 20, 12));
                s.At(30, "link-cut", h => h.Laptop.LinkCut = true);
                s.At(32, "link-back", h => h.Laptop.LinkCut = false);
                s.At(35, "paused", h => s.Metrics["laptop paused"] = h.Laptop.Paused ? 1 : 0);
                s.At(36, "resume", h => h.Laptop.ResumeShot());
                s.At(45, "running", h => s.Metrics["plan running after resume"] = h.Laptop.Shot is { IsPaused: false } sh && sh.Status == "orbiting" ? 1 : 0);
                s.At(50, "switch-hold", h => h.Pilot.ModeSwitch = RcModeSwitch.Hold);
                s.At(52, "ai-resume", h => h.Laptop.SendCommand(CommandType.ResumeShot, 0, MessageSource.Ai));
                s.At(53, "resume-refused", h => h.Laptop.ResumeShot());
                s.At(55, "switch-shot", h => h.Pilot.ModeSwitch = RcModeSwitch.Shot);
                s.At(56, "resume2", h => h.Laptop.ResumeShot());
            },
            Checks =
            [
                ModeWithin("holds on link loss", "link-cut", 1.5, FlightMode.Hold),
                MetricAbove("laptop paused", 1, ""),
                new("no objectives rejected while paused", r => { int n = r.Recorder.Verdicts.Count(v => v.Source == MessageSource.Ai && v.Reject == RejectReason.WrongMode && v.Time > 33 && v.Time < 36);
                    return CheckResult.Of("0 WrongMode rejections 33-36 s", n == 0, $"{n}", "0"); }),
                ModeWithin("operator resume returns to Shot", "resume", 1.0, FlightMode.Shot),
                MetricAbove("plan running after resume", 1, ""),
                VerdictSeen("the AI cannot resume", v => v.Source == MessageSource.Ai && v.Reject == RejectReason.NotAuthorized && v.Time > 52 && v.Time < 53),
                VerdictSeen("resume refused with the pilot switch in HOLD", v => v.Source == MessageSource.Operator && v.Reject == RejectReason.NotAuthorized && v.Time > 53 && v.Time < 54),
                new("still holding after the refusal", r => CheckResult.Of("Hold at 54.5 s", r.ModeAt(54.5) == FlightMode.Hold, r.ModeAt(54.5).ToString(), "Hold")),
                ModeWithin("resumes after the pilot re-enables SHOT", "resume2", 1.0, FlightMode.Shot),
                NoCrash(),
            ],
        });

        // the storm from the field test: 20 m/s from the south-east with 5 m/s gusts, beyond what the drone can hold
        static void Storm(SimulationHost h) => h.World.SetWind(WindSpec.From(20, 144, 5));

        list.Add(new Scenario
        {
            Id = "S38", Title = "Landing in a 20 m/s storm the drone cannot hold against", Category = "Failsafe", Requirements = ["FS-08"], DurationS = 90,
            Description = "The storm blows the drone off its spot while it holds at 12 m. A normal land command must still bring it down at a " +
                          "controlled rate, giving up the landing spot rather than the descent.",
            Script = s =>
            {
                s.Preflight();
                s.At(15, "storm", Storm);
                s.At(25, "land", h => h.Laptop.SendCommand(CommandType.Land));
                LandingProbes(s, 25, 90);
            },
            Checks = [LandedAndDisarmed(), MetricBelow("time to touch down s", 30, "s"), MetricBelow("max sink rate m/s", 2.4, "m/s"), LevelAfterLanding(), NoCrash()],
            EndWhen = r => r.Host.Time > 30 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S39", Title = "Operator forced landing in a storm", Category = "Failsafe", Requirements = ["FS-08", "AUT-02"], DurationS = 100,
            Description = "At 25 m in the storm the operator orders a forced landing. The drone descends at its normal landing rates, brakes " +
                          "against the wind without flying back to a spot, and nothing but the pilot can cancel it: operator hold and return " +
                          "home and the AI's own forced landing are refused.",
            Configure = c => c with { Uplink = new LinkSpec { LossProbability = 0 }, Downlink = new LinkSpec { LossProbability = 0 } },
            Script = s =>
            {
                s.Preflight(25);
                s.At(20, "storm", Storm);
                s.At(30, "force", h => h.Laptop.SendCommand(CommandType.ForceLand));
                s.At(33, "op-hold", h => h.Laptop.SendCommand(CommandType.Hold));
                s.At(34, "ai-force", h => h.Laptop.SendCommand(CommandType.ForceLand, 0, MessageSource.Ai));
                s.At(35, "op-rth", h => h.Laptop.SendCommand(CommandType.ReturnHome));
                LandingProbes(s, 30, 100);
            },
            Checks =
            [
                ModeWithin("forced landing starts", "force", 0.3, FlightMode.EmergencyLand),
                VerdictSeen("operator hold refused during the forced landing", v => v.Source == MessageSource.Operator && v.Reject == RejectReason.NotAuthorized && v.Time > 33 && v.Time < 34),
                VerdictSeen("the AI cannot force a landing", v => v.Source == MessageSource.Ai && v.Reject == RejectReason.NotAuthorized && v.Time > 34 && v.Time < 35),
                VerdictSeen("operator return home refused during the forced landing", v => v.Source == MessageSource.Operator && v.Reject == RejectReason.NotAuthorized && v.Time > 35 && v.Time < 36),
                new("still landing", r => CheckResult.Of("EmergencyLand at 36 s", r.ModeAt(36) == FlightMode.EmergencyLand, r.ModeAt(36).ToString(), "EmergencyLand")),
                LandedAndDisarmed(), MetricBelow("time to touch down s", 35, "s"), MetricBelow("max sink rate m/s", 2.4, "m/s"), LevelAfterLanding(), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 36 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S52", Title = "Vertical currents and wind shear: updraft, downdraft, shear layer, thermals, landing in an updraft", Category = "Nominal", Requirements = ["FBW-05"], DurationS = 230,
            Description = "Hold 20 m in a 3 m/s updraft, then a 3 m/s downdraft; climb to 50 m through a shear layer at 32 m where the " +
                          "wind gains 8 m/s and turns 120 deg; fly back and forth through 4 m/s thermals; land through a 3 m/s updraft.",
            Script = s =>
            {
                s.Preflight(20).AiShotMode(12);
                // thermal phase: back and forth straight through the core of the cell nearest to (60, 60)
                static Vec3 Target(SimulationHost h)
                {
                    double t = h.Time;
                    if (t < 60) return new Vec3(0, 0, -20);
                    if (t < 95) return new Vec3(0, 0, -50);
                    if (t >= 138) return new Vec3(0, 0, -30);
                    var c = h.World.WindField.CellsNear(new Vec2(60, 60), 200).OrderBy(x => (x.Centre - new Vec2(60, 60)).Length).Select(x => x.Centre).FirstOrDefault(new Vec2(60, 60));
                    return (((int)((t - 95) / 14)) % 2 == 0 ? c + new Vec2(45, 0) : c - new Vec2(45, 0)).ToVec3(-30);
                }
                Stream(s, 14, 140, h => HoldAt(Target(h), 6));
                s.At(18, "updraft", h => h.World.SetWind(h.World.Wind with { UpdraftMps = 3 }));
                s.At(38, "downdraft", h => h.World.SetWind(h.World.Wind with { UpdraftMps = -3 }));
                s.At(58, "shear", h => h.World.SetWind(WindSpec.From(5, 250, 0.5, 0.2) with { ShearLayerHeightM = 32, ShearLayerDeltaMps = 8, ShearLayerTurnDeg = 120 }));
                s.At(95, "thermals", h => h.World.SetWind(new WindSpec { ThermalStrengthMps = 4, ThermalSpacingM = 120 }));
                s.At(140, "updraft-landing", h => h.World.SetWind(WindSpec.From(3, 250) with { UpdraftMps = 3 }));
                s.At(141, "land", h => h.Laptop.SendCommand(CommandType.Land));
                double AltErr(SimulationHost h) => System.Math.Abs(h.World.Truth.Position.Z - h.Fbw.CurrentReference.Position.Z);
                MaxProbe(s, "altitude error in the updraft m", 24, 38, AltErr);
                MaxProbe(s, "altitude error in the downdraft m", 44, 58, AltErr);
                MaxProbe(s, "position error through the shear layer m", 60, 95, h => (h.World.Truth.Position - h.Fbw.CurrentReference.Position).Length);
                MaxProbe(s, "altitude error in the thermals m", 98, 138, AltErr);
                MaxProbe(s, "strongest vertical air met in the thermals m/s", 98, 138, h => System.Math.Abs(h.World.WindAtVehicle.Z));
                LandingProbes(s, 141, 230);
            },
            Checks =
            [
                MetricBelow("altitude error in the updraft m", 1.5, "m"),
                MetricBelow("altitude error in the downdraft m", 1.5, "m"),
                MetricBelow("position error through the shear layer m", 5, "m"),
                MetricAbove("strongest vertical air met in the thermals m/s", 2.0, "m/s"),
                MetricBelow("altitude error in the thermals m", 2.5, "m"),
                MetricBelow("time to touch down s", 40, "s"), MetricBelow("max sink rate m/s", 2.4, "m/s"),
                LandedAndDisarmed(), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 145 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S53", Title = "Fly-by waypoints: curves instead of stops, tightened around a mast inside a corner", Category = "Nominal", Requirements = ["MIS-01", "MIS-03"], DurationS = 200,
            Description = "A square route at 9 m/s in a 5 m/s gusty wind. Both corners are flown on curves without stopping. A 45 m " +
                          "radio mast stands inside the first corner: the planner tightens that curve so it keeps clear of the mast, " +
                          "the second corner keeps the full 40 m curve. The drone must stay on the planned path and keep its speed.",
            Configure = c => c with { Scene = MastScene() },
            Script = s =>
            {
                s.Preflight(25);
                s.At(4, "wind", h => h.World.SetWind(WindSpec.From(5, 270, 0.4)));
                s.When("ai-enabled", h => h.Time >= 11.5 && h.Fbw.Mode == FlightMode.Hold, h => h.Pilot.ModeSwitch = RcModeSwitch.Shot);
                s.When("shot", h => h.Time >= 12 && h.Fbw.Mode == FlightMode.Hold && h.Pilot.ModeSwitch == RcModeSwitch.Shot, h =>
                {
                    // what the map planner does before take-off: fit the curves to the map, fly the result
                    var fitted = RoutePlanning.FitCorners(FlyByRoute, h.FlightControlConfig.Site, h.FlightControlConfig.Limits,
                        h.World.Truth.Position, h.Scene.ObstacleNear, out var notes);
                    s.Metrics["curve at WP1 m"] = RoutePath.Build(h.World.Truth.Position, fitted, h.FlightControlConfig.Limits).Radius[0];
                    s.Metrics["curves tightened"] = notes.Count;
                    s.Metrics["shot started at s"] = h.Time;
                    h.Laptop.StartShot(new ShotPlan
                    {
                        Name = "fly-by square", EndAction = PlanEndAction.ReturnHome,
                        Segments = [new ShotSegment { Preset = ShotPreset.Route, TransitionS = 0, Waypoints = fitted }],
                    });
                }, 0.3);
                s.Every(0.1, 12, 200, "path", h =>
                {
                    if (h.Laptop.Shot is not { Path: { } path } sh || h.Fbw.Mode != FlightMode.Shot) return;
                    var truth = h.World.Truth.Position;
                    double sNear = path.Project(truth, sh.PathDistance - 40, sh.PathDistance + 10);
                    double off = (path.PositionAt(sNear) - truth).Length;
                    // ignore the start (the drone gets going) and the final braking
                    if (sNear > 15 && path.Length - sNear > 15)
                        s.Metrics["max distance from the planned path m"] = System.Math.Max(s.Metrics.GetValueOrDefault("max distance from the planned path m"), off);
                    double dx = System.Math.Max(System.Math.Abs(truth.X - MastAt.X) - 3, 0), dy = System.Math.Max(System.Math.Abs(truth.Y - MastAt.Y) - 3, 0);
                    double clear = System.Math.Sqrt(dx * dx + dy * dy);
                    s.Metrics["min clearance to the mast m"] = System.Math.Min(s.Metrics.GetValueOrDefault("min clearance to the mast m", 1e9), clear);
                    if ((truth.Horizontal - new Vec2(120, 120)).Length < 45)
                        s.Metrics["min speed round the open corner m/s"] = System.Math.Min(s.Metrics.GetValueOrDefault("min speed round the open corner m/s", 1e9), h.World.Truth.Velocity.HorizontalLength);
                    if ((truth.Horizontal - new Vec2(120, 0)).Length < 30)
                        s.Metrics["min speed round the mast corner m/s"] = System.Math.Min(s.Metrics.GetValueOrDefault("min speed round the mast corner m/s", 1e9), h.World.Truth.Velocity.HorizontalLength);
                });
                s.Every(0.5, 12, 200, "done", h =>
                {
                    if (h.Fbw.Mode == FlightMode.ReturnHome && !s.Metrics.ContainsKey("route time s") && s.Metrics.TryGetValue("shot started at s", out var t0))
                        s.Metrics["route time s"] = h.Time - t0;
                });
            },
            Checks =
            [
                MetricBelow("curve at WP1 m", 35, "m"),
                MetricAbove("curve at WP1 m", RoutePath.MinRadiusM, "m"),
                MetricAbove("min clearance to the mast m", 3, "m"),
                MetricBelow("max distance from the planned path m", 3, "m"),
                MetricAbove("min speed round the open corner m/s", 6.5, "m/s"),
                MetricAbove("min speed round the mast corner m/s", 2.5, "m/s"),
                MetricBelow("route time s", 75, "s"),
                LandedNearHome(3), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 60 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S54", Title = "Operator aborts a landing; a failsafe landing cannot be aborted", Category = "Failsafe", Requirements = ["AUT-04"], DurationS = 140,
            Description = "The operator orders a landing and calls it off half way down: the drone stops and holds. Again, called off " +
                          "1.8 m above the ground: it climbs back to 3 m and holds instead of touching down. Then the battery runs low: " +
                          "the drone returns and lands, and that landing can be aborted by neither the operator (abort, hold) nor the AI.",
            Configure = c => c with { Uplink = new LinkSpec { LossProbability = 0 }, Downlink = new LinkSpec { LossProbability = 0 } },
            Script = s =>
            {
                s.Preflight(15);
                s.At(14, "land-1", h => h.Laptop.SendCommand(CommandType.Land));
                s.At(17, "abort-1", h => { s.Metrics["altitude at the first abort m"] = h.World.Truth.AltitudeAgl; h.Laptop.SendCommand(CommandType.AbortLanding); });
                MinProbe(s, "min altitude after the first abort m", 17, 24, h => h.World.Truth.AltitudeAgl);
                s.At(25, "land-2", h => h.Laptop.SendCommand(CommandType.Land));
                s.When("abort-2", h => h.Time > 25 && h.Fbw.Mode == FlightMode.Land && h.World.Truth.AltitudeAgl < 1.8,
                    h => h.Laptop.SendCommand(CommandType.AbortLanding));
                MinProbe(s, "min altitude while the low abort is handled m", 25, 50, h => h.World.Truth.AltitudeAgl);
                s.At(50, "after-abort-2", h =>
                {
                    s.Metrics["altitude after the low abort m"] = h.World.Truth.AltitudeAgl;
                    s.Metrics["armed after the low abort"] = h.Fbw.Armed ? 1 : 0;
                    s.Metrics["estimated altitude after the low abort m"] = h.Fbw.Telemetry.AltitudeAgl;
                });
                s.At(52, "battery-low", h => h.World.ForceBatteryRemaining(0.24));
                s.When("fs-abort", h => h.Time > 52 && h.Fbw.Mode == FlightMode.Land && h.World.Truth.AltitudeAgl < 8,
                    h => h.Laptop.SendCommand(CommandType.AbortLanding));
                s.When("fs-hold", h => h.Time > 52 && h.Fbw.Mode == FlightMode.Land && h.World.Truth.AltitudeAgl < 8,
                    h => h.Laptop.SendCommand(CommandType.Hold), 0.3);
                s.When("ai-abort", h => h.Time > 52 && h.Fbw.Mode == FlightMode.Land && h.World.Truth.AltitudeAgl < 8,
                    h => h.Laptop.SendCommand(CommandType.AbortLanding, 0, MessageSource.Ai), 0.6);
                s.Every(0.1, 52, 140, "fs-landing", h =>
                {
                    if (h.Fbw.Mode == FlightMode.Land && !s.Metrics.ContainsKey("failsafe landing at s")) s.Metrics["failsafe landing at s"] = h.Time;
                    if (s.Metrics.ContainsKey("failsafe landing at s") && h.Fbw.Mode is not (FlightMode.Land or FlightMode.Idle))
                        s.Metrics["failsafe landing interrupted"] = 1;
                });
            },
            Checks =
            [
                ModeWithin("first abort: holding", "abort-1", 0.5, FlightMode.Hold),
                new("first abort stops the descent", r =>
                {
                    double lost = r.Metrics.GetValueOrDefault("altitude at the first abort m") - r.Metrics.GetValueOrDefault("min altitude after the first abort m", double.NaN);
                    return CheckResult.Of("altitude lost after the abort < 2 m", lost < 2, $"{lost:F2} m", "< 2 m");
                }),
                ModeWithin("low abort: holding", "abort-2", 0.5, FlightMode.Hold),
                MetricAbove("min altitude while the low abort is handled m", 0.5, "m"),
                // the drone holds 3 m by its own estimate; the true height also carries the barometer's drift
                MetricAbove("estimated altitude after the low abort m", 2.9, "m"),
                MetricAbove("altitude after the low abort m", 2.0, "m"),
                MetricAbove("armed after the low abort", 0.5, ""),
                new("operator abort refused during the failsafe landing", r => AbortRefused(r, "fs-abort", MessageSource.Operator)),
                new("operator hold refused during the failsafe landing", r => AbortRefused(r, "fs-hold", MessageSource.Operator)),
                new("AI abort refused", r => AbortRefused(r, "ai-abort", MessageSource.Ai)),
                new("failsafe landing not interrupted", r => CheckResult.Of("stays in Land until touchdown", !r.Metrics.ContainsKey("failsafe landing interrupted"),
                    r.Metrics.ContainsKey("failsafe landing interrupted") ? "interrupted" : "not interrupted", "not interrupted")),
                LandedAndDisarmed(), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 60 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S55", Title = "Return home climbs only as much as the distance requires", Category = "Failsafe", Requirements = ["FS-09"], DurationS = 170,
            Description = "Hovering at 8 m, 5 m from the pad, the operator asks for a return: the drone comes straight back at 8 m without " +
                          "climbing, and the operator aborts the landing. Then from 150 m away at 10 m a second return climbs to 30 m " +
                          "(the cone above home) before flying back, and lands.",
            Configure = c => c with { Uplink = new LinkSpec { LossProbability = 0 }, Downlink = new LinkSpec { LossProbability = 0 } },
            Script = s =>
            {
                s.Preflight(8).AiShotMode(12);
                Stream(s, 14, 28, h => HoldAt(new Vec3(4, 3, -8)));
                s.At(28, "rth-near", h => h.Laptop.SendCommand(CommandType.ReturnHome));
                MaxProbe(s, "max altitude on the near return m", 28.5, 45, h => h.Fbw.Mode is FlightMode.ReturnHome or FlightMode.Land ? h.World.Truth.AltitudeAgl : 0);
                s.When("abort", h => h.Time > 28 && h.Fbw.Mode == FlightMode.Land && h.World.Truth.AltitudeAgl < 5,
                    h => h.Laptop.SendCommand(CommandType.AbortLanding));
                s.At(50, "shot-again", h => h.Laptop.SendCommand(CommandType.StartShot));
                Stream(s, 50.5, 85, h => HoldAt(new Vec3(150, 0, -10), 8));
                s.At(85, "rth-far", h =>
                {
                    s.Metrics["distance from home at the far return m"] = h.World.Truth.Position.HorizontalLength;
                    h.Laptop.SendCommand(CommandType.ReturnHome);
                });
                MaxProbe(s, "max altitude on the far return m", 85, 170, h => h.World.Truth.AltitudeAgl);
            },
            Checks =
            [
                MetricBelow("max altitude on the near return m", 8.6, "m"),
                ModeWithin("operator return landing can be aborted", "abort", 0.5, FlightMode.Hold),
                MetricAbove("distance from home at the far return m", 140, "m"),
                MetricAbove("max altitude on the far return m", 28.5, "m"),
                MetricBelow("max altitude on the far return m", 31.5, "m"),
                LandedNearHome(3), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 90 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S56", Title = "Critical battery: advance warning, countdown, then a landing in place", Category = "Failsafe", Requirements = ["FS-10"], DurationS = 150,
            Description = "The battery drains towards critical on the way home. The drone announces the forced landing in advance " +
                          "from the drain rate; at critical it stops and counts down 10 s, the operator's return home is refused, " +
                          "nobody takes over and it lands where it stopped.",
            Configure = c => c with { Uplink = new LinkSpec { LossProbability = 0 }, Downlink = new LinkSpec { LossProbability = 0 } },
            Script = s =>
            {
                s.Preflight(20).AiShotMode(12);
                Stream(s, 14, 30, h => HoldAt(new Vec3(120, 60, -20), 8));
                s.At(30, "battery-low", h => h.World.ForceBatteryRemaining(0.135));
                s.Every(0.1, 30, 150, "countdown", h =>
                {
                    var tel = h.Fbw.Telemetry;
                    if (tel.ForcedLandingInS is double eta && (tel.Failsafes & FailsafeFlags.BatteryCritical) == 0 && !s.Metrics.ContainsKey("predicted at s"))
                    { s.Metrics["predicted at s"] = h.Time; s.Metrics["predicted landing at s"] = h.Time + eta; }
                    if (h.Fbw.Mode == FlightMode.Hold && (tel.Failsafes & FailsafeFlags.BatteryCritical) != 0 && !s.Metrics.ContainsKey("countdown at s"))
                    {
                        s.Metrics["countdown at s"] = h.Time;
                    }
                    if (h.Fbw.Mode == FlightMode.EmergencyLand && !s.Metrics.ContainsKey("forced landing at s"))
                    {
                        // where it stopped during the countdown (it was flying home at 6 m/s when it began)
                        s.Metrics["forced landing at s"] = h.Time;
                        s.Metrics["stop north"] = h.World.Truth.Position.X; s.Metrics["stop east"] = h.World.Truth.Position.Y;
                    }
                });
                s.When("op-rth", h => s.Metrics.TryGetValue("countdown at s", out var t0) && h.Time > t0 + 3, h => h.Laptop.SendCommand(CommandType.ReturnHome));
            },
            Checks =
            [
                new("countdown lasts 10 s", r =>
                {
                    double d = r.Metrics.GetValueOrDefault("forced landing at s", double.NaN) - r.Metrics.GetValueOrDefault("countdown at s", double.NaN);
                    return CheckResult.Of("hold then forced landing after 9.5-11 s", d is >= 9.5 and <= 11, $"{d:F1} s", "9.5-11 s");
                }),
                new("advance warning", r =>
                {
                    double lead = r.Metrics.GetValueOrDefault("forced landing at s", double.NaN) - r.Metrics.GetValueOrDefault("predicted at s", double.NaN);
                    return CheckResult.Of("forced landing announced >= 20 s ahead", lead >= 20, $"{lead:F0} s ahead", ">= 20 s");
                }),
                new("advance estimate", r =>
                {
                    double err = r.Metrics.GetValueOrDefault("predicted landing at s", double.NaN) - r.Metrics.GetValueOrDefault("forced landing at s", double.NaN);
                    double lead = r.Metrics.GetValueOrDefault("forced landing at s", double.NaN) - r.Metrics.GetValueOrDefault("predicted at s", double.NaN);
                    return CheckResult.Of("first estimate within 35 % of the actual time", System.Math.Abs(err) <= 0.35 * lead, $"off by {err:F0} s of {lead:F0} s", "<= 35 %");
                }),
                new("operator return refused during the countdown", r => AbortRefused(r, "op-rth", MessageSource.Operator)),
                new("lands where it stopped", r =>
                {
                    var p = r.Host.World.Truth.Position.Horizontal;
                    double d = (p - new Vec2(r.Metrics.GetValueOrDefault("stop north"), r.Metrics.GetValueOrDefault("stop east"))).Length;
                    return CheckResult.Of("within 3 m of where it stopped", d <= 3, $"{d:F1} m", "<= 3 m");
                }),
                LandedAndDisarmed(), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 60 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S57", Title = "Critical battery: the pilot takes over the countdown and lands elsewhere; the last reserve still lands", Category = "Failsafe", Requirements = ["FS-10", "AUT-01"], DurationS = 120,
            Description = "At critical battery the drone counts down. The pilot pushes the stick and flies about 30 m to a better spot: " +
                          "the countdown ends, the pilot has control. The pilot then lets go and the drone hovers in MANUAL until the " +
                          "battery reaches the 5 % reserve, where it lands in place by itself.",
            Configure = c => c with { Uplink = new LinkSpec { LossProbability = 0 }, Downlink = new LinkSpec { LossProbability = 0 } },
            Script = s =>
            {
                s.Preflight(20);
                s.At(20, "battery-critical", h => h.World.ForceBatteryRemaining(0.11));
                s.When("countdown", h => h.Fbw.Mode == FlightMode.Hold && (h.Fbw.Telemetry.Failsafes & FailsafeFlags.BatteryCritical) != 0, h =>
                {
                    s.Metrics["countdown at s"] = h.Time;
                    s.Metrics["countdown north"] = h.World.Truth.Position.X; s.Metrics["countdown east"] = h.World.Truth.Position.Y;
                });
                s.When("sticks", h => s.Metrics.TryGetValue("countdown at s", out var t0) && h.Time > t0 + 4, h => { s.Metrics["sticks at s"] = h.Time; h.Pilot.Pitch = 0.6; });
                s.When("release", h => s.Metrics.TryGetValue("sticks at s", out var t1) && h.Time > t1 + 6, h => h.Pilot.Pitch = 0);
                s.At(50, "reserve", h => h.World.ForceBatteryRemaining(0.045));
                s.Every(0.1, 20, 120, "modes", h =>
                {
                    if (h.Fbw.Mode == FlightMode.EmergencyLand && !s.Metrics.ContainsKey("forced landing at s")) s.Metrics["forced landing at s"] = h.Time;
                });
            },
            Checks =
            [
                ModeWithin("countdown starts", "battery-critical", 3, FlightMode.Hold),
                ModeWithin("pilot sticks take over", "sticks", 0.5, FlightMode.Manual),
                new("no forced landing while the pilot flies", r =>
                {
                    double t = r.Metrics.GetValueOrDefault("forced landing at s", double.NaN);
                    return CheckResult.Of("forced landing only after the reserve", t >= r.Mark("reserve"), $"{t:F1} s", $">= {r.Mark("reserve"):F1} s");
                }),
                ModeWithin("lands at the reserve", "reserve", 3, FlightMode.EmergencyLand),
                new("landed away from the countdown spot", r =>
                {
                    var p = r.Host.World.Truth.Position.Horizontal;
                    double d = (p - new Vec2(r.Metrics.GetValueOrDefault("countdown north"), r.Metrics.GetValueOrDefault("countdown east"))).Length;
                    return CheckResult.Of("pilot moved the landing spot >= 15 m", d >= 15, $"{d:F1} m", ">= 15 m");
                }),
                LandedAndDisarmed(), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 55 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S58", Title = "Director's look: framing, zoom, focus and exposure held on a moving car", Category = "Nominal", Requirements = ["CAM-02"], DurationS = 100,
            Description = "The plan asks for 4K 50p log, a 180-degree shutter, ND16 (fitted before take-off), focus on the car, and the car " +
                          "on the right third filling 30 % of the frame from 30 m back. The camera operator (vision model) keeps the framing " +
                          "with the gimbal, the size with the zoom and the focus on the car's distance while the drone follows it round the loop.",
            Script = s =>
            {
                // the crew fits the ND filter the pre-flight check asked for
                s.At(1, "fit-nd", h => h.Laptop.SendCamera(new Kite.Core.Camera.CameraSettings { Nd = 16 }, MessageSource.Operator));
                s.Preflight(12).Shot(12, ShotLibrary.DirectorsLook());
                // measure once the zoom has settled
                s.At(35, "measure", h => h.Compliance.Reset());
                s.Every(0.5, 35.5, 100, "look", h =>
                {
                    var c = h.Compliance;
                    var cam = h.World.Camera.Status;
                    s.Metrics["framing error RMS"] = c.FramingRms;
                    s.Metrics["framing bias x"] = c.FramingBiasX;
                    s.Metrics["framing bias y"] = c.FramingBiasY;
                    s.Metrics["subject size within 25 % %"] = 100 * c.SizeOkFraction;
                    s.Metrics["subject sharp %"] = 100 * c.SharpFraction;
                    s.Metrics["exposure within 0.7 EV %"] = 100 * c.ExposureOkFraction;
                    s.Metrics["motion blur p95 px"] = c.MotionBlurP95;
                    s.Metrics["motion blur median px"] = c.MotionBlurMedian;
                    s.Metrics["shutter 1/x"] = 1 / cam.ShutterS;
                    s.Metrics["zoom x"] = cam.ZoomRatio;
                    s.Metrics["recording 4K50 log"] = cam.Recording && cam.Resolution == "3840x2160" && cam.FrameRate == 50 && cam.Profile == Kite.Core.Camera.PictureProfile.Log ? 1 : 0;
                });
            },
            Checks =
            [
                // the car held on the right third at about 50 mm-equivalent round the loop: within 4 % of the frame (RMS)
                MetricBelow("framing error RMS", 0.08, ""),
                MetricAbove("subject size within 25 % %", 80, "%"),
                MetricAbove("subject sharp %", 95, "%"),
                MetricAbove("exposure within 0.7 EV %", 95, "%"),
                // smear of the subject during the 1/100 s exposure at 4K (gimbal vibration and tracking): about 0.2 % of the width
                MetricBelow("motion blur median px", 10, "px"),
                MetricBelow("motion blur p95 px", 25, "px"),
                MetricAbove("shutter 1/x", 95, ""), MetricBelow("shutter 1/x", 105, ""),
                MetricAbove("zoom x", 1.5, "x"),
                MetricAbove("recording 4K50 log", 0.5, ""),
                NoCrash(),
            ],
        });

        list.Add(new Scenario
        {
            Id = "S59", Title = "Zoom moves: a dolly zoom, a timed push-in, and the operator taking the zoom", Category = "Nominal", Requirements = ["CAM-03", "AUT-05"], DurationS = 150,
            Description = "On the hiker: a dolly from 40 m to 12 m that keeps the hiker the size it has when the move starts (the zoom " +
                          "opens as the drone closes in: the 'vertigo' shot); a hover with a smooth 12-second push-in to 100 mm; then a " +
                          "follow framed at 25 % of the frame height during which the operator zooms in by hand, the AI's zoom stays " +
                          "out of it, and the operator hands the zoom back.",
            Script = s =>
            {
                s.Preflight(10).Shot(12, ZoomMovesPlan());
                // ---- the dolly zoom: the hiker's size in the frame (simulator truth) against its size when the move began
                double size0 = double.NaN, zoomStart = double.NaN, zoomEnd = double.NaN;
                int inBand = 0, all = 0;
                s.Every(0.1, 12, 150, "dolly zoom", h =>
                {
                    if (h.Laptop.Shot is not { SegmentIndex: 0 } sh || double.IsNaN(sh.CameraClockStart) || double.IsNaN(h.Compliance.SubjectHeight)) return;
                    double hs = h.Compliance.SubjectHeight, t = h.Time - sh.CameraClockStart;
                    if (t < 1.0) return;                         // the size is captured at the start of the move
                    if (double.IsNaN(size0)) { size0 = hs; zoomStart = h.World.Camera.ZoomRatio; }
                    zoomEnd = h.World.Camera.ZoomRatio;
                    all++;
                    if (System.Math.Abs(hs / size0 - 1) <= 0.2) inBand++;
                    s.Metrics["dolly zoom: size within 20 % %"] = 100.0 * inBand / all;
                    s.Metrics["dolly zoom: zoom opened x"] = zoomStart / zoomEnd;
                });
                // ---- the push-in: the camera's zoom against the move's curve
                double z0 = double.NaN, sumE2 = 0;
                int n = 0;
                s.Every(0.1, 12, 150, "push-in", h =>
                {
                    if (h.Laptop.Shot is not { SegmentIndex: 1 } sh || sh.CurrentCameraSetup?.Zoom is not { } move) return;
                    double u = CameraOperator.MoveFraction(move, CameraClock.Of(sh), h.Time);
                    if (double.IsNaN(u)) return;
                    double z = h.World.Camera.ZoomRatio;
                    if (double.IsNaN(z0)) z0 = z;
                    double z1 = move.ToMm!.Value / h.World.Config.Camera.WideFocal35Mm;
                    double want = System.Math.Exp(System.Math.Log(z0) + move.Shape(u) * (System.Math.Log(z1) - System.Math.Log(z0)));
                    double e = System.Math.Log(z / want);
                    sumE2 += e * e; n++;
                    s.Metrics["push-in: zoom error RMS %"] = 100 * System.Math.Sqrt(sumE2 / n);
                    s.Metrics["push-in: final focal mm"] = z * h.World.Config.Camera.WideFocal35Mm;
                });
                // ---- the operator's zoom during the follow
                double followAt = double.NaN, zHeld = double.NaN, zBefore = double.NaN;
                s.When("follow", h => h.Laptop.Shot is { SegmentIndex: 2 }, h => followAt = h.Time);
                s.When("operator zooms in", h => h.Time > followAt + 12, h => { zBefore = h.World.Camera.ZoomRatio; h.Laptop.OperatorZoom(+1); });
                s.When("operator stops", h => h.Time > followAt + 12.8, h => h.Laptop.OperatorZoom(0));
                s.When("held 1", h => h.Time > followAt + 15, h =>
                {
                    zHeld = h.World.Camera.ZoomRatio;
                    s.Metrics["operator zoomed in x"] = zHeld / zBefore;
                    s.Metrics["drone reports the operator holds the zoom"] = h.Laptop.OperatorHoldsZoom ? 1 : 0;
                });
                s.When("held 2", h => h.Time > followAt + 21, h =>
                {
                    s.Metrics["operator zoom kept %"] = 100 * System.Math.Abs(h.World.Camera.ZoomRatio / zHeld - 1);
                    s.Metrics["AI zoom requests refused"] = h.Laptop.Verdicts.Count(v => v.Detail?.Contains("zoom held by the operator") == true);
                    h.Laptop.ReleaseZoom();
                });
                int back = 0, backAll = 0;
                s.Every(0.1, 12, 150, "size after release", h =>
                {
                    if (double.IsNaN(followAt) || h.Time < followAt + 25 || h.Time > followAt + 32 || double.IsNaN(h.Compliance.SubjectHeight)) return;
                    double hs = h.Compliance.SubjectHeight;
                    backAll++;
                    if (System.Math.Abs(hs / 0.25 - 1) <= ShotCompliance.SizeTolerance) back++;
                    s.Metrics["size back to 25 % after release %"] = 100.0 * back / backAll;
                });
            },
            Checks =
            [
                // the vertigo shot: the hiker stays the same size while the zoom opens by about 3x (40 m to 12 m)
                MetricAbove("dolly zoom: size within 20 % %", 85, "%"),
                MetricAbove("dolly zoom: zoom opened x", 2.5, "x"),
                // the push-in follows its smooth curve (no stop-and-go) and ends at 100 mm
                MetricBelow("push-in: zoom error RMS %", 6, "%"),
                MetricAbove("push-in: final focal mm", 95, "mm"), MetricBelow("push-in: final focal mm", 105, "mm"),
                // the operator's 0.8 s of zoom-in (about 1.7x) is kept: the AI does not take the zoom back
                MetricAbove("operator zoomed in x", 1.4, "x"),
                MetricAbove("drone reports the operator holds the zoom", 0.5, ""),
                MetricBelow("operator zoom kept %", 3, "%"),
                MetricAbove("size back to 25 % after release %", 80, "%"),
                NoCrash(),
            ],
        });

        // ===== environments ==========================================================================================
        list.Add(new Scenario
        {
            Id = "S50", Title = "CityLife: waypoint tour filming the jogger and Torre Generali", Category = "Nominal", Requirements = ["MIS-01", "ENV-03"], DurationS = 260,
            Description = "Milan CityLife scene. The operator flies a five-waypoint route planned on the map: two legs keep the jogger in " +
                          "frame, two keep the top of Torre Generali in frame, then the drone returns home. The route stays clear of the " +
                          "towers, the residences and the height-limited zones in the drone's memory.",
            Configure = c => c with { Scene = CityLifeScene.Create() },
            Script = s =>
            {
                s.Preflight(30);
                s.Shot(12, CityLifeTour());
                var seen = new Dictionary<string, (int In, int All)>();
                s.Every(0.1, 12, 260, "framing", h =>
                {
                    if (h.Laptop.Shot is not { } sh || sh.ActiveTarget is not { } t || h.Fbw.Mode != FlightMode.Shot) return;
                    // count once the drone has had a few seconds to turn towards the new target
                    if ((h.World.Truth.Velocity.HorizontalLength < 0.5 && sh.Status.StartsWith("to WP")) ) return;
                    var point = t.SubjectId is string id ? h.World.Subjects.First(x => x.Id == id).Centre : new Vec3(t.North, t.East, -t.HeightM);
                    bool inFrame = Frames.ProjectToImage(point, h.World.CameraPosition, h.World.CameraAttitude, h.World.Config.Camera, out double x, out double y)
                                   && System.Math.Abs(x) <= 1 && System.Math.Abs(y) <= 1;
                    var (i, a) = seen.GetValueOrDefault(t.Id);
                    seen[t.Id] = (i + (inFrame ? 1 : 0), a + 1);
                    s.Metrics[$"{t.Id} in frame %"] = 100.0 * seen[t.Id].In / seen[t.Id].All;
                });
                s.Every(0.5, 12, 260, "done", h => { if (h.Fbw.Mode == FlightMode.ReturnHome && !s.Metrics.ContainsKey("route done at s")) s.Metrics["route done at s"] = h.Time; });
            },
            Checks =
            [
                MetricAbove("route done at s", 20, "s"),
                MetricAbove("jogger in frame %", 85, "%"),
                MetricAbove("generali in frame %", 85, "%"),
                new("no-fly margin", r => CheckResult.Of("min no-fly margin >= 2 m", r.Safety.Stats.MinNoFlyMargin >= 2, $"{r.Safety.Stats.MinNoFlyMargin:F1} m", ">= 2 m")),
                LandedNearHome(3), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 60 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S51", Title = "Independent camera: nose follows the route, gimbal holds a direction and pans 360 deg", Category = "Nominal", Requirements = ["MIS-02"], DurationS = 130,
            Description = "Route with independentCamera on. Leg 1 flies north with the camera held at 60 deg (east-north-east): the nose " +
                          "must follow the route and the gimbal must hold the bearing. At waypoint 2 the drone hovers 24 s while the camera " +
                          "pans a full turn: the drone turns only as much as the +/-90 deg gimbal needs.",
            Script = s =>
            {
                s.Preflight(25);
                s.Shot(12, IndependentCameraDemo());
                double maxNose = 0, maxCam = 0, swept = 0, errSq = 0, prevYaw = double.NaN; int n = 0;
                s.Every(0.05, 12, 130, "camera-probe", h =>
                {
                    if (h.Laptop.Shot is not { } sh || h.Fbw.Mode != FlightMode.Shot || sh.CameraBearingDeg is not double want) return;
                    var f = h.World.CameraAttitude.Rotate(Vec3.UnitX);
                    double camYaw = System.Math.Atan2(f.Y, f.X);
                    double err = System.Math.Abs(MathUtil.WrapPi(camYaw - want * MathUtil.Deg2Rad)) * MathUtil.Rad2Deg;
                    var t = h.World.Truth;
                    if (sh.WaypointIndex == 0 && !sh.HoldingAtWaypoint && t.Position.X > 30 && t.Position.X < 100)
                    {
                        maxNose = System.Math.Max(maxNose, System.Math.Abs(MathUtil.WrapPi(t.Yaw)) * MathUtil.Rad2Deg);
                        maxCam = System.Math.Max(maxCam, err);
                        s.Metrics["leg: nose off the route max deg"] = maxNose;
                        s.Metrics["leg: camera off 60 deg max deg"] = maxCam;
                    }
                    if (sh.WaypointIndex == 1 && sh.HoldingAtWaypoint)
                    {
                        if (!double.IsNaN(prevYaw)) swept += MathUtil.WrapPi(camYaw - prevYaw);
                        prevYaw = camYaw;
                        errSq += err * err; n++;
                        s.Metrics["pan: camera turned deg"] = swept * MathUtil.Rad2Deg;
                        s.Metrics["pan: tracking error RMS deg"] = System.Math.Sqrt(errSq / n);
                    }
                });
            },
            Checks =
            [
                MetricBelow("leg: nose off the route max deg", 12, "deg"),
                MetricBelow("leg: camera off 60 deg max deg", 10, "deg"),
                MetricAbove("pan: camera turned deg", 320, "deg"),
                MetricBelow("pan: tracking error RMS deg", 12, "deg"),
                LandedAndDisarmed(), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 40 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S60", Title = "CityLife: a lap of Torre Generali, then the jogger found again (designation, radar sweep)", Category = "Nominal", Requirements = ["MIS-04"], DurationS = JoggerAfterTowerStartS + 330,
            Description = "The tester's plan from the written brief: a lap of Torre Generali, then a zigzag over the park filming the " +
                          "jogger, who is also the plan's subject (designated at the start, long out of date when the route turns to " +
                          "him). The plan starts when the jogger is beyond the tracker's 250 m at the turn: the operator designates him " +
                          "again and the camera looks where he should be until he comes within range. Later trees hide him for 12 s while " +
                          "he follows the curve of his path: the camera sweeps round like a radar until the tracker finds him again.",
            Configure = c => c with { Scene = CityLifeScene.Create() },
            Script = s =>
            {
                s.Preflight(40);
                s.Shot(JoggerAfterTowerStartS, TowerThenJoggerPlan());
                int all = 0, inFrame = 0;
                double outSince = double.NaN, worst = 0, switchAt = double.NaN, foundAt = double.NaN, refoundAt = double.NaN;
                const double hideFrom = 25, hideFor = 12;
                s.Every(0.1, JoggerAfterTowerStartS, JoggerAfterTowerStartS + 240, "jogger", h =>
                {
                    if (h.Laptop.Shot is not { } sh || sh.ActiveSubjectId != "hiker" || h.Fbw.Mode != FlightMode.Shot) return;
                    var jog = h.World.Subjects.First(x => x.Id == "hiker");
                    if (double.IsNaN(switchAt))
                    {
                        switchAt = h.Time;
                        s.Metrics["jogger distance at the turn m"] = (jog.Centre - h.World.CameraPosition).Length;
                    }
                    double since = h.Time - switchAt;
                    h.World.Faults.TrackerOcclusion = since >= hideFrom && since < hideFrom + hideFor;   // trees
                    if (sh.RadarSearch) s.Metrics["radar sweep used"] = 1;
                    if (double.IsNaN(foundAt) && h.Laptop.Tracker.Detecting) { foundAt = h.Time; s.Metrics["jogger found after s"] = foundAt - switchAt; }
                    if (since >= hideFrom + hideFor && double.IsNaN(refoundAt) && h.Laptop.Tracker.Detecting)
                    {
                        refoundAt = h.Time;
                        s.Metrics["found again after the trees s"] = since - hideFrom - hideFor;
                    }
                    bool f = Frames.ProjectToImage(jog.Centre, h.World.CameraPosition, h.World.CameraAttitude, h.World.Camera.Current, out double x, out double y)
                             && System.Math.Abs(x) <= 1 && System.Math.Abs(y) <= 1;
                    all++;
                    if (f) { inFrame++; outSince = double.NaN; }
                    else { if (double.IsNaN(outSince)) outSince = h.Time; worst = System.Math.Max(worst, h.Time - outSince); }
                    s.Metrics["jogger in frame %"] = 100.0 * inFrame / all;
                    s.Metrics["jogger out of frame longest s"] = worst;
                });
            },
            Checks =
            [
                // the case this scenario is about: the jogger too far for the tracker when the route turns to him
                MetricAbove("jogger distance at the turn m", 250, "m"),
                MetricBelow("jogger found after s", 20, "s"),
                // hidden by trees: the radar sweep finds him within about a turn (360 deg at 25 deg/s = 14.4 s)
                MetricAbove("radar sweep used", 0.5, ""),
                MetricBelow("found again after the trees s", 16, "s"),
                MetricAbove("jogger in frame %", 75, "%"),
                LandedNearHome(3), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > JoggerAfterTowerStartS + 60 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S62", Title = "Follow the car until the next corner, then the copse from above (end condition, overhead)", Category = "Nominal", Requirements = ["MIS-05"], DurationS = 170,
            Description = "A tester's request: \"segui la macchina fino alla prima curva e poi inquadra il centro del boschetto dall'alto\". " +
                          "The follow has no duration: it ends when the laptop's tracker estimate of the car comes within 15 m of the " +
                          "first corner ahead of it (chosen in flight from the car's direction, not the nearest). The drone then " +
                          "climbs, flies right above the copse and films it with the camera straight down.",
            Script = s =>
            {
                s.Preflight(15);
                s.Shot(15, FollowToCornerThenOverhead());
                int ahead = -1;
                bool ended = false;
                int above = 0, aboveDown = 0;
                s.Every(0.1, 15, 170, "until", h =>
                {
                    if (h.Laptop.Shot is not { } sh || h.Fbw.Mode != FlightMode.Shot) return;
                    var car = h.World.Subjects.First(x => x.Id == "red-car");
                    // the corner ahead of the car (truth) once it is being followed
                    if (sh.SegmentIndex == 0 && ahead < 0 && h.Laptop.Tracker.Detecting && car.Velocity.HorizontalLength > 3)
                        ahead = ShotExecutor.NextPoint(LoopCorners, car.Position.Horizontal, car.Velocity.Horizontal);
                    if (sh.SegmentIndex == 1 && !ended)
                    {
                        ended = true;
                        s.Metrics["follow ended on the event"] = sh.LastUntilFired == true ? 1 : 0;
                        s.Metrics["follow ended at s"] = sh.LastUntilAt;
                        double toAhead = ahead < 0 ? double.PositiveInfinity : (car.Position.Horizontal - new Vec2(LoopCorners[ahead].North, LoopCorners[ahead].East)).Length;
                        s.Metrics["car from the corner ahead at the end m"] = toAhead;
                    }
                    if (sh.SegmentIndex == 1 && sh.HoldingAtWaypoint)
                    {
                        var d = h.World.Truth.Position.Horizontal - new Vec2(85, 82);
                        var f = h.World.CameraAttitude.Rotate(Vec3.UnitX);
                        double down = System.Math.Asin(MathUtil.Clamp(f.Z, -1, 1)) * MathUtil.Rad2Deg;
                        above++;
                        if (d.Length < 4 && down > 75) aboveDown++;
                        s.Metrics["above the copse, camera down %"] = 100.0 * aboveDown / above;
                    }
                });
            },
            Checks =
            [
                MetricAbove("follow ended on the event", 0.5, ""),
                MetricBelow("car from the corner ahead at the end m", 20, "m"),
                MetricAbove("above the copse, camera down %", 80, "%"),
                LandedNearHome(3), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 60 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S63", Title = "Wait for the car at a corner, then follow it for one lap (wait, laps)", Category = "Nominal", Requirements = ["MIS-06"], DurationS = 330,
            Description = "The drone waits above the copse with the camera on the car until it reaches the loop's north-west corner, " +
                          "then follows it until it has gone round once: its direction turned a full circle and it is back near " +
                          "where the lap started. Both steps end on the laptop's tracker estimate, each with a maximum time.",
            Script = s =>
            {
                s.Preflight(15);
                s.Shot(15, WaitThenFollowALap());
                bool waitEnded = false, lapEnded = false;
                Vec2 lapStart = default;
                double lapFrom = double.NaN;
                ShotExecutor? kept = null;                       // the laptop lets go of the plan when it ends
                s.Every(0.1, 15, 330, "wait-lap", h =>
                {
                    kept = h.Laptop.Shot ?? kept;
                    if (kept is not { } sh) return;
                    var car = h.World.Subjects.First(x => x.Id == "red-car");
                    if (!waitEnded && sh.SegmentIndex == 1)
                    {
                        waitEnded = true;
                        s.Metrics["wait ended on the event"] = sh.LastUntilFired == true ? 1 : 0;
                        s.Metrics["car from the north-west corner at the end of the wait m"] = (car.Position.Horizontal - new Vec2(192, 28)).Length;
                        lapStart = car.Position.Horizontal;
                        lapFrom = h.Time;
                    }
                    if (waitEnded && !lapEnded && (sh.SegmentIndex >= 2 || sh.IsFinished))
                    {
                        lapEnded = true;
                        s.Metrics["lap ended on the event"] = sh.LastUntilFired == true ? 1 : 0;
                        s.Metrics["lap took s"] = h.Time - lapFrom;
                        s.Metrics["car from the lap start at the end m"] = (car.Position.Horizontal - lapStart).Length;
                    }
                });
            },
            Checks =
            [
                MetricAbove("wait ended on the event", 0.5, ""),
                MetricBelow("car from the north-west corner at the end of the wait m", 20, "m"),
                MetricAbove("lap ended on the event", 0.5, ""),
                // one lap of the 588 m loop at 6.5-11 m/s: 55-90 s
                MetricAbove("lap took s", 50, "s"),
                MetricBelow("lap took s", 100, "s"),
                MetricBelow("car from the lap start at the end m", 30, "m"),
                LandedNearHome(3), NoCrash(),
            ],
            EndWhen = r => r.Host.Time > 60 && Settled(r),
        });

        list.Add(new Scenario
        {
            Id = "S64", Title = "Following the hiker past a passer-by: the tracker keeps the hiker, the drone keeps 30 m from the passer-by",
            Category = "Nominal", Requirements = ["VIS-01", "ENV-06"], DurationS = 110,
            Description = "The vision pipeline, no shortcuts: the detector reports every person as a box with no identity. At 25 s a " +
                          "passer-by stops 1.5 m from the footpath, 25 s ahead of the hiker. The tracker must stay on the hiker as " +
                          "they pass (by position and look), and report the passer-by as a bystander, so the drone keeps 30 m from " +
                          "them while it films the hiker. (With --oracle it fails: the old tracker never reported bystanders.)",
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Follow("hiker", 15, 12));
                s.At(25, "passer-by", h =>
                {
                    var hk = h.World.Subjects.First(x => x.Id == "hiker");
                    var w = h.World.Subjects.First(x => x.Id == "walker");
                    var side = new Vec3(-hk.Velocity.Y, hk.Velocity.X, 0).Normalized() * 1.5;
                    w.Paused = true;
                    w.Teleport(hk.Position + hk.Velocity * 25 + side, 0);
                });
                double run = 0, lastSample = double.NegativeInfinity;
                s.Metrics["time on the passer-by s"] = 0;
                s.Metrics["longest on the passer-by s"] = 0;
                s.Every(0.05, 26, 110, "identity", h =>
                {
                    // Evaluate the source detection, never infer an ID switch from a noisy ground position.
                    // Truth stays in the scorer. Neither tracker nor guidance consumes these labels.
                    if (h.Laptop.Tracker is not VisionTracker tracker ||
                        tracker.Perception.Subject is not { } track ||
                        tracker.Detector.LastDeliveredFrame is not { } frame ||
                        track.LastSeen != frame.Time || h.Time - frame.Time > tracker.Perception.FreshS)
                    {
                        run = 0;
                        return;
                    }
                    if (lastSample == frame.Time) return;
                    lastSample = frame.Time;
                    int index = frame.Detections.ToList().IndexOf(track.LastDetection);
                    if (index < 0) throw new InvalidOperationException("Tracked detection missing from scored frame.");
                    var id = tracker.Detector.LastTruth[index];
                    if (id == "hiker")
                    {
                        var hk = h.World.Subjects.First(x => x.Id == "hiker");
                        double error = (track.PositionAt(h.Time) - hk.Position).HorizontalLength;
                        const string key = "max hiker position error m";
                        s.Metrics[key] = System.Math.Max(s.Metrics.GetValueOrDefault(key), error);
                    }
                    if (id == "walker")
                    {
                        run += 0.05;
                        s.Metrics["time on the passer-by s"] += 0.05;
                        s.Metrics["longest on the passer-by s"] = System.Math.Max(s.Metrics["longest on the passer-by s"], run);
                    }
                    else run = 0;
                });
                MinProbe(s, "min distance to the passer-by m", 26, 110, h => (h.World.Truth.Position - h.World.Subjects.First(x => x.Id == "walker").Position).HorizontalLength);
                FramingProbe(s, "hiker", 70, 110);
            },
            Checks =
            [
                MetricBelow("longest on the passer-by s", 1.0, "s"),
                MetricBelow("max hiker position error m", 2.5, "m"),
                MetricAbove("min distance to the passer-by m", 30, "m"),
                VerdictSeen("objective flagged Bystander", v => (v.Constraints & ConstraintFlags.Bystander) != 0),
                MetricAbove("subject in frame %", 80, "%"),
                NoCrash(),
            ],
        });

        // ===== pre-flight ============================================================================================
        list.Add(new Scenario
        {
            Id = "S40", Title = "Arming refused with an invalid operator registration", Category = "Pre-flight", Requirements = ["PRE-01"], DurationS = 8,
            Configure = c => c with { FlightControl = SimulationHost.DefaultFlightControl(WorldScene.CreateDefault()) with { OperatorRegistration = "ITAkite0demo0019-abc" } },
            Script = s => s.At(ArmAt, "arm", h => h.Pilot.ArmSwitch = true),
            Checks = [new("not armed", r => CheckResult.Of("arming refused", !r.Host.Fbw.Armed, $"armed={r.Host.Fbw.Armed}", "false"))],
        });

        list.Add(new Scenario
        {
            Id = "S41", Title = "Model error: true mass +20 %", Category = "Nominal", Requirements = ["FBW-03"], DurationS = 70,
            Configure = c => c with { Simulation = new SimulationConfig { Airframe = Core.Vehicle.AirframeSpec.Default with { MassKg = 1.92 } } },
            Script = s =>
            {
                s.Preflight().Shot(15, ShotLibrary.Follow("red-car"));
                DistanceProbe(s, "red-car", 35, 70, 15, "distance error RMS m");
            },
            Checks = [MetricBelow("distance error RMS m", 7, "m"), NoCrash()],
        });

        return list;
    }

    /// <summary>Position at the start of the S14 robustness window (the hover point).</summary>
    private static Vec3 Rows0(this SimulationHost h)
    {
        var rows = h.Recorder.Rows;
        for (int i = rows.Count - 1; i >= 0; i--) if (rows[i].Time <= 19) return rows[i].Truth.Position;
        return h.World.Truth.Position;
    }
}
