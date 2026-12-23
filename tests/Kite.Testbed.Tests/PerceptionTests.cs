using Kite.Core;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.Core.Vision;
using Kite.Shots.Perception;
using Kite.Simulation;

namespace Kite.Testbed.Tests;

/// <summary>
/// The vision pipeline without the simulator's shortcuts: the emulated detector reports boxes only, and the laptop's
/// perception must place them, tell people apart, pick the designated one and find it again.
/// </summary>
public class PerceptionTests
{
    private static readonly CameraSpec Cam = new();

    private static PathFollowerSubject Person(string id, Vec2 at) =>
        new(id, SubjectKind.Person, new Vec3(0.5, 0.5, 1.8), [at, at + new Vec2(1, 0)], closed: false,
            cruiseSpeed: 0, cornerSpeed: 0, accel: 1, startDistance: 0, involved: false);

    /// <summary>A drone hovering at <paramref name="pos"/>, camera yawed and pitched as given.</summary>
    private static Telemetry Tel(double t, Vec3 pos, double yaw, double pitch) => new()
    {
        Time = t, Position = pos, Attitude = Quat.FromEuler(0, 0, yaw), Gimbal = new GimbalState(pitch, 0, 0),
    };

    [Fact]
    public void Geolocation_PlacesABoxBackOnTheGround()
    {
        var cam = new Vec3(0, 0, -50);
        double yaw = 0.6, pitch = -35 * MathUtil.Deg2Rad;
        var pose = new CameraPose(0, cam, yaw, pitch, 1);
        foreach (var at in new[] { new Vec2(60, 40), new Vec2(45, 20), new Vec2(80, 70) })
        {
            var p = Person("p", at);
            Assert.True(p.ImageBox(cam, pose.Attitude, Cam, out double x, out double y, out _, out _));
            Assert.True(Geolocator.Locate(x, y, ObjectClass.Person, pose, Cam, out var g, out double sigma));
            Assert.True((g.Horizontal - at).Length < 1.0, $"{at}: placed at {g.Horizontal}");
            Assert.InRange(sigma, 0.3, 3.0);
        }
    }

    [Fact]
    public void Geolocation_RefusesRaysAboveTheHorizon()
    {
        var pose = new CameraPose(0, new Vec3(0, 0, -50), 0, 5 * MathUtil.Deg2Rad, 1);
        Assert.False(Geolocator.Locate(0, 0, ObjectClass.Person, pose, Cam, out _, out _));
    }

    [Fact]
    public void Detector_LinesOfSight_BuildingsBlockTreesFilter()
    {
        var building = new Obstacle("b", ObstacleKind.Building, new Vec2(50, 0), new Vec2(10, 10), 0, 30);
        var tree = new Obstacle("t", ObstacleKind.Tree, new Vec2(50, 0), Vec2.Zero, 4, 12);
        var cam = new Vec3(0, 0, -20);
        var behind = new Vec3(100, 0, -1);
        Assert.Equal(SimulatedDetector.Block.Building, SimulatedDetector.Blocked(cam, behind, [building]));
        Assert.Equal(SimulatedDetector.Block.Tree, SimulatedDetector.Blocked(cam, behind, [tree]));
        Assert.Equal(SimulatedDetector.Block.None, SimulatedDetector.Blocked(cam, new Vec3(100, 30, -1), [building, tree]));
        // high enough to look over the building
        Assert.Equal(SimulatedDetector.Block.None, SimulatedDetector.Blocked(new Vec3(0, 0, -100), behind, [building]));
    }

    [Fact]
    public void Detector_MissesSubjectsTooSmallToSee()
    {
        var det = new SimulatedDetector(new DetectorSpec { LatencyS = 0, FalsePositivesPerFrame = 0 }, 1);
        var far = Person("far", new Vec2(900, 0));
        var near = Person("near", new Vec2(60, 3));
        var cam = new Vec3(0, 0, -30);
        var att = Frames.CameraAttitude(0, -20 * MathUtil.Deg2Rad, 0);
        int nearSeen = 0;
        for (int i = 0; i < 50; i++)
        {
            foreach (var f in det.Detect(i * 0.05, [far, near], [], cam, att, Cam)) nearSeen += f.Detections.Count;
            Assert.DoesNotContain("far", det.LastTruth);
        }
        Assert.True(nearSeen > 40, $"near person seen in {nearSeen}/50 frames");
    }

    /// <summary>Two people 25 m apart; the operator points near one of them, a few metres off.</summary>
    private sealed class Field
    {
        public readonly PathFollowerSubject A = Person("a", new Vec2(70, -12));
        public readonly PathFollowerSubject B = Person("b", new Vec2(70, 13));
        public readonly SimulatedDetector Detector = new(new DetectorSpec { FalsePositivesPerFrame = 0.05 }, 7);
        public readonly SubjectPerception Perception = new(Cam);
        public readonly Vec3 CamPos = new(0, 0, -40);
        public const double Yaw = 0, Pitch = -28 * MathUtil.Deg2Rad;
        public double T;

        public SubjectTrack? Step(double seconds)
        {
            SubjectTrack? last = null;
            for (double end = T + seconds; T < end - 1e-9; T += 0.05)
            {
                if ((int)System.Math.Round(T / 0.05) % 2 == 0) Perception.AddTelemetry(Tel(T, CamPos, Yaw, Pitch));
                foreach (var f in Detector.Detect(T, [A, B], [], CamPos, Frames.CameraAttitude(Yaw, Pitch, 0), Cam)) Perception.Update(f);
                last = Perception.Output(T) ?? last;
            }
            return last;
        }
    }

    [Fact]
    public void Perception_LocksOnTheDesignatedPerson_AndReportsTheOtherAsBystander()
    {
        var f = new Field();
        f.Step(0.5);
        f.Perception.Designate(new SubjectDesignation("a", ObjectClass.Person, new Vec3(73, -9, 0), Vec3.Zero, 8, f.T));
        var track = f.Step(2.0);
        Assert.NotNull(f.Perception.Subject);
        Assert.True(track is { Visible: true }, "subject visible");
        Assert.True((track!.Value.Position.Horizontal - f.A.Position.Horizontal).Length < 2.0, $"track at {track.Value.Position}, subject at {f.A.Position}");
        Assert.NotNull(track.Value.ImageHeight);
        var by = f.Perception.Bystanders(f.T);   // no drone given: the estimate itself
        Assert.NotNull(by);
        Assert.Single(by!);
        Assert.True((by![0].Horizontal - f.B.Position.Horizontal).Length < 2.5, $"bystander at {by[0]}");
    }

    [Fact]
    public void Perception_FindsTheSubjectAgainByItsLook_NotTheNearestPerson()
    {
        var f = new Field();
        f.Step(0.5);
        f.Perception.Designate(new SubjectDesignation("a", ObjectClass.Person, new Vec3(71, -11, 0), Vec3.Zero, 8, f.T));
        f.Step(3.0);
        int firstTrack = f.Perception.Subject!.Id;
        // the camera goes blind; meanwhile the two swap places (the subject is now where the other one was)
        f.Detector.Blind = true;
        f.Step(4.0);
        Assert.False(f.Perception.Detecting);
        f.A.Teleport(new Vec3(70, 13, 0), 0);
        f.B.Teleport(new Vec3(70, -12, 0), 0);
        f.Detector.Blind = false;
        var track = f.Step(3.0);
        Assert.NotNull(f.Perception.Subject);
        Assert.NotEqual(firstTrack, f.Perception.Subject!.Id);
        Assert.True((track!.Value.Position.Horizontal - f.A.Position.Horizontal).Length < 2.0,
            $"re-locked at {track.Value.Position}, subject at {f.A.Position} (other person at {f.B.Position})");
    }

    [Fact]
    public void Perception_WaitsWhenTheDesignationFitsTwoPeopleEqually()
    {
        var f = new Field();
        f.Step(0.5);
        // half way between them, with a large uncertainty: both fit
        f.Perception.Designate(new SubjectDesignation("a", ObjectClass.Person, new Vec3(70, 0.5, 0), Vec3.Zero, 15, f.T));
        f.Step(1.0);
        Assert.Null(f.Perception.Subject);
        Assert.Contains("candidates", f.Perception.Status);
        // after the wait it takes one rather than never filming
        f.Step(3.0);
        Assert.NotNull(f.Perception.Subject);
    }

    [Fact]
    public void Perception_FirstOutput_IsTheOperatorsPoint()
    {
        var p = new SubjectPerception(Cam);
        p.Designate(new SubjectDesignation("car", ObjectClass.Car, new Vec3(100, 50, 0), new Vec3(5, 0, 0), 8, 10));
        var first = p.Output(10.05);
        Assert.True(first is { Visible: true, Confidence: < 0.5 });
        Assert.Equal(new Vec3(100, 50, 0), first!.Value.Position);
        var next = p.Output(11.05);
        Assert.True(next is { Visible: false });
        Assert.True((next!.Value.Position - new Vec3(105.25, 50, 0)).Length < 0.01);
        Assert.Null(p.Output(13));
    }

    [Fact]
    public void SixPixelPersonIsBelowEightPixelDetectorThreshold()
    {
        var person = Person("small", new Vec2(320, 0));
        var pos = new Vec3(0, 0, -30);
        var attitude = Frames.CameraAttitude(0, -.09, 0);
        var spec = new DetectorSpec { LatencyS = 0, FalsePositivesPerFrame = 0 };
        var detector = new SimulatedDetector(spec, 1);
        Assert.True(person.ImageBox(pos, attitude, Cam, out _, out _, out double height));
        Assert.InRange(height * spec.InputHeightPx, 6, 7);
        for (int i = 0; i < 100; i++)
            Assert.Empty(Assert.Single(detector.Detect(i * .05, [person], [], pos, attitude, Cam)).Detections);
    }

    [Fact]
    public void SimilarAppearanceDoesNotHideASeparateBystander()
    {
        var p = new SubjectPerception(Cam);
        p.Designate(new("hiker", ObjectClass.Person, new Vec3(39.125, 0, 0), Vec3.Zero, 1, 0));
        var hiker = new Detection(ObjectClass.Person, 0, 0, .03, .08, .98, [1, 0]);
        var other = hiker with { X = .65, Appearance = [.85f, .527f] };
        for (int i = 0; i < 10; i++)
        {
            double t = i * .05;
            p.AddTelemetry(Tel(t, new Vec3(0, 0, -40), 0, -Math.PI / 4));
            p.Update(new DetectionFrame(t, [hiker, other]));
        }
        Assert.NotNull(p.Subject);
        Assert.True(Assert.Single(p.Bystanders(.5)!).Y > 30);
    }
}
