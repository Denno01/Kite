using Kite.Core;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.Core.Vision;

namespace Kite.Shots.Perception;

/// <summary>Where the camera was and where it looked when a frame was taken, from the drone's telemetry.</summary>
public readonly record struct CameraPose(double Time, Vec3 Position, double Yaw, double Pitch, double Zoom)
{
    public Quat Attitude => Frames.CameraAttitude(Yaw, Pitch, 0);
}

/// <summary>
/// Recent camera poses from telemetry, so a detection can be placed with the pose of the moment its frame was taken
/// (it arrives a tenth of a second later, and the gimbal may be turning). Telemetry comes at 10 Hz: the pose between
/// two reports is interpolated; a little past the newest one it is extrapolated with the drone's velocity.
/// </summary>
public sealed class CameraPoseHistory
{
    private readonly List<(CameraPose Pose, Vec3 Velocity)> _poses = new();

    /// <summary>Position of the camera relative to the drone's centre, body axes (the gimbal mount).</summary>
    public Vec3 MountOffsetBody { get; init; }

    public void Add(Telemetry t)
    {
        if (_poses.Count > 0 && t.Time <= _poses[^1].Pose.Time) return;
        var pos = t.Position + t.Attitude.Rotate(MountOffsetBody);
        _poses.Add((new CameraPose(t.Time, pos, MathUtil.WrapPi(t.Attitude.Yaw + t.Gimbal.YawRelRad), t.Gimbal.PitchRad, t.Camera?.ZoomRatio ?? 1), t.Velocity));
        if (_poses.Count > 64) _poses.RemoveRange(0, 16);
    }

    public bool Empty => _poses.Count == 0;

    /// <summary>The camera pose at <paramref name="time"/>; false when there is no telemetry near that time.</summary>
    public bool TryAt(double time, out CameraPose pose)
    {
        pose = default;
        if (_poses.Count == 0) return false;
        var last = _poses[^1];
        if (time >= last.Pose.Time)
        {
            double ahead = time - last.Pose.Time;
            if (ahead > 0.5) return false;
            pose = last.Pose with { Time = time, Position = last.Pose.Position + last.Velocity * ahead };
            return true;
        }
        if (time <= _poses[0].Pose.Time)
        {
            if (_poses[0].Pose.Time - time > 0.5) return false;
            pose = _poses[0].Pose;
            return true;
        }
        int i = _poses.Count - 1;
        while (i > 0 && _poses[i - 1].Pose.Time > time) i--;
        var a = _poses[i - 1].Pose;
        var b = _poses[i].Pose;
        double u = (time - a.Time) / System.Math.Max(1e-9, b.Time - a.Time);
        pose = new CameraPose(time, Vec3.Lerp(a.Position, b.Position, u),
            MathUtil.WrapPi(a.Yaw + MathUtil.WrapPi(b.Yaw - a.Yaw) * u),
            a.Pitch + (b.Pitch - a.Pitch) * u,
            System.Math.Exp(System.Math.Log(System.Math.Max(1, a.Zoom)) * (1 - u) + System.Math.Log(System.Math.Max(1, b.Zoom)) * u));
        return true;
    }
}

/// <summary>
/// Places a detection on the ground: the ray through the box centre, from the camera pose of the frame, meets the
/// plane at half the object's typical height (flat terrain, as everywhere in the prototype). The error grows with the
/// range and as the camera looks closer to the horizon.
/// </summary>
public static class Geolocator
{
    /// <summary>Typical height (m) of an object of each class: where the box centre is above the ground.</summary>
    public static double TypicalHeightM(ObjectClass c) => c switch
    {
        ObjectClass.Person => 1.75,
        ObjectClass.Car => 1.5,
        ObjectClass.Bicycle => 1.6,
        _ => 1.0,
    };

    /// <summary>Lowest depression angle (deg) at which a ground position is still meaningful.</summary>
    public const double MinDepressionDeg = 2.0;

    /// <summary>
    /// The ground position (Down = 0) of the object seen at (x, y) in the image, and its standard error (m). False when
    /// the ray does not reach the ground in front of the camera.
    /// </summary>
    public static bool Locate(double x, double y, ObjectClass cls, CameraPose pose, CameraSpec camera, out Vec3 ground, out double sigmaM)
    {
        ground = default;
        sigmaM = double.NaN;
        var cam = camera.Zoomed(pose.Zoom);
        double tanH = System.Math.Tan(0.5 * cam.HorizontalFovDeg * MathUtil.Deg2Rad);
        double tanV = tanH / cam.AspectRatio;
        var dir = pose.Attitude.Rotate(new Vec3(1, x * tanH, y * tanV)).Normalized();
        if (dir.Z < System.Math.Sin(MinDepressionDeg * MathUtil.Deg2Rad)) return false;
        double planeZ = -0.5 * TypicalHeightM(cls);
        double t = (planeZ - pose.Position.Z) / dir.Z;
        if (t <= 0) return false;
        var p = pose.Position + dir * t;
        ground = new Vec3(p.X, p.Y, 0);
        // about a pixel of box error, a little attitude error, and the object's own height: all stretched along the
        // line of sight when it grazes the ground
        double angle = 0.004 / System.Math.Max(1, pose.Zoom) + 0.003;
        sigmaM = 0.3 + t * angle / System.Math.Max(0.08, dir.Z);
        return true;
    }
}
