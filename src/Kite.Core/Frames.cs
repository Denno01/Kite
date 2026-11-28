using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Core;

/// <summary>
/// Frame conventions used everywhere in Kite. READ THIS before touching flight code.
///
/// WORLD frame: local NED (North, East, Down), metres, origin = home point on the ground (take-off pad).
///   Flat terrain at Down = 0 is assumed in the prototype, so altitude above ground (AGL) = -Down.
/// BODY frame: FRD (Forward, Right, Down) attached to the airframe, origin at the centre of mass.
/// ATTITUDE: unit quaternion rotating BODY -> WORLD (see <see cref="Quat"/>), Euler ZYX (roll, pitch, yaw).
/// ANGULAR RATE: body-frame (p, q, r) in rad/s; positive r = yawing clockwise seen from above.
/// ACCELEROMETER: measures SPECIFIC FORCE in body frame: f_body = R^T (a_world - g_world), so at rest
///   on level ground it reads (0, 0, -9.81).
/// CAMERA frame: FRD as well (X = optical axis). Camera attitude = Euler(0, gimbalPitch, vehicleYaw + gimbalYawRel).
///   Negative gimbal pitch looks down; -pi/2 looks straight down.
/// IMAGE coordinates (framing offsets): x in [-1, 1] left to right, y in [-1, 1] top to bottom, (0, 0) = centre.
/// </summary>
public static class Frames
{
    /// <summary>Standard gravity, m/s^2.</summary>
    public const double Gravity = 9.80665;

    /// <summary>Gravity vector in NED (points down, i.e. +Z).</summary>
    public static readonly Vec3 GravityNed = new(0, 0, Gravity);

    /// <summary>Altitude above ground for a NED position (flat terrain).</summary>
    public static double AltitudeAgl(Vec3 positionNed) => -positionNed.Z;

    /// <summary>NED position from horizontal (north, east) and altitude above ground.</summary>
    public static Vec3 FromAltitude(Vec2 northEast, double altitudeAgl) => new(northEast.X, northEast.Y, -altitudeAgl);

    /// <summary>Yaw angle (rad) that points the nose from <paramref name="from"/> towards <paramref name="to"/>.</summary>
    public static double BearingTo(Vec3 from, Vec3 to) => System.Math.Atan2(to.Y - from.Y, to.X - from.X);

    /// <summary>Unit horizontal vector for a yaw angle (0 = north).</summary>
    public static Vec3 HeadingVector(double yaw) => new(System.Math.Cos(yaw), System.Math.Sin(yaw), 0);

    /// <summary>Elevation angle (rad) of <paramref name="to"/> seen from <paramref name="from"/>; positive = above the horizon.</summary>
    public static double ElevationTo(Vec3 from, Vec3 to)
    {
        var d = to - from;
        return System.Math.Atan2(-d.Z, d.HorizontalLength);
    }

    /// <summary>Camera attitude (camera FRD to world NED) from vehicle yaw and stabilised gimbal angles.</summary>
    public static Quat CameraAttitude(double vehicleYaw, double gimbalPitch, double gimbalYawRel)
        => Quat.FromEuler(0, gimbalPitch, vehicleYaw + gimbalYawRel);

    /// <summary>
    /// Projects a world point into normalised image coordinates for a camera at <paramref name="cameraPosition"/>
    /// with attitude <paramref name="cameraAttitude"/>. Returns false if the point is behind the camera.
    /// x, y in [-1, 1] when inside the frame (x right, y down).
    /// </summary>
    public static bool ProjectToImage(Vec3 point, Vec3 cameraPosition, Quat cameraAttitude, CameraSpec camera, out double x, out double y)
    {
        var pc = cameraAttitude.InverseRotate(point - cameraPosition); // camera FRD
        x = y = 0;
        if (pc.X <= 1e-6) return false;
        double tanH = System.Math.Tan(0.5 * camera.HorizontalFovDeg * MathUtil.Deg2Rad);
        double tanV = tanH / camera.AspectRatio;
        x = (pc.Y / pc.X) / tanH;
        y = (pc.Z / pc.X) / tanV;
        return true;
    }
}
