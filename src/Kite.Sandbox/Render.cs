using System.Numerics;
using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Simulation;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>Conversion between the Kite NED world frame and Raylib's render frame (X east, Y up, Z south).</summary>
internal static class R
{
    /// <summary>NED (north, east, down) to render (x = east, y = up, z = -north).</summary>
    public static Vector3 V(Vec3 ned) => new((float)ned.Y, (float)-ned.Z, (float)-ned.X);
    public static Vector3 V(Vec2 ne, double altitude) => new((float)ne.Y, (float)altitude, (float)-ne.X);

    /// <summary>Applies the NED attitude q (body FRD to NED) to the current Rlgl matrix as an axis-angle rotation.</summary>
    public static void Rotate(Quat q)
    {
        var rv = q.ToRotationVector();
        double angle = rv.Length;
        if (angle < 1e-9) return;
        var axis = V(rv / angle);
        Rlgl.Rotatef((float)(angle * MathUtil.Rad2Deg), axis.X, axis.Y, axis.Z);
    }

    /// <summary>Body FRD vector expressed in the local render frame obtained after <see cref="Rotate"/>.</summary>
    public static Vector3 Body(Vec3 frd) => V(frd);

    public static Color A(Color c, float alpha) => new(c.R, c.G, c.B, (byte)System.Math.Clamp(alpha * 255, 0, 255));
}

/// <summary>Draws the static world and the moving objects.</summary>
internal static class WorldRenderer
{
    private static readonly Color Grass = new(96, 128, 72, 255);
    private static readonly Color Road = new(70, 70, 74, 255);
    private static readonly Color Path = new(150, 130, 95, 255);
    private static readonly Color Wall = new(205, 200, 190, 255);
    private static readonly Color Roof = new(150, 70, 55, 255);

    public static void Ground(WorldScene scene, Texture2D? aerial = null, bool overlays = true)
    {
        bool urban = scene.Style == SceneStyle.Urban;
        Raylib.DrawPlane(Vector3.Zero, new Vector2((float)scene.GroundSizeM, (float)scene.GroundSizeM), urban ? new Color(118, 118, 114, 255) : Grass);
        if (aerial is Texture2D tex && scene.Image is MapImage mi)
        {
            // aerial photo draped on the ground (north up); roads and areas are in the picture already
            var tl = mi.ToNe(0, 0); var br = mi.ToNe(mi.WidthPx, mi.HeightPx);
            Rlgl.DisableBackfaceCulling();
            Rlgl.SetTexture(tex.Id);
            Rlgl.Begin(DrawMode.Quads);
            Rlgl.Color4ub(255, 255, 255, 255);
            Rlgl.Normal3f(0, 1, 0);
            Rlgl.TexCoord2f(0, 0); Rlgl.Vertex3f((float)tl.Y, 0.03f, (float)-tl.X);
            Rlgl.TexCoord2f(0, 1); Rlgl.Vertex3f((float)tl.Y, 0.03f, (float)-br.X);
            Rlgl.TexCoord2f(1, 1); Rlgl.Vertex3f((float)br.Y, 0.03f, (float)-br.X);
            Rlgl.TexCoord2f(1, 0); Rlgl.Vertex3f((float)br.Y, 0.03f, (float)-tl.X);
            Rlgl.End();
            Rlgl.SetTexture(0);
            Rlgl.DrawRenderBatchActive();
            Rlgl.EnableBackfaceCulling();
            if (overlays) HomePad(scene);
            return;
        }
        if (!urban && overlays)
        {
            Rlgl.PushMatrix();
            Rlgl.Translatef(0, 0.02f, 0);
            Raylib.DrawGrid((int)(scene.GroundSizeM / 20), 20f);
            Rlgl.PopMatrix();
        }
        foreach (var a in scene.Areas)
        {
            var c = a.Kind switch
            {
                AreaKind.Park or AreaKind.Field => new Color(92, 130, 70, 255),
                AreaKind.Plaza => new Color(170, 166, 156, 255),
                AreaKind.Sand => new Color(176, 156, 118, 255),
                _ => new Color(70, 110, 160, 255),
            };
            Rlgl.DisableBackfaceCulling();
            for (int i = 1; i < a.Polygon.Length - 1; i++)
                Raylib.DrawTriangle3D(R.V(a.Polygon[0], 0.02), R.V(a.Polygon[i], 0.02), R.V(a.Polygon[i + 1], 0.02), c);
            Rlgl.DrawRenderBatchActive();
            Rlgl.EnableBackfaceCulling();
        }

        foreach (var road in scene.Roads)
        {
            var pts = road.Points;
            int n = road.Closed ? pts.Length : pts.Length - 1;
            for (int i = 0; i < n; i++)
            {
                var a = pts[i];
                var b = pts[(i + 1) % pts.Length];
                Segment(a, b, road.WidthM, road.WidthM < 3.5 ? Path : Road, 0.05f);
            }
        }

        if (overlays) HomePad(scene);
    }

    private static void HomePad(WorldScene scene)
    {
        // home pad
        Raylib.DrawCylinder(R.V(scene.HomePad, 0.03), 2.5f, 2.5f, 0.04f, 24, new Color(220, 220, 220, 255));
        Raylib.DrawCube(R.V(scene.HomePad, 0.08), 0.4f, 0.02f, 2.6f, new Color(40, 40, 40, 255));
        Raylib.DrawCube(R.V(scene.HomePad + new Vec2(0, -0.8), 0.08), 0.3f, 0.02f, 2.2f, new Color(40, 40, 40, 255));
        Raylib.DrawCube(R.V(scene.HomePad + new Vec2(0, 0.8), 0.08), 0.3f, 0.02f, 2.2f, new Color(40, 40, 40, 255));
        Raylib.DrawCube(R.V(scene.HomePad, 0.08), 1.6f, 0.02f, 0.3f, new Color(40, 40, 40, 255));
    }

    private static void Segment(Vec2 a, Vec2 b, double width, Color c, float y)
    {
        var mid = (a + b) / 2;
        var d = b - a;
        double len = d.Length;
        if (len < 1e-3) return;
        double yaw = System.Math.Atan2(d.Y, d.X);
        Rlgl.PushMatrix();
        Rlgl.Translatef((float)mid.Y, y, (float)-mid.X);
        Rlgl.Rotatef((float)(-yaw * MathUtil.Rad2Deg), 0, 1, 0);
        Raylib.DrawCube(Vector3.Zero, (float)width, 0.04f, (float)(len + width * 0.5), c);
        Rlgl.PopMatrix();
    }

    public static void Obstacles(WorldScene scene)
    {
        bool urban = scene.Style == SceneStyle.Urban;
        foreach (var o in scene.Obstacles)
        {
            if (o.Kind == ObstacleKind.Tree)
            {
                var basePos = R.V(o.CentreNE, 0);
                Raylib.DrawCylinder(basePos, 0.25f, 0.35f, (float)(o.Height * 0.35), 6, new Color(90, 60, 40, 255));
                Raylib.DrawCylinder(basePos + new Vector3(0, (float)(o.Height * 0.3), 0), 0, (float)o.Radius, (float)(o.Height * 0.7), 8, new Color(40, 95, 45, 255));
            }
            else
            {
                Rlgl.PushMatrix();
                var c = R.V(o.CentreNE, o.Height / 2);
                Rlgl.Translatef(c.X, c.Y, c.Z);
                Rlgl.Rotatef((float)(-o.YawRad * MathUtil.Rad2Deg), 0, 1, 0);
                var wall = !urban ? Wall : o.Height > 100 ? new Color(120, 150, 186, 255) : o.Label is not null ? new Color(196, 198, 204, 255) : new Color(186, 176, 160, 255);
                var roof = !urban ? Roof : o.Height > 100 ? new Color(90, 112, 140, 255) : new Color(128, 124, 120, 255);
                Raylib.DrawCube(Vector3.Zero, (float)o.Size.Y, (float)o.Height, (float)o.Size.X, wall);
                Raylib.DrawCubeWires(Vector3.Zero, (float)o.Size.Y, (float)o.Height, (float)o.Size.X, Ui.Mix(wall, Color.Black, 0.35f));
                Raylib.DrawCube(new Vector3(0, (float)o.Height / 2 + 0.3f, 0), (float)o.Size.Y + 0.6f, 0.6f, (float)o.Size.X + 0.6f, roof);
                Rlgl.PopMatrix();
            }
        }
    }

    public static void Subjects(IReadOnlyList<SimSubject> subjects, string? tracked, bool overlays = true)
    {
        foreach (var s in subjects)
        {
            var p = R.V(s.Position);
            if (s.Kind == SubjectKind.Car)
            {
                Rlgl.PushMatrix();
                Rlgl.Translatef(p.X, p.Y + (float)s.Size.Z / 2, p.Z);
                Rlgl.Rotatef((float)(-s.Heading * MathUtil.Rad2Deg), 0, 1, 0);
                Raylib.DrawCube(Vector3.Zero, (float)s.Size.Y, (float)s.Size.Z * 0.6f, (float)s.Size.X, new Color(200, 30, 30, 255));
                Raylib.DrawCube(new Vector3(0, (float)s.Size.Z * 0.45f, 0.3f), (float)s.Size.Y * 0.9f, (float)s.Size.Z * 0.4f, (float)s.Size.X * 0.5f, new Color(60, 70, 90, 255));
                Rlgl.PopMatrix();
            }
            else
            {
                var c = s.Involved ? new Color(40, 160, 240, 255) : new Color(250, 160, 30, 255);
                Raylib.DrawCylinder(p, 0.22f, 0.25f, (float)s.Size.Z * 0.75f, 8, c);
                Raylib.DrawSphere(p + new Vector3(0, (float)s.Size.Z * 0.88f, 0), 0.16f, new Color(230, 190, 160, 255));
                if (overlays && !s.Involved) Raylib.DrawCircle3D(p + new Vector3(0, 0.1f, 0), 30f, new Vector3(1, 0, 0), 90, R.A(Color.Orange, 0.6f));
            }
            if (s.Id == tracked)
                Raylib.DrawCircle3D(p + new Vector3(0, 0.15f, 0), (float)System.Math.Max(s.Size.X, 1.5), new Vector3(1, 0, 0), 90, Color.Yellow);
        }
    }

    /// <summary>Translucent operating volume: keep-in walls, no-fly zones, VLOS circle and ceiling outline.</summary>
    public static void Envelope(Kite.Core.Vehicle.SiteConfig site, double vlosRadius, double ceiling)
    {
        Rlgl.DisableDepthMask();
        if (site.Geofence.KeepIn is Polygon2 poly) Walls(poly.Vertices, 0, ceiling, R.A(new Color(80, 170, 255, 255), 0.08f), new Color(80, 170, 255, 255));
        foreach (var z in site.Geofence.NoFlyZones)
        {
            double top = double.IsFinite(z.CeilingAgl) ? z.CeilingAgl : ceiling + 5;
            var verts = z.Polygon?.Vertices ?? Polygon2.Circle(z.Centre, z.Radius, 40).Vertices;
            Walls(verts, z.FloorAgl, top, R.A(new Color(230, 40, 40, 255), 0.16f), new Color(230, 40, 40, 255));
        }
        Rlgl.EnableDepthMask();
        Raylib.DrawCircle3D(R.V(site.PilotPosition) + new Vector3(0, 0.2f, 0), (float)vlosRadius, new Vector3(1, 0, 0), 90, new Color(255, 255, 255, 160));
    }

    private static void Walls(Vec2[] v, double floor, double top, Color fill, Color line)
    {
        for (int i = 0; i < v.Length; i++)
        {
            var a = v[i];
            var b = v[(i + 1) % v.Length];
            var a0 = R.V(a, floor); var b0 = R.V(b, floor); var a1 = R.V(a, top); var b1 = R.V(b, top);
            Raylib.DrawTriangle3D(a0, b0, b1, fill);
            Raylib.DrawTriangle3D(a0, b1, a1, fill);
            Raylib.DrawTriangle3D(b0, a0, b1, fill);
            Raylib.DrawTriangle3D(b1, a0, a1, fill);
            Raylib.DrawLine3D(a1, b1, line);
            Raylib.DrawLine3D(a0, b0, line);
        }
    }

    /// <summary>Quadcopter drawn from its true pose. <paramref name="scale"/> enlarges it for visibility from far away.</summary>
    public static void Drone(SimWorld world, float scale, Color statusColor)
    {
        var t = world.Truth;
        var af = world.Config.Airframe;
        var p = R.V(t.Position);

        // shadow and altitude line
        Raylib.DrawCylinder(new Vector3(p.X, 0.06f, p.Z), 0.6f * scale, 0.6f * scale, 0.01f, 16, new Color(0, 0, 0, 90));
        Raylib.DrawLine3D(p, new Vector3(p.X, 0.06f, p.Z), new Color(255, 255, 255, 90));

        Rlgl.PushMatrix();
        Rlgl.Translatef(p.X, p.Y, p.Z);
        R.Rotate(t.Attitude);
        Rlgl.Scalef(scale, scale, scale);
        Raylib.DrawCube(Vector3.Zero, 0.16f, 0.08f, 0.26f, new Color(45, 45, 50, 255));
        Raylib.DrawCube(R.Body(new Vec3(0, 0, -0.05)), 0.12f, 0.03f, 0.18f, statusColor);
        Raylib.DrawSphere(R.Body(new Vec3(0.15, 0, 0)), 0.035f, Color.Red);
        double maxT = af.Motors.Max(m => m.MaxThrustN);
        for (int i = 0; i < af.Motors.Length; i++)
        {
            var mpos = R.Body(af.Motors[i].PositionBody);
            Raylib.DrawCylinderEx(Vector3.Zero, mpos, 0.012f, 0.012f, 6, new Color(30, 30, 30, 255));
            Raylib.DrawCylinder(mpos - new Vector3(0, 0.02f, 0), 0.02f, 0.02f, 0.04f, 8, new Color(20, 20, 20, 255));
            float thr = i < world.MotorThrustN.Count ? (float)(world.MotorThrustN[i] / maxT) : 0;
            var prop = af.Motors[i].YawTorqueSign > 0 ? new Color(120, 200, 255, 255) : new Color(255, 200, 120, 255);
            Raylib.DrawCylinder(mpos + new Vector3(0, 0.025f, 0), 0.127f, 0.127f, 0.005f, 20, R.A(prop, 0.25f + 0.6f * thr));
        }
        Rlgl.PopMatrix();

        // gimbal and camera (true attitude from the 3-axis gimbal model)
        var camAtt = world.CameraAttitude;
        var camPos = R.V(world.CameraPosition);
        var mount = R.V(t.Position + t.Attitude.Rotate(world.Config.Gimbal.MountOffsetBody.WithZ(0.04)));
        Raylib.DrawCylinderEx(mount, camPos, 0.012f * scale, 0.012f * scale, 6, new Color(25, 25, 25, 255));
        Rlgl.PushMatrix();
        Rlgl.Translatef(camPos.X, camPos.Y, camPos.Z);
        R.Rotate(camAtt);
        Rlgl.Scalef(scale, scale, scale);
        Raylib.DrawCube(Vector3.Zero, 0.07f, 0.06f, 0.09f, new Color(35, 35, 40, 255));
        Raylib.DrawCylinderEx(R.Body(new Vec3(0.04, 0, 0)), R.Body(new Vec3(0.075, 0, 0)), 0.025f, 0.025f, 12, new Color(15, 15, 15, 255));
        Rlgl.PopMatrix();

        // camera frustum
        var cam = world.Config.Camera;
        p = camPos;
        double th = System.Math.Tan(0.5 * cam.HorizontalFovDeg * MathUtil.Deg2Rad), tv = th / cam.AspectRatio;
        const double L = 12;
        foreach (var (sx, sy) in new[] { (-1, -1), (1, -1), (1, 1), (-1, 1) })
        {
            var dir = camAtt.Rotate(new Vec3(1, sx * th, sy * tv)) * L;
            Raylib.DrawLine3D(p, R.V(world.CameraPosition + dir), new Color(255, 255, 120, 120));
        }
    }
}
