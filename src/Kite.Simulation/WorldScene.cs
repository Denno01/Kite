using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Simulation;

public enum ObstacleKind { Building, Tree }

/// <summary>
/// Static obstacle. Buildings are boxes (footprint Size = north x east extent before rotation, rotated by YawRad, the
/// heading of the Size.X axis); trees are vertical cylinders (Radius). <paramref name="Label"/> marks a landmark shown
/// by name on maps.
/// </summary>
public sealed record Obstacle(string Name, ObstacleKind Kind, Vec2 CentreNE, Vec2 Size, double Radius, double Height, double YawRad = 0, string? Label = null)
{
    /// <summary>Footprint corners (N/E) of a building, or a 12-gon for a tree.</summary>
    public Vec2[] Footprint()
    {
        if (Kind == ObstacleKind.Tree) return Polygon2.Circle(CentreNE, Radius, 12).Vertices;
        double c = System.Math.Cos(YawRad), s = System.Math.Sin(YawRad);
        Vec2 R(double n, double e) => CentreNE + new Vec2(c * n - s * e, s * n + c * e);
        double hn = Size.X / 2, he = Size.Y / 2;
        return [R(hn, -he), R(hn, he), R(-hn, he), R(-hn, -he)];
    }

    /// <summary>Horizontal clearance of a sphere of radius r at position p (negative = intersecting), considering height.</summary>
    public bool Intersects(Vec3 p, double r)
    {
        double alt = -p.Z;
        if (alt - r > Height) return false;
        var d = p.Horizontal - CentreNE;
        if (Kind == ObstacleKind.Tree) return d.Length < Radius + r;
        double c = System.Math.Cos(-YawRad), s = System.Math.Sin(-YawRad);
        var local = new Vec2(c * d.X - s * d.Y, s * d.X + c * d.Y);
        double dx = System.Math.Max(System.Math.Abs(local.X) - Size.X / 2, 0);
        double dy = System.Math.Max(System.Math.Abs(local.Y) - Size.Y / 2, 0);
        return dx * dx + dy * dy < r * r;
    }
}

/// <summary>Road or path drawn on the ground. <paramref name="Name"/> is shown on maps.</summary>
public sealed record Road(Vec2[] Points, double WidthM, bool Closed, string? Name = null);

public enum AreaKind { Park, Plaza, Sand, Field, Water }

/// <summary>
/// A named place on the map that people (and the planning LLM) can refer to: a lawn, a corner, a meadow, a path, a
/// square. <see cref="RadiusM"/> gives its rough extent, <see cref="HeightM"/> the height of anything standing there
/// (0 = open ground). Labelled buildings, named roads and subjects are places too; these are the open-air ones.
/// </summary>
public sealed record NamedPlace(string Name, string Kind, Vec2 At, double RadiusM = 0, double HeightM = 0, string? Note = null, string[]? Aliases = null);

/// <summary>Coloured ground area (convex polygon, N/E vertices) drawn under roads and buildings.</summary>
public sealed record GroundArea(AreaKind Kind, Vec2[] Polygon);

public enum SceneStyle { Countryside, Urban }

/// <summary>
/// Optional aerial image of the scene, loaded by the sandbox from <c>assets/maps/{FileName}</c> when present (it is
/// not shipped: use imagery you are licensed to use). Pixel (OriginPx) is the home pad; image up is north.
/// </summary>
public sealed record MapImage(string FileName, int WidthPx, int HeightPx, Vec2 OriginPx, double MetresPerPixel)
{
    /// <summary>N/E position of an image pixel (x right, y down).</summary>
    public Vec2 ToNe(double x, double y) => new((OriginPx.Y - y) * MetresPerPixel, (x - OriginPx.X) * MetresPerPixel);
}

/// <summary>
/// The synthetic world: ground, obstacles, roads, moving subjects and the suggested site configuration
/// (geofence, no-fly zones, pilot position) to use with it.
/// </summary>
public sealed class WorldScene
{
    /// <summary>Short id used on the command line and for mission files ("default", "citylife").</summary>
    public string Id { get; set; } = "default";
    public string Title { get; set; } = "Test field";
    public string Description { get; set; } = "";
    public SceneStyle Style { get; set; } = SceneStyle.Countryside;
    public List<GroundArea> Areas { get; } = new();
    /// <summary>Free text labels for maps (district names, parks).</summary>
    public List<(string Text, Vec2 At)> MapLabels { get; } = new();
    public MapImage? Image { get; set; }
    public List<Obstacle> Obstacles { get; } = new();
    /// <summary>Residential, commercial, industrial and recreational areas (planning: the Open A3 150 m rule).</summary>
    public List<LandUseArea> LandUse { get; } = new();
    /// <summary>Which category the scene can realistically be flown in, shown in the menu and the planner (null = Open A3 is possible).</summary>
    public string? CategoryNote { get; set; }
    public List<Road> Roads { get; } = new();
    /// <summary>Named open-air places (lawns, corners, meadows, paths, squares) for planning by name.</summary>
    public List<NamedPlace> Places { get; } = new();
    /// <summary>Other names (e.g. Italian) for labelled buildings and named roads, keyed by their label or name.</summary>
    public Dictionary<string, string[]> Aliases { get; } = new(StringComparer.OrdinalIgnoreCase);
    public List<SimSubject> Subjects { get; } = new();
    public SiteConfig SuggestedSite { get; set; } = new();
    public Vec2 HomePad { get; set; } = Vec2.Zero;
    public double GroundSizeM { get; set; } = 1000;

    /// <summary>
    /// Route planning: the name of an obstacle closer to <paramref name="p"/> than the planning clearance (6 m from a
    /// building, 2.5 m from a tree), or null. This is map knowledge for the planner; the drone itself does not know it.
    /// </summary>
    public string? ObstacleNear(Vec3 p)
    {
        foreach (var o in Obstacles)
            if (o.Intersects(p, o.Kind == ObstacleKind.Tree ? 2.5 : 6)) return o.Label ?? (o.Kind == ObstacleKind.Tree ? "a tree" : $"a building ({o.Height:F0} m)");
        return null;
    }

    public bool CheckCollision(Vec3 position, double radius, out string obstacle)
    {
        foreach (var o in Obstacles)
        {
            if (o.Intersects(position, radius)) { obstacle = o.Name; return true; }
        }
        obstacle = "";
        return false;
    }

    /// <summary>
    /// Default test site (about 800 m x 800 m of flat countryside):
    /// home pad at the origin, a road loop to the north-east driven by "red-car", a footpath walked by "hiker"
    /// (involved actor), a "walker" (uninvolved person) on a lane east of the loop, a farmhouse with a keep-out zone,
    /// and a village to the south-east protected by a no-fly zone that includes the EASA A3 150 m buffer.
    /// </summary>
    public static WorldScene CreateDefault()
    {
        var scene = new WorldScene
        {
            Id = "default",
            Title = "Test field",
            Description = "800 m of flat countryside: a road loop with the red car, a hiker on a footpath, a walker, a farmhouse and a village behind no-fly zones.",
        };

        // --- road loop (rounded rectangle) N 0..200, E 20..140 -----------------------------------------------
        var loop = RoundedRectangle(new Vec2(100, 80), 100, 60, 30, 8);
        scene.Roads.Add(new Road(loop, 6, true, "road loop"));
        // access road from home
        scene.Roads.Add(new Road([new Vec2(-30, 0), new Vec2(0, 0), new Vec2(0, 50)], 4, false, "access road"));

        // --- footpath (hiker) south-west of home -------------------------------------------------------------
        var footpath = RoundedRectangle(new Vec2(-80, -80), 40, 40, 10, 4);
        scene.Roads.Add(new Road(footpath, 2, true, "footpath"));

        // --- lane east of the loop (uninvolved walker) -----------------------------------------------------------
        var lane = new[] { new Vec2(20, 200), new Vec2(200, 200) };
        scene.Roads.Add(new Road(lane, 3, false, "east lane"));

        // --- farmhouse with keep-out zone south of the loop ---------------------------------------------------
        scene.Obstacles.Add(new Obstacle("farmhouse", ObstacleKind.Building, new Vec2(150, -90), new Vec2(16, 10), 0, 8, 0.3, "farmhouse"));
        scene.Obstacles.Add(new Obstacle("barn", ObstacleKind.Building, new Vec2(170, -105), new Vec2(20, 12), 0, 10, 0.3, "barn"));

        // --- village to the south-east ---------------------------------------------------------------------------
        var villageCentre = new Vec2(-220, 260);
        var rng = new Random(42);
        for (int i = 0; i < 14; i++)
        {
            double a = i * 2.4, r = 12 + 4 * i;
            var c = villageCentre + new Vec2(System.Math.Cos(a) * r * 0.9, System.Math.Sin(a) * r);
            scene.Obstacles.Add(new Obstacle($"house-{i + 1}", ObstacleKind.Building, c,
                new Vec2(8 + rng.Next(6), 8 + rng.Next(8)), 0, 6 + rng.Next(8), rng.NextDouble()));
        }
        scene.Obstacles.Add(new Obstacle("church", ObstacleKind.Building, villageCentre + new Vec2(5, -5), new Vec2(12, 24), 0, 22, 0, "village church"));
        // the village is a residential area: A3 keeps 150 m from it (the no-fly zone below includes that buffer). The isolated
        // farmhouse is not tagged as an area; it has its own keep-out zone, and the 1:1 rule protects the people there.
        scene.LandUse.Add(new LandUseArea(LandUseKind.Residential, "village", Polygon2.Circle(villageCentre, 60, 16)));

        // --- tree rows -------------------------------------------------------------------------------------------
        for (int i = 0; i < 12; i++)
            scene.Obstacles.Add(new Obstacle($"tree-w{i}", ObstacleKind.Tree, new Vec2(-20 + i * 18, -175), Vec2.Zero, 3.5, 9 + (i % 3)));
        for (int i = 0; i < 10; i++)
            scene.Obstacles.Add(new Obstacle($"tree-n{i}", ObstacleKind.Tree, new Vec2(250, -60 + i * 22), Vec2.Zero, 4, 11 + (i % 4)));
        for (int i = 0; i < 6; i++)
            scene.Obstacles.Add(new Obstacle($"tree-c{i}", ObstacleKind.Tree, new Vec2(70 + (i % 3) * 30, 70 + (i / 3) * 25), Vec2.Zero, 4, 10));

        // --- subjects --------------------------------------------------------------------------------------------
        scene.Subjects.Add(new PathFollowerSubject("red-car", SubjectKind.Car, new Vec3(4.5, 1.8, 1.5), loop, closed: true,
            cruiseSpeed: 11, cornerSpeed: 6.5, accel: 2.0, startDistance: 0, involved: true) { Label = "red car" });
        scene.Subjects.Add(new PathFollowerSubject("hiker", SubjectKind.Person, new Vec3(0.5, 0.5, 1.8), footpath, closed: true,
            cruiseSpeed: 1.4, cornerSpeed: 1.0, accel: 0.5, startDistance: 0, involved: true) { Label = "hiker" });
        scene.Subjects.Add(new PathFollowerSubject("walker", SubjectKind.Person, new Vec3(0.5, 0.5, 1.75), lane, closed: false,
            cruiseSpeed: 1.2, cornerSpeed: 1.2, accel: 0.5, startDistance: 0, involved: false) { Label = "walker" });

        // --- named places (open air) -----------------------------------------------------------------------------
        scene.Places.Add(new NamedPlace("home pad", "take-off pad", Vec2.Zero, 3, Aliases: ["home", "pad", "base", "casa", "piazzola"]));
        scene.Places.Add(new NamedPlace("loop north-west corner", "road corner", new Vec2(192, 28), 15));
        scene.Places.Add(new NamedPlace("loop north-east corner", "road corner", new Vec2(192, 132), 15));
        scene.Places.Add(new NamedPlace("loop south-west corner", "road corner", new Vec2(8, 28), 15));
        scene.Places.Add(new NamedPlace("loop south-east corner", "road corner", new Vec2(8, 132), 15));
        scene.Places.Add(new NamedPlace("loop north straight", "road", new Vec2(200, 80), 30));
        scene.Places.Add(new NamedPlace("loop south straight", "road", new Vec2(0, 80), 30));
        scene.Places.Add(new NamedPlace("loop west straight", "road", new Vec2(100, 20), 40));
        scene.Places.Add(new NamedPlace("loop east straight", "road", new Vec2(100, 140), 40));
        scene.Places.Add(new NamedPlace("copse", "trees", new Vec2(85, 82), 25, 10, "six trees inside the road loop", ["grove", "trees in the loop", "boschetto", "alberi"]));
        scene.Places.Add(new NamedPlace("west tree row", "trees", new Vec2(79, -175), 100, 11, "a row of trees along east -175 m, from north -20 to 178 m"));
        scene.Places.Add(new NamedPlace("north tree row", "trees", new Vec2(250, 39), 100, 14, "a row of trees along north 250 m, from east -60 to 138 m"));
        scene.Places.Add(new NamedPlace("farmyard", "yard", new Vec2(160, -97), 25, 10, "around the farmhouse and the barn (keep-out zone)", ["aia", "cortile"]));
        scene.Places.Add(new NamedPlace("village", "village", new Vec2(-220, 260), 60, 22, "houses and a church; no-fly zone with its 150 m buffer", ["villaggio", "paese"]));
        scene.Places.Add(new NamedPlace("north meadow", "field", new Vec2(290, 100), 30, Aliases: ["prato nord", "campo nord"]));
        scene.Places.Add(new NamedPlace("east meadow", "field", new Vec2(100, 245), 35, Aliases: ["prato est", "campo est"]));
        scene.Places.Add(new NamedPlace("south meadow", "field", new Vec2(-110, 60), 35, Aliases: ["prato sud", "campo sud"]));
        scene.Places.Add(new NamedPlace("west meadow", "field", new Vec2(60, -120), 35, Aliases: ["prato ovest", "campo ovest"]));
        scene.Aliases["village church"] = ["chiesa", "church", "campanile"];
        scene.Aliases["farmhouse"] = ["cascina", "fattoria", "casa colonica"];
        scene.Aliases["barn"] = ["fienile", "stalla"];
        scene.Aliases["road loop"] = ["anello", "circuito", "strada ad anello"];
        scene.Aliases["access road"] = ["strada di accesso", "vialetto"];
        scene.Aliases["footpath"] = ["sentiero", "percorso"];
        scene.Aliases["east lane"] = ["stradina est", "viottolo"];

        // --- site: geofence, no-fly zones, pilot -----------------------------------------------------------------
        scene.SuggestedSite = new SiteConfig
        {
            Name = "Kite default test field",
            PilotPosition = new Vec3(-5, -5, 0),
            Origin = new GeoReference(new GeoPoint(45.0, 9.0, 120)),
            Geofence = new Geofence
            {
                KeepIn = Polygon2.Rectangle(-150, -200, 320, 280),
                MaxAltitudeAgl = 120,
                NoFlyZones =
                [
                    new NoFlyZone { Name = "Village + 150 m buffer (EASA A3)", Centre = villageCentre, Radius = 60 + 150 },
                    new NoFlyZone { Name = "Farmhouse", Polygon = Polygon2.Circle(new Vec2(158, -96), 40, 16) },
                ],
            },
        };
        return scene;
    }

    /// <summary>Closed polyline of a rounded rectangle (counter-clockwise seen from above in N/E coordinates).</summary>
    public static Vec2[] RoundedRectangle(Vec2 centre, double halfNorth, double halfEast, double cornerRadius, int cornerSegments)
    {
        var pts = new List<Vec2>();
        double r = System.Math.Min(cornerRadius, System.Math.Min(halfNorth, halfEast));
        var corners = new (Vec2 c, double a0)[]
        {
            (centre + new Vec2(halfNorth - r, halfEast - r), 0),
            (centre + new Vec2(-halfNorth + r, halfEast - r), System.Math.PI / 2),
            (centre + new Vec2(-halfNorth + r, -halfEast + r), System.Math.PI),
            (centre + new Vec2(halfNorth - r, -halfEast + r), 3 * System.Math.PI / 2),
        };
        foreach (var (c, a0) in corners)
        {
            for (int i = 0; i <= cornerSegments; i++)
            {
                double a = a0 + System.Math.PI / 2 * i / cornerSegments;
                pts.Add(c + new Vec2(System.Math.Cos(a), System.Math.Sin(a)) * r);
            }
        }
        return pts.ToArray();
    }
}

public enum SubjectKind { Car, Person, Other }

/// <summary>
/// What the production tells the drone team about a participant before the flight: the route they were asked to take
/// and roughly how fast. Never where they are now: in flight the tracker finds them.
/// </summary>
public sealed record SubjectBrief(Vec2[] Route, bool Closed, double SpeedMps);

/// <summary>Something moving on the ground that the camera may film. Position is the base point on the ground (Down = 0).</summary>
public abstract class SimSubject
{
    protected SimSubject(string id, SubjectKind kind, Vec3 size, bool involved)
    {
        Id = id; Kind = kind; Size = size; Involved = involved;
    }

    public string Id { get; }
    /// <summary>Name shown on maps and menus (defaults to the id).</summary>
    public string Label { get; set; } = "";
    public string DisplayName => string.IsNullOrEmpty(Label) ? Id : Label;
    public SubjectKind Kind { get; }
    /// <summary>Length, width, height (m).</summary>
    public Vec3 Size { get; }
    /// <summary>True for briefed, consenting participants (actors, crew); false for uninvolved persons (EASA distance rules apply).</summary>
    public bool Involved { get; }
    /// <summary>The production's brief for a participant (null for passers-by: nobody knows about them in advance).</summary>
    public SubjectBrief? Brief { get; protected init; }
    public Vec3 Position { get; protected set; }
    public Vec3 Velocity { get; protected set; }
    public double Heading { get; protected set; }
    public bool Paused { get; set; }
    /// <summary>Geometric centre (half height above the base).</summary>
    public Vec3 Centre => Position + new Vec3(0, 0, -Size.Z / 2);

    /// <summary>
    /// The subject's bounding box in the image, as a detector would draw it: the 8 corners of its oriented box
    /// projected, giving the centre (x, y in -1..1) and the box height as a fraction of the frame height. A car seen
    /// from above is taller in the image than its 1.5 m: its length shows. False if any corner is behind the camera.
    /// </summary>
    public bool ImageBox(Vec3 cameraPosition, Quat cameraAttitude, CameraSpec camera, out double x, out double y, out double height)
        => ImageBox(cameraPosition, cameraAttitude, camera, out x, out y, out _, out height);

    /// <summary>As <see cref="ImageBox(Vec3, Quat, CameraSpec, out double, out double, out double)"/>, also giving the half width.</summary>
    public bool ImageBox(Vec3 cameraPosition, Quat cameraAttitude, CameraSpec camera, out double x, out double y, out double halfWidth, out double height)
    {
        x = y = height = halfWidth = 0;
        double c = System.Math.Cos(Heading), s = System.Math.Sin(Heading);
        double minX = double.MaxValue, maxX = double.MinValue, minY = double.MaxValue, maxY = double.MinValue;
        for (int i = 0; i < 8; i++)
        {
            double l = (i & 1) == 0 ? -Size.X / 2 : Size.X / 2, w = (i & 2) == 0 ? -Size.Y / 2 : Size.Y / 2, up = (i & 4) == 0 ? 0 : -Size.Z;
            var p = Position + new Vec3(c * l - s * w, s * l + c * w, up);
            if (!Frames.ProjectToImage(p, cameraPosition, cameraAttitude, camera, out double px, out double py)) return false;
            minX = System.Math.Min(minX, px); maxX = System.Math.Max(maxX, px);
            minY = System.Math.Min(minY, py); maxY = System.Math.Max(maxY, py);
        }
        x = (minX + maxX) / 2;
        y = (minY + maxY) / 2;
        height = (maxY - minY) / 2;
        halfWidth = (maxX - minX) / 2;
        return true;
    }

    public abstract void Step(double time, double dt);

    /// <summary>Moves the subject instantly (scenario setup).</summary>
    public virtual void Teleport(Vec3 position, double heading)
    {
        Position = position;
        Heading = heading;
        Velocity = Vec3.Zero;
    }
}

/// <summary>Follows a polyline with a speed profile: cruise speed on straights, slower where the path turns.</summary>
public sealed class PathFollowerSubject : SimSubject
{
    private readonly Vec2[] _pts;
    private readonly double[] _cum;
    private readonly double _length;
    private readonly bool _closed;
    private readonly double _cruise, _corner, _accel;
    private double _s, _speed;
    private int _direction = 1;

    public PathFollowerSubject(string id, SubjectKind kind, Vec3 size, Vec2[] points, bool closed,
        double cruiseSpeed, double cornerSpeed, double accel, double startDistance, bool involved)
        : base(id, kind, size, involved)
    {
        _closed = closed;
        _pts = closed ? [.. points, points[0]] : points;
        _cum = new double[_pts.Length];
        for (int i = 1; i < _pts.Length; i++) _cum[i] = _cum[i - 1] + (_pts[i] - _pts[i - 1]).Length;
        _length = _cum[^1];
        _cruise = cruiseSpeed; _corner = cornerSpeed; _accel = accel;
        _s = startDistance;
        // a participant was asked to take this route at about this speed
        if (involved) Brief = new SubjectBrief(points, closed, cruiseSpeed);
        Place();
    }

    public double PathLength => _length;
    /// <summary>Speed multiplier (scenarios can make the subject stop or speed up).</summary>
    public double SpeedScale { get; set; } = 1.0;

    public override void Step(double time, double dt)
    {
        if (Paused) { _speed = 0; Velocity = Vec3.Zero; return; }
        double target = TurnAhead(_s, 15) > 0.35 ? _corner : _cruise;
        target *= SpeedScale;
        _speed = MathUtil.MoveTowards(_speed, target, _accel * dt);
        _s += _direction * _speed * dt;
        if (_closed)
        {
            _s %= _length;
            if (_s < 0) _s += _length;
        }
        else if (_s >= _length) { _s = _length; _direction = -1; }
        else if (_s <= 0) { _s = 0; _direction = 1; }
        Place();
    }

    private void Place()
    {
        var (p, dir) = Sample(_s);
        if (_direction < 0) dir = -dir;
        Position = p.ToVec3(0);
        Heading = System.Math.Atan2(dir.Y, dir.X);
        Velocity = (dir * _speed).ToVec3(0);
    }

    private (Vec2 p, Vec2 dir) Sample(double s)
    {
        s = MathUtil.Clamp(s, 0, _length);
        int i = Array.BinarySearch(_cum, s);
        if (i < 0) i = ~i;
        i = System.Math.Clamp(i, 1, _pts.Length - 1);
        double segLen = _cum[i] - _cum[i - 1];
        double t = segLen > 1e-9 ? (s - _cum[i - 1]) / segLen : 0;
        var a = _pts[i - 1];
        var b = _pts[i];
        return (a + (b - a) * t, (b - a).Normalized());
    }

    /// <summary>Heading change (rad) over the next <paramref name="lookahead"/> metres.</summary>
    private double TurnAhead(double s, double lookahead)
    {
        double s2 = s + _direction * lookahead;
        if (_closed) { s2 %= _length; if (s2 < 0) s2 += _length; }
        var d1 = Sample(s).dir;
        var d2 = Sample(s2).dir;
        return System.Math.Abs(MathUtil.WrapPi(System.Math.Atan2(d2.Y, d2.X) - System.Math.Atan2(d1.Y, d1.X)));
    }
}
