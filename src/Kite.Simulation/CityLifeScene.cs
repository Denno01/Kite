using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Simulation;

/// <summary>
/// Milan, CityLife district (Parco Tre Torri), laid out from an 833 x 1032 px aerial view at about 1.1 m/px, north up.
/// Positions are approximate (good to ~10 m); heights of the three towers are the real ones. This is a simulation
/// environment only: flying here for real needs authorisation (urban area, Linate CTR), not the Open category.
/// </summary>
public static class CityLifeScene
{
    /// <summary>Calibration of the reference aerial image: pixel of the home pad and scale.</summary>
    public static readonly MapImage Image = new("citylife.png", 833, 1032, new Vec2(330, 500), 1.1);

    private static Vec2 P(double x, double y) => Image.ToNe(x, y);
    private static Vec2[] Ps(params (double x, double y)[] px) => px.Select(p => P(p.x, p.y)).ToArray();
    private static double Deg(double d) => d * MathUtil.Deg2Rad;

    public static WorldScene Create()
    {
        var scene = new WorldScene
        {
            Id = "citylife",
            Title = "Milano CityLife",
            Description = "Parco Tre Torri in Milan: Torre Allianz (209 m), Torre Generali (177 m) and Torre PwC (175 m), " +
                          "CityOval, MiCo, the Hadid and Libeskind residences and the streets around. Urban, people in the park.",
            Style = SceneStyle.Urban,
            Image = Image,
            GroundSizeM = 1400,
        };

        // ---- ground areas (convex pieces) --------------------------------------------------------------------------
        void Area(AreaKind k, params (double, double)[] px) => scene.Areas.Add(new GroundArea(k, Ps(px)));
        Area(AreaKind.Park, (122, 205), (285, 172), (300, 325), (126, 332));
        Area(AreaKind.Park, (126, 332), (300, 325), (318, 500), (120, 498));
        Area(AreaKind.Park, (300, 172), (468, 142), (452, 282), (322, 318));
        Area(AreaKind.Park, (300, 440), (440, 455), (432, 562), (262, 562));
        Area(AreaKind.Park, (452, 470), (650, 505), (648, 562), (440, 562));
        Area(AreaKind.Park, (560, 285), (690, 285), (690, 345), (560, 345));
        Area(AreaKind.Park, (398, 720), (446, 720), (446, 872), (398, 872));
        Area(AreaKind.Plaza, (420, 395), (560, 385), (568, 520), (425, 525));
        Area(AreaKind.Plaza, (398, 560), (446, 560), (446, 720), (398, 720));
        Area(AreaKind.Sand, (470, 142), (660, 152), (652, 288), (458, 280));
        Area(AreaKind.Sand, (640, 238), (742, 238), (742, 330), (640, 330));
        Area(AreaKind.Field, (540, 2), (760, 2), (760, 92), (540, 92));

        // ---- roads -------------------------------------------------------------------------------------------------
        void Road(string? name, double width, bool closed, params (double, double)[] px) => scene.Roads.Add(new Road(Ps(px), width, closed, name));
        Road("Viale Berengario", 22, false, (110, 0), (106, 300), (100, 690), (95, 876), (58, 945), (15, 1032));
        Road("Viale Cassiodoro", 22, false, (820, 20), (768, 140), (760, 400), (752, 705), (748, 886), (744, 1032));
        Road("Viale Duilio", 18, false, (500, 118), (650, 128), (768, 140), (833, 152));
        Road("Viale Ezio", 20, false, (95, 876), (420, 884), (748, 886), (833, 858));
        Road("Via Ambrogio Spinola", 11, false, (100, 688), (396, 692));
        Road("Via Senofonte", 11, false, (446, 702), (752, 705));
        Road("Via Pompeo", 9, false, (505, 705), (505, 885));
        Road("Via Plutarco", 9, false, (565, 705), (565, 886));
        Road(null, 8, false, (100, 768), (396, 774));
        Road(null, 8, false, (212, 690), (216, 878));
        Road(null, 8, false, (304, 692), (306, 880));
        Road("Via Tintoretto", 9, false, (282, 882), (286, 1032));
        Road(null, 9, false, (420, 885), (420, 1032));
        Road(null, 9, false, (562, 886), (566, 1032));
        Road(null, 9, false, (748, 886), (833, 960));
        Road(null, 10, false, (0, 300), (100, 300));
        Road(null, 10, false, (0, 560), (100, 560));
        Road(null, 10, false, (768, 420), (833, 420));
        Road(null, 10, false, (752, 640), (833, 640));
        // pedestrian axis Piazza Elsa Morante -> Fontana delle Quattro Stagioni, and the park paths
        Road("Piazza Elsa Morante", 14, false, (422, 525), (422, 700));
        Road(null, 6, false, (422, 700), (422, 884));
        Road(null, 4, false, (470, 440), (330, 330), (230, 232), (150, 172));
        Road(null, 4, false, (470, 440), (300, 470), (118, 482));
        Road(null, 4, false, (470, 440), (560, 330), (650, 200));
        Road(null, 4, false, (470, 440), (600, 520), (752, 560));
        Road(null, 4, false, (180, 180), (250, 330), (292, 468));
        Road(null, 4, false, (470, 440), (360, 545), (300, 560));
        var jogLoop = Ps((160, 250), (280, 205), (318, 320), (292, 455), (150, 468), (130, 350));
        scene.Roads.Add(new Road(jogLoop, 4, true));

        // ---- landmarks -------------------------------------------------------------------------------------------
        void B(string name, string? label, double x, double y, double lenN, double lenE, double h, double yawDeg = 0)
            => scene.Obstacles.Add(new Obstacle(name, ObstacleKind.Building, P(x, y), new Vec2(lenN, lenE), 0, h, Deg(yawDeg), label));
        B("torre-allianz", "Torre Allianz (Isozaki) 209 m", 505, 300, 62, 26, 209, 30);
        B("torre-generali", "Torre Generali (Hadid) 177 m", 402, 395, 44, 40, 177, 15);
        B("torre-pwc", "Torre PwC (Libeskind) 175 m", 552, 442, 58, 34, 175, -35);
        B("shopping-district", "CityLife Shopping District", 362, 386, 150, 42, 20, -58);
        B("cityoval", "CityOval - Palazzo delle Scintille", 690, 460, 104, 106, 30);
        B("mico", "MiCo - Fiera Milano Congressi", 215, 112, 175, 150, 32, -15);
        B("mico-2", "MiCo hall 2", 392, 55, 105, 125, 24);
        B("vigorelli", "Velodromo Vigorelli", 650, 46, 95, 225, 14);
        B("ne-offices", null, 690, 368, 42, 95, 22, 5);
        B("ne-block", null, 716, 298, 85, 48, 26);
        // Residenze Hadid (wavy white blocks) and Residenze Libeskind
        foreach (var (x, y, h, yaw) in new[] { (150.0, 520.0, 44.0, -20.0), (192, 556, 38, -35), (158, 612, 42, 10), (214, 620, 30, -40), (190, 664, 26, 0), (246, 652, 34, 20) })
            B($"hadid-{x}", null, x, y, 52, 20, h, yaw);
        foreach (var (x, y, h, yaw) in new[] { (300.0, 604.0, 50.0, -30.0), (346, 628, 36, 15), (290, 662, 28, 70), (366, 672, 22, 0), (382, 600, 32, -60) })
            B($"libeskind-{x}", null, x, y, 46, 22, h, yaw);
        foreach (var (x, y, h) in new[] { (510.0, 600.0, 28.0), (580, 625, 32), (640, 648, 24), (700, 670, 26), (720, 600, 30), (650, 590, 20) })
            B($"residences-se-{x}", null, x, y, 34, 48, h, -10);
        B("fontana", "Fontana delle Quattro Stagioni", 422, 792, 14, 14, 2);
        B("castello-pozzi", "Castello Pozzi", 130, 722, 22, 22, 16);
        // ---- land use (the Open A3 150 m rule): the whole district is residential, commercial or recreational ----------
        foreach (var a in scene.Areas.Where(a => a.Kind is AreaKind.Park or AreaKind.Plaza))
            scene.LandUse.Add(new LandUseArea(LandUseKind.Recreational, a.Kind == AreaKind.Park ? "Parco Tre Torri" : "Piazza Tre Torri", new Polygon2 { Vertices = a.Polygon }));
        foreach (var o in scene.Obstacles.Where(o => o.Kind == ObstacleKind.Building))
        {
            var (kind, name) = o.Name switch
            {
                "vigorelli" => (LandUseKind.Recreational, "Velodromo Vigorelli"),
                "fontana" => (LandUseKind.Recreational, "Fontana delle Quattro Stagioni"),
                var id when id.StartsWith("hadid") => (LandUseKind.Residential, "Residenze Hadid"),
                var id when id.StartsWith("libeskind") => (LandUseKind.Residential, "Residenze Libeskind"),
                var id when id.StartsWith("residences") => (LandUseKind.Residential, "residences on Via Senofonte"),
                "castello-pozzi" => (LandUseKind.Residential, "Castello Pozzi"),
                _ => (LandUseKind.Commercial, o.Label ?? "offices"),
            };
            scene.LandUse.Add(new LandUseArea(kind, name, new Polygon2 { Vertices = o.Footprint() }));
        }
        scene.CategoryNote = "Specific category only: the whole district is residential, commercial or recreational " +
                             "(Open A3 keeps 150 m from them) and Milan has UAS geographical zones. Flying here for real " +
                             "needs an ENAC operational authorisation or a declared standard scenario.";

        // ---- named places (open air), described plainly: lawns, squares, paths -------------------------------------
        void Place(string name, string kind, double x, double y, double r, string? note = null, string[]? aliases = null, double h = 0)
            => scene.Places.Add(new NamedPlace(name, kind, P(x, y), r * Image.MetresPerPixel, h, note, aliases));
        Place("home pad", "take-off pad", 330, 500, 3, "on the south lawn of the park", ["home", "pad", "base", "casa", "piazzola"]);
        Place("Parco Tre Torri", "park", 260, 340, 130, "the whole park west of the towers", ["the park", "CityLife park", "parco", "parco CityLife"]);
        Place("north-west lawn", "lawn", 210, 255, 60, aliases: ["prato nord-ovest"]);
        Place("west lawn", "lawn", 215, 415, 75, aliases: ["prato ovest"]);
        Place("north lawn", "lawn", 385, 230, 60, aliases: ["prato nord"]);
        Place("south lawn", "lawn", 350, 505, 45, "the home pad is here", ["prato sud"]);
        Place("south-east lawn", "lawn", 545, 530, 50, aliases: ["prato sud-est"]);
        Place("east garden", "garden", 625, 315, 35, aliases: ["giardino est"]);
        Place("Piazza Tre Torri", "square", 490, 455, 55, "the square at the foot of the three towers: often crowded", ["tower square", "piazza delle torri"]);
        Place("Piazza Elsa Morante", "square", 422, 610, 25, "pedestrian axis south of the towers");
        Place("south garden axis", "garden", 422, 800, 25, "garden along the axis, with the Fontana delle Quattro Stagioni", ["giardino sud"]);
        Place("jogging loop", "path", 225, 340, 75, "the running path round the west of the park", ["running path", "jogging path", "percorso jogging", "pista"]);
        Place("construction site", "site", 560, 215, 60, "fenced building site", ["cantiere"]);
        scene.Aliases["Torre Allianz (Isozaki) 209 m"] = ["Allianz", "il dritto", "torre Isozaki"];
        scene.Aliases["Torre Generali (Hadid) 177 m"] = ["Generali", "lo storto", "torre Hadid"];
        scene.Aliases["Torre PwC (Libeskind) 175 m"] = ["PwC", "il curvo", "torre Libeskind"];
        scene.Aliases["CityLife Shopping District"] = ["centro commerciale", "shopping district"];
        scene.Aliases["Fontana delle Quattro Stagioni"] = ["fontana"];
        Place("Residenze Hadid", "residences", 195, 590, 70, "homes: privacy no-fly zone", h: 44);
        Place("Residenze Libeskind", "residences", 335, 635, 60, "homes: privacy no-fly zone", h: 50);
        Place("residences on Via Senofonte", "residences", 615, 635, 80, "homes: privacy no-fly zone", h: 32);

        scene.MapLabels.Add(("Parco Tre Torri", P(230, 300)));
        scene.MapLabels.Add(("Piazza Tre Torri", P(490, 470)));
        scene.MapLabels.Add(("construction site", P(560, 215)));

        // ---- surrounding city blocks (procedural, deterministic) ---------------------------------------------------
        var district = new Polygon2 { Vertices = Ps((112, 125), (748, 125), (748, 702), (112, 702)) };
        var piazzale = new Polygon2 { Vertices = Ps((0, 380), (96, 380), (96, 480), (0, 480)) };
        var rng = new Random(2026);
        int n = 0;
        for (double y = 18; y < 1032; y += 42)
        {
            for (double x = 18; x < 833; x += 42)
            {
                var c = P(x, y);
                if (district.SignedDistance(c) > -30 || piazzale.Contains(c)) continue;
                if (x > 392 && x < 452 && y > 700 && y < 900) continue; // garden axis
                if (scene.Obstacles.Any(o => (o.CentreNE - c).Length < 40)) continue;
                double size = 26 + rng.NextDouble() * 10;
                if (scene.Roads.Any(r => DistanceToRoad(r, c) < r.WidthM / 2 + size * 0.6)) continue;
                bool villini = y > 700 && y < 880;
                double h = villini ? 10 + rng.Next(10) : 16 + rng.Next(14);
                var block = new Obstacle($"block-{++n}", ObstacleKind.Building, c, new Vec2(size, size * (0.8 + rng.NextDouble() * 0.4)), 0, h, Deg(rng.Next(-4, 5)));
                scene.Obstacles.Add(block);
                scene.LandUse.Add(new LandUseArea(LandUseKind.Residential, "city blocks (homes and shops)", new Polygon2 { Vertices = block.Footprint() }));
            }
        }

        // ---- trees: park clusters and avenue rows -------------------------------------------------------------------
        int t = 0;
        foreach (var area in scene.Areas.Where(a => a.Kind == AreaKind.Park))
        {
            var poly = new Polygon2 { Vertices = area.Polygon };
            var lo = new Vec2(area.Polygon.Min(v => v.X), area.Polygon.Min(v => v.Y));
            var hi = new Vec2(area.Polygon.Max(v => v.X), area.Polygon.Max(v => v.Y));
            int count = (int)((hi - lo).X * (hi - lo).Y / 2500);
            for (int i = 0; i < count; i++)
            {
                var p = new Vec2(lo.X + rng.NextDouble() * (hi.X - lo.X), lo.Y + rng.NextDouble() * (hi.Y - lo.Y));
                if (poly.SignedDistance(p) < 4) continue;
                if (p.Length < 25) continue; // keep the home pad clear
                if (scene.Roads.Any(r => DistanceToRoad(r, p) < r.WidthM / 2 + 3)) continue;
                if (scene.Obstacles.Any(o => o.Kind == ObstacleKind.Building && (o.CentreNE - p).Length < System.Math.Max(o.Size.X, o.Size.Y) * 0.7 + 4)) continue;
                scene.Obstacles.Add(new Obstacle($"tree-{++t}", ObstacleKind.Tree, p, Vec2.Zero, 3 + rng.NextDouble() * 2, 9 + rng.Next(8)));
            }
        }
        foreach (var (a, b, side) in new[] { (P(106, 140), P(100, 680), 16.0), (P(120, 892), P(740, 896), 15.0), (P(760, 160), P(752, 690), -16.0) })
        {
            var d = b - a;
            int k = (int)(d.Length / 24);
            var nrm = new Vec2(-d.Y, d.X).Normalized() * side;
            for (int i = 0; i <= k; i++)
                scene.Obstacles.Add(new Obstacle($"tree-{++t}", ObstacleKind.Tree, a + d * ((double)i / k) + nrm, Vec2.Zero, 3, 11));
        }

        // ---- subjects ----------------------------------------------------------------------------------------------
        var carLoop = Ps((505, 705), (752, 705), (748, 886), (505, 885));
        scene.Subjects.Add(new PathFollowerSubject("red-car", SubjectKind.Car, new Vec3(4.5, 1.8, 1.5), carLoop, closed: true,
            cruiseSpeed: 11, cornerSpeed: 5.5, accel: 2.0, startDistance: 0, involved: true) { Label = "red car" });
        scene.Subjects.Add(new PathFollowerSubject("hiker", SubjectKind.Person, new Vec3(0.5, 0.5, 1.8), jogLoop, closed: true,
            cruiseSpeed: 2.8, cornerSpeed: 2.2, accel: 0.8, startDistance: 0, involved: true) { Label = "jogger" });
        scene.Subjects.Add(new PathFollowerSubject("walker", SubjectKind.Person, new Vec3(0.5, 0.5, 1.75), Ps((422, 560), (422, 860)), closed: false,
            cruiseSpeed: 1.2, cornerSpeed: 1.2, accel: 0.5, startDistance: 40, involved: false) { Label = "passer-by" });
        scene.Subjects.Add(new PathFollowerSubject("walker-2", SubjectKind.Person, new Vec3(0.5, 0.5, 1.7), Ps((470, 440), (600, 520), (752, 560)), closed: false,
            cruiseSpeed: 1.3, cornerSpeed: 1.0, accel: 0.5, startDistance: 0, involved: false) { Label = "passer-by" });

        // ---- the drone's memory: operating area, ceiling and no-fly zones ----------------------------------------
        NoFlyZone Tower(string name, double x, double y, double r) => new() { Name = name, Centre = P(x, y), Radius = r };
        NoFlyZone Box(string name, Obstacle o, double grow, double ceiling) => new()
        {
            Name = name,
            Polygon = Grow(o, grow),
            CeilingAgl = ceiling,
        };
        Obstacle Get(string id) => scene.Obstacles.First(o => o.Name == id);
        scene.SuggestedSite = new SiteConfig
        {
            Name = "Milano CityLife (simulation)",
            PilotPosition = new Vec3(-4, -6, 0),
            Origin = new GeoReference(new GeoPoint(45.4768, 9.1535, 125)),
            Geofence = new Geofence
            {
                KeepIn = new Polygon2 { Vertices = Ps((122, 200), (300, 165), (500, 135), (742, 160), (742, 560), (446, 560), (446, 690), (122, 690)) },
                MaxAltitudeAgl = 120,
                NoFlyZones =
                [
                    Tower("Torre Allianz", 505, 300, 52),
                    Tower("Torre Generali", 402, 395, 46),
                    Tower("Torre PwC", 552, 442, 48),
                    Box("Shopping District (below 35 m)", Get("shopping-district"), 10, 35),
                    Box("CityOval (below 45 m)", Get("cityoval"), 10, 45),
                    Box("MiCo (below 47 m)", Get("mico"), 10, 47),
                    Box("Offices (below 37 m)", Get("ne-offices"), 10, 37),
                    Box("Offices (below 41 m)", Get("ne-block"), 10, 41),
                    new NoFlyZone { Name = "Residenze Hadid (privacy)", Polygon = new Polygon2 { Vertices = Ps((118, 488), (272, 520), (282, 690), (118, 690)) } },
                    new NoFlyZone { Name = "Residenze Libeskind (privacy)", Polygon = new Polygon2 { Vertices = Ps((262, 572), (408, 572), (408, 690), (262, 690)) } },
                    new NoFlyZone { Name = "Residences Senofonte (privacy)", Polygon = new Polygon2 { Vertices = Ps((476, 568), (742, 568), (742, 700), (476, 700)) } },
                ],
            },
        };
        return scene;
    }

    private static Polygon2 Grow(Obstacle o, double m) => new()
    {
        Vertices = (o with { Size = o.Size + new Vec2(2 * m, 2 * m) }).Footprint(),
    };

    private static double DistanceToRoad(Road r, Vec2 p)
    {
        double best = double.PositiveInfinity;
        int segs = r.Closed ? r.Points.Length : r.Points.Length - 1;
        for (int i = 0; i < segs; i++)
        {
            var a = r.Points[i];
            var b = r.Points[(i + 1) % r.Points.Length];
            var ab = b - a;
            double l2 = ab.X * ab.X + ab.Y * ab.Y;
            double u = l2 < 1e-9 ? 0 : MathUtil.Clamp01(((p - a).X * ab.X + (p - a).Y * ab.Y) / l2);
            best = System.Math.Min(best, (p - (a + ab * u)).Length);
        }
        return best;
    }
}
