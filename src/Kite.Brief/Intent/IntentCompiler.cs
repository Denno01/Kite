using Kite.Brief.Map;
using Kite.Core.Camera;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Shots;

namespace Kite.Brief.Intent;

/// <summary>A problem with an intent. <see cref="ForModel"/>: the model can fix it (sent back in the repair round).</summary>
public sealed record IntentProblem(int Step, string Message, bool ForModel = true)
{
    public override string ToString() => Step >= 0 ? $"step {Step + 1}: {Message}" : Message;
}

/// <summary>A route segment of the compiled plan: where it starts and which intent step each waypoint comes from.</summary>
/// <remarks><c>StartKnown</c> is false after a shot on a moving subject: <c>Start</c> is then only a guess (the subject's last position).</remarks>
public sealed record CompiledRoute(int Segment, Vec3 Start, int[] WaypointStep, bool StartKnown = true);

public sealed record CompiledPlan(ShotPlan Plan, List<IntentProblem> Problems, List<string> Notes, List<CompiledRoute> Routes);

/// <summary>
/// Turns a <see cref="MissionIntent"/> into a <see cref="ShotPlan"/>: places resolved on the map, orbits and road runs
/// drawn as waypoints, subject shots as presets, the camera look as camera setups. The geometry is done here, not by
/// the model: stand-off from buildings, orbit circles starting on the near side, road runs between two places, heights
/// and speeds clamped to the drone's limits. What the model got wrong comes back as <see cref="IntentProblem"/>s it can fix.
/// Consent (briefed subjects) and the operating category are never decided here: they are the operator's.
/// </summary>
public sealed class IntentCompiler(MapKnowledge map, OperationalLimits limits, SiteConfig? site = null)
{
    private readonly Kite.Core.Geo.Geofence? fence = site?.Geofence;
    // the drone's own route planner (return home uses it): detours around no-fly zones for the hops between steps
    private readonly Kite.FlightControl.Supervisor.EnvelopeProtection? env = site is null ? null : new(limits, site);

    /// <summary>
    /// Moves a point the compiler drew (a stand-off, the start of a reveal) out along <paramref name="outward"/> until
    /// it is clear of the no-fly zones and inside the area with the drone's margin, so the drone can actually reach it.
    /// </summary>
    private Vec2 Clear(Vec2 p, Vec2 outward, double heightM, int step, List<string> notes)
    {
        if (fence is null || outward.Length < 1e-6) return p;
        var u = outward / outward.Length;
        double need = limits.GeofenceMargin + 3;
        for (int k = 0; k <= 60; k++)
        {
            var q = p + u * (5 * k);
            var e = fence.Evaluate(q.ToVec3(-heightM));
            if (e.ViolatedNoFlyZone is null && e.NoFlyMargin >= need)
            {
                if (k > 0) notes.Add($"step {step + 1}: point moved {5 * k} m to keep clear of a no-fly zone");
                return q;
            }
        }
        return p;
    }

    /// <summary>
    /// The longest stretch of a circle (radians start, degrees length, in the orbit's direction, from the near side) whose
    /// points are clear of zones, inside the area and within line of sight; capped at <paramref name="sweepDeg"/>.
    /// </summary>
    private (double Start, double Length) BestArc(Vec2 centre, double a0, double sign, double sweepDeg, double radius, double heightM)
    {
        const int n = 72;                                           // 5-degree samples round the whole circle
        var ok = new bool[n];
        for (int k = 0; k < n; k++)
        {
            double a = a0 + sign * 2 * System.Math.PI * k / n;
            var p = centre + new Vec2(System.Math.Cos(a), System.Math.Sin(a)) * radius;
            ok[k] = Reachable(p, heightM) && map.InArea(p) && (p - map.Pilot).Length <= map.MaxDistanceFromPilotM - 10;
        }
        if (ok.All(x => x)) return (a0, sweepDeg);                 // nothing in the way: the whole sweep, even several turns
        int bestStart = 0, bestLen = 0;
        for (int st = 0; st < n; st++)
        {
            if (!ok[st] || ok[(st - 1 + n) % n]) continue;           // runs start after a blocked sample
            int len = 0;
            while (len < n && ok[(st + len) % n]) len++;
            // on a tie, prefer the stretch that includes the near side (sample 0, where the drone arrives)
            bool near = st == 0 || st + len > n;
            if (len > bestLen || (len == bestLen && near)) { bestLen = len; bestStart = st; }
        }
        // a run of k samples spans (k - 1) steps of 5 degrees
        double length = System.Math.Min(sweepDeg, System.Math.Max(0, (bestLen - 1) * 5.0));
        return (a0 + sign * 2 * System.Math.PI * bestStart / n, length);
    }

    private bool Reachable(Vec2 p, double heightM)
    {
        if (fence is null) return true;
        var e = fence.Evaluate(p.ToVec3(-heightM));
        return e.ViolatedNoFlyZone is null && e.NoFlyMargin >= limits.GeofenceMargin + 3;
    }

    /// <summary>A route's steps in words for the operator ("orbit copse, goto farmhouse"), from the map's names.</summary>
    private string Describe(IEnumerable<IntentStep> steps)
    {
        var parts = steps.Select(s =>
        {
            string act = (s.Action ?? "").Trim().ToLowerInvariant();
            string? what = s.Place is string p ? map.FindPlace(p)?.Name ?? p
                : s.Road is string r ? map.FindRoad(r)?.Name ?? r
                : s.Subject is string sb ? map.FindSubject(sb)?.Name ?? sb
                : s.LookAt is string la ? map.FindPlace(la)?.Name ?? map.FindSubject(la)?.Name ?? la
                : null;
            return what is null ? act : $"{act} {what}";
        }).Where(x => x.Length > 0).ToList();
        // consecutive repeats once ("goto copse, goto copse" from a split orbit)
        var kept = parts.Where((x, i) => i == 0 || x != parts[i - 1]).ToList();
        return kept.Count == 0 ? "route drawn from the brief" : string.Join(", ", kept);
    }

    public const double DefaultHeightM = 30;
    public const double MinHeightM = 5;
    /// <summary>Height and speed of an orbit of a place, and of a road run, when the step gives none.</summary>
    public const double OrbitHeightM = 40, OrbitSpeedMps = 5, RoadHeightM = 25, RoadSpeedMps = 6;
    /// <summary>Distance kept from a building's footprint when the model only names the building.</summary>
    public const double BuildingStandoffM = 20;

    /// <summary>"next-corner" and the ways a model writes it: the first road corner ahead of the subject, chosen in flight.</summary>
    public static bool IsNextCorner(string key) =>
        System.Text.RegularExpressions.Regex.IsMatch(key.Trim(), @"^(next|first|nearest)[- _]?(road[- _]?)?(corner|curve|bend|turn)$|^(prossima|prima)[- _]?curva$", System.Text.RegularExpressions.RegexOptions.IgnoreCase);

    private static string RoadNotPlace(string road) =>
        $"'{road}' is a road, not a place: to fly over it use {{\"action\":\"alongRoad\",\"road\":\"{road}\"}} (one alongRoad is the whole lap of a loop road); to film something on it, use lookAt with a place or subject";

    public CompiledPlan Compile(MissionIntent intent, Vec3 start, OperatingCategory category = OperatingCategory.OpenA3, string? prompt = null)
    {
        var problems = new List<IntentProblem>();
        var notes = new List<string>();
        var segments = new List<ShotSegment>();
        var routes = new List<CompiledRoute>();
        var targets = new Dictionary<string, RecordTarget>();
        var route = new List<Waypoint>();
        var routeSteps = new List<int>();
        Vec3 routeStart = start;
        string? presetSubject = null;
        var cur = start;
        double ceiling = map.CeilingM;
        bool startKnown = true;          // false after a shot on a moving subject: the drone is wherever the subject went
        double? transit = null;          // set on the route being built when it starts from an unknown position
        IntentStep[] allSteps = [];

        SegmentTrigger? routeUntil = null;   // a wait: the route segment ends on this event

        void CloseRoute()
        {
            if (route.Count == 0) return;
            routes.Add(new CompiledRoute(segments.Count, routeStart, routeSteps.ToArray(), startKnown));
            segments.Add(new ShotSegment { Preset = ShotPreset.Route, TransitionS = 0, Description = Describe(routeSteps.Where(k => k < allSteps.Length).Select(k => allSteps[k])), Waypoints = route.ToArray(), TransitHeightM = transit, Until = routeUntil });
            routeUntil = null;
            route.Clear();
            routeSteps.Clear();
            startKnown = true;
            transit = null;
        }

        /// <summary>
        /// After a shot on a moving subject: the next route starts from an unknown position. Guess: the point of the
        /// subject's route nearest the drone (the brief knows the route, not where the subject will be).
        /// </summary>
        void AfterSubjectShot(MapSubject subj, double heightM)
        {
            cur = subj.NearestOnRoute(cur.Horizontal).ToVec3(-heightM);
            startKnown = false;
        }

        double Height(double? h, double def, int i)
        {
            double v = h ?? def;
            double c = System.Math.Clamp(v, MinHeightM, ceiling);
            if (h is not null && System.Math.Abs(c - v) > 0.01) notes.Add($"step {i + 1}: height {v:0} m clamped to {c:0} m");
            return c;
        }
        double Speed(double? v, double def) => System.Math.Clamp(v ?? def, 1, map.MaxSpeedMps);

        /// <summary>
        /// Height and speed of point <paramref name="k"/> of <paramref name="n"/> on a step that varies them: evenly to
        /// toHeightM (a spiral), or a different value at every point inside a range (spread with the golden ratio, so
        /// neighbours differ and the whole range is used, the same plan every time).
        /// </summary>
        (double Height, double Speed) Varied(IntentStep s, double h, double sp, int k, int n, int step)
        {
            static double Spread(int k, double phase) { double u = 0.5 + phase + k * 0.6180339887; return u - System.Math.Floor(u); }
            double hk = h, sk = sp;
            if (s.ToHeightM is double to) hk = h + (Height(to, h, step) - h) * k / System.Math.Max(1, n);
            else if (s.HeightRangeM is [double lo, double hi] && System.Math.Abs(hi - lo) >= 1)
                hk = Height(System.Math.Min(lo, hi) + Spread(k, 0) * System.Math.Abs(hi - lo), h, step);
            if (s.SpeedRangeMps is [double slo, double shi] && System.Math.Abs(shi - slo) >= 0.5)
                sk = Speed(System.Math.Min(slo, shi) + Spread(k, 0.37) * System.Math.Abs(shi - slo), sp);
            return (System.Math.Round(hk), System.Math.Round(sk, 1));
        }

        string? Target(string? key, int i)
        {
            if (key is null) return null;
            if (map.FindSubject(key) is { } s)
            {
                if (!s.Involved) { problems.Add(new(i, $"'{s.Id}' is not part of the shoot: never film them (choose an involved subject or a place)")); return null; }
                targets.TryAdd(s.Id, new RecordTarget { Id = s.Id, Name = s.Name, SubjectId = s.Id });
                return s.Id;
            }
            if (map.FindPlace(key) is { } p)
            {
                targets.TryAdd(p.Id, new RecordTarget { Id = p.Id, Name = p.Name, North = p.At.X, East = p.At.Y, HeightM = p.AimHeightM });
                return p.Id;
            }
            // looking "at the road" while flying it is the default anyway: the camera looks ahead along the route
            if (map.FindRoad(key) is { } road)
            {
                notes.Add($"step {i + 1}: lookAt '{road.Id}' is a road, not a point; the camera looks ahead along the route");
                return null;
            }
            problems.Add(new(i, $"unknown place or subject '{key}' for lookAt (did you mean {string.Join(", ", map.Suggest(key))}?)"));
            return null;
        }

        Vec2 InSight(Vec2 p, int i)
        {
            double max = map.MaxDistanceFromPilotM - 10;
            var d = p - map.Pilot;
            if (d.Length <= max || d.Length > max + 60) return p;    // well beyond: leave it to the checks (and the model)
            notes.Add($"step {i + 1}: point pulled {d.Length - max:0} m closer to stay within sight of the pilot");
            return map.Pilot + d * (max / d.Length);
        }

        /// <summary>Where a step puts the drone (horizontal), from a place (with optional bearing and distance) or N/E.</summary>
        Vec2? Where(IntentStep s, int i, out MapPlace? place)
        {
            if (WhereRaw(s, i, out place) is not Vec2 raw) return null;
            var v = InSight(raw, i);
            // pulled towards the pilot into a zone (the stand-off in front of a tower): keep going towards the pilot until clear
            double h = s.HeightM ?? DefaultHeightM;
            var toPilot = map.Pilot - v;
            if ((v - raw).Length > 0.01 && !Reachable(v, h) && toPilot.Length > 1) v = Clear(v, toPilot / toPilot.Length, h, i, notes);
            return v;
        }

        Vec2? WhereRaw(IntentStep s, int i, out MapPlace? place)
        {
            place = null;
            if (s.Place is string key)
            {
                place = map.FindPlace(key);
                if (place is null)
                {
                    if (map.FindRoad(key) is { } road) { problems.Add(new(i, RoadNotPlace(road.Id))); return null; }
                    problems.Add(new(i, $"unknown place '{key}' (did you mean {string.Join(", ", map.Suggest(key))}?)"));
                    return null;
                }
                double hh = s.HeightM ?? DefaultHeightM;
                if (s.BearingDeg is double b)
                {
                    double d = s.DistanceM ?? place.RadiusM + BuildingStandoffM;
                    if (place.IsBuilding && d < place.RadiusM + 10) { notes.Add($"step {i + 1}: {d:0} m from {place.Name} is inside or against it; kept {place.RadiusM + BuildingStandoffM:0} m"); d = place.RadiusM + BuildingStandoffM; }
                    return Clear(place.At + Dir(b) * d, Dir(b), hh, i, notes);
                }
                if (place.IsBuilding)
                {
                    // never into a building: stop short of it, on the side the drone comes from
                    var from = cur.Horizontal - place.At;
                    var u = from.Length > 1 ? from / from.Length : new Vec2(-1, 0);
                    notes.Add($"step {i + 1}: {place.Name} is a building; the drone stops {place.RadiusM + BuildingStandoffM:0} m from its centre");
                    return Clear(place.At + u * (place.RadiusM + BuildingStandoffM), u, hh, i, notes);
                }
                // an open place in or against a no-fly zone (the farmyard round the farmhouse): stop outside the zone, on
                // the side the drone comes from
                var back = cur.Horizontal - place.At;
                return Clear(place.At, back.Length > 1 ? back / back.Length : new Vec2(-1, 0), hh, i, notes);
            }
            if (s.North is double n && s.East is double e) return new Vec2(n, e);
            return null;
        }

        CameraAim? Aim(IntentStep s) => s.CameraBearingDeg is double cb
            ? new CameraAim { BearingDeg = cb, PitchDeg = s.CameraPitchDeg ?? -10, SweepDeg = s.SweepDeg ?? 0 }
            : null;

        int lastStep = -1;
        void Add(Vec2 at, double h, double speed, int i, string? lookAt, CameraAim? cam, double hold, CameraSetup? setup, string? name)
        {
            if (route.Count == 0)
            {
                routeStart = cur;
                if (!startKnown)
                {
                    // climb, cruise above everything, descend over the destination: the climb is the drone's (TransitHeightM),
                    // the cruise ends at a waypoint above the destination, the descent is what the checks can see
                    transit = System.Math.Min(map.TransitHeightM, ceiling);
                    if (h < transit.Value - 0.5)
                    {
                        route.Add(new Waypoint { North = System.Math.Round(at.X, 1), East = System.Math.Round(at.Y, 1), HeightM = System.Math.Round(transit.Value, 1), SpeedMps = speed, TurnRadiusM = 0, Name = "transit" });
                        routeSteps.Add(i);
                        notes.Add($"step {i + 1}: after the subject shot the drone climbs to {transit:0} m, flies above everything to the destination and descends there");
                    }
                    cur = new Vec3(at.X, at.Y, -transit.Value);
                    lastStep = i;                  // no detour planning for the hop: it is flown above the obstacles
                }
            }
            // the hop into a new step: go round any no-fly zone in the way instead of straight through it
            if (i != lastStep && env is not null && (at - cur.Horizontal).Length > 5)
            {
                var path = Kite.FlightControl.Supervisor.PathPlanner.Plan(cur.Horizontal, at, System.Math.Max(h, -cur.Z), env);
                if (path.Count == 0)
                    problems.Add(new(i, "no safe route to the next step within the operating area, pilot range and no-fly zones"));
                if (path.Count > 1)
                {
                    foreach (var p in path.Take(path.Count - 1))
                    {
                        route.Add(new Waypoint { North = System.Math.Round(p.X, 1), East = System.Math.Round(p.Y, 1), HeightM = System.Math.Round(h, 1), SpeedMps = speed, Name = "detour" });
                        routeSteps.Add(i);
                    }
                    notes.Add($"step {i + 1}: route goes round a no-fly zone ({path.Count - 1} extra waypoint{(path.Count > 2 ? "s" : "")})");
                }
            }
            lastStep = i;
            route.Add(new Waypoint
            {
                North = System.Math.Round(at.X, 1), East = System.Math.Round(at.Y, 1), HeightM = System.Math.Round(h, 1), SpeedMps = speed, HoldS = hold,
                LookAt = lookAt, Camera = lookAt is null ? cam : null, CameraSetup = setup, Name = name,
            });
            routeSteps.Add(i);
            cur = new Vec3(at.X, at.Y, -h);
        }

        /// <summary>
        /// The step's end event for the plan ("until the car reaches the next corner", "for two laps"), with a maximum time:
        /// the one asked for, else a generous guess from the subject's speed on the map (the battery check counts it).
        /// </summary>
        SegmentTrigger? Until(IntentStep s, MapSubject subj, int i)
        {
            if (s.Until is not { } u) return null;
            // the speed the production gave (0 if none): else a typical one
            double speed = subj.SpeedMps > 0.5 ? subj.SpeedMps : subj.Kind switch { "car" => 10, "bike" or "bicycle" => 6, _ => 1.4 };
            // where the subject is when the step starts is not known: at worst it has just passed the point, and needs a
            // whole lap (a loop) or the route there and back (an open route) to come round again
            double worstM = subj.RouteLengthM * (subj.RouteClosed ? 1 : 2);
            double? asked = u.MaxS ?? s.DurationS;
            double Max(double guess) => System.Math.Round(System.Math.Clamp(asked ?? guess, 10, 1800));
            if (u.SubjectReaches is string key && !string.IsNullOrWhiteSpace(key))
            {
                if (u.Laps is not null) notes.Add($"step {i + 1}: until has both a place and laps; the place is used");
                if (IsNextCorner(key))
                {
                    var corners = map.Places.Where(p => p.Kind.Contains("corner", StringComparison.OrdinalIgnoreCase)).ToArray();
                    if (corners.Length == 0) { problems.Add(new(i, "this map has no road corners: give until.subjectReaches the place the subject must reach")); return null; }
                    double span = corners.SelectMany(a => corners.Select(b => (a.At - b.At).Length)).Max();
                    return new SegmentTrigger
                    {
                        SubjectId = subj.Id, Next = true, MaxS = Max(span / speed * 1.5 + 20),
                        Points = corners.Select(c => new TriggerPoint { Name = c.Name, North = c.At.X, East = c.At.Y, RadiusM = System.Math.Max(15, c.RadiusM) }).ToArray(),
                    };
                }
                if (map.FindPlace(key) is { } place)
                    return new SegmentTrigger
                    {
                        SubjectId = subj.Id, MaxS = Max((worstM + (place.At - subj.NearestOnRoute(place.At)).Length) / speed + 30),
                        Points = [new TriggerPoint { Name = place.Name, North = place.At.X, East = place.At.Y, RadiusM = System.Math.Max(15, place.RadiusM) }],
                    };
                problems.Add(new(i, map.FindRoad(key) is { } rd
                    ? $"until.subjectReaches '{rd.Id}' is a road: give a place on it (a corner, a straight) or \"next-corner\""
                    : $"unknown place '{key}' for until.subjectReaches (did you mean {string.Join(", ", map.Suggest(key))}, or \"next-corner\"?)"));
                return null;
            }
            if (u.Laps is double laps)
            {
                if (!(laps > 0 && laps <= 20)) { problems.Add(new(i, "until.laps must be between 1 and 20")); return null; }
                // a lap of its route (a loop), else of the closed road nearest its route, at its speed, with half again as margin
                var near = subj.Route.Length > 0 ? subj.Route[0] : map.Pilot;
                var loop = subj.RouteClosed ? null : map.Roads.Where(r => r.Closed).MinBy(r => r.Points.Min(p => (p - near).Length));
                double lap = subj.RouteClosed ? subj.RouteLengthM / speed : loop is null ? 180 : loop.LengthM / speed;
                return new SegmentTrigger { SubjectId = subj.Id, Laps = laps, MaxS = Max(laps * lap * 1.5 + 20) };
            }
            problems.Add(new(i, "until needs subjectReaches (a place or \"next-corner\") or laps"));
            return null;
        }

        bool UseSubject(MapSubject s, int i)
        {
            if (!s.Involved) { problems.Add(new(i, $"'{s.Id}' is not part of the shoot: never film them")); return false; }
            if (presetSubject is not null && presetSubject != s.Id)
            {
                problems.Add(new(i, $"a plan can follow only one subject with follow/orbit/reveal/dolly; it already uses '{presetSubject}' (film '{s.Id}' with lookAt on a goto instead)"));
                return false;
            }
            presetSubject = s.Id;
            return true;
        }

        var steps = (intent.Steps ?? []).ToArray();   // a copy: steps get normalised below
        // "return home" is the plan's end, not a destination: trailing goto home-pad steps (and the holds and pans around
        // them) are dropped and the end action set, so the drone does not come down to 5 m and pan over its own pad
        {
            int keep = steps.Length;
            bool home = false;
            while (keep > 0)
            {
                var st = steps[keep - 1];
                string act = (st.Action ?? "").Trim().ToLowerInvariant();
                bool isHome = act is "goto" or "reveal" && map.FindPlace(st.Place)?.Id == "home-pad";
                if (!isHome && act is not ("hold" or "pan")) break;
                home |= isHome;
                keep--;
            }
            if (home)
            {
                notes.Add($"{steps.Length - keep} final step{(steps.Length - keep == 1 ? "" : "s")} to the home pad replaced by the end action 'return home'");
                steps = steps.Take(keep).ToArray();
                intent = intent with { End = "returnHome" };
            }
        }
        allSteps = steps;
        if (steps.Length > IntentJson.MaxSteps)
        {
            problems.Add(new(-1, $"the plan has {steps.Length} steps: use at most {IntentJson.MaxSteps}, one per move, without repeating steps"));
            steps = steps.Take(IntentJson.MaxSteps).ToArray();
        }
        for (int i = 0; i < steps.Length; i++)
        {
            var s = steps[i];
            // "un giro sopra il loop": an orbit of a road is a lap of the road, flown along it (the model often writes
            // orbit for any "giro"); a circle round a 600 m loop of road would be nonsense
            if ((s.Action ?? "").Trim().ToLowerInvariant() == "orbit" && s.Subject is null && s.Place is string rp
                && map.FindPlace(rp) is null && map.FindRoad(rp) is { } lapRoad)
            {
                notes.Add($"step {i + 1}: '{lapRoad.Id}' is a road: its lap is flown along the road (alongRoad), not as a circle");
                if (s.Degrees is double dg && System.Math.Abs(dg) > 400)
                    notes.Add($"step {i + 1}: one run along the road; several laps of a road are not drawn yet");
                s = s with { Action = "alongRoad", Road = lapRoad.Id, Place = null, Degrees = null, RadiusM = null };
                steps[i] = s;
            }
            var look = ToSetup(s.Look, i, problems);
            if (ToZoom(s, i, problems) is { } zm) look = (look ?? new CameraSetup()) with { Zoom = zm };
            switch ((s.Action ?? "").Trim().ToLowerInvariant())
            {
                case "goto" when s.Overhead == true && map.FindPlace(s.Place) is { } over:
                {
                    // "dall'alto": right above the place's centre, clear of what stands there, camera straight down on it
                    double clear = over.HeightM + 15;
                    double h = Height(s.HeightM ?? System.Math.Max(OrbitHeightM, clear), OrbitHeightM, i);
                    if (h < clear) { notes.Add($"step {i + 1}: {h:0} m is too low over {over.Name} ({over.HeightM:0} m tall); raised to {clear:0} m"); h = Height(clear, clear, i); }
                    notes.Add($"step {i + 1}: right above {over.Name} at {h:0} m, camera straight down");
                    Add(InSight(over.At, i), h, Speed(s.SpeedMps, 6), i, Target(over.Id, i), null, s.HoldS ?? s.DurationS ?? 10, look, $"above {over.Name}");
                    break;
                }
                case "goto":
                {
                    var at = Where(s, i, out var place);
                    if (at is null) { if (s.Place is null) problems.Add(new(i, "goto needs a place (or north and east)")); break; }
                    // going to a building (or to a place the drone has to stop short of): film it unless told otherwise
                    string? lookAt = Target(s.LookAt, i);
                    if (lookAt is null && s.CameraBearingDeg is null && place is not null && (place.IsBuilding || (at.Value - place.At).Length > 5))
                        lookAt = Target(place.Id, i);
                    Add(at.Value, Height(s.HeightM, cur.Z < -1 ? -cur.Z : DefaultHeightM, i), Speed(s.SpeedMps, 6), i, lookAt, Aim(s), s.HoldS ?? 0, look, place?.Name);
                    break;
                }
                case "orbit":
                {
                    if (s.Subject is not null && map.FindSubject(s.Subject) is { } subj)
                    {
                        if (!UseSubject(subj, i)) break;
                        CloseRoute();
                        if (s.HeightRangeM is not null || s.SpeedRangeMps is not null || s.ToHeightM is not null)
                            notes.Add($"step {i + 1}: an orbit of a moving subject keeps one height and speed (varying them works on orbits of places and on roads)");
                        double r = System.Math.Max(8, s.RadiusM ?? 20), sp = Speed(s.SpeedMps, 4);
                        double degPerS = sp / r * MathUtil.Rad2Deg;
                        double deg = System.Math.Abs(s.Degrees ?? 360);
                        var orbitUntil = Until(s, subj, i);
                        segments.Add(new ShotSegment
                        {
                            Preset = ShotPreset.Orbit, DurationS = orbitUntil is null ? s.DurationS ?? deg / degPerS : 0, CameraSetup = look, Until = orbitUntil,
                            Parameters = new ShotParameters { OrbitRadiusM = r, HeightM = Height(s.HeightM, 12, i), OrbitSpeedDegPerSec = degPerS, Clockwise = s.Clockwise ?? true },
                        });
                        AfterSubjectShot(subj, Height(s.HeightM, 12, i));
                        break;
                    }
                    if (s.Subject is not null) { problems.Add(new(i, $"unknown subject '{s.Subject}' (did you mean {string.Join(", ", map.Suggest(s.Subject))}?)")); break; }
                    MapPlace? centre = s.Place is null ? null : map.FindPlace(s.Place);
                    if (s.Place is not null && centre is null && map.FindRoad(s.Place) is { } rd) { problems.Add(new(i, RoadNotPlace(rd.Id))); break; }
                    if (s.Place is not null && centre is null) { problems.Add(new(i, $"unknown place '{s.Place}' (did you mean {string.Join(", ", map.Suggest(s.Place))}?)")); break; }
                    Vec2? c = centre?.At ?? (s.North is double n && s.East is double e ? new Vec2(n, e) : null);
                    if (c is null) { problems.Add(new(i, "orbit needs a place, a subject, or north and east")); break; }
                    // around a building the circle must clear its footprint; over open ground any circle will do
                    double minR = centre is { IsBuilding: true } ? centre.RadiusM + 15 : 10;
                    double radius = s.RadiusM ?? (centre is { IsBuilding: true } ? centre.RadiusM + 25 : System.Math.Clamp((centre?.RadiusM ?? 0) + 25, 30, 80));
                    if (radius < minR) { notes.Add($"step {i + 1}: orbit radius {radius:0} m too tight for {centre?.Name ?? "the point"}; widened to {minR:0} m"); radius = minR; }
                    double h = Height(s.HeightM, OrbitHeightM, i);
                    double sweep = System.Math.Clamp(System.Math.Abs(s.Degrees ?? 360), 30, 720);
                    int n0 = System.Math.Max(4, (int)System.Math.Ceiling(sweep / 30));
                    double sign = (s.Clockwise ?? true) ? 1 : -1;
                    var away = cur.Horizontal - c.Value;
                    double a0 = away.Length > 1 ? System.Math.Atan2(away.Y, away.X) : 0;   // start on the side the drone comes from
                    // Fly the part of the circle that is legal, as a pilot would: for radii from the requested one upwards,
                    // find the longest stretch (5-degree samples, starting on the near side) that is clear of the no-fly
                    // zones, inside the area and within line of sight of the pilot. The smallest radius that allows the
                    // whole sweep wins; otherwise the longest stretch, with a note. Under 60 degrees the orbit is refused.
                    double r0 = radius;
                    var arc = BestArc(c.Value, a0, sign, sweep, radius, h);
                    for (double rr = radius + 5; rr <= r0 + 100 && arc.Length < sweep - 1e-6; rr += 5)
                    {
                        var cand = BestArc(c.Value, a0, sign, sweep, rr, h);
                        if (cand.Length > arc.Length + 1e-6) { arc = cand; radius = rr; }
                    }
                    if (arc.Length < 60)
                    {
                        problems.Add(new(i, $"an orbit of {centre?.Name ?? "this point"} is not possible here: the circle runs into no-fly zones, out of the area or beyond {map.MaxDistanceFromPilotM:0} m from the pilot. Film it from a goto with lookAt, or orbit something else"));
                        break;
                    }
                    if (radius > r0) notes.Add($"step {i + 1}: orbit widened to {radius:0} m to keep clear of a no-fly zone");
                    if (arc.Length < sweep - 1e-6)
                        notes.Add($"step {i + 1}: orbit of {centre?.Name ?? "the point"} limited to {arc.Length:0} degrees on the reachable side (the rest is in a no-fly zone, out of the area or out of the pilot's sight)");
                    a0 = arc.Start;
                    sweep = arc.Length;
                    // fly the arc from whichever end is nearer the drone
                    var pStart = c.Value + Dir(a0 * MathUtil.Rad2Deg) * radius;
                    double aEnd = a0 + sign * sweep * MathUtil.Deg2Rad;
                    var pEnd = c.Value + Dir(aEnd * MathUtil.Rad2Deg) * radius;
                    if (sweep < 359 && (pEnd - cur.Horizontal).Length < (pStart - cur.Horizontal).Length) { a0 = aEnd; sign = -sign; }
                    n0 = System.Math.Max(2, (int)System.Math.Ceiling(sweep / 30));
                    string? tgt = centre is not null ? Target(centre.Id, i) : null;
                    if (s.LookAt is not null) tgt = Target(s.LookAt, i);
                    double sp2 = Speed(s.SpeedMps, OrbitSpeedMps);
                    for (int k = 0; k <= n0; k++)
                    {
                        double a = a0 + sign * sweep * MathUtil.Deg2Rad * k / n0;
                        var (hk, sk) = Varied(s, h, sp2, k, n0, i);
                        Add(c.Value + new Vec2(System.Math.Cos(a), System.Math.Sin(a)) * radius, hk, sk, i, tgt, null, 0, look, k == 0 ? $"orbit {centre?.Name ?? "point"}" : null);
                    }
                    break;
                }
                case "alongroad":
                {
                    var road = map.FindRoad(s.Road ?? s.Place);
                    if (road is null) { problems.Add(new(i, $"unknown road '{s.Road}' (roads: {string.Join(", ", map.Roads.Select(r => r.Id))})")); break; }
                    var pts = RoadRun(road, s.From, s.To, cur.Horizontal, i, problems);
                    if (pts.Count == 0) break;
                    double h = Height(s.HeightM, RoadHeightM, i), sp = Speed(s.SpeedMps, RoadSpeedMps);
                    string? tgt = Target(s.LookAt, i);
                    for (int k = 0; k < pts.Count; k++)
                    {
                        var (hk, sk) = Varied(s, h, sp, k, System.Math.Max(1, pts.Count - 1), i);
                        Add(pts[k], hk, sk, i, tgt, Aim(s), 0, look, null);
                    }
                    break;
                }
                case "follow":
                case "dolly":
                case "reveal" when s.Subject is not null:
                {
                    var subj = map.FindSubject(s.Subject);
                    if (subj is null) { problems.Add(new(i, $"{s.Action} needs an involved subject: unknown '{s.Subject}' (subjects: {string.Join(", ", map.Subjects.Where(x => x.Involved).Select(x => x.Id))})")); break; }
                    if (!UseSubject(subj, i)) break;
                    CloseRoute();
                    string action = s.Action!.Trim().ToLowerInvariant();
                    var seg = action switch
                    {
                        "follow" => new ShotSegment
                        {
                            Preset = ShotPreset.Follow, DurationS = s.DurationS ?? 30,
                            Parameters = new ShotParameters
                            {
                                DistanceM = System.Math.Clamp(s.DistanceM ?? 15, 5, 80), HeightM = Height(s.HeightM, 12, i),
                                AngleDeg = (s.Side ?? "behind").ToLowerInvariant() switch { "right" => 90, "front" => 0, "left" => 270, _ => 180 },
                            },
                        },
                        // the move's own length plus a few seconds at the end: "until done" never ends on a moving subject
                        "dolly" => new ShotSegment
                        {
                            Preset = ShotPreset.Dolly,
                            DurationS = s.DurationS ?? System.Math.Round(System.Math.Abs(System.Math.Clamp(s.DistanceM ?? 40, 5, 150) - System.Math.Clamp(s.RadiusM ?? 12, 5, 150)) / Speed(s.SpeedMps, 2) + 5),
                            Parameters = new ShotParameters
                            {
                                DollyStartDistanceM = System.Math.Clamp(s.DistanceM ?? 40, 5, 150), DollyEndDistanceM = System.Math.Clamp(s.RadiusM ?? 12, 5, 150),
                                DollySpeedMps = Speed(s.SpeedMps, 2), HeightM = Height(s.HeightM, 10, i),
                            },
                        },
                        _ => new ShotSegment
                        {
                            Preset = ShotPreset.Reveal, DurationS = s.DurationS ?? 25,
                            Parameters = new ShotParameters
                            {
                                DistanceM = 12, RevealStartHeightM = 6, RevealEndHeightM = Height(s.HeightM, 45, i),
                                RevealPullbackM = System.Math.Clamp(s.DistanceM ?? 40, 10, 150), RevealStartPitchDeg = -40, RevealEndPitchDeg = -5,
                            },
                        },
                    };
                    if (s.Until is not null && action is "follow" && Until(s, subj, i) is { } trig)
                        seg = seg with { Until = trig, DurationS = 0 };
                    else if (s.Until is not null)
                        notes.Add($"step {i + 1}: until works on follow, orbit of a subject and wait; this {action} keeps its own length");
                    segments.Add(seg with { CameraSetup = look });
                    AfterSubjectShot(subj, seg.Parameters.HeightM);
                    break;
                }
                case "reveal":
                {
                    // reveal of a place: start close and low, pull back and up, camera on the place
                    var place = map.FindPlace(s.Place);
                    if (place is null) { problems.Add(new(i, s.Place is null ? "reveal needs a place or a subject" : $"unknown place '{s.Place}' (did you mean {string.Join(", ", map.Suggest(s.Place))}?)")); break; }
                    var from = cur.Horizontal - place.At;
                    double b = s.BearingDeg ?? (from.Length > 1 ? System.Math.Atan2(from.Y, from.X) * MathUtil.Rad2Deg : 180);
                    double r0 = place.RadiusM + (place.IsBuilding ? BuildingStandoffM : 10);
                    double r1 = r0 + System.Math.Clamp(s.DistanceM ?? 80, 20, 250);
                    string? tgt = Target(place.Id, i);
                    double h0 = Height(null, place.IsBuilding ? System.Math.Max(10, System.Math.Min(place.HeightM * 0.3, 25)) : 8, i);
                    var p0 = Clear(place.At + Dir(b) * r0, Dir(b), h0, i, notes);
                    // the pull-back keeps its length from wherever the start had to be
                    var p1 = Clear(p0 + Dir(b) * (r1 - r0), Dir(b), Height(s.HeightM, 60, i), i, notes);
                    Add(p0, h0, Speed(null, 5), i, tgt, null, 2, look, $"reveal {place.Name}");
                    Add(p1, Height(s.HeightM, 60, i), Speed(s.SpeedMps, 3), i, tgt, null, 0, look, null);
                    break;
                }
                case "hold":
                {
                    double d = s.DurationS ?? s.HoldS ?? 10;
                    // a look or zoom on the hover applies to it (a zoom then plays while hovering)
                    if (route.Count > 0) route[^1] = route[^1] with { HoldS = route[^1].HoldS + d, CameraSetup = look is null ? route[^1].CameraSetup : CameraSetup.Chain(route[^1].CameraSetup, look) };
                    else
                    {
                        CloseRoute();
                        segments.Add(new ShotSegment { Preset = ShotPreset.Hold, DurationS = d, TransitionS = 0, CameraSetup = look });
                    }
                    break;
                }
                case "wait":
                {
                    // hover (where the drone is, or at a place) with the camera on the subject until the event: the next
                    // step starts when it happens. The camera keeps the subject so the tracker can tell when it does.
                    var subj = map.FindSubject(s.Subject ?? s.LookAt);
                    if (subj is null) { problems.Add(new(i, $"wait needs the subject it waits for (subjects: {string.Join(", ", map.Subjects.Where(x => x.Involved).Select(x => x.Id))})")); break; }
                    if (s.Until is null) { problems.Add(new(i, "wait needs until: {\"subjectReaches\": place or \"next-corner\"} or {\"laps\": n}")); break; }
                    var trig = Until(s, subj, i);
                    string? tgt = Target(subj.Id, i);
                    if (trig is null || tgt is null) break;
                    Vec2 at = cur.Horizontal;
                    MapPlace? wplace = null;
                    if (s.Place is not null || s.North is not null) { if (Where(s, i, out wplace) is Vec2 w) at = w; else break; }
                    CloseRoute();
                    Add(at, Height(s.HeightM, cur.Z < -1 ? -cur.Z : DefaultHeightM, i), Speed(s.SpeedMps, 6), i, tgt, null, trig.MaxS, look, wplace is null ? "wait" : $"wait at {wplace.Name}");
                    routeUntil = trig;
                    CloseRoute();
                    break;
                }
                case "pan":
                {
                    var aim = new CameraAim { BearingDeg = s.CameraBearingDeg ?? 0, PitchDeg = s.CameraPitchDeg ?? -10, SweepDeg = s.SweepDeg ?? 360 };
                    double d = s.DurationS ?? 15;
                    if (route.Count == 0) Add(cur.Horizontal, Height(s.HeightM, cur.Z < -1 ? -cur.Z : DefaultHeightM, i), 4, i, null, aim, d, look, "pan");
                    else route[^1] = route[^1] with { HoldS = route[^1].HoldS + d, Camera = aim, LookAt = null, CameraSetup = look ?? route[^1].CameraSetup };
                    break;
                }
                default:
                    problems.Add(new(i, $"unknown action '{s.Action}' (use goto, orbit, alongRoad, follow, reveal, dolly, hold, pan, wait)"));
                    break;
            }
        }
        CloseRoute();
        if (segments.Count == 0 && (intent.Questions?.Length ?? 0) == 0 && !problems.Any(p => p.Step >= 0)) problems.Add(new(-1, "the plan has no steps"));

        var end = (intent.End ?? "returnHome").Trim().ToLowerInvariant() switch
        {
            "hold" => PlanEndAction.Hold,
            "land" => PlanEndAction.Land,
            _ => PlanEndAction.ReturnHome,
        };
        var plan = new ShotPlan
        {
            Name = Shorten(intent.Summary) ?? "plan from the brief",
            Prompt = prompt,
            SubjectId = presetSubject ?? targets.Values.FirstOrDefault(t => t.SubjectId is not null)?.SubjectId,
            Segments = segments.ToArray(),
            Targets = targets.Count > 0 ? targets.Values.ToArray() : null,
            EndAction = end,
            Category = category,
            IndependentCamera = true,
            CameraSetup = ToSetup(intent.Look, -1, problems),
        };
        return new CompiledPlan(plan, problems, notes, routes);
    }

    private static Vec2 Dir(double bearingDeg) => new(System.Math.Cos(bearingDeg * MathUtil.Deg2Rad), System.Math.Sin(bearingDeg * MathUtil.Deg2Rad));

    private static string? Shorten(string? s) => string.IsNullOrWhiteSpace(s) ? null : s.Length <= 80 ? s.Trim() : s[..77].Trim() + "...";

    /// <summary>
    /// The part of a road between the points nearest two places (or the whole road; a loop starts at the point nearest
    /// the drone and goes once round), as waypoints no closer than 15 m.
    /// </summary>
    private List<Vec2> RoadRun(MapRoad road, string? fromKey, string? toKey, Vec2 drone, int step, List<IntentProblem> problems)
    {
        var pts = road.Points.ToList();
        if (road.Closed) pts.Add(pts[0]);
        var cum = new double[pts.Count];
        for (int k = 1; k < pts.Count; k++) cum[k] = cum[k - 1] + (pts[k] - pts[k - 1]).Length;
        double total = cum[^1];

        double Project(Vec2 p)
        {
            double best = 0, bestD = double.MaxValue;
            for (int k = 1; k < pts.Count; k++)
            {
                var a = pts[k - 1]; var d = pts[k] - a;
                double t = d.LengthSquared > 0 ? MathUtil.Clamp01(Vec2.Dot(p - a, d) / d.LengthSquared) : 0;
                double dist = (a + d * t - p).Length;
                if (dist < bestD) { bestD = dist; best = cum[k - 1] + t * d.Length; }
            }
            return best;
        }
        Vec2 At(double s)
        {
            s = road.Closed ? ((s % total) + total) % total : MathUtil.Clamp(s, 0, total);
            for (int k = 1; k < pts.Count; k++)
                if (cum[k] >= s) { double t = (s - cum[k - 1]) / System.Math.Max(1e-9, cum[k] - cum[k - 1]); return pts[k - 1] + (pts[k] - pts[k - 1]) * t; }
            return pts[^1];
        }
        double? PlaceS(string? key)
        {
            if (key is null) return null;
            if (map.FindPlace(key) is { } p) return Project(p.At);
            problems.Add(new(step, $"unknown place '{key}' on the road (did you mean {string.Join(", ", map.Suggest(key))}?)"));
            return null;
        }

        double s0 = PlaceS(fromKey) ?? Project(drone);
        double s1 = PlaceS(toKey) ?? (road.Closed ? s0 + total : (System.Math.Abs(s0) < total / 2 ? total : 0));
        if (road.Closed && s1 <= s0) s1 += total;
        double len = System.Math.Abs(s1 - s0);
        int n = System.Math.Clamp((int)System.Math.Ceiling(len / 25), 1, 40);
        var outp = new List<Vec2>();
        for (int k = 0; k <= n; k++)
        {
            var p = At(s0 + (s1 - s0) * k / n);
            if (outp.Count == 0 || (p - outp[^1]).Length >= 15) outp.Add(p);
        }
        return outp;
    }

    /// <summary>Common names of the formats ("4K", "1080p", "Full HD", "3840×2160") as WIDTHxHEIGHT; anything else unchanged.</summary>
    public static string? Resolution(string? r)
    {
        if (r is null) return null;
        string t = r.Trim().ToLowerInvariant().Replace(" ", "").Replace('×', 'x').Replace('*', 'x');
        return t switch
        {
            "4k" or "uhd" or "4kuhd" or "uhd4k" or "2160p" or "2160" => "3840x2160",
            "1080p" or "1080" or "fullhd" or "fhd" or "hd1080" => "1920x1080",
            _ => System.Text.RegularExpressions.Regex.IsMatch(t, @"^\d{3,4}x\d{3,4}$") ? t : r,
        };
    }

    /// <summary>The step's zoom move; contradictions and impossible values come back as problems.</summary>
    private static ZoomMove? ToZoom(IntentStep s, int step, List<IntentProblem> problems)
    {
        if (s.Zoom is not { } z) return null;
        bool vertigo = z.Vertigo == true;
        int kinds = (z.ToMm is not null ? 1 : 0) + (z.ToSize is not null ? 1 : 0) + (vertigo ? 1 : 0);
        if (kinds == 0) { problems.Add(new(step, "zoom needs toMm (a focal length), toSize (the subject's height in the frame) or vertigo")); return null; }
        if (kinds > 1) { problems.Add(new(step, "zoom: give only one of toMm, toSize or vertigo")); return null; }
        if (vertigo && (s.Action ?? "").Trim().ToLowerInvariant() != "dolly")
        {
            problems.Add(new(step, "vertigo (the dolly zoom) needs a move towards or away from a subject: use it on a dolly step"));
            return null;
        }
        double? Size(double? v, string what)
        {
            if (v is not double x) return null;
            if (x > 1 && x <= 100) x /= 100;                    // "60" meant 60 %
            if (x <= 0 || x > 1) { problems.Add(new(step, $"zoom {what} is a fraction of the frame height (0.5 = half)")); return null; }
            return x;
        }
        double? Mm(double? v, string what)
        {
            if (v is not double x) return null;
            if (x < 5 || x > 2000) { problems.Add(new(step, $"zoom {what} {x:0} mm is not a focal length")); return null; }
            return x;
        }
        double? d = z.DurationS is double dd && dd > 0 ? dd : null;
        return new ZoomMove
        {
            FromMm = Mm(z.FromMm, "fromMm"), ToMm = Mm(z.ToMm, "toMm"),
            FromSubjectHeight = Size(z.FromSize, "fromSize"), ToSubjectHeight = Size(z.ToSize, "toSize"),
            KeepSize = vertigo, StartS = System.Math.Max(0, z.StartS ?? 0), DurationS = d,
        };
    }

    /// <summary>The model's look as a camera setup; unknown words come back as problems.</summary>
    private static CameraSetup? ToSetup(IntentLook? l, int step, List<IntentProblem> problems)
    {
        if (l is null) return null;
        T? Parse<T>(string? v, string what) where T : struct, Enum
        {
            if (v is null) return null;
            if (Enum.TryParse<T>(v.Replace("-", "").Replace(" ", ""), true, out var r)) return r;
            problems.Add(new(step, $"unknown {what} '{v}'"));
            return null;
        }
        var settings = new CameraSettings
        {
            Resolution = Resolution(l.Resolution), FrameRate = l.FrameRate, Profile = Parse<PictureProfile>(l.Profile, "profile"),
            Exposure = Parse<ExposureMode>(l.Exposure, "exposure mode"), ShutterAngleDeg = l.ShutterAngleDeg, Aperture = l.Aperture,
            IsoMax = l.IsoMax, Nd = l.Nd, WhiteBalanceK = l.WhiteBalanceK, Focus = Parse<FocusMode>(l.Focus, "focus mode"), FocalLengthMm = l.FocalLengthMm,
        };
        Framing? framing = l.SubjectX is null && l.SubjectY is null && l.SubjectHeight is null && l.LeadRoom is null ? null
            : new Framing { SubjectX = l.SubjectX, SubjectY = l.SubjectY, SubjectHeight = l.SubjectHeight, LeadRoom = l.LeadRoom };
        bool empty = settings == new CameraSettings();
        return empty && framing is null ? null : new CameraSetup { Settings = empty ? null : settings, Framing = framing };
    }
}
