using System.Text.Json;
using System.Text.Json.Serialization;
using Kite.Core.Camera;

namespace Kite.Shots;

/// <summary>
/// How the director wants the subject framed. The camera operator (the vision model on the laptop) keeps the subject
/// there live: gimbal for the position, zoom for the size. Positions are -1..1 across the frame (+x right, +y down).
/// </summary>
public sealed record Framing
{
    /// <summary>Horizontal position of the subject (0.33 = right third, -0.33 = left third).</summary>
    public double? SubjectX { get; init; }
    /// <summary>Vertical position of the subject's centre (+ = lower in the frame, leaving headroom above).</summary>
    public double? SubjectY { get; init; }
    /// <summary>Subject height as a fraction of the frame height (0.25 = a quarter): the zoom keeps it there.</summary>
    public double? SubjectHeight { get; init; }
    /// <summary>Leave space ahead of the subject: it is kept on the side opposite to where it is moving.</summary>
    public bool? LeadRoom { get; init; }

    public Framing Merge(Framing? over) => over is null ? this : new()
    {
        SubjectX = over.SubjectX ?? SubjectX,
        SubjectY = over.SubjectY ?? SubjectY,
        SubjectHeight = over.SubjectHeight ?? SubjectHeight,
        LeadRoom = over.LeadRoom ?? LeadRoom,
    };
}

/// <summary>Speed profile of a <see cref="ZoomMove"/>.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<ZoomEase>))]
public enum ZoomEase
{
    /// <summary>Starts and ends gently (the default: what a camera operator does by hand).</summary>
    Smooth,
    /// <summary>Even speed from start to end.</summary>
    Linear,
}

/// <summary>
/// A zoom that changes during a segment or a route leg, played by the camera operator. Either a focal-length move
/// (<see cref="FromMm"/> to <see cref="ToMm"/>: a slow push-in on a detail, a pull-out that opens the view) or a size
/// move (<see cref="FromSubjectHeight"/> to <see cref="ToSubjectHeight"/>: the subject grows or shrinks in the frame
/// while the zoom keeps it there), or <see cref="KeepSize"/>: the subject keeps the size it has when the move starts
/// while the drone flies towards or away from it (the dolly zoom, "vertigo"). Zoom speed is even in perceived terms
/// (logarithmic). The move ends at its final value and stays there.
/// </summary>
public sealed record ZoomMove
{
    /// <summary>Focal length (35 mm-equivalent) at the start; null = where the zoom is when the move starts.</summary>
    public double? FromMm { get; init; }
    /// <summary>Focal length at the end.</summary>
    public double? ToMm { get; init; }
    /// <summary>Subject height (fraction of the frame) at the start; null = its size when the move starts.</summary>
    public double? FromSubjectHeight { get; init; }
    /// <summary>Subject height at the end.</summary>
    public double? ToSubjectHeight { get; init; }
    /// <summary>Keep the subject the size it has when the move starts (dolly zoom).</summary>
    public bool KeepSize { get; init; }
    /// <summary>
    /// Seconds after the segment starts (Dolly and Reveal: after their move starts; routes: after the leg starts, or
    /// after arriving when the waypoint has a hover). On a route, consecutive legs with the same camera setup (the legs
    /// of one step, or a route whose zoom is set on the segment) count as one: the move spans them.
    /// </summary>
    public double StartS { get; init; }
    /// <summary>
    /// Length of the move (s). Null = the whole segment or leg (route legs: along the leg, or over the hover like a
    /// pan); a segment without a duration then gets <see cref="DefaultDurationS"/>.
    /// </summary>
    public double? DurationS { get; init; }
    public ZoomEase Ease { get; init; } = ZoomEase.Smooth;

    public const double DefaultDurationS = 8;

    /// <summary>True for a move on the focal length (the zoom is set directly, not driven by the subject's size).</summary>
    [JsonIgnore] public bool IsFocal => ToMm is not null && !KeepSize && ToSubjectHeight is null;

    /// <summary>The move in a few words for the operator ("zoom to 100 mm in 12 s", "dolly zoom").</summary>
    public override string ToString()
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        string when = (StartS > 0 ? $" after {StartS.ToString("0", inv)} s" : "") + (DurationS is double d ? $" in {d.ToString("0", inv)} s" : "");
        if (KeepSize) return "dolly zoom (subject keeps its size)" + when;
        if (ToSubjectHeight is double h) return $"zoom to the subject at {(h * 100).ToString("0", inv)} % of the frame" + when;
        if (ToMm is double mm) return (FromMm is double f ? $"zoom {f.ToString("0", inv)}-" : "zoom to ") + $"{mm.ToString("0", inv)} mm" + when;
        return "zoom";
    }

    /// <summary>The eased fraction (0..1) of a move <paramref name="u"/> of the way through (u clamped to 0..1).</summary>
    public double Shape(double u)
    {
        u = System.Math.Clamp(double.IsFinite(u) ? u : 0, 0, 1);
        return Ease == ZoomEase.Linear ? u : u * u * (3 - 2 * u);
    }
}

/// <summary>
/// The director's "look" for a plan, a segment or a route leg: camera settings (format, exposure, focus, zoom,
/// profile) and framing. Set on the plan as the default and refined on segments and waypoints: fields left out keep
/// the outer value.
/// </summary>
public sealed record CameraSetup
{
    public CameraSettings? Settings { get; init; }
    public Framing? Framing { get; init; }
    /// <summary>A zoom move for this segment or leg (an inner one replaces an outer one).</summary>
    public ZoomMove? Zoom { get; init; }

    public CameraSetup Merge(CameraSetup? over) => over is null ? this : new()
    {
        Settings = Settings is null ? over.Settings : Settings.Merge(over.Settings),
        Framing = Framing is null ? over.Framing : Framing.Merge(over.Framing),
        Zoom = over.Zoom ?? Zoom,
    };

    /// <summary>Merges a chain of setups, outermost first (nulls skipped); null when all are null.</summary>
    public static CameraSetup? Chain(params CameraSetup?[] setups)
    {
        CameraSetup? r = null;
        foreach (var s in setups) if (s is not null) r = r is null ? s : r.Merge(s);
        return r;
    }
}

/// <summary>Camera-move presets. The server's large model composes them into a <see cref="ShotPlan"/>.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<ShotPreset>))]
public enum ShotPreset
{
    /// <summary>Stay at a fixed offset from the moving subject.</summary>
    Follow,
    /// <summary>Circle around the subject.</summary>
    Orbit,
    /// <summary>Move towards or away from the subject along a line.</summary>
    Dolly,
    /// <summary>Rise and pull back while tilting the camera up to reveal the landscape.</summary>
    Reveal,
    /// <summary>Hover in place, camera on the subject.</summary>
    Hold,
    /// <summary>Fly through the segment's waypoints in order, camera on each waypoint's record target.</summary>
    Route,
}

/// <summary>
/// Under which category the plan is meant to be flown. The pre-flight check applies the Open A3 distances only to
/// <see cref="OpenA3"/>; <see cref="Specific"/> means the operator holds an authorisation (or declared a standard
/// scenario) whose own limits apply instead. The fly-by-wire enforces the drone's memory in both cases.
/// </summary>
[JsonConverter(typeof(JsonStringEnumConverter<OperatingCategory>))]
public enum OperatingCategory
{
    /// <summary>Open category, subcategory A3 (privately built drone): 150 m from residential, commercial, industrial and recreational areas.</summary>
    OpenA3,
    /// <summary>Specific category, under an operational authorisation or a declared standard scenario.</summary>
    Specific,
}

/// <summary>What the laptop asks the drone to do when the plan is finished.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<PlanEndAction>))]
public enum PlanEndAction
{
    /// <summary>Leave Shot mode and hold position (default).</summary>
    Hold,
    /// <summary>Return to the home pad and land.</summary>
    ReturnHome,
    /// <summary>Land where the plan ended.</summary>
    Land,
}

/// <summary>
/// One waypoint of a <see cref="ShotPreset.Route"/> segment. Position in metres from the home pad (north, east), height
/// above the ground. The leg towards this waypoint is flown at <see cref="SpeedMps"/>.
/// </summary>
public sealed record Waypoint
{
    public double North { get; init; }
    public double East { get; init; }
    public double HeightM { get; init; } = 30;
    /// <summary>Ground speed on the leg that ends here (the fly-by-wire may impose a lower one).</summary>
    public double SpeedMps { get; init; } = 6;
    /// <summary>Hover time once the waypoint is reached.</summary>
    public double HoldS { get; init; }
    /// <summary>
    /// How the route turns here when there is no hover: null = fly through on a curve sized for the speed (the default),
    /// a radius in metres = fly through on that curve (cut back to fit the legs), 0 = stop at the waypoint, then turn.
    /// The map planner tightens a curve that would pass too close to an obstacle. See <see cref="RoutePath"/>.
    /// </summary>
    public double? TurnRadiusM { get; init; }
    /// <summary>Id of a <see cref="ShotPlan.Targets"/> entry to keep in frame on the way here; null = look ahead.</summary>
    public string? LookAt { get; init; }
    /// <summary>Record footage on the leg that ends here.</summary>
    public bool Record { get; init; } = true;
    public string? Name { get; init; }
    /// <summary>Camera direction when no <see cref="LookAt"/> target is filmed: a compass bearing, tilt and optional pan.</summary>
    public CameraAim? Camera { get; init; }
    /// <summary>Camera settings and framing on the leg that ends here (over the segment's and the plan's).</summary>
    public CameraSetup? CameraSetup { get; init; }
}

/// <summary>
/// Where the camera points on a route leg without a target: compass bearing (0 north, 90 east), tilt (0 horizon,
/// -90 straight down) and an optional pan. The pan runs during the waypoint's hover, or along the leg when there is no
/// hover: +360 is a full clockwise turn. With <see cref="ShotPlan.IndependentCamera"/> the gimbal does the work and the
/// nose keeps following the route; otherwise the whole drone turns.
/// </summary>
public sealed record CameraAim
{
    public double BearingDeg { get; init; }
    public double PitchDeg { get; init; } = -10;
    public double SweepDeg { get; init; }
}

/// <summary>
/// Something to film: a tracked subject (<see cref="SubjectId"/>, e.g. "red-car") or a fixed point of interest
/// (north, east, height above the ground: a building top, a fountain, a stage).
/// </summary>
public sealed record RecordTarget
{
    public required string Id { get; init; }
    public string? Name { get; init; }
    /// <summary>Tracker id of a moving subject; null = fixed point.</summary>
    public string? SubjectId { get; init; }
    /// <summary>
    /// For a tracked subject (a person, or a vehicle with people in it): the operator confirms they are involved
    /// persons, informed of the risks and explicitly agreed to take part (Reg. (EU) 2019/947, UAS.OPEN.050). Filming
    /// identifiable people is also personal-data processing (GDPR). The pre-flight check refuses a route that films an
    /// unconfirmed subject.
    /// </summary>
    public bool Briefed { get; init; }
    public double North { get; init; }
    public double East { get; init; }
    public double HeightM { get; init; }
}

/// <summary>Parameters of a shot segment. Distances in metres, angles in degrees, speeds in m/s.</summary>
public sealed record ShotParameters
{
    /// <summary>Horizontal distance from the subject (Follow, Dolly, Reveal start).</summary>
    public double DistanceM { get; init; } = 15;
    /// <summary>Height above the ground.</summary>
    public double HeightM { get; init; } = 12;
    /// <summary>Azimuth of the drone relative to the subject's heading: 180 = behind, 90 = on the subject's right, 0 = in front.</summary>
    public double AngleDeg { get; init; } = 180;
    /// <summary>Where the subject should appear in the image, -1 left .. +1 right.</summary>
    public double FrameOffsetX { get; init; }
    /// <summary>Where the subject should appear in the image, -1 top .. +1 bottom.</summary>
    public double FrameOffsetY { get; init; }
    public double OrbitRadiusM { get; init; } = 20;
    public double OrbitSpeedDegPerSec { get; init; } = 12;
    /// <summary>Orbit direction seen from above.</summary>
    public bool Clockwise { get; init; } = true;
    public double DollyStartDistanceM { get; init; } = 40;
    public double DollyEndDistanceM { get; init; } = 12;
    public double DollySpeedMps { get; init; } = 2;
    public double RevealStartHeightM { get; init; } = 6;
    public double RevealEndHeightM { get; init; } = 40;
    public double RevealStartPitchDeg { get; init; } = -45;
    public double RevealEndPitchDeg { get; init; } = -5;
    public double RevealPullbackM { get; init; } = 40;
    /// <summary>Speed cap requested from the fly-by-wire (it may impose a lower one).</summary>
    public double MaxSpeedMps { get; init; } = 12;
    /// <summary>The subject position is predicted this far ahead to compensate tracking and control latency.</summary>
    public double LeadTimeS { get; init; } = 0.3;
    /// <summary>
    /// When the tracker loses the subject, keep flying the shot towards where the subject should be (last position plus
    /// last velocity) for this long, so it comes back into frame. After that, hold and keep looking at the last
    /// predicted position until the subject is detected again. 0 = hold as soon as the subject is lost.
    /// </summary>
    public double LostSearchS { get; init; } = 10;
}

/// <summary>One step of a shot plan.</summary>
public sealed record ShotSegment
{
    public ShotPreset Preset { get; init; }
    public ShotParameters Parameters { get; init; } = new();
    /// <summary>Duration in seconds; 0 = until stopped.</summary>
    public double DurationS { get; init; }
    /// <summary>Blend time from the previous segment.</summary>
    public double TransitionS { get; init; } = 3;
    public string? Description { get; init; }
    /// <summary>Waypoints of a <see cref="ShotPreset.Route"/> segment.</summary>
    public Waypoint[]? Waypoints { get; init; }
    /// <summary>
    /// Route segments that start from a position unknown when the plan was made (after a shot that followed a moving
    /// subject): the drone first climbs straight up to this height, above every obstacle on the map, and only then
    /// flies to the first waypoint. The planner puts the first waypoint at the same height, so the hop is a safe
    /// climb, cruise and descent.
    /// </summary>
    public double? TransitHeightM { get; init; }
    /// <summary>Camera settings and framing for this segment (over the plan's).</summary>
    public CameraSetup? CameraSetup { get; init; }
    /// <summary>
    /// The segment ends when this happens ("follow the car until it reaches the corner", "wait until it arrives"),
    /// or after <see cref="SegmentTrigger.MaxS"/> at the latest; <see cref="DurationS"/> is then not used.
    /// </summary>
    public SegmentTrigger? Until { get; init; }
}

/// <summary>A point a subject can reach: a place on the map, with the distance that counts as there.</summary>
public sealed record TriggerPoint
{
    public string Name { get; init; } = "";
    public double North { get; init; }
    public double East { get; init; }
    public double RadiusM { get; init; } = 15;
}

/// <summary>
/// An event that ends a segment, watched by the laptop on the tracker's estimate of a subject (never on the drone: the
/// fly-by-wire only sees where the next segment sends it). Exactly one of <see cref="Points"/> and <see cref="Laps"/>.
/// <see cref="MaxS"/> is mandatory: an event that never happens (the car stopped, the subject lost) cannot hold the
/// plan, and the battery estimate counts it.
/// </summary>
public sealed record SegmentTrigger
{
    /// <summary>Tracker id of the subject; null = the plan's subject.</summary>
    public string? SubjectId { get; init; }
    /// <summary>The subject comes within a point's radius. With <see cref="Next"/>, only the first point ahead of it counts.</summary>
    public TriggerPoint[]? Points { get; init; }
    /// <summary>
    /// "The next corner": of <see cref="Points"/>, the first ahead of the subject in its direction of travel, chosen once
    /// when the segment first has a moving estimate of it (and not the one it is at already).
    /// </summary>
    public bool Next { get; init; }
    /// <summary>The subject goes round this many times (its direction turns a full 360 deg per lap) and is back near where it was.</summary>
    public double? Laps { get; init; }
    /// <summary>The segment ends after this long even if the event did not happen (s).</summary>
    public double MaxS { get; init; } = 120;

    public string Describe(string? subjectName = null)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        string who = subjectName ?? SubjectId ?? "the subject";
        string what = Laps is double l ? $"{who} has done {l.ToString("0.#", inv)} lap{(l == 1 ? "" : "s")}"
            : Next ? $"{who} reaches the next {(Points is { Length: > 0 } p && p.All(x => x.Name.Contains("corner")) ? "corner" : "of " + string.Join(", ", (Points ?? []).Select(x => x.Name)))}"
            : $"{who} reaches {string.Join(" or ", (Points ?? []).Select(x => x.Name))}";
        return $"until {what} (max {MaxS.ToString("0", inv)} s)";
    }
}

/// <summary>A complete shot, as produced by the server from a preset or a free-text prompt.</summary>
public sealed record ShotPlan
{
    public string Name { get; init; } = "shot";
    /// <summary>Original free-text request, if any.</summary>
    public string? Prompt { get; init; }
    /// <summary>Tracker id of the subject to film.</summary>
    public string? SubjectId { get; init; }
    public ShotSegment[] Segments { get; init; } = [];
    /// <summary>Points of interest and subjects referenced by route waypoints (<see cref="Waypoint.LookAt"/>).</summary>
    public RecordTarget[]? Targets { get; init; }
    /// <summary>What to do when the last segment ends.</summary>
    public PlanEndAction EndAction { get; init; } = PlanEndAction.Hold;
    /// <summary>Category the plan is meant for (default Open A3); see <see cref="OperatingCategory"/>.</summary>
    public OperatingCategory Category { get; init; } = OperatingCategory.OpenA3;
    /// <summary>The director's default camera settings and framing for the whole plan.</summary>
    public CameraSetup? CameraSetup { get; init; }
    /// <summary>
    /// Route segments: the camera is aimed independently of the vehicle's heading. The nose follows the route; the
    /// gimbal pans and tilts to the waypoint's target or direction, and the drone only turns as much as the gimbal's
    /// pan range requires. False: the drone turns to point the camera (the gimbal only tilts and trims).
    /// </summary>
    public bool IndependentCamera { get; init; }
}

/// <summary>JSON (de)serialisation and validation of shot plans (the contract with the server's large model).</summary>
public static class ShotPlanJson
{
    public static readonly JsonSerializerOptions Options = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        WriteIndented = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.CamelCase, allowIntegerValues: false) },
    };

    public static string Serialize(ShotPlan plan) => JsonSerializer.Serialize(plan, Options);

    public static ShotPlan Deserialize(string json) =>
        JsonSerializer.Deserialize<ShotPlan>(json, Options) ?? throw new JsonException("empty shot plan");

    /// <summary>Read a saved mission before any editor or executor traverses its segments.</summary>
    public static ShotPlan ReadFile(string file)
    {
        var plan = Deserialize(File.ReadAllText(file));
        var errors = Validate(plan);
        if (errors.Count != 0) throw new JsonException(string.Join("; ", errors));
        return plan;
    }

    /// <summary>Returns human-readable problems; empty = valid.</summary>
    public static List<string> Validate(ShotPlan plan, double maxHeightM = 115)
    {
        var errors = new List<string>();
        if (!Enum.IsDefined(plan.Category)) errors.Add("unknown operating category");
        if (plan.Segments is null || plan.Segments.Length == 0) errors.Add("the plan has no segments");
        else
        {
            for (int i = 0; i < plan.Segments.Length; i++)
            {
                var s = plan.Segments[i];
                if (s is null) { errors.Add($"segment {i + 1}: missing"); continue; }
                var p = s.Parameters;
                string at = $"segment {i + 1} ({s.Preset})";
                if (s.TransitHeightM is double transit && (!(transit > 0) || transit > maxHeightM))
                    errors.Add($"{at}: invalid transit height");
                if (!Enum.IsDefined(s.Preset)) errors.Add($"{at}: unknown preset");
                if (p is null) { errors.Add($"{at}: missing parameters"); continue; }
                if (s.DurationS < 0 || !double.IsFinite(s.DurationS)) errors.Add($"{at}: duration must be >= 0");
                if (s.TransitionS < 0 || !double.IsFinite(s.TransitionS)) errors.Add($"{at}: transition must be >= 0");
                if (s.Until is { } u)
                {
                    if (!(u.MaxS > 0) || u.MaxS > 1800) errors.Add($"{at}: until needs maxS in (0, 1800] s");
                    bool pts = u.Points is { Length: > 0 }, laps = u.Laps is not null;
                    if (pts == laps) errors.Add($"{at}: until needs either points or laps");
                    if (u.Laps is double l && !(l > 0 && l <= 20)) errors.Add($"{at}: until laps must be in (0, 20]");
                    foreach (var tp in u.Points ?? [])
                        if (tp is null || !double.IsFinite(tp.North) || !double.IsFinite(tp.East) || !(tp.RadiusM > 0) || tp.RadiusM > 200)
                            errors.Add($"{at}: until point '{tp?.Name}' needs a position and a radius in (0, 200] m");
                    if (u.SubjectId is null && plan.SubjectId is null) errors.Add($"{at}: until needs a subject (the segment's or the plan's)");
                }
                foreach (var (name, v) in new[] { ("distanceM", p.DistanceM), ("orbitRadiusM", p.OrbitRadiusM), ("dollyStartDistanceM", p.DollyStartDistanceM),
                             ("dollyEndDistanceM", p.DollyEndDistanceM), ("dollySpeedMps", p.DollySpeedMps), ("revealPullbackM", p.RevealPullbackM), ("maxSpeedMps", p.MaxSpeedMps), ("lostSearchS", p.LostSearchS) })
                    if (!(v >= 0) || !double.IsFinite(v)) errors.Add($"{at}: {name} must be a non-negative number");
                foreach (var (name, v) in new[] { ("heightM", p.HeightM), ("revealStartHeightM", p.RevealStartHeightM), ("revealEndHeightM", p.RevealEndHeightM) })
                    if (!(v >= 0) || v > maxHeightM) errors.Add($"{at}: {name} must be between 0 and {maxHeightM} m");
                if (System.Math.Abs(p.FrameOffsetX) > 1 || System.Math.Abs(p.FrameOffsetY) > 1) errors.Add($"{at}: frame offsets must be within [-1, 1]");
                if (s.Preset == ShotPreset.Orbit && p.OrbitRadiusM < 3) errors.Add($"{at}: orbit radius below 3 m");
                if (p.LostSearchS > 60) errors.Add($"{at}: lostSearchS above 60 s");
                if (p.MaxSpeedMps > 19) errors.Add($"{at}: maxSpeedMps above 19 m/s is never allowed");
                if (s.Preset == ShotPreset.Route)
                {
                    if (s.Waypoints is not { Length: > 0 }) { errors.Add($"{at}: a route needs at least one waypoint"); continue; }
                    for (int k = 0; k < s.Waypoints.Length; k++)
                    {
                        var w = s.Waypoints[k];
                        string wat = $"{at} waypoint {k + 1}";
                        if (w is null) { errors.Add($"{wat}: missing"); continue; }
                        if (!double.IsFinite(w.North) || !double.IsFinite(w.East) || System.Math.Abs(w.North) > 10_000 || System.Math.Abs(w.East) > 10_000)
                            errors.Add($"{wat}: position must be finite and within 10 km");
                        if (!(w.HeightM >= 2) || w.HeightM > maxHeightM) errors.Add($"{wat}: heightM must be between 2 and {maxHeightM} m");
                        if (!(w.SpeedMps > 0) || w.SpeedMps > 19) errors.Add($"{wat}: speedMps must be in (0, 19] m/s");
                        if (!(w.HoldS >= 0) || w.HoldS > 600) errors.Add($"{wat}: holdS must be between 0 and 600 s");
                        if (w.TurnRadiusM is double tr && (!(tr >= 0) || tr > 500)) errors.Add($"{wat}: turnRadiusM must be between 0 and 500 m");
                        if (w.LookAt is string id && plan.Targets?.Any(t => t?.Id == id) != true) errors.Add($"{wat}: lookAt '{id}' is not in targets");
                        if (w.Camera is { } cam)
                        {
                            if (w.LookAt is not null) errors.Add($"{wat}: use either lookAt or camera, not both");
                            if (!double.IsFinite(cam.BearingDeg)) errors.Add($"{wat}: camera bearingDeg must be a number");
                            if (!(cam.PitchDeg >= -90 && cam.PitchDeg <= 30)) errors.Add($"{wat}: camera pitchDeg must be between -90 and 30");
                            if (!(System.Math.Abs(cam.SweepDeg) <= 1080)) errors.Add($"{wat}: camera sweepDeg must be within +/-1080");
                        }
                    }
                }
                else if (s.Waypoints is { Length: > 0 }) errors.Add($"{at}: waypoints are only used by the route preset");
            }
        }
        if (plan.Targets is not null)
        {
            var ids = new HashSet<string>();
            foreach (var t in plan.Targets)
            {
                if (t is null || string.IsNullOrWhiteSpace(t.Id)) { errors.Add("every target needs an id"); continue; }
                if (!ids.Add(t.Id)) errors.Add($"target '{t.Id}' is defined twice");
                if (t.SubjectId is null && (!double.IsFinite(t.North) || !double.IsFinite(t.East) || !(t.HeightM >= 0) || t.HeightM > 1000))
                    errors.Add($"target '{t.Id}': a fixed target needs a finite position and a height between 0 and 1000 m");
            }
        }
        if (!Enum.IsDefined(plan.EndAction)) errors.Add("unknown endAction");
        ValidateCamera(plan.CameraSetup, "plan", errors);
        for (int i = 0; i < (plan.Segments?.Length ?? 0); i++)
        {
            if (plan.Segments![i] is null) continue;
            ValidateCamera(plan.Segments[i].CameraSetup, $"segment {i + 1}", errors);
            for (int k = 0; k < (plan.Segments[i].Waypoints?.Length ?? 0); k++)
                ValidateCamera(plan.Segments[i].Waypoints![k]?.CameraSetup, $"segment {i + 1} waypoint {k + 1}", errors);
        }
        if (plan.Segments is { Length: > 0 } && plan.Segments.Any(s => s is not null && s.Preset is not (ShotPreset.Hold or ShotPreset.Route)) && string.IsNullOrWhiteSpace(plan.SubjectId))
            errors.Add("subjectId is required for presets that track a subject");
        return errors;
    }

    /// <summary>Range checks of a camera setup (what any camera could accept; the camera's own limits are checked by CameraPlanning).</summary>
    private static void ValidateCamera(CameraSetup? c, string at, List<string> errors)
    {
        if (c is null) return;
        if (c.Settings is { } s)
        {
            if (!s.IsFinite) errors.Add($"{at} camera: numbers must be finite");
            if (s.FrameRate is double f && (f < 1 || f > 240)) errors.Add($"{at} camera: frameRate must be 1-240 fps");
            if (s.ShutterS is double t && (t <= 0 || t > 1)) errors.Add($"{at} camera: shutterS must be in (0, 1] s");
            if (s.ShutterAngleDeg is double a && (a <= 0 || a > 360)) errors.Add($"{at} camera: shutterAngleDeg must be in (0, 360]");
            if (s.Aperture is double n && (n < 0.7 || n > 64)) errors.Add($"{at} camera: aperture must be f/0.7-f/64");
            if (s.Iso is double iso && (iso < 25 || iso > 409600)) errors.Add($"{at} camera: iso out of range");
            if (s.IsoMax is double im && (im < 25 || im > 409600)) errors.Add($"{at} camera: isoMax out of range");
            if (s.Nd is double nd && (nd < 1 || nd > 100000)) errors.Add($"{at} camera: nd is a factor >= 1 (ND16 = 16)");
            if (s.ExposureCompensationEv is double ev && System.Math.Abs(ev) > 5) errors.Add($"{at} camera: exposure compensation beyond 5 EV");
            if (s.WhiteBalanceK is double wb && (wb < 1500 || wb > 15000)) errors.Add($"{at} camera: whiteBalanceK must be 1500-15000 K");
            if (s.FocusDistanceM is double fd && fd <= 0) errors.Add($"{at} camera: focusDistanceM must be > 0");
            if (s.FocalLengthMm is double fl && (fl < 5 || fl > 2000)) errors.Add($"{at} camera: focalLengthMm out of range");
            if (s.Resolution is string r && Optics.WidthPx(r) == 1920 && r != "1920x1080") errors.Add($"{at} camera: resolution must look like 3840x2160");
        }
        if (c.Framing is { } fr)
        {
            if (fr.SubjectX is double x && (!double.IsFinite(x) || System.Math.Abs(x) > 1)) errors.Add($"{at} framing: subjectX must be within [-1, 1]");
            if (fr.SubjectY is double y && (!double.IsFinite(y) || System.Math.Abs(y) > 1)) errors.Add($"{at} framing: subjectY must be within [-1, 1]");
            if (fr.SubjectHeight is double h && (!double.IsFinite(h) || h <= 0 || h > 1)) errors.Add($"{at} framing: subjectHeight must be in (0, 1]");
        }
        if (c.Zoom is { } z)
        {
            bool Bad(double? v, double lo, double hi) => v is double x && (!double.IsFinite(x) || x < lo || x > hi);
            if (Bad(z.FromMm, 5, 2000) || Bad(z.ToMm, 5, 2000)) errors.Add($"{at} zoom: focal lengths out of range");
            if (Bad(z.FromSubjectHeight, 0.01, 1) || Bad(z.ToSubjectHeight, 0.01, 1)) errors.Add($"{at} zoom: subject heights must be in (0, 1]");
            if (!double.IsFinite(z.StartS) || z.StartS < 0) errors.Add($"{at} zoom: startS must be >= 0");
            if (z.DurationS is double d && (!double.IsFinite(d) || d <= 0 || d > 3600)) errors.Add($"{at} zoom: durationS must be in (0, 3600] s");
            int kinds = (z.ToMm is not null ? 1 : 0) + (z.ToSubjectHeight is not null ? 1 : 0) + (z.KeepSize ? 1 : 0);
            if (kinds != 1) errors.Add($"{at} zoom: give exactly one of toMm, toSubjectHeight or keepSize");
            if (z.FromMm is not null && z.ToMm is null) errors.Add($"{at} zoom: fromMm needs toMm");
            if (z.FromSubjectHeight is not null && z.ToSubjectHeight is null) errors.Add($"{at} zoom: fromSubjectHeight needs toSubjectHeight");
        }
    }
}

/// <summary>Ready-made plans for the four presets of the design brief, plus the brief's free-text example.</summary>
public static class ShotLibrary
{
    public static ShotPlan Follow(string subjectId, double distanceM = 15, double heightM = 12, double angleDeg = 180, double frameX = 0) => new()
    {
        Name = "Follow",
        SubjectId = subjectId,
        Segments = [new ShotSegment { Preset = ShotPreset.Follow, Parameters = new ShotParameters { DistanceM = distanceM, HeightM = heightM, AngleDeg = angleDeg, FrameOffsetX = frameX } }],
    };

    public static ShotPlan Orbit(string subjectId, double radiusM = 20, double heightM = 12, double speedDegPerSec = 12, bool clockwise = true) => new()
    {
        Name = "Orbit",
        SubjectId = subjectId,
        Segments = [new ShotSegment { Preset = ShotPreset.Orbit, Parameters = new ShotParameters { OrbitRadiusM = radiusM, HeightM = heightM, OrbitSpeedDegPerSec = speedDegPerSec, Clockwise = clockwise } }],
    };

    public static ShotPlan Dolly(string subjectId, double fromM = 40, double toM = 12, double speedMps = 2, double heightM = 10) => new()
    {
        Name = "Dolly",
        SubjectId = subjectId,
        Segments = [new ShotSegment { Preset = ShotPreset.Dolly, Parameters = new ShotParameters { DollyStartDistanceM = fromM, DollyEndDistanceM = toM, DollySpeedMps = speedMps, HeightM = heightM } }],
    };

    public static ShotPlan Reveal(string subjectId, double durationS = 25) => new()
    {
        Name = "Reveal",
        SubjectId = subjectId,
        Segments = [new ShotSegment { Preset = ShotPreset.Reveal, DurationS = durationS, Parameters = new ShotParameters { DistanceM = 12, RevealStartHeightM = 6, RevealEndHeightM = 45, RevealPullbackM = 40, RevealStartPitchDeg = -40, RevealEndPitchDeg = -5 } }],
    };

    /// <summary>
    /// «Segui l'auto rossa, tienila sulla destra dell'inquadratura e poi allontanati lentamente per mostrare il paesaggio.»
    /// = follow the red car keeping it on the right of the frame, then slowly pull away to reveal the landscape.
    /// </summary>
    /// <summary>
    /// A director's look on the red car, as the LLM would write it: 4K 50p in log, 180-degree shutter (exposure adapted
    /// with the aperture, ISO up to 800, an ND16 fitted before take-off), white balance 5600 K, focus held on the car,
    /// and the car on the right third, slightly low, its box filling 30 % of the frame height: from 30 m back that takes
    /// a long lens, which the zoom keeps adjusted.
    /// </summary>
    public static ShotPlan DirectorsLook(string subjectId = "red-car") => Follow(subjectId, 30, 15, 180) with
    {
        Name = "Director's look: red car, right third",
        Prompt = "Segui l'auto rossa da lontano in 4K 50p log, shutter a 180 gradi, auto sul terzo destro, un terzo dell'altezza del quadro, sempre a fuoco.",
        CameraSetup = new CameraSetup
        {
            Settings = new CameraSettings
            {
                Resolution = "3840x2160", FrameRate = 50, Exposure = ExposureMode.ShutterPriority, ShutterAngleDeg = 180, IsoMax = 800,
                Nd = 16, WhiteBalanceK = 5600, Focus = FocusMode.Subject, Profile = PictureProfile.Log,
            },
            Framing = new Framing { SubjectX = 0.33, SubjectY = 0.1, SubjectHeight = 0.3 },
        },
    };

    public static ShotPlan ExampleFromBrief() => new()
    {
        Name = "Red car: follow then reveal",
        Prompt = "Segui l'auto rossa, tienila sulla destra dell'inquadratura e poi allontanati lentamente per mostrare il paesaggio.",
        SubjectId = "red-car",
        Segments =
        [
            new ShotSegment
            {
                Preset = ShotPreset.Follow, DurationS = 40, Description = "follow the red car, subject on the right third",
                Parameters = new ShotParameters { DistanceM = 18, HeightM = 12, AngleDeg = 200, FrameOffsetX = 0.33, MaxSpeedMps = 12 },
            },
            new ShotSegment
            {
                Preset = ShotPreset.Reveal, DurationS = 25, TransitionS = 4, Description = "slow pull-back revealing the landscape",
                Parameters = new ShotParameters { DistanceM = 18, RevealStartHeightM = 12, RevealEndHeightM = 45, RevealPullbackM = 50, RevealStartPitchDeg = -25, RevealEndPitchDeg = -5, MaxSpeedMps = 6 },
            },
        ],
    };
}
