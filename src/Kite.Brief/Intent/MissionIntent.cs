using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Json.Serialization;

namespace Kite.Brief.Intent;

/// <summary>
/// What the planning model returns: a short list of map-aware steps ("orbit the church", "follow the red car from the
/// right", "fly along the road loop") with the camera look, never raw flight code. <see cref="IntentCompiler"/> turns it
/// into a ShotPlan with the geometry worked out. Ids refer to the map brief.
/// </summary>
public sealed record MissionIntent
{
    /// <summary>One or two sentences describing the plan, in the language of the request.</summary>
    public string? Summary { get; init; }
    /// <summary>Questions for the operator when the request is ambiguous (then the steps may be empty).</summary>
    public string[]? Questions { get; init; }
    /// <summary>The camera look for the whole plan.</summary>
    public IntentLook? Look { get; init; }
    public IntentStep[]? Steps { get; init; }
    /// <summary>hold, returnHome or land.</summary>
    public string? End { get; init; }
}

/// <summary>One step. Which fields count depends on <see cref="Action"/>; see the prompt's action reference.</summary>
public sealed record IntentStep
{
    /// <summary>goto, orbit, alongRoad, follow, reveal, dolly, hold, pan, wait.</summary>
    public string Action { get; init; } = "";
    public string? Place { get; init; }
    public string? Subject { get; init; }
    public string? Road { get; init; }
    public string? From { get; init; }
    public string? To { get; init; }
    public double? North { get; init; }
    public double? East { get; init; }
    /// <summary>With a place: where to be, as a compass direction from the place (0 north, 90 east) and a distance.</summary>
    public double? BearingDeg { get; init; }
    public double? DistanceM { get; init; }
    public double? HeightM { get; init; }
    /// <summary>Orbits of places and road runs: climb or descend evenly to this height along the step (a spiral).</summary>
    public double? ToHeightM { get; init; }
    /// <summary>Orbits of places and road runs: [min, max]; every point of the step gets a different height in it.</summary>
    public double[]? HeightRangeM { get; init; }
    /// <summary>Orbits of places and road runs: [min, max]; every leg gets a different speed in it.</summary>
    public double[]? SpeedRangeMps { get; init; }
    public double? RadiusM { get; init; }
    /// <summary>Orbit: how far round (360 = full circle).</summary>
    public double? Degrees { get; init; }
    public bool? Clockwise { get; init; }
    public double? SpeedMps { get; init; }
    public double? DurationS { get; init; }
    public double? HoldS { get; init; }
    /// <summary>Follow: behind, left, right, front.</summary>
    public string? Side { get; init; }
    /// <summary>Place or subject id the camera keeps in frame during this step.</summary>
    public string? LookAt { get; init; }
    public double? CameraBearingDeg { get; init; }
    public double? CameraPitchDeg { get; init; }
    public double? SweepDeg { get; init; }
    public IntentLook? Look { get; init; }
    /// <summary>A zoom that changes during this step (a push-in, a pull-out, the vertigo dolly zoom).</summary>
    public IntentZoom? Zoom { get; init; }
    /// <summary>goto: right above the place, camera straight down ("dall'alto", top-down).</summary>
    public bool? Overhead { get; init; }
    /// <summary>follow, orbit of a subject, dolly, wait: the step ends when this happens instead of after a time.</summary>
    public IntentUntil? Until { get; init; }
}

/// <summary>
/// An event that ends a step, in the model's words: the subject reaches a place (or "next-corner": the first road
/// corner ahead of it, worked out in flight), or goes round a number of laps. <see cref="MaxS"/> caps it.
/// </summary>
public sealed record IntentUntil
{
    public string? SubjectReaches { get; init; }
    public double? Laps { get; init; }
    public double? MaxS { get; init; }
}

/// <summary>
/// A zoom move in the model's words: to a focal length (<see cref="ToMm"/>), to a subject size (<see cref="ToSize"/>,
/// fraction of the frame height), or <see cref="Vertigo"/> (the subject keeps its size while the drone moves: with
/// a dolly). Over the whole step unless <see cref="DurationS"/> is given, after <see cref="StartS"/> seconds.
/// </summary>
public sealed record IntentZoom
{
    public double? FromMm { get; init; }
    public double? ToMm { get; init; }
    public double? FromSize { get; init; }
    public double? ToSize { get; init; }
    public bool? Vertigo { get; init; }
    public double? DurationS { get; init; }
    public double? StartS { get; init; }
}

/// <summary>The director's look in the model's words: format, exposure, focus and framing.</summary>
public sealed record IntentLook
{
    public string? Resolution { get; init; }
    public double? FrameRate { get; init; }
    /// <summary>standard, flat, log.</summary>
    public string? Profile { get; init; }
    /// <summary>auto, manual, shutterPriority, aperturePriority.</summary>
    public string? Exposure { get; init; }
    public double? ShutterAngleDeg { get; init; }
    public double? Aperture { get; init; }
    public double? IsoMax { get; init; }
    public double? Nd { get; init; }
    public double? WhiteBalanceK { get; init; }
    /// <summary>auto, subject, manual, infinity.</summary>
    public string? Focus { get; init; }
    public double? FocalLengthMm { get; init; }
    public double? SubjectX { get; init; }
    public double? SubjectY { get; init; }
    public double? SubjectHeight { get; init; }
    public bool? LeadRoom { get; init; }
}

public static class IntentJson
{
    public static readonly JsonSerializerOptions Options = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        AllowTrailingCommas = true,
        ReadCommentHandling = JsonCommentHandling.Skip,
        NumberHandling = JsonNumberHandling.AllowReadingFromString,
        WriteIndented = true,
        // readable logs: accents and apostrophes as they are
        Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
    };

    /// <summary>
    /// Reads the model's answer: tolerates code fences and text around the JSON object. Returns null with a reason
    /// when there is no usable JSON.
    /// </summary>
    /// <summary>The reason the last <see cref="Parse"/> failed (for the repair message).</summary>
    [ThreadStatic] public static string? LastError;

    /// <summary>True when the text opens more braces or brackets than it closes: the answer stopped part-way.</summary>
    public static bool LooksCutOff(string text)
    {
        int depth = 0;
        bool inString = false, escaped = false;
        foreach (char c in text)
        {
            if (inString)
            {
                if (escaped) escaped = false;
                else if (c == '\\') escaped = true;
                else if (c == '"') inString = false;
                continue;
            }
            if (c == '"') inString = true;
            else if (c is '{' or '[') depth++;
            else if (c is '}' or ']') depth--;
        }
        return depth > 0 || inString;
    }

    public static MissionIntent? Parse(string text, out string? error)
    {
        var r = ParseCore(text, out error);
        LastError = error;
        return r;
    }

    private static MissionIntent? ParseCore(string text, out string? error)
    {
        error = null;
        string s = text.Trim();
        int a = s.IndexOf('{'), b = s.LastIndexOf('}');
        if (a < 0 || b <= a) { error = "the answer contains no JSON object"; return null; }
        s = s[a..(b + 1)];
        try
        {
            var intent = JsonSerializer.Deserialize<MissionIntent>(s, Options);
            if (intent is null) error = "empty JSON";
            return intent;
        }
        catch (JsonException e)
        {
            error = "the JSON does not match the format: " + e.Message;
            return null;
        }
    }

    /// <summary>
    /// The intent as far as the model has written it: the summary and the steps already closed, the step being written
    /// left out. Used to draw the route while the answer streams in; null before the first step is complete.
    /// </summary>
    public static MissionIntent? ParsePartial(string text, out int steps)
    {
        steps = 0;
        int depth = 0, lastEnd = -1, keyStart = -1;
        bool inString = false, escaped = false, inSteps = false, closed = false;
        string? lastString = null;
        for (int i = 0; i < text.Length && !closed; i++)
        {
            char c = text[i];
            if (inString)
            {
                if (escaped) escaped = false;
                else if (c == '\\') escaped = true;
                else if (c == '"') { inString = false; if (depth == 1) lastString = text[(keyStart + 1)..i]; }
                continue;
            }
            switch (c)
            {
                case '"': inString = true; keyStart = i; break;
                case '{': depth++; break;
                case '[':
                    depth++;
                    if (depth == 2 && lastString == "steps") inSteps = true;
                    break;
                case '}':
                    depth--;
                    if (inSteps && depth == 2) { lastEnd = i; steps++; }
                    break;
                case ']':
                    depth--;
                    if (inSteps && depth == 1) closed = true;
                    break;
            }
        }
        if (steps == 0) return null;
        int a = text.IndexOf('{');
        if (a < 0 || a > lastEnd) return null;
        try { return JsonSerializer.Deserialize<MissionIntent>(text[a..(lastEnd + 1)] + "]}", Options); }
        catch (JsonException) { return null; }
    }

    /// <summary>The summary as far as the model has written it (the string may still be open), or null.</summary>
    public static string? PartialSummary(string text)
    {
        var m = System.Text.RegularExpressions.Regex.Match(text, "\"summary\"\\s*:\\s*\"((?:[^\"\\\\]|\\\\.)*)");
        if (!m.Success) return null;
        return m.Groups[1].Value.Replace("\\\"", "\"").Replace("\\n", " ").Replace("\\\\", "\\");
    }

    public static string Serialize(MissionIntent intent) => JsonSerializer.Serialize(intent, Options);

    /// <summary>JSON schema of <see cref="MissionIntent"/>, given to the server to constrain the answer.</summary>
    public static JsonNode Schema => JsonNode.Parse(SchemaText)!;

    private const string Look = """
        {
          "type": "object",
          "properties": {
            "resolution": { "type": "string", "enum": ["3840x2160", "1920x1080"] },
            "frameRate": { "type": "number" },
            "profile": { "type": "string", "enum": ["standard", "flat", "log"] },
            "exposure": { "type": "string", "enum": ["auto", "manual", "shutterPriority", "aperturePriority"] },
            "shutterAngleDeg": { "type": "number" },
            "aperture": { "type": "number" },
            "isoMax": { "type": "number" },
            "nd": { "type": "number" },
            "whiteBalanceK": { "type": "number" },
            "focus": { "type": "string", "enum": ["auto", "subject", "manual", "infinity"] },
            "focalLengthMm": { "type": "number" },
            "subjectX": { "type": "number" },
            "subjectY": { "type": "number" },
            "subjectHeight": { "type": "number" },
            "leadRoom": { "type": "boolean" }
          },
          "additionalProperties": false
        }
        """;

    private static readonly string SchemaText = """
        {
          "type": "object",
          "properties": {
            "summary": { "type": "string" },
            "questions": { "type": "array", "items": { "type": "string" }, "maxItems": 3 },
            "look": LOOK,
            "steps": {
              "type": "array",
              "maxItems": MAXSTEPS,
              "items": {
                "type": "object",
                "properties": {
                  "action": { "type": "string", "enum": ["goto", "orbit", "alongRoad", "follow", "reveal", "dolly", "hold", "pan", "wait"] },
                  "place": { "type": "string" },
                  "subject": { "type": "string" },
                  "road": { "type": "string" },
                  "from": { "type": "string" },
                  "to": { "type": "string" },
                  "north": { "type": "number" },
                  "east": { "type": "number" },
                  "bearingDeg": { "type": "number" },
                  "distanceM": { "type": "number" },
                  "heightM": { "type": "number" },
                  "toHeightM": { "type": "number" },
                  "heightRangeM": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
                  "speedRangeMps": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
                  "radiusM": { "type": "number" },
                  "degrees": { "type": "number" },
                  "clockwise": { "type": "boolean" },
                  "speedMps": { "type": "number" },
                  "durationS": { "type": "number" },
                  "holdS": { "type": "number" },
                  "side": { "type": "string", "enum": ["behind", "left", "right", "front"] },
                  "lookAt": { "type": "string" },
                  "cameraBearingDeg": { "type": "number" },
                  "cameraPitchDeg": { "type": "number" },
                  "sweepDeg": { "type": "number" },
                  "overhead": { "type": "boolean" },
                  "until": {
                    "type": "object",
                    "properties": {
                      "subjectReaches": { "type": "string" },
                      "laps": { "type": "number" },
                      "maxS": { "type": "number" }
                    },
                    "additionalProperties": false
                  },
                  "look": LOOK,
                  "zoom": {
                    "type": "object",
                    "properties": {
                      "fromMm": { "type": "number" },
                      "toMm": { "type": "number" },
                      "fromSize": { "type": "number" },
                      "toSize": { "type": "number" },
                      "vertigo": { "type": "boolean" },
                      "durationS": { "type": "number" },
                      "startS": { "type": "number" }
                    },
                    "additionalProperties": false
                  }
                },
                "required": ["action"],
                "additionalProperties": false
              }
            },
            "end": { "type": "string", "enum": ["hold", "returnHome", "land"] }
          },
          "required": ["summary", "steps"],
          "additionalProperties": false
        }
        """.Replace("LOOK", Look).Replace("MAXSTEPS", MaxSteps.ToString(System.Globalization.CultureInfo.InvariantCulture));

    /// <summary>Most steps a plan may have: enough for any shot list, and a stop for a model that starts repeating itself.</summary>
    public const int MaxSteps = 12;
}
