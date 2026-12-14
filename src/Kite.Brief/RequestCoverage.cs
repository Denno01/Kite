using System.Globalization;
using System.Text.RegularExpressions;
using Kite.Brief.Intent;

namespace Kite.Brief;

/// <summary>
/// Did the plan keep what the request asked for? Small models drop details ("4K, log, 180-degree shutter, on the left
/// third") and asking them again rarely helps. The camera words in a request (Italian and English) are unambiguous, so
/// they are read here and filled into the plan's look where the model left them out; the operator sees a note.
/// A focal length the request never mentions is removed: a fixed zoom nobody asked for fights the framing.
/// </summary>
public static class RequestCoverage
{
    /// <summary>The camera settings the request states explicitly.</summary>
    public static IntentLook Extract(string request)
    {
        string t = request.ToLowerInvariant();
        string? resolution = Regex.IsMatch(t, @"\b(4k|uhd|2160p?|3840)\b") ? "3840x2160"
            : Regex.IsMatch(t, @"\b(1080p?|full ?hd|fhd)\b") ? "1920x1080" : null;
        double? fps = Regex.Match(t, @"\b(\d{2,3})\s?(fps|p)\b|\b(\d{2,3})\s?fotogrammi") is { Success: true } m
            ? double.Parse(m.Groups[1].Success ? m.Groups[1].Value : m.Groups[3].Value, CultureInfo.InvariantCulture) : null;
        if (fps is double f && (f < 12 || f > 240 || f is 1080 or 2160)) fps = null;
        string? profile = Regex.IsMatch(t, @"\blog\b|\b[ds]-?log\b") ? "log" : Regex.IsMatch(t, @"\bflat\b|\bpiatto\b") ? "flat" : null;
        double? shutter = Regex.Match(t, @"\b(\d{2,3})\s?(°|deg\w*|gradi)\s*(shutter|di otturatore|otturatore)|\b(shutter|otturatore)\w*\s*(a\s*)?(\d{2,3})\s?(°|deg\w*|gradi)?")
            is { Success: true } s ? double.Parse(s.Groups[1].Success ? s.Groups[1].Value : s.Groups[6].Value, CultureInfo.InvariantCulture) : null;
        if (shutter is double sa && (sa <= 0 || sa > 360)) shutter = null;
        double? subjectX = Regex.IsMatch(t, @"\b(left third|terzo sinistro|sul terzo di sinistra|sinistra dell'inquadratura|lato sinistro dell'inquadratura)\b") ? -0.33
            : Regex.IsMatch(t, @"\b(right third|terzo destro|sul terzo di destra|destra dell'inquadratura|lato destro dell'inquadratura)\b") ? 0.33 : null;
        string? focus = Regex.IsMatch(t, @"\b(in focus|sharp|a fuoco|messo a fuoco)\b") ? "subject" : null;
        double? nd = Regex.Match(t, @"\bnd\s?(\d{1,3})\b") is { Success: true } n ? double.Parse(n.Groups[1].Value, CultureInfo.InvariantCulture) : null;
        double? wb = Regex.Match(t, @"\b(\d{4})\s?k\b") is { Success: true } w ? double.Parse(w.Groups[1].Value, CultureInfo.InvariantCulture) : null;
        if (wb is double k && (k < 1500 || k > 15000)) wb = null;
        return new IntentLook
        {
            Resolution = resolution, FrameRate = fps, Profile = profile, ShutterAngleDeg = shutter,
            Exposure = shutter is not null ? "shutterPriority" : null, SubjectX = subjectX, Focus = focus, Nd = nd, WhiteBalanceK = wb,
        };
    }

    private static bool MentionsZoom(string request) =>
        Regex.IsMatch(request.ToLowerInvariant(), @"\bzoom\w*|\b\d{2,3}\s?mm\b|\btele\w*|\bwide\b|\bgrandangol\w*|\bprimo piano\b|\bclose-?up\b|\bdettaglio\b|\bfocale\b|\bvertig\w*|\bpush-?in\b|\bstring\w* (sul|sulla|sull'|su)\b|\ballarg\w* (l'|la )?(inquadratura|quadro)\b|\bingrand\w*");

    /// <summary>
    /// The intent with the request's explicit camera settings filled into the plan's look where no look sets them, and
    /// focal lengths the request never asked for removed; <paramref name="notes"/> says what changed.
    /// </summary>
    public static MissionIntent Apply(string request, MissionIntent intent, List<string> notes)
    {
        var want = Extract(request);
        var looks = new List<IntentLook>();
        if (intent.Look is not null) looks.Add(intent.Look);
        looks.AddRange((intent.Steps ?? []).Select(s => s.Look).OfType<IntentLook>());
        bool Has(Func<IntentLook, object?> get) => looks.Any(l => get(l) is not null);

        var look = intent.Look ?? new IntentLook();
        var added = new List<string>();
        void Fill<T>(T? value, Func<IntentLook, object?> get, Func<IntentLook, T, IntentLook> set, string what)
        {
            if (value is null || Has(get)) return;
            look = set(look, value);
            added.Add(what);
        }
        Fill(want.Resolution, l => l.Resolution, (l, v) => l with { Resolution = v }, $"resolution {want.Resolution}");
        Fill(want.FrameRate, l => l.FrameRate, (l, v) => l with { FrameRate = v }, $"{want.FrameRate:0.##} fps");
        Fill(want.Profile, l => l.Profile, (l, v) => l with { Profile = v }, $"{want.Profile} profile");
        Fill(want.ShutterAngleDeg, l => l.ShutterAngleDeg, (l, v) => l with { ShutterAngleDeg = v, Exposure = l.Exposure ?? "shutterPriority" }, $"{want.ShutterAngleDeg:0}-degree shutter");
        Fill(want.SubjectX, l => l.SubjectX, (l, v) => l with { SubjectX = v }, want.SubjectX < 0 ? "subject on the left third" : "subject on the right third");
        Fill(want.Focus, l => l.Focus, (l, v) => l with { Focus = v }, "focus on the subject");
        Fill(want.Nd, l => l.Nd, (l, v) => l with { Nd = v }, $"ND{want.Nd:0}");
        Fill(want.WhiteBalanceK, l => l.WhiteBalanceK, (l, v) => l with { WhiteBalanceK = v }, $"white balance {want.WhiteBalanceK:0} K");
        if (added.Count > 0) notes.Add("camera settings taken from the request: " + string.Join(", ", added));

        var steps = intent.Steps;
        if (!MentionsZoom(request))
        {
            bool stripped = look.FocalLengthMm is not null || (steps ?? []).Any(s => s.Look?.FocalLengthMm is not null);
            look = look with { FocalLengthMm = null };
            steps = steps?.Select(s => s.Look?.FocalLengthMm is null ? s : s with { Look = s.Look with { FocalLengthMm = null } }).ToArray();
            if (stripped) notes.Add("a fixed focal length the request did not ask for was removed (the zoom stays free for the framing)");
            if ((steps ?? []).Any(s => s.Zoom is not null))
            {
                steps = steps!.Select(s => s with { Zoom = null }).ToArray();
                notes.Add("a zoom move the request did not ask for was removed");
            }
        }
        steps = Tidy(request, steps, notes);
        // one duration in the request and one timed step without any: that is where it goes (small models drop it)
        var durations = DurationWords.Matches(request).Where(m => !m.Groups["least"].Success).Select(Number).Where(n => n > 0).Distinct().ToList();
        if (durations.Count == 1 && steps is not null)
        {
            double n = durations[0];
            var without = Enumerable.Range(0, steps.Length)
                .Where(i => Timed.Contains(steps[i].Action.Trim().ToLowerInvariant()) && steps[i].DurationS is null && steps[i].HoldS is null).ToList();
            bool used = steps.Any(s => (s.DurationS ?? s.HoldS) is double d && System.Math.Abs(d - n) <= System.Math.Max(1, 0.1 * n));
            if (!used && without.Count == 1)
            {
                steps = steps.Select((s, i) => i == without[0] ? s with { DurationS = n } : s).ToArray();
                notes.Add($"step {without[0] + 1} ({steps[without[0]].Action}): the request's {n.ToString("0.#", CultureInfo.InvariantCulture)} s taken as its duration");
            }
        }

        steps = FillHeight(request, steps, notes);
        steps = MergeLaps(request, steps, notes);
        steps = FillRamp(request, steps, notes);
        steps = FillVariation(request, steps, notes);

        bool empty = look == new IntentLook();
        return intent with { Look = empty ? null : look, Steps = steps };
    }

    private static readonly Regex LapWords = new(
        @"\b(?<n>\d{1,2}|un|uno|una|one|a|due|two|tre|three|quattro|four|cinque|five)\s+(solo\s+|singolo\s+|single\s+|full\s+|complete\s+|whole\s+)?(giri|giro|laps?|circles?|orbits?|loops?)\b(?!\s+(di|del|della|dell'|in|nella|nel)\s+(prova|città|citta|ricognizione))",
        RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);
    private static readonly Dictionary<string, int> LapNumbers = new(StringComparer.OrdinalIgnoreCase)
    {
        ["un"] = 1, ["uno"] = 1, ["una"] = 1, ["one"] = 1, ["a"] = 1, ["due"] = 2, ["two"] = 2,
        ["tre"] = 3, ["three"] = 3, ["quattro"] = 4, ["four"] = 4, ["cinque"] = 5, ["five"] = 5,
    };

    /// <summary>The number of laps the request asks for, when it states exactly one ("un giro", "two laps").</summary>
    public static int? Laps(string request)
    {
        var counts = LapWords.Matches(request)
            .Select(m => int.TryParse(m.Groups["n"].Value, NumberStyles.None, CultureInfo.InvariantCulture, out int v) ? v : LapNumbers[m.Groups["n"].Value])
            .Where(v => v is > 0 and <= 10).Distinct().ToList();
        return counts.Count == 1 ? counts[0] : null;
    }

    private static string? OrbitCentre(IntentStep s) =>
        s.Action.Trim().ToLowerInvariant() != "orbit" ? null
        : s.Subject is not null ? "subject:" + s.Subject.Trim().ToLowerInvariant()
        : s.Place is not null ? "place:" + s.Place.Trim().ToLowerInvariant()
        : s.North is double n && s.East is double e ? FormattableString.Invariant($"point:{n:0},{e:0}") : null;

    /// <summary>
    /// Laps as the request counts them. Small models split one lap into several orbits of the same place to change
    /// height or speed (a tangle of circles on the map). When the request states a number of laps, consecutive orbits of
    /// one centre beyond that number become one orbit of that many laps, their heights and speeds kept as ranges; a
    /// lone orbit longer than the laps asked for is cut to them.
    /// </summary>
    private static IntentStep[]? MergeLaps(string request, IntentStep[]? steps, List<string> notes)
    {
        if (steps is null || Laps(request) is not int laps) return steps;
        double want = 360.0 * laps;
        var result = new List<IntentStep>();
        for (int i = 0; i < steps.Length;)
        {
            string? centre = OrbitCentre(steps[i]);
            int j = i + 1;
            while (centre is not null && j < steps.Length && OrbitCentre(steps[j]) == centre) j++;
            if (centre is null) { result.Add(steps[i]); i++; continue; }
            var group = steps[i..j];
            double total = group.Sum(s => System.Math.Abs(s.Degrees ?? 360));
            if (group.Length > 1 && total > want + 1)
            {
                var heights = group.SelectMany(s => s.HeightRangeM ?? (s.HeightM is double h ? [h] : [])).Concat(group.Select(s => s.ToHeightM).OfType<double>()).ToList();
                var speeds = group.SelectMany(s => s.SpeedRangeMps ?? (s.SpeedMps is double v ? [v] : [])).ToList();
                var first = group[0];
                var merged = first with
                {
                    Degrees = want,
                    HeightM = heights.Count > 0 ? heights[0] : first.HeightM,
                    ToHeightM = null,
                    HeightRangeM = heights.Count > 0 && heights.Max() - heights.Min() >= 1 ? [heights.Min(), heights.Max()] : first.HeightRangeM,
                    SpeedRangeMps = speeds.Count > 0 && speeds.Max() - speeds.Min() >= 0.5 ? [speeds.Min(), speeds.Max()] : first.SpeedRangeMps,
                    DurationS = group.All(s => s.DurationS is not null) ? group.Sum(s => s.DurationS!.Value) : null,
                    Zoom = group.Select(s => s.Zoom).FirstOrDefault(z => z is not null),
                };
                result.Add(merged);
                notes.Add($"steps {i + 1}-{j}: {group.Length} orbits of the same centre joined into {laps} lap{(laps > 1 ? "s" : "")}, as the request asks"
                    + (merged.HeightRangeM is not null || merged.SpeedRangeMps is not null ? " (their heights and speeds kept as ranges along the lap)" : ""));
            }
            else
            {
                result.AddRange(group);
                if (group.Length == 1 && total > want + 1)
                {
                    result[^1] = group[0] with { Degrees = want, DurationS = null };
                    notes.Add($"step {i + 1}: orbit of {total:0} degrees cut to {laps} lap{(laps > 1 ? "s" : "")}, as the request asks");
                }
            }
            i = j;
        }
        return result.ToArray();
    }

    private static readonly Regex RampWords = new(
        @"\b(?:da|dai|from)\s+(?<a>\d+(?:[.,]\d+)?)\s*(?:m|metri|metres|meters)?\s+(?:a|ai|fino\s+a|to|up\s+to|down\s+to)\s+(?<b>\d+(?:[.,]\d+)?)\s*(?:m|metri|metres|meters)\b",
        RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);
    private static readonly Regex ClimbWords = new(
        @"\b(sal(endo|ire|e|ga|ita|endo)|scend(endo|ere|e|a|i)|alzand\w*|abbassand\w*|spiral\w*|climb\w*|ris(e|es|ing)|ascend\w*|descend\w*|going\s+(up|down))\b",
        RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);

    /// <summary>
    /// "Salendo da 20 a 60 metri" / "climbing from 20 to 60 m" on the one orbit of a place or road run that has no
    /// changing height: heightM and toHeightM, a spiral. The model tends to keep one of the two numbers.
    /// </summary>
    private static IntentStep[]? FillRamp(string request, IntentStep[]? steps, List<string> notes)
    {
        if (steps is null || !ClimbWords.IsMatch(request)) return steps;
        var ramps = RampWords.Matches(request).ToList();
        if (ramps.Count != 1) return steps;
        double a = double.Parse(ramps[0].Groups["a"].Value.Replace(',', '.'), CultureInfo.InvariantCulture);
        double b = double.Parse(ramps[0].Groups["b"].Value.Replace(',', '.'), CultureInfo.InvariantCulture);
        if (a < 2 || b < 2 || a > 500 || b > 500 || System.Math.Abs(a - b) < 2) return steps;
        var along = Enumerable.Range(0, steps.Length).Where(i => steps[i].Action.Trim().ToLowerInvariant() switch
        {
            "orbit" => steps[i].Subject is null,
            "alongroad" => true,
            _ => false,
        }).ToList();
        if (along.Count != 1) return steps;
        var s = steps[along[0]];
        if (s.ToHeightM is not null && s.HeightM is not null || s.HeightRangeM is not null) return steps;
        var result = steps.ToArray();
        result[along[0]] = s with { HeightM = a, ToHeightM = b };
        notes.Add(FormattableString.Invariant($"step {along[0] + 1}: from {a:0} m to {b:0} m along the step, as the request asks"));
        return result;
    }

    private static readonly Regex VaryWords = new(
        @"\b(divers\w*|variabil\w*|vari[aeo]?|variand\w*|variar\w*|differen\w*|random\w*|casual\w*|alternat\w*|cambiand\w*|mix\w*|vary\w*|varied|various|changing|change)\b",
        RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);
    private static readonly Regex HeightNoun = new(@"\b(altezz\w*|quot[ae]|height\w*|altitud\w*)\b", RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);
    private static readonly Regex SpeedNoun = new(@"\b(velocit\w*|speed\w*|andatur\w*|ritm\w*|pace)\b", RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);

    /// <summary>Whether the request asks for heights or speeds that change along a lap or a road ("altezze diverse", "varying speed").</summary>
    public static (bool Heights, bool Speeds) AsksVariation(string request)
    {
        bool h = false, s = false;
        foreach (Match m in VaryWords.Matches(request))
        {
            int a = System.Math.Max(0, m.Index - 40), b = System.Math.Min(request.Length, m.Index + m.Length + 40);
            string near = request[a..b];
            h |= HeightNoun.IsMatch(near);
            s |= SpeedNoun.IsMatch(near);
        }
        return (h, s);
    }

    /// <summary>
    /// Heights and speeds that vary along orbits of places and road runs when the request asks for them and the model
    /// gave one value: about ±30 % of the height (at least 10 m apart) and 0.6-1.4 times the speed.
    /// </summary>
    private static IntentStep[]? FillVariation(string request, IntentStep[]? steps, List<string> notes)
    {
        if (steps is null) return steps;
        var (wantH, wantS) = AsksVariation(request);
        if (!wantH && !wantS) return steps;
        static bool Varies(IntentStep s) => s.Action.Trim().ToLowerInvariant() switch
        {
            "orbit" => s.Subject is null,
            "alongroad" => true,
            _ => false,
        };
        var targets = Enumerable.Range(0, steps.Length).Where(i => Varies(steps[i])).ToList();
        bool hasH = targets.Any(i => steps[i].HeightRangeM is not null || steps[i].ToHeightM is not null);
        bool hasS = targets.Any(i => steps[i].SpeedRangeMps is not null);
        var filled = new List<string>();
        var result = steps.ToArray();
        foreach (int i in targets)
        {
            var s = result[i];
            bool road = s.Action.Trim().ToLowerInvariant() == "alongroad";
            if (wantH && !hasH)
            {
                double h = s.HeightM ?? (road ? Intent.IntentCompiler.RoadHeightM : Intent.IntentCompiler.OrbitHeightM);
                double d = System.Math.Max(5, 0.3 * h);
                double lo = System.Math.Max(Intent.IntentCompiler.MinHeightM, System.Math.Round(h - d));
                s = s with { HeightRangeM = [lo, System.Math.Max(lo + 10, System.Math.Round(h + d))] };
                filled.Add($"step {i + 1}: heights {s.HeightRangeM[0]:0}-{s.HeightRangeM[1]:0} m");
            }
            if (wantS && !hasS)
            {
                double v = s.SpeedMps ?? (road ? Intent.IntentCompiler.RoadSpeedMps : Intent.IntentCompiler.OrbitSpeedMps);
                s = s with { SpeedRangeMps = [System.Math.Max(1, System.Math.Round(0.6 * v, 1)), System.Math.Round(1.4 * v, 1)] };
                filled.Add(FormattableString.Invariant($"step {i + 1}: speeds {s.SpeedRangeMps[0]:0.#}-{s.SpeedRangeMps[1]:0.#} m/s"));
            }
            result[i] = s;
        }
        if (filled.Count > 0) notes.Add("the request asks for varying heights or speeds: " + string.Join(", ", filled));
        return result;
    }

    private static readonly Regex HoverWords = new(
        @"\b(ferm\w*|hover\w*|hold\w*|rest[ai]\w*|stay\w*|paus\w*|aspett\w*|wait\w*|immobil\w*|stazion\w*|sospes\w*)\b",
        RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);

    /// <summary>A hover with nothing to film or face: only its duration says anything.</summary>
    private static bool BareHold(IntentStep s) => s.Action.Trim().Equals("hold", StringComparison.OrdinalIgnoreCase)
        && s.LookAt is null && s.Place is null && s.Subject is null && s.CameraBearingDeg is null && s.North is null;
    /// <summary>A goto without a place or coordinates: the compiler refuses it.</summary>
    private static bool Placeless(IntentStep s) => s.Action.Trim().Equals("goto", StringComparison.OrdinalIgnoreCase)
        && s.Place is null && s.North is null && s.East is null;
    private static bool SubjectShot(IntentStep s) => s.Action.Trim().ToLowerInvariant() is "follow" or "dolly";

    /// <summary>
    /// What the 12B does with a shot's numbers: "segui l'auto per 30 secondi" became a follow without a duration
    /// followed by a hold of 30 s; "a 25 metri" a goto without a place at 25 m; and after a dolly it wrote ten holds of
    /// 1 s up to the step limit. A bare hold or a placeless goto right after a follow or dolly gives the shot its missing
    /// duration and height and goes; repeated hovers and pans go; hovers of 2 s or less the request did not ask for go.
    /// </summary>
    private static IntentStep[]? Tidy(string request, IntentStep[]? steps, List<string> notes)
    {
        if (steps is null || steps.Length < 2) return steps;
        bool hover = HoverWords.IsMatch(request);
        var list = steps.ToList();
        var did = new List<string>();
        for (int i = 0; i + 1 < list.Count; i++)
        {
            var shot = list[i];
            var next = list[i + 1];
            if (!SubjectShot(shot) || !(Placeless(next) || BareHold(next) && !hover)) continue;
            double? dur = next.DurationS ?? next.HoldS;
            if (shot.DurationS is null && dur is double d && d >= 3) { shot = shot with { DurationS = d }; did.Add($"{d:0} s"); }
            if (shot.HeightM is null && next.HeightM is double h) { shot = shot with { HeightM = h }; did.Add($"{h:0} m"); }
            list[i] = shot;
            list.RemoveAt(i + 1);
            i--;                                                     // the step after may be another piece of it
        }
        if (did.Count > 0) notes.Add($"the follow/dolly's {string.Join(" and ", did)} were in a separate step: moved into the shot");

        int before = list.Count;
        string Key(IntentStep s) => System.Text.Json.JsonSerializer.Serialize(s);
        // repeated hovers and pans only: repeated orbits are laps (MergeLaps counts them against the request)
        list = list.Where((s, i) => i == 0 || s.Action.Trim().ToLowerInvariant() is not ("hold" or "pan") || Key(s) != Key(list[i - 1])).ToList();
        if (!hover) list = list.Where((s, i) => !(BareHold(s) && (s.DurationS ?? s.HoldS ?? 0) <= 2 && list.Count > 1)).ToList();
        if (list.Count < before) notes.Add($"{before - list.Count} repeated or empty hover step{(before - list.Count == 1 ? "" : "s")} removed");
        return list.ToArray();
    }

    private static readonly Regex ClauseBreak = new(@"[,.;:]|\b(poi|quindi|then|after that|dopo)\b", RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);
    private static readonly (string Action, Regex Verb)[] ActionVerbs =
    [
        ("follow", new(@"\b(segu\w*|insegu\w*|follow\w*|track\w*|accompagn\w*)\b", RegexOptions.IgnoreCase)),
        ("orbit", new(@"\b(gir[aio]\w*|orbit\w*|circl\w*|attorno|intorno|around)\b", RegexOptions.IgnoreCase)),
        ("alongRoad", new(@"\b(percorr\w*|lungo|along|strada|road)\b", RegexOptions.IgnoreCase)),
        ("dolly", new(@"\b(dolly|avvicin\w*|towards|push)\b", RegexOptions.IgnoreCase)),
        ("reveal", new(@"\b(reveal\w*|rivel\w*|svel\w*)\b", RegexOptions.IgnoreCase)),
        ("goto", new(@"\b(vai|va|raggiung\w*|go|fly to|sorvol\w*)\b", RegexOptions.IgnoreCase)),
    ];

    /// <summary>
    /// A height the request states ("a 25 metri") that no step carries goes to the one step without a height that the
    /// sentence around it describes ("segui il jogger ... a 25 metri": the follow), or to the only step without one.
    /// </summary>
    private static IntentStep[]? FillHeight(string request, IntentStep[]? steps, List<string> notes)
    {
        if (steps is null || steps.Length == 0) return steps;
        var result = steps.ToArray();
        foreach (Match m in HeightWords.Matches(request))
        {
            double n = Number(m);
            if (n < 2 || n > 500) continue;
            bool Near(double? h) => h is double v && System.Math.Abs(v - n) <= System.Math.Max(1.5, 0.05 * n);
            if (result.Any(s => Near(s.HeightM) || Near(s.ToHeightM) || (s.HeightRangeM ?? []).Any(v => Near(v)))) continue;
            var open = Enumerable.Range(0, result.Length).Where(i => result[i].HeightM is null && result[i].Action.Trim().ToLowerInvariant() is not ("hold" or "pan")).ToList();
            // the sentence the number is in: from the previous break to the next
            int a = 0, b = request.Length;
            foreach (Match br in ClauseBreak.Matches(request))
            {
                if (br.Index + br.Length <= m.Index) a = br.Index + br.Length;
                else if (br.Index >= m.Index + m.Length) { b = br.Index; break; }
            }
            string clause = request[a..b];
            var actions = ActionVerbs.Where(v => v.Verb.IsMatch(clause)).Select(v => v.Action).ToList();
            var byVerb = open.Where(i => actions.Contains(result[i].Action.Trim(), StringComparer.OrdinalIgnoreCase)).ToList();
            int? at = byVerb.Count == 1 ? byVerb[0] : actions.Count == 0 && open.Count == 1 ? open[0] : null;
            if (at is not int k) continue;
            result[k] = result[k] with { HeightM = n };
            notes.Add($"step {k + 1} ({result[k].Action}): the request's {n.ToString("0.#", CultureInfo.InvariantCulture)} m taken as its height");
        }
        return result;
    }

    /// <summary>Actions whose length is a duration.</summary>
    private static readonly HashSet<string> Timed = ["follow", "hold", "pan", "dolly"];
    private static double Number(Match m) => double.Parse(m.Groups["n"].Value.Replace(',', '.'), CultureInfo.InvariantCulture);

    private static readonly Regex DurationWords = new(
        @"(?<least>almeno|at least|minimo)?\s*(?<![\d/.,])(?<n>\d+(?:[.,]\d+)?)\s*(?:secondi|secondo|seconds?|secs?|s)\b",
        RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);
    private static readonly Regex HeightWords = new(
        @"\b(?:a|at|to|quota(?:\s+di)?|altezza(?:\s+di)?|height(?:\s+of)?|altitude(?:\s+of)?)\s+(?<n>\d+(?:[.,]\d+)?)\s*(?:m|metri|metres|meters)\b" +
        @"(?!\s*(?:/|al\s+sec|per\s+sec|a\s+sec|da\b|dal|dalla|dallo|di\s+distanza|lontan|away|from|di\s+raggio|radius|wide|di\s+diametro|per\s+lato|sideways))" +
        @"|(?<n>\d+(?:[.,]\d+)?)\s*(?:m|metri|metres|meters)\s+(?:di\s+quota|di\s+altezza|d'altezza|in\s+altezza|high|up|of\s+altitude)",
        RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);

    /// <summary>
    /// Durations and heights the request states ("per 30 secondi", "a 25 metri") that no step of the plan carries: small
    /// models drop them (a follow without its duration flies the default 30 s). Worded for a repair message, so the model
    /// puts each number in the step it belongs to; the software cannot know which step that is.
    /// </summary>
    public static List<string> MissingNumbers(string request, MissionIntent intent)
    {
        var steps = intent.Steps ?? [];
        var missing = new List<string>();
        foreach (Match m in DurationWords.Matches(request))
        {
            double n = Number(m);
            if (n <= 0) continue;
            bool least = m.Groups["least"].Success;
            bool there = steps.Any(s => (s.DurationS ?? s.HoldS) is double d && (least ? d >= n - 0.5 : System.Math.Abs(d - n) <= System.Math.Max(1, 0.1 * n)));
            string text = $"the request says {(least ? "at least " : "")}{n.ToString("0.#", CultureInfo.InvariantCulture)} seconds (\"{m.Value.Trim()}\"), but no step has that durationS: put it in the step it belongs to";
            if (!there && !missing.Contains(text)) missing.Add(text);
        }
        foreach (Match m in HeightWords.Matches(request))
        {
            double n = Number(m);
            if (n < 2 || n > 500) continue;
            bool Near(double? h) => h is double v && System.Math.Abs(v - n) <= System.Math.Max(1.5, 0.05 * n);
            bool there = steps.Any(s => Near(s.HeightM) || Near(s.ToHeightM) || (s.HeightRangeM ?? []).Any(v => Near(v)));
            string text = $"the request says {n.ToString("0.#", CultureInfo.InvariantCulture)} m (\"{m.Value.Trim()}\"), but no step has heightM {n.ToString("0.#", CultureInfo.InvariantCulture)}: put it in the step it belongs to";
            if (!there && !missing.Contains(text)) missing.Add(text);
        }
        return missing;
    }

    /// <summary>The language to write the summary in, from common words: "Italian" or "English".</summary>
    public static string Language(string request)
    {
        string t = " " + Regex.Replace(request.ToLowerInvariant(), @"[^\p{L}]+", " ") + " ";
        // " a " is in both languages: it decides nothing
        string[] it = [" il ", " la ", " le ", " di ", " del ", " della ", " che ", " poi ", " e ", " con ", " gli ", " alla ", " al ", " per ", " un ", " una ", " sul ", " dal ",
            " da ", " fai ", " vai ", " giro ", " giri ", " attorno ", " intorno ", " metri ", " secondi ", " sopra ", " fino ", " verso ",
            " non ", " è ", " quale ", " cosa ", " nel ", " nella ", " dove ", " questo ", " quella "];
        string[] en = [" the ", " then ", " and ", " with ", " of ", " to ", " from ", " an ", " on ", " around ", " fly ",
            " lap ", " laps ", " over ", " towards ", " seconds ", " metres ", " meters "];
        return it.Count(t.Contains) > en.Count(t.Contains) ? "Italian" : "English";
    }
}
