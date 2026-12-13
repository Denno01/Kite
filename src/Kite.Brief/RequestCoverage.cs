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
        Regex.IsMatch(request.ToLowerInvariant(), @"\bzoom\w*|\b\d{2,3}\s?mm\b|\btele\w*|\bwide\b|\bgrandangol\w*|\bprimo piano\b|\bclose-?up\b|\bdettaglio\b|\bfocale\b");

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
        }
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

        bool empty = look == new IntentLook();
        return intent with { Look = empty ? null : look, Steps = steps };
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
            bool there = steps.Any(s => s.HeightM is double h && System.Math.Abs(h - n) <= System.Math.Max(1.5, 0.05 * n));
            string text = $"the request says {n.ToString("0.#", CultureInfo.InvariantCulture)} m (\"{m.Value.Trim()}\"), but no step has heightM {n.ToString("0.#", CultureInfo.InvariantCulture)}: put it in the step it belongs to";
            if (!there && !missing.Contains(text)) missing.Add(text);
        }
        return missing;
    }

    /// <summary>The language to write the summary in, from common words: "Italian" or "English".</summary>
    public static string Language(string request)
    {
        string t = " " + Regex.Replace(request.ToLowerInvariant(), @"[^\p{L}]+", " ") + " ";
        string[] it = [" il ", " la ", " le ", " di ", " del ", " della ", " che ", " poi ", " e ", " con ", " gli ", " alla ", " al ", " per ", " un ", " una ", " sul ", " dal "];
        string[] en = [" the ", " then ", " and ", " with ", " of ", " to ", " from ", " a ", " an ", " on ", " around ", " fly "];
        return it.Count(t.Contains) > en.Count(t.Contains) ? "Italian" : "English";
    }
}
