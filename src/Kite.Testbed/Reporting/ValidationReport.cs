using System.Globalization;
using System.Text;
using System.Text.Json;
using Kite.Testbed.Scenarios;

namespace Kite.Testbed.Reporting;

/// <summary>Writes the validation campaign results as Markdown (human evidence) and JSON (machine-readable).</summary>
public static class ValidationReport
{
    public static string ToMarkdown(IReadOnlyList<ScenarioResult> results, string title, string? environmentNote = null)
    {
        var ci = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        int passed = results.Count(r => r.Passed);
        sb.AppendLine($"# {title}");
        sb.AppendLine();
        if (environmentNote is not null) { sb.AppendLine(environmentNote); sb.AppendLine(); }
        sb.AppendLine($"**Result: {passed}/{results.Count} runs passed.**");
        sb.AppendLine();
        sb.AppendLine("Evidence from software-in-the-loop simulation only. It does not replace hardware-in-the-loop tests, tethered and controlled-area flight tests.");
        sb.AppendLine();

        sb.AppendLine("## Summary");
        sb.AppendLine();
        sb.AppendLine("| Scenario | Title | Seeds | Passed | Requirements |");
        sb.AppendLine("|---|---|---|---|---|");
        foreach (var g in results.GroupBy(r => r.ScenarioId))
        {
            var first = g.First();
            int ok = g.Count(r => r.Passed);
            string status = ok == g.Count() ? "PASS" : "**FAIL**";
            sb.AppendLine($"| {g.Key} | {first.Title} | {g.Count()} | {status} ({ok}/{g.Count()}) | {string.Join(", ", first.Requirements)} |");
        }
        sb.AppendLine();

        sb.AppendLine("## Details");
        foreach (var r in results)
        {
            sb.AppendLine();
            sb.AppendLine($"### {r.ScenarioId} seed {r.Seed}: {(r.Passed ? "PASS" : "FAIL")}");
            sb.AppendLine();
            sb.AppendLine($"{r.Title}. Simulated {r.SimulatedSeconds.ToString("F1", ci)} s in {r.WallSeconds.ToString("F2", ci)} s wall time.");
            sb.AppendLine();
            if (r.Error is not null)
            {
                sb.AppendLine("```");
                sb.AppendLine(r.Error);
                sb.AppendLine("```");
            }
            if (r.Checks.Count > 0)
            {
                sb.AppendLine("| Check | Result | Measured | Expected |");
                sb.AppendLine("|---|---|---|---|");
                foreach (var c in r.Checks)
                    sb.AppendLine($"| {Escape(c.Name)} | {(c.Passed ? "pass" : "**FAIL**")} | {Escape(c.Measured)} | {Escape(c.Expected)} |");
                sb.AppendLine();
            }
            if (r.Violations.Count > 0)
            {
                sb.AppendLine("Safety invariant violations:");
                sb.AppendLine();
                foreach (var v in r.Violations)
                    sb.AppendLine($"- **{v.RuleId}** {v.Description}: {v.Detail} (from {v.FirstTime.ToString("F1", ci)} s to {v.LastTime.ToString("F1", ci)} s, {v.Samples} samples)");
                sb.AppendLine();
            }
            if (r.ExpectedViolations.Count > 0)
            {
                sb.AppendLine("Expected (scripted) violations: " + string.Join(", ", r.ExpectedViolations.Select(v => $"{v.RuleId} ({v.Detail})")));
                sb.AppendLine();
            }
            var s = r.Stats;
            sb.AppendLine(FormattableString.Invariant(
                $"Envelope extremes: max altitude {Fmt(s.MaxAltitudeAgl)} m, max ground speed {Fmt(s.MaxHorizontalSpeed)} m/s, max tilt {Fmt(s.MaxTiltDeg)} deg, " +
                $"min fence margin {Fmt(s.MinKeepInMargin)} m, min no-fly margin {Fmt(s.MinNoFlyMargin)} m, max pilot distance {Fmt(s.MaxPilotDistance)} m, " +
                $"min subject distance {Fmt(s.MinSubjectDistance)} m, airborne {Fmt(s.AirborneTime)} s."));
        }
        return sb.ToString();
    }

    private static string Fmt(double v) => double.IsFinite(v) ? v.ToString("F1", CultureInfo.InvariantCulture) : "n/a";
    private static string Escape(string s) => s.Replace("|", "\\|").Replace("\n", " ");

    public static string ToJson(IReadOnlyList<ScenarioResult> results)
    {
        var opts = new JsonSerializerOptions { WriteIndented = true, NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals };
        return JsonSerializer.Serialize(results.Select(r => new
        {
            r.ScenarioId, r.Title, r.Category, r.Requirements, r.Seed, r.Passed, r.SimulatedSeconds, r.WallSeconds, r.Error,
            Checks = r.Checks, Violations = r.Violations, ExpectedViolations = r.ExpectedViolations,
            Stats = new
            {
                r.Stats.MaxAltitudeAgl, r.Stats.MaxHorizontalSpeed, r.Stats.MaxTiltDeg, r.Stats.MinKeepInMargin, r.Stats.MinNoFlyMargin,
                r.Stats.MaxPilotDistance, r.Stats.MinSubjectDistance, r.Stats.AiObjectivesExecutedWhilePilotFlying, r.Stats.AirborneTime,
            },
            r.Metrics,
        }), opts);
    }
}
