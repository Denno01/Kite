using System.Diagnostics;
using System.Globalization;
using Kite.Testbed.Reporting;
using Kite.Testbed.Scenarios;

// Kite validation campaign: runs the scenario suite headless (deterministic, faster than real time) and writes a
// Markdown + JSON report. Exit code 0 = every run passed, 1 = at least one failure (CI friendly).
//
//   dotnet run --project src/Kite.Validation -c Release -- [--filter S0] [--seeds 1] [--monte-carlo 10] [--out validation-report] [--logs] [--oracle] [--list]

CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

string? filter = null;
int seeds = 1;
int monteCarlo = 0;
string outDir = "validation-report";
bool logs = false;
bool oracle = false;
for (int i = 0; i < args.Length; i++)
{
    switch (args[i])
    {
        case "--filter": filter = args[++i]; break;
        case "--seeds": seeds = int.Parse(args[++i], CultureInfo.InvariantCulture); break;
        case "--monte-carlo": monteCarlo = int.Parse(args[++i], CultureInfo.InvariantCulture); break;
        case "--out": outDir = args[++i]; break;
        case "--logs": logs = true; break;
        case "--oracle": oracle = true; break;   // the old tracker (true position + noise), to compare with the vision pipeline
        case "--list":
            foreach (var sc in ScenarioLibrary.All) Console.WriteLine($"{sc.Id,-4} {sc.Category,-11} {sc.Title}  [{string.Join(", ", sc.Requirements)}]");
            return 0;
        case "-h":
        case "--help":
            Console.WriteLine("Options: --filter <id prefix> --seeds <n> --monte-carlo <n> --out <dir> --logs --oracle --list");
            return 0;
        default:
            Console.Error.WriteLine($"unknown option {args[i]}");
            return 2;
    }
}

var scenarios = ScenarioLibrary.All.Where(s => filter is null || s.Id.StartsWith(filter, StringComparison.OrdinalIgnoreCase)).ToList();
var jobs = new List<(Scenario Scenario, int Seed, bool Randomise)>();
foreach (var s in scenarios)
{
    for (int seed = 1; seed <= seeds; seed++) jobs.Add((s, seed, false));
    if (s.MonteCarlo) for (int k = 0; k < monteCarlo; k++) jobs.Add((s, 1000 + k, true));
}

if (jobs.Count == 0 || seeds < 0 || monteCarlo < 0)
{
    Console.Error.WriteLine("Select at least one scenario and run with non-negative seed counts.");
    return 2;
}

Console.WriteLine($"Kite validation: {jobs.Count} runs ({scenarios.Count} scenarios, {seeds} nominal seed(s), {monteCarlo} Monte Carlo runs per eligible scenario)");
var sw = Stopwatch.StartNew();
var results = new ScenarioResult[jobs.Count];
var logDir = logs ? Path.Combine(outDir, "logs") : null;
Parallel.For(0, jobs.Count, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 2) }, i =>
{
    var (s, seed, rnd) = jobs[i];
    results[i] = ScenarioRunner.Run(s, seed, new RunOptions { Randomise = rnd, LogDirectory = logDir, Oracle = oracle });
    var r = results[i];
    lock (results)
    {
        Console.ForegroundColor = r.Passed ? ConsoleColor.Green : ConsoleColor.Red;
        Console.Write(r.Passed ? "PASS " : "FAIL ");
        Console.ResetColor();
        Console.WriteLine($"{r.ScenarioId} seed {r.Seed,-5} {r.Title} ({r.SimulatedSeconds:F0} s sim, {r.WallSeconds:F1} s)");
        if (!r.Passed)
        {
            foreach (var c in r.Checks.Where(c => !c.Passed)) Console.WriteLine($"       check: {c.Name}: {c.Measured} (expected {c.Expected})");
            foreach (var v in r.Violations) Console.WriteLine($"       safety: {v.RuleId} {v.Detail}");
            if (r.Error is not null) Console.WriteLine("       error: " + r.Error.Split('\n')[0]);
        }
    }
});

var ordered = results.OrderBy(r => r.ScenarioId).ThenBy(r => r.Seed).ToList();
Directory.CreateDirectory(outDir);
string note = $"Generated {DateTime.Now:yyyy-MM-dd HH:mm} on {Environment.MachineName} with .NET {Environment.Version}.";
File.WriteAllText(Path.Combine(outDir, "report.md"), ValidationReport.ToMarkdown(ordered, "Kite fly-by-wire validation report", note));
File.WriteAllText(Path.Combine(outDir, "report.json"), ValidationReport.ToJson(ordered));
int passed = ordered.Count(r => r.Passed);
Console.WriteLine($"{passed}/{ordered.Count} runs passed in {sw.Elapsed.TotalSeconds:F1} s. Report: {Path.GetFullPath(Path.Combine(outDir, "report.md"))}");
return passed == ordered.Count ? 0 : 1;
