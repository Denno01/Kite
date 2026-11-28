using Kite.Testbed.Scenarios;

namespace Kite.Testbed.Tests;

/// <summary>Runs the whole validation suite as part of `dotnet test` (about 3 s of CPU per scenario at most).</summary>
public class ScenarioTests
{
    public static IEnumerable<object[]> Ids => ScenarioLibrary.All.Select(s => new object[] { s.Id });

    [Theory]
    [MemberData(nameof(Ids))]
    public void Scenario_Passes(string id)
    {
        var scenario = ScenarioLibrary.Find(id)!;
        var r = ScenarioRunner.Run(scenario, seed: 1);
        var why = string.Join("; ", r.Checks.Where(c => !c.Passed).Select(c => $"{c.Name}: {c.Measured}")
            .Concat(r.Violations.Select(v => $"{v.RuleId}: {v.Detail}")).Append(r.Error ?? ""));
        Assert.True(r.Passed, $"{id} failed: {why}");
    }

    [Fact]
    public void SameSeed_GivesIdenticalRuns()
    {
        var s = ScenarioLibrary.Find("S03")!;
        var a = ScenarioRunner.Run(s, 3, new RunOptions { Randomise = true });
        var b = ScenarioRunner.Run(s, 3, new RunOptions { Randomise = true });
        Assert.Equal(a.Metrics["distance error RMS m"], b.Metrics["distance error RMS m"]);
        Assert.Equal(a.Stats.MaxAltitudeAgl, b.Stats.MaxAltitudeAgl);
    }
}
