namespace Kite.Simulation;

/// <summary>A world the sandbox and the validation suite can load.</summary>
public sealed record EnvironmentInfo(string Id, string Title, string Description, Func<WorldScene> Create);

/// <summary>Registry of the available environments.</summary>
public static class Environments
{
    public static IReadOnlyList<EnvironmentInfo> All { get; } =
    [
        new("default", "Test field", "Flat countryside with a road loop, a footpath, a farmhouse and a village behind no-fly zones. The reference site of the validation suite.", WorldScene.CreateDefault),
        new("citylife", "Milano CityLife", "Parco Tre Torri, Milan: three towers up to 209 m, CityOval, MiCo, residences protected for privacy, people in the park and traffic around.", CityLifeScene.Create),
    ];

    public static EnvironmentInfo? Find(string id) => All.FirstOrDefault(e => e.Id.Equals(id, StringComparison.OrdinalIgnoreCase));
}
