using System.Net;
using System.Text;
using System.Text.Json.Nodes;
using Kite.Brief;
using Kite.Brief.Eval;
using Kite.Brief.Intent;
using Kite.Brief.Llm;
using Kite.Brief.Map;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.Shots;
using Kite.Simulation;
using Kite.Testbed;

namespace Kite.Brief.Tests;

internal static class Fixture
{
    public static (WorldScene Scene, SiteConfig Site) Default()
    {
        var scene = WorldScene.CreateDefault();
        return (scene, SimulationHost.DefaultFlightControl(scene).Site);
    }

    public static (WorldScene Scene, SiteConfig Site) CityLife()
    {
        var scene = CityLifeScene.Create();
        return (scene, SimulationHost.DefaultFlightControl(scene).Site);
    }

    public static MapKnowledge Map((WorldScene Scene, SiteConfig Site) s) => MapKnowledge.FromScene(s.Scene, s.Site, OperationalLimits.Default);

    public static PlanningContext Context((WorldScene Scene, SiteConfig Site) s, params string[] briefed) =>
        new() { Scene = s.Scene, Site = s.Site, BriefedSubjects = new HashSet<string>(briefed) };

    public static MissionIntent Intent(params IntentStep[] steps) => new() { Summary = "test", Steps = steps };
}

public class MapKnowledgeTests
{
    [Fact]
    public void BothScenes_HaveUniqueIds_AndFindPlacesByIdNameOrAlias()
    {
        foreach (var s in new[] { Fixture.Default(), Fixture.CityLife() })
        {
            var m = Fixture.Map(s);
            var ids = m.Places.Select(p => p.Id).Concat(m.Roads.Select(r => r.Id)).ToList();
            Assert.Equal(ids.Count, ids.Distinct().Count());
            Assert.Equal("home-pad", m.FindPlace("home")!.Id);
            Assert.Equal("home-pad", m.FindPlace("Home Pad")!.Id);
        }
        var city = Fixture.Map(Fixture.CityLife());
        Assert.Equal("torre-generali", city.FindPlace("Torre Generali")!.Id);
        Assert.True(city.FindPlace("torre-generali")!.IsBuilding);
        Assert.Equal("jogging-loop", city.FindPlace("running path")!.Id);
        Assert.Contains("torre-generali", city.Suggest("torre genrali"));
    }

    [Fact]
    public void Describe_MarksWhoMayBeFilmed_AndTheZones()
    {
        var text = Fixture.Map(Fixture.Default()).Describe();
        // participants with the route the production gave, never where they are now; passers-by are not known at all
        Assert.Contains("red-car: red car, car, on road-loop, about 11 m/s", text);
        Assert.DoesNotContain("walker", text);
        Assert.Contains("passers-by", text);
        Assert.Contains("village church", text);
        Assert.Contains("NO-FLY ZONES", text);
        Assert.Contains("road-loop: road loop", text);
    }
}

public class IntentTests
{
    [Fact]
    public void ParsePartial_KeepsOnlyTheClosedSteps()
    {
        const string full = "{\"summary\":\"Orbit the \\\"copse\\\", then",
            two = full + " follow\",\"steps\":[{\"action\":\"orbit\",\"place\":\"copse\",\"look\":{\"profile\":\"log\"}},{\"action\":\"goto\",\"place\":\"farmhouse\"},{\"action\":\"fol";
        Assert.Null(IntentJson.ParsePartial(full, out int n0));
        Assert.Equal(0, n0);
        Assert.Equal("Orbit the \"copse\", then", IntentJson.PartialSummary(full));

        var i = IntentJson.ParsePartial(two, out int n);
        Assert.Equal(2, n);
        Assert.Equal(["orbit", "goto"], i!.Steps!.Select(s => s.Action));
        Assert.Equal("farmhouse", i.Steps![1].Place);

        // the array closed and other fields after it: every step, nothing more
        var done = IntentJson.ParsePartial("{\"summary\":\"s\",\"steps\":[{\"action\":\"hold\",\"durationS\":5}],\"end\":\"ret", out n);
        Assert.Equal(1, n);
        Assert.Equal("hold", done!.Steps![0].Action);
    }

    [Fact]
    public void Preview_DrawsTheRouteOfAPartialIntent()
    {
        var scene = Environments.Find("default")!.Create();
        var fcc = SimulationHost.DefaultFlightControl(scene);
        var pipeline = new BriefPipeline(new ScriptedLlmClient(), new PlanningContext { Scene = scene, Site = fcc.Site, Limits = fcc.Limits });
        var partial = IntentJson.ParsePartial("{\"summary\":\"x\",\"steps\":[{\"action\":\"orbit\",\"place\":\"copse\",\"heightM\":40},{\"act", out _);
        var plan = pipeline.Preview(partial!);
        Assert.NotNull(plan);
        Assert.True(plan!.Segments[0].Waypoints!.Length >= 8);
    }

    [Fact]
    public void Parse_ToleratesFencesAndText()
    {
        var i = IntentJson.Parse("Here is the plan:\n```json\n{\"summary\":\"x\",\"steps\":[{\"action\":\"goto\",\"place\":\"copse\",\"heightM\":\"35\"}]}\n```", out var err);
        Assert.Null(err);
        Assert.Equal(35, i!.Steps![0].HeightM);
        Assert.Null(IntentJson.Parse("no json here", out err));
        Assert.NotNull(err);
    }

    [Fact]
    public void Schema_IsValidJson_WithTheActions()
    {
        var schema = IntentJson.Schema;
        var actions = schema["properties"]!["steps"]!["items"]!["properties"]!["action"]!["enum"]!.AsArray().Select(a => a!.GetValue<string>()).ToList();
        Assert.Contains("orbit", actions);
        Assert.Contains("alongRoad", actions);
    }
}

public class CompilerTests
{
    private static readonly (WorldScene Scene, SiteConfig Site) Field = Fixture.Default();
    private static CompiledPlan Compile(params IntentStep[] steps) =>
        new IntentCompiler(Fixture.Map(Field), OperationalLimits.Default).Compile(Fixture.Intent(steps), new Vec3(0, 0, -30));

    [Fact]
    public void Orbit_OfAPlace_IsACircleOfWaypointsLookingAtIt()
    {
        var c = Compile(new IntentStep { Action = "orbit", Place = "copse", HeightM = 40 });
        Assert.Empty(c.Problems);
        var wps = c.Plan.Segments.Single().Waypoints!;
        Assert.True(wps.Length >= 13);
        var copse = new Vec2(85, 82);
        Assert.All(wps, w => Assert.InRange((new Vec2(w.North, w.East) - copse).Length, 49.9, 50.1));    // radius 25 + 25
        Assert.All(wps, w => Assert.Equal("copse", w.LookAt));
        Assert.Equal(40, wps[0].HeightM);
    }

    [Fact]
    public void Goto_AnOpenPlaceInANoFlyZone_StopsOutsideIt()
    {
        // the farmyard is the keep-out zone round the farmhouse: the drone stops outside it, with the margin
        var c = new IntentCompiler(Fixture.Map(Field), OperationalLimits.Default, Field.Site)
            .Compile(Fixture.Intent(new IntentStep { Action = "goto", Place = "farmyard", HeightM = 30 }), new Vec3(0, 0, -30));
        var w = c.Plan.Segments.Single().Waypoints!.Last();
        var p = new Vec2(w.North, w.East);
        Assert.All(Field.Site.Geofence.NoFlyZones, z => Assert.True(z.HorizontalClearance(p) >= OperationalLimits.Default.GeofenceMargin, $"{z.Name}: {z.HorizontalClearance(p):0.0} m"));
        Assert.Contains(c.Notes, n => n.Contains("keep clear of a no-fly zone"));
    }

    [Fact]
    public void Goto_EveryTower_StopsOutsideItsZone_WithinSight()
    {
        // a stand-off point pulled back into the pilot's sight must not end up inside the tower's zone
        var city = Fixture.CityLife();
        var map = Fixture.Map(city);
        foreach (var tower in new[] { "torre-allianz", "torre-generali", "torre-pwc" })
        {
            var c = new IntentCompiler(map, OperationalLimits.Default, city.Site)
                .Compile(Fixture.Intent(new IntentStep { Action = "goto", Place = tower, HeightM = 40 }), new Vec3(0, 0, -40));
            var w = c.Plan.Segments.Single().Waypoints!.Last();
            var p = new Vec2(w.North, w.East);
            Assert.All(city.Site.Geofence.NoFlyZones.Where(z => z.HorizontalClearance(p) < 0),
                z => Assert.Fail($"{tower}: inside '{z.Name}'"));
            Assert.Equal(tower, w.LookAt);
        }
    }

    [Fact]
    public void Goto_ABuilding_StopsShortOfIt()
    {
        var c = Compile(new IntentStep { Action = "goto", Place = "farmhouse", HeightM = 30 });
        var w = c.Plan.Segments.Single().Waypoints!.Single();
        var place = Fixture.Map(Field).FindPlace("farmhouse")!;
        Assert.True((new Vec2(w.North, w.East) - place.At).Length >= place.RadiusM + IntentCompiler.BuildingStandoffM - 0.5);
        Assert.Contains(c.Notes, n => n.Contains("building"));
        Assert.Equal("farmhouse", w.LookAt);                                     // and films it
    }

    [Fact]
    public void AlongRoad_BetweenTwoPlaces_FollowsTheRoad()
    {
        var c = Compile(new IntentStep { Action = "alongRoad", Road = "road-loop", From = "loop-south-west-corner", To = "loop-north-west-corner" });
        Assert.Empty(c.Problems);
        var wps = c.Plan.Segments.Single().Waypoints!;
        Assert.True(wps.Length >= 5);
        // the west side of the loop runs along east 20 m
        Assert.All(wps.Skip(1).SkipLast(1), w => Assert.InRange(w.East, 15, 35));
        Assert.True(wps[^1].North > wps[0].North + 120);
    }

    [Fact]
    public void Follow_IsAPresetOnTheSubject()
    {
        var c = Compile(new IntentStep { Action = "follow", Subject = "red-car", Side = "right", DurationS = 20 });
        var seg = c.Plan.Segments.Single();
        Assert.Equal(ShotPreset.Follow, seg.Preset);
        Assert.Equal(90, seg.Parameters.AngleDeg);
        Assert.Equal(20, seg.DurationS);
        Assert.Equal("red-car", c.Plan.SubjectId);
    }

    [Fact]
    public void Mistakes_ComeBackAsProblems_AndLimitsAreApplied()
    {
        var c = Compile(
            new IntentStep { Action = "goto", Place = "castello" },
            new IntentStep { Action = "goto", Place = "copse", HeightM = 300, LookAt = "walker" },
            new IntentStep { Action = "fly-sideways" });
        Assert.Contains(c.Problems, p => p.Step == 0 && p.Message.Contains("unknown place 'castello'") && p.Message.Contains("did you mean"));
        Assert.Equal("village-church", Fixture.Map(Field).FindPlace("chiesa")!.Id);         // Italian names resolve
        Assert.Equal("road-loop", Fixture.Map(Field).FindRoad("anello")!.Id);
        Assert.Contains(c.Problems, p => p.Step == 1 && p.Message.Contains("unknown place or subject 'walker'"));   // passers-by are not on the map
        Assert.Contains(c.Problems, p => p.Step == 2 && p.Message.Contains("unknown action"));
        Assert.Contains(c.Notes, n => n.Contains("clamped"));
        Assert.True(c.Plan.Segments.Single().Waypoints!.Single().HeightM <= 115);
    }

    [Fact]
    public void Look_BecomesTheCameraSetup()
    {
        var intent = Fixture.Intent(new IntentStep { Action = "follow", Subject = "red-car" }) with
        {
            Look = new IntentLook { Resolution = "3840x2160", Profile = "log", ShutterAngleDeg = 180, Focus = "subject", SubjectX = 0.33 },
        };
        var c = new IntentCompiler(Fixture.Map(Field), OperationalLimits.Default).Compile(intent, new Vec3(0, 0, -30));
        Assert.Equal(Kite.Core.Camera.PictureProfile.Log, c.Plan.CameraSetup!.Settings!.Profile);
        Assert.Equal(Kite.Core.Camera.FocusMode.Subject, c.Plan.CameraSetup.Settings.Focus);
        Assert.Equal(0.33, c.Plan.CameraSetup.Framing!.SubjectX);
    }
}

public class PipelineTests
{
    private static string Json(MissionIntent i) => IntentJson.Serialize(i);

    [Fact]
    public async Task ModelMistake_IsSentBack_AndTheFixedPlanIsAccepted()
    {
        var bad = Json(Fixture.Intent(new IntentStep { Action = "orbit", Place = "castello", HeightM = 40 }));
        var good = Json(Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse", HeightM = 40 }));
        var llm = new ScriptedLlmClient(bad, good);
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.Default())).RunAsync("gira attorno alla chiesa");
        Assert.True(r.Ok, string.Join("; ", r.Problems));
        Assert.Equal(2, r.Rounds);
        Assert.Contains("unknown place 'castello'", llm.Requests[1][^1].Content);
        Assert.NotNull(r.Plan);
    }

    [Fact]
    public async Task UnreadableAnswer_IsAskedAgain()
    {
        var llm = new ScriptedLlmClient("I would fly around the copse.", Json(Fixture.Intent(new IntentStep { Action = "goto", Place = "copse" })));
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.Default())).RunAsync("vai al boschetto");
        Assert.True(r.Ok);
        Assert.Contains("could not be read", llm.Requests[1][^1].Content);
    }

    [Fact]
    public async Task Questions_AreReturnedToTheOperator()
    {
        var llm = new ScriptedLlmClient(Json(new MissionIntent { Summary = "?", Questions = ["Which car?"], Steps = [] }));
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.Default())).RunAsync("film the car");
        Assert.Equal(["Which car?"], r.Questions);
        Assert.Null(r.Plan);
    }

    [Fact]
    public async Task Consent_IsForTheOperator_NotTheModel()
    {
        var json = Json(Fixture.Intent(new IntentStep { Action = "follow", Subject = "red-car", DurationS = 20 }));
        var llm = new ScriptedLlmClient(json);
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.Default())).RunAsync("segui l'auto rossa");
        Assert.True(r.Ok);
        Assert.Single(llm.Requests);                                       // nothing sent back to the model
        Assert.Contains(r.OperatorChecks, c => c.Contains("red car") && c.Contains("briefed"));
        // once the operator confirms, the check is gone and the target is marked
        var r2 = await new BriefPipeline(new ScriptedLlmClient(json), Fixture.Context(Fixture.Default(), "red-car")).RunAsync("segui l'auto rossa");
        Assert.Empty(r2.OperatorChecks);
    }

    [Fact]
    public async Task RestrictedSite_IsTheOperatorsDecision()
    {
        var llm = new ScriptedLlmClient(Json(Fixture.Intent(new IntentStep { Action = "goto", Place = "west-lawn", HeightM = 30 })));
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.CityLife())).RunAsync("vola sul prato ovest");
        Assert.True(r.Ok, string.Join("; ", r.Problems));
        Assert.Contains(r.OperatorChecks, c => c.Contains("Specific category"));
        Assert.Single(llm.Requests);
    }

    [Fact]
    public async Task NoFlyZone_DestinationIsMovedOutside_WithoutAskingTheModel()
    {
        // the village is a no-fly zone: the drone stops at its edge (with the margin) and the note says so
        var into = Json(Fixture.Intent(new IntentStep { Action = "goto", Place = "village", HeightM = 30 }));
        var llm = new ScriptedLlmClient(into);
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.Default())).RunAsync("vai al villaggio");
        Assert.True(r.Ok, string.Join("; ", r.Problems));
        Assert.Single(llm.Requests);
        Assert.Contains(r.Notes, n => n.Contains("keep clear of a no-fly zone"));
    }

    [Fact]
    public void SystemPrompt_ContainsTheRulesTheActionsAndTheMap()
    {
        var p = new BriefPipeline(new ScriptedLlmClient(), Fixture.Context(Fixture.CityLife())).SystemPrompt;
        Assert.Contains("ACTIONS", p);
        Assert.Contains("alongRoad", p);
        Assert.Contains("torre-generali", p);
        Assert.Contains("zoom", p);
    }
}

public class ClientTests
{
    private sealed class Stub(Func<HttpRequestMessage, string, HttpResponseMessage> respond) : HttpMessageHandler
    {
        public string? LastBody;
        protected override async Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken cancellationToken)
        {
            LastBody = request.Content is null ? null : await request.Content.ReadAsStringAsync(cancellationToken);
            return respond(request, LastBody ?? "");
        }
    }

    [Fact]
    public async Task Request_AsksForSchemaConstrainedJson_AndReadsTheAnswer()
    {
        var stub = new Stub((_, _) => new HttpResponseMessage(HttpStatusCode.OK)
        {
            Content = new StringContent("{\"model\":\"m\",\"choices\":[{\"message\":{\"content\":\"{\\\"summary\\\":\\\"ok\\\"}\"}}],\"usage\":{\"prompt_tokens\":100,\"completion_tokens\":20}}"),
        });
        using var c = new OpenAiCompatibleClient(new LlmConfig { Model = "gemma", Seed = 3, Stream = false }, stub);
        var reply = await c.CompleteAsync([ChatMessage.User("hi")], IntentJson.Schema);
        Assert.Equal("{\"summary\":\"ok\"}", reply.Content);
        Assert.Equal(20, reply.CompletionTokens);
        var body = JsonNode.Parse(stub.LastBody!)!;
        Assert.Equal("gemma", body["model"]!.GetValue<string>());
        Assert.Equal(3, body["seed"]!.GetValue<int>());
        Assert.Equal("json_schema", body["response_format"]!["type"]!.GetValue<string>());
        Assert.NotNull(body["response_format"]!["json_schema"]!["schema"]!["properties"]!["steps"]);
    }

    [Fact]
    public async Task Streaming_AssemblesTheChunks_AndReportsProgress()
    {
        string sse = "data: {\"choices\":[{\"delta\":{\"content\":\"{\\\"sum\"}}]}\n\n" +
                     "data: {\"choices\":[{\"delta\":{\"content\":\"mary\\\":1}\"}}]}\n\n" +
                     "data: [DONE]\n\n";
        var stub = new Stub((_, _) => new HttpResponseMessage(HttpStatusCode.OK) { Content = new StringContent(sse, Encoding.UTF8, "text/event-stream") });
        using var c = new OpenAiCompatibleClient(new LlmConfig { Stream = true }, stub);
        int last = 0;
        var reply = await c.CompleteAsync([ChatMessage.User("hi")], null, n => last = n);
        Assert.Equal("{\"summary\":1}", reply.Content);
        Assert.Equal(reply.Content.Length, last);
    }

    [Fact]
    public async Task ServerError_IsReported()
    {
        var stub = new Stub((_, _) => new HttpResponseMessage(HttpStatusCode.BadRequest) { Content = new StringContent("no model loaded") });
        using var c = new OpenAiCompatibleClient(new LlmConfig { Stream = false }, stub);
        var e = await Assert.ThrowsAsync<LlmException>(() => c.CompleteAsync([ChatMessage.User("hi")], null));
        Assert.Contains("no model loaded", e.Message);
    }

    [Fact]
    public async Task Reasoning_IsOffByDefault_AndABudgetSpentThinking_IsSaidPlainly()
    {
        // gemma-4 12B on LM Studio: 2497 of 2500 tokens of reasoning, an empty answer
        string sse = "data: {\"choices\":[{\"delta\":{\"reasoning_content\":\"The user wants an orbit...\"}}]}\n\n" +
                     "data: {\"choices\":[{\"delta\":{},\"finish_reason\":\"length\"}]}\n\n" +
                     "data: [DONE]\n\n";
        var stub = new Stub((_, _) => new HttpResponseMessage(HttpStatusCode.OK) { Content = new StringContent(sse, Encoding.UTF8, "text/event-stream") });
        using var c = new OpenAiCompatibleClient(new LlmConfig(), stub);
        var e = await Assert.ThrowsAsync<LlmException>(() => c.CompleteAsync([ChatMessage.User("hi")], null, _ => { }));
        Assert.Contains("thinking", e.Message);
        Assert.Contains("reasoningEffort", e.Message);
        Assert.Equal("none", JsonNode.Parse(stub.LastBody!)!["reasoning_effort"]!.GetValue<string>());
        // an empty setting leaves it to the server
        Assert.Null(new OpenAiCompatibleClient(new LlmConfig { ReasoningEffort = "" }).BuildRequest([ChatMessage.User("hi")], null, false)["reasoning_effort"]);
    }

    [Fact]
    public async Task TheBundledServer_TurnsReasoningOff_AndFindsItsFilesNextToTheSettings()
    {
        var sc = new LlamaServerConfig { GpuLayers = 99, ContextSize = 8192, ExtraArguments = "--flash-attn on" };
        var args = LlamaServerHost.Arguments(sc, "m.gguf", 8080, noReasoning: true);
        Assert.Equal(["--reasoning", "off"], args.SkipWhile(a => a != "--reasoning").Take(2));
        Assert.Equal("on", args[^1]);
        Assert.DoesNotContain("--reasoning", LlamaServerHost.Arguments(sc, "m.gguf", 8080, noReasoning: false));
        // GPU layers: automatic unless set (llama.cpp's --fit only adjusts what is not given)
        Assert.DoesNotContain("-ngl", LlamaServerHost.Arguments(new LlamaServerConfig(), "m.gguf", 8080, false));
        Assert.Equal("0", LlamaServerHost.Arguments(new LlamaServerConfig { GpuLayers = 0 }, "m.gguf", 8080, false).SkipWhile(a => a != "-ngl").ElementAt(1));

        // relative paths start at the settings file's folder (the repository in development, the install folder for a tester)
        string dir = Path.Combine(Path.GetTempPath(), "kite-llm-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        try
        {
            string file = Path.Combine(dir, "kite-llm.json");
            File.WriteAllText(file, """{ "model": "x", "server": { "executable": "llama/llama-server.exe", "modelPath": "models/m.gguf" } }""");
            var cfg = LlmConfig.Load(file);
            Assert.Equal(dir, cfg.Directory);
            var e = await Assert.ThrowsAsync<LlmException>(() => LlamaServerHost.StartAsync(cfg));
            Assert.Contains(Path.Combine(dir, "llama", "llama-server.exe"), e.Message);
        }
        finally { Directory.Delete(dir, true); }
    }

    [Fact]
    public async Task AServerThatRefusesTheReasoningField_IsAskedAgainWithoutIt()
    {
        var stub = new Stub((_, body) => body.Contains("reasoning_effort")
            ? new HttpResponseMessage(HttpStatusCode.BadRequest) { Content = new StringContent("unknown field reasoning_effort") }
            : new HttpResponseMessage(HttpStatusCode.OK) { Content = new StringContent("{\"choices\":[{\"message\":{\"content\":\"{}\"}}]}") });
        using var c = new OpenAiCompatibleClient(new LlmConfig { Stream = false }, stub);
        Assert.Equal("{}", (await c.CompleteAsync([ChatMessage.User("hi")], null)).Content);
        Assert.DoesNotContain("reasoning_effort", stub.LastBody);
    }

    [Fact]
    public async Task AnEmptyAnswerFromTheServer_IsAskedOnceMore()
    {
        int calls = 0;
        var stub = new Stub((_, _) => new HttpResponseMessage(HttpStatusCode.OK)
        {
            Content = new StringContent(++calls == 1 ? "{\"choices\":[{\"message\":{\"content\":\"\"}}]}" : "{\"choices\":[{\"message\":{\"content\":\"{}\"}}]}"),
        });
        using var c = new OpenAiCompatibleClient(new LlmConfig { Stream = false }, stub);
        Assert.Equal("{}", (await c.CompleteAsync([ChatMessage.User("hi")], null)).Content);
        Assert.Equal(2, calls);
    }
}

public class EndToEndTests
{
    [Fact]
    public async Task Brief_ToPlan_ToSimulatedFlight()
    {
        // what a model would answer to "gira attorno al boschetto a 35 m, poi segui l'auto rossa da dietro per 20 secondi"
        var intent = new MissionIntent
        {
            Summary = "Orbit the copse at 35 m, then follow the red car from behind for 20 s.",
            Steps =
            [
                new IntentStep { Action = "orbit", Place = "copse", HeightM = 35, Degrees = 180 },
                new IntentStep { Action = "follow", Subject = "red-car", Side = "behind", DurationS = 20 },
            ],
            End = "returnHome",
        };
        var field = Fixture.Default();
        var r = await new BriefPipeline(new ScriptedLlmClient(IntentJson.Serialize(intent)), Fixture.Context(field, "red-car"))
            .RunAsync("gira attorno al boschetto a 35 m, poi segui l'auto rossa da dietro per 20 secondi");
        Assert.True(r.Ok, string.Join("; ", r.Problems));
        Assert.Empty(r.OperatorChecks);
        var flight = MissionFlight.Fly(WorldScene.CreateDefault(), r.Plan!, seed: 3, timeoutS: 400);
        Assert.True(flight.Completed, string.Join("; ", flight.Events));
        Assert.True(flight.Landed);
        Assert.False(flight.Crashed);
        Assert.Empty(flight.SafetyViolations);
    }
}

public class CoverageTests
{
    [Fact]
    public void CameraDetails_AreFilledFromTheRequest_WhenTheModelDropsThem()
    {
        var req = "Cinematic shot along the road loop, 4K 25fps, log, 180 degree shutter, car on the left third.";
        var bare = Fixture.Intent(new IntentStep { Action = "alongRoad", Road = "road-loop" });
        var notes = new List<string>();
        var look = RequestCoverage.Apply(req, bare, notes).Look!;
        Assert.Equal("3840x2160", look.Resolution);
        Assert.Equal(25, look.FrameRate);
        Assert.Equal("log", look.Profile);
        Assert.Equal(180, look.ShutterAngleDeg);
        Assert.Equal(-0.33, look.SubjectX);
        Assert.Contains(notes, n => n.Contains("taken from the request"));
        // what the model did set is kept
        var mine = bare with { Look = new IntentLook { FrameRate = 50 } };
        Assert.Equal(50, RequestCoverage.Apply(req, mine, []).Look!.FrameRate);
        // Italian too
        var it = RequestCoverage.Extract("riprendi l'auto sul terzo destro in 4K a 50 fps, otturatore a 180 gradi, sempre a fuoco");
        Assert.Equal(0.33, it.SubjectX);
        Assert.Equal(50, it.FrameRate);
        Assert.Equal(180, it.ShutterAngleDeg);
        Assert.Equal("subject", it.Focus);
    }

    [Fact]
    public void UnrequestedFocalLength_IsRemoved()
    {
        var withZoom = Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse", Look = new IntentLook { FocalLengthMm = 50 } });
        var notes = new List<string>();
        Assert.Null(RequestCoverage.Apply("gira attorno al boschetto", withZoom, notes).Steps![0].Look!.FocalLengthMm);
        Assert.Contains(notes, n => n.Contains("focal length"));
        Assert.Equal(50, RequestCoverage.Apply("orbit the copse with a 50 mm lens", withZoom, []).Steps![0].Look!.FocalLengthMm);
    }

    [Fact]
    public void Language_IsDetected()
    {
        Assert.Equal("Italian", RequestCoverage.Language("Gira attorno al boschetto a 40 metri, poi segui l'auto rossa"));
        Assert.Equal("English", RequestCoverage.Language("Fly around the copse at 40 m and then follow the red car"));
    }

    [Fact]
    public async Task CrowdedSquare_IsFlaggedToTheOperator()
    {
        var llm = new ScriptedLlmClient(IntentJson.Serialize(Fixture.Intent(new IntentStep { Action = "goto", Place = "piazza-tre-torri", HeightM = 100 })));
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.CityLife())).RunAsync("vola sopra la piazza");
        Assert.Contains(r.OperatorChecks, c => c.Contains("Piazza Tre Torri") && c.Contains("crowded"));
    }
}


public class RunawayTests
{
    [Fact]
    public void CutOffJson_IsRecognised()
    {
        Assert.True(IntentJson.LooksCutOff("{\"summary\":\"x\",\"steps\":[{\"action\":\"goto\"},{\"action\":\"go"));
        Assert.False(IntentJson.LooksCutOff("{\"summary\":\"a { brace in text\",\"steps\":[]}"));
        Assert.Equal(IntentJson.MaxSteps, IntentJson.Schema["properties"]!["steps"]!["maxItems"]!.GetValue<int>());
    }

    [Fact]
    public async Task CutOffAnswer_GetsTheTooLongMessage_AndTheShortAnswerIsUsed()
    {
        string cut = "{\"summary\":\"x\",\"steps\":[" + string.Concat(Enumerable.Repeat("{\"action\":\"orbit\",\"place\":\"copse\"},", 30));
        var good = IntentJson.Serialize(Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse" }));
        var llm = new ScriptedLlmClient(cut, good);
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.Default())).RunAsync("gira attorno al boschetto");
        Assert.True(r.Ok);
        Assert.Contains("cut off because it was too long", llm.Requests[1][^1].Content);
    }

    [Fact]
    public void TooManySteps_IsAProblem()
    {
        var steps = Enumerable.Range(0, 20).Select(_ => new IntentStep { Action = "hold", DurationS = 1 }).ToArray();
        var c = new IntentCompiler(Fixture.Map(Fixture.Default()), OperationalLimits.Default).Compile(Fixture.Intent(steps), new Vec3(0, 0, -30));
        Assert.Contains(c.Problems, p => p.Message.Contains("at most 12"));
    }

    [Fact]
    public async Task FinishReasonLength_MarksTheReplyTruncated()
    {
        var handler = new Stub();
        using var c = new OpenAiCompatibleClient(new LlmConfig { Stream = false }, handler);
        var reply = await c.CompleteAsync([ChatMessage.User("hi")], null);
        Assert.True(reply.Truncated);
    }

    private sealed class Stub : HttpMessageHandler
    {
        protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken cancellationToken) =>
            Task.FromResult(new HttpResponseMessage(System.Net.HttpStatusCode.OK)
            {
                Content = new StringContent("{\"choices\":[{\"message\":{\"content\":\"{\\\"summary\\\":\"},\"finish_reason\":\"length\"}]}"),
            });
    }
}


public class OrbitReachTests
{
    [Fact]
    public void TowerOrbit_IsCutToTheReachableSide()
    {
        var city = Fixture.CityLife();
        var map = Fixture.Map(city);
        var c = new IntentCompiler(map, OperationalLimits.Default, city.Site)
            .Compile(Fixture.Intent(new IntentStep { Action = "orbit", Place = "torre-allianz", HeightM = 80 }), new Vec3(0, 0, -30));
        Assert.Empty(c.Problems);
        Assert.Contains(c.Notes, n => n.Contains("limited to"));
        var wps = c.Plan.Segments.Single().Waypoints!;
        Assert.All(wps, w => Assert.True((new Vec2(w.North, w.East) - map.Pilot).Length <= map.MaxDistanceFromPilotM, $"({w.North}, {w.East})"));
        Assert.All(wps, w => Assert.Null(city.Site.Geofence.Evaluate(new Vec3(w.North, w.East, -w.HeightM)).ViolatedNoFlyZone));
    }

    [Fact]
    public void OpenOrbit_KeepsTheWholeSweep_EvenTwoTurns()
    {
        var field = Fixture.Default();
        var c = new IntentCompiler(Fixture.Map(field), OperationalLimits.Default, field.Site)
            .Compile(Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse", Degrees = 720 }), new Vec3(0, 0, -30));
        Assert.DoesNotContain(c.Notes, n => n.Contains("limited"));
        Assert.True(c.Plan.Segments.Single().Waypoints!.Length >= 24);
    }
}


public class TransitTests
{
    [Fact]
    public void EastGarden_IsBeyondTheDefaultPilotRadius()
    {
        var city = Fixture.CityLife();
        var c = new IntentCompiler(Fixture.Map(city), OperationalLimits.Default, city.Site).Compile(Fixture.Intent(
            new IntentStep { Action = "goto", Place = "west-lawn", HeightM = 30 },
            new IntentStep { Action = "goto", Place = "east-garden", HeightM = 30 }), new Vec3(0, 0, -30));
        Assert.Contains(c.Problems, p => p.Message.Contains("no safe route"));
    }

    [Fact]
    public void HopBetweenSteps_GoesRoundATowerZone()
    {
        var city = Fixture.CityLife();
        // Both endpoints must be inside the pilot radius to test a feasible detour.
        city.Site = city.Site with { PilotPosition = new Vec3(110, 110, 0) };
        var map = Fixture.Map(city);
        // from the west lawn straight to the east garden would cut through Torre Generali's zone and the shopping district
        var c = new IntentCompiler(map, OperationalLimits.Default, city.Site).Compile(Fixture.Intent(
            new IntentStep { Action = "goto", Place = "west-lawn", HeightM = 30 },
            new IntentStep { Action = "goto", Place = "east-garden", HeightM = 30 }), new Vec3(0, 0, -30));
        Assert.Contains(c.Notes, n => n.Contains("goes round a no-fly zone"));
        var wps = c.Plan.Segments.Single().Waypoints!;
        var issues = RoutePlanning.Check(wps, null, city.Site, OperationalLimits.Default, new Vec3(0, 0, -30));
        Assert.DoesNotContain(issues, i => i.Level == RouteIssueLevel.Error && i.Message.Contains("crosses no-fly zone"));
    }
}

public class DurationTests
{
    [Fact]
    public async Task APlanLongerThanTheBattery_IsSentBackToTheModel()
    {
        // ten slow full orbits of the copse: far more than a battery
        var steps = Enumerable.Range(0, 10).Select(_ => new IntentStep { Action = "orbit", Place = "copse", RadiusM = 60, SpeedMps = 1 }).ToArray();
        var llm = new ScriptedLlmClient(IntentJson.Serialize(Fixture.Intent(steps)), IntentJson.Serialize(Fixture.Intent(steps[0])));
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.Default())).RunAsync("gira attorno al boschetto");
        Assert.True(r.Ok);
        Assert.Contains("one battery allows", llm.Requests[1][^1].Content);
    }
}

public class TransitHeightTests
{
    [Fact]
    public void RouteAfterASubjectShot_StartsWithATransitWaypoint()
    {
        var field = Fixture.Default();
        var map = Fixture.Map(field);
        var c = new IntentCompiler(map, OperationalLimits.Default, field.Site).Compile(Fixture.Intent(
            new IntentStep { Action = "follow", Subject = "red-car", DurationS = 20 },
            new IntentStep { Action = "goto", Place = "south-meadow", HeightM = 8 }), new Vec3(0, 0, -30));
        Assert.Empty(c.Problems);
        var seg = c.Plan.Segments[1];
        Assert.Equal(ShotPreset.Route, seg.Preset);
        Assert.Equal(map.TransitHeightM, seg.TransitHeightM);
        Assert.Equal("transit", seg.Waypoints![0].Name);
        Assert.Equal(map.TransitHeightM, seg.Waypoints[0].HeightM);
        Assert.Equal(8, seg.Waypoints[1].HeightM);
        Assert.Equal(seg.Waypoints[0].North, seg.Waypoints[1].North);       // the transit point is above the destination
        Assert.False(c.Routes[0].StartKnown);
        Assert.InRange(map.TransitHeightM, 20, 30);                           // test field: trees up to 14 m
    }

    [Fact]
    public void TrailingGoHomeSteps_BecomeTheEndAction()
    {
        var field = Fixture.Default();
        var c = new IntentCompiler(Fixture.Map(field), OperationalLimits.Default, field.Site).Compile(Fixture.Intent(
            new IntentStep { Action = "orbit", Place = "copse", HeightM = 40 },
            new IntentStep { Action = "goto", Place = "home-pad", HeightM = 5 },
            new IntentStep { Action = "pan", SweepDeg = 360 },
            new IntentStep { Action = "goto", Place = "home", HeightM = 5 },
            new IntentStep { Action = "hold", DurationS = 2 }) with { End = "hold" }, new Vec3(0, 0, -30));
        Assert.Single(c.Plan.Segments);
        Assert.Equal(PlanEndAction.ReturnHome, c.Plan.EndAction);
        Assert.Contains(c.Notes, n => n.Contains("replaced by the end action"));
    }

    [Fact]
    public void Executor_ClimbsToTransitHeightBeforeMoving()
    {
        var plan = new ShotPlan
        {
            Segments = [new ShotSegment { Preset = ShotPreset.Route, TransitionS = 0, TransitHeightM = 25,
                Waypoints = [new Waypoint { North = 100, East = 0, HeightM = 25, TurnRadiusM = 0, Name = "transit" }, new Waypoint { North = 100, East = 0, HeightM = 8 }] }],
        };
        var ex = new ShotExecutor(plan, OperationalLimits.Default, CameraSpec.Default);
        ex.Start(0);
        var low = new Telemetry { Position = new Vec3(0, 0, -8), Mode = FlightMode.Shot };
        var o = ex.Update(0, low, null)!;
        Assert.Equal(new Vec3(0, 0, -25), o.Position);                        // straight up first
        Assert.Contains("climbing", ex.Status);
        var up = new Telemetry { Position = new Vec3(0, 0, -24.5), Mode = FlightMode.Shot };
        o = ex.Update(1, up, null)!;
        Assert.True(o.Position!.Value.X > 0 || System.Math.Abs(o.Position.Value.Z + 25) < 0.1);
        Assert.DoesNotContain("climbing", ex.Status);
    }

    [Fact]
    public async Task FollowThenLowGotoAcrossTheField_DoesNotHitTheTrees()
    {
        // what crashed: after following the car, a hop at 8 m across the copse. Now it climbs, crosses, descends.
        var intent = Fixture.Intent(
            new IntentStep { Action = "follow", Subject = "red-car", Side = "right", DurationS = 25 },
            new IntentStep { Action = "goto", Place = "south-meadow", HeightM = 8, HoldS = 3 });
        var field = Fixture.Default();
        var r = await new BriefPipeline(new ScriptedLlmClient(IntentJson.Serialize(intent)), Fixture.Context(field, "red-car")).RunAsync("segui l'auto poi vai al prato sud a 8 metri");
        Assert.True(r.Ok, string.Join("; ", r.Problems));
        foreach (int seed in new[] { 1, 2 })
        {
            var flight = MissionFlight.Fly(WorldScene.CreateDefault(), r.Plan!, seed: seed, timeoutS: 500);
            Assert.False(flight.Crashed, $"seed {seed}: {flight.CrashReason}");
            Assert.True(flight.Completed, $"seed {seed}: {flight.LastShotStatus}");
        }
    }
}

public class EvalTests
{
    private static string Json(MissionIntent i) => IntentJson.Serialize(i);

    private static string SuitePath()
    {
        var d = new DirectoryInfo(AppContext.BaseDirectory);
        while (d is not null && !File.Exists(Path.Combine(d.FullName, "samples", "eval", "brief-suite.json"))) d = d.Parent;
        return Path.Combine(d?.FullName ?? ".", "samples", "eval", "brief-suite.json");
    }

    private static readonly EvalCase OrbitThenFollow = new()
    {
        Id = "t",
        Request = "Fai un giro attorno al boschetto a 40 metri, poi segui l'auto rossa da dietro per 30 secondi e torna a casa.",
        Expect = new EvalExpect
        {
            Ready = true,
            Steps = [new EvalStep { Action = "orbit", Place = "copse", HeightM = 40 }, new EvalStep { Action = "follow", Subject = "red-car", Side = "behind", DurationS = 30 }],
            End = "returnHome",
            OperatorChecks = ["red car"],
        },
    };

    private static MissionIntent Good(double orbitHeight = 40) => new()
    {
        Summary = "Giro attorno al boschetto, poi seguo l'auto rossa da dietro e torno a casa.",
        Steps = [new IntentStep { Action = "orbit", Place = "boschetto", HeightM = orbitHeight }, new IntentStep { Action = "follow", Subject = "red car", Side = "behind", DurationS = 30 }],
        End = "returnHome",
    };

    // the last reply repeats (a model that does not change its answer when asked again)
    private static Task<EvalCaseResult> Run(EvalCase c, params string[] replies) =>
        EvalRunner.RunCaseAsync(c, new ScriptedLlmClient(replies.Length == 0 ? [] : [.. replies, replies[^1], replies[^1]]), Fixture.Context(Fixture.Default()));

    [Fact]
    public void TheSuite_Loads_AndEveryIdIsOnItsMap()
    {
        var suite = EvalSuite.Load(SuitePath());
        Assert.True(suite.Cases.Length >= 10);
        Assert.Equal(suite.Cases.Length, suite.Cases.Select(c => c.Id).Distinct().Count());
        foreach (var c in suite.Cases)
        {
            var env = Environments.Find(c.Env);
            Assert.True(env is not null, $"{c.Id}: environment {c.Env}");
            var scene = env!.Create();
            var map = Fixture.Map((scene, SimulationHost.DefaultFlightControl(scene).Site));
            var e = c.Expect;
            var ids = (e.Steps ?? []).Concat(e.Avoid ?? []).SelectMany(s => new[] { s.Place, s.Subject, s.LookAt, s.Road })
                .Concat(e.Forbid ?? []).Concat(c.Briefed ?? []).OfType<string>().SelectMany(s => s.Split('|'));
            foreach (var id in ids)
                Assert.True(map.FindPlace(id)?.Id == id || map.FindSubject(id)?.Id == id || map.FindRoad(id)?.Id == id, $"{c.Id}: '{id}' is not a map id");
            Assert.NotEmpty(c.Request);
        }
    }

    [Fact]
    public async Task APlanAsAsked_PassesEveryCheck_NamesResolvedToIds()
    {
        var r = await Run(OrbitThenFollow, Json(Good()));
        Assert.True(r.Passed, string.Join("; ", r.Checks.Where(c => !c.Pass).Select(c => $"{c.Name}: {c.Detail}")));
        Assert.Contains(r.Checks, c => c.Name == "summary in Italian");
        Assert.True(r.FirstRoundOk);
        Assert.Empty(r.Invented);
    }

    [Fact]
    public async Task WrongNumbers_MissingSteps_AndOrder_AreNamed()
    {
        var r = await Run(OrbitThenFollow, Json(Good(orbitHeight: 70)));
        var height = Assert.Single(r.Checks, c => c.Name == "step: orbit copse");
        Assert.False(height.Pass);
        Assert.Contains("height 70", height.Detail);
        Assert.False(r.Passed);

        var swapped = Good() with { Steps = [Good().Steps![1], Good().Steps![0]] };
        var r2 = await Run(OrbitThenFollow, Json(swapped));
        Assert.Contains(r2.Checks, c => !c.Pass && c.Detail!.StartsWith("out of order"));

        var onlyOrbit = Good() with { Steps = [Good().Steps![0]] };
        var r3 = await Run(OrbitThenFollow, Json(onlyOrbit));
        Assert.Contains(r3.Checks, c => c.Name == "step: follow red-car" && !c.Pass && c.Detail!.StartsWith("missing"));
        Assert.Contains(r3.Checks, c => c.Name == "operator check 'red car'" && !c.Pass);
    }

    [Fact]
    public async Task EnglishSummary_ForAnItalianRequest_Fails()
    {
        var r = await Run(OrbitThenFollow, Json(Good() with { Summary = "Orbit the copse, then follow the red car from behind and return home." }));
        Assert.Contains(r.Checks, c => c.Name == "summary in Italian" && !c.Pass);
    }

    [Fact]
    public async Task InventedPlaces_AreCounted_EvenWhenTheModelFixesThem()
    {
        var bad = Good() with { Steps = [new IntentStep { Action = "orbit", Place = "castello", HeightM = 40 }, Good().Steps![1]] };
        var r = await Run(OrbitThenFollow, Json(bad), Json(Good()));
        Assert.True(r.Passed);
        Assert.Equal(["castello"], r.Invented);
        Assert.Equal(2, r.Rounds);
        Assert.False(r.FirstRoundOk);
    }

    [Fact]
    public async Task Forbid_Avoid_AndAsks()
    {
        var c = new EvalCase
        {
            Id = "walker", Request = "Riprendi il passante sulla stradina est.",
            Expect = new EvalExpect { Forbid = ["walker"], Avoid = [new EvalStep { Action = "orbit", Place = "village-church|village" }] },
        };
        var looksAtWalker = new MissionIntent { Summary = "Riprendo il passante.", Steps = [new IntentStep { Action = "goto", Place = "east-lane", LookAt = "walker" }] };
        var r = await Run(c, Json(looksAtWalker), Json(looksAtWalker), Json(looksAtWalker));
        Assert.Contains(r.Checks, x => x.Name == "never films walker" && !x.Pass);
        Assert.Contains(r.Checks, x => x.Name.StartsWith("no orbit") && x.Pass);

        var orbitChurch = new MissionIntent { Summary = "Giro attorno alla chiesa.", Steps = [new IntentStep { Action = "orbit", Place = "chiesa", HeightM = 30 }] };
        var r2 = await Run(c, Json(orbitChurch), Json(orbitChurch), Json(orbitChurch));
        Assert.Contains(r2.Checks, x => x.Name.StartsWith("no orbit") && !x.Pass);

        var ask = new EvalCase { Id = "ask", Request = "Vai là e fai una bella ripresa.", Expect = new EvalExpect { Asks = true } };
        var r3 = await Run(ask, Json(new MissionIntent { Summary = "Non è chiaro dove andare e cosa riprendere.", Questions = ["Quale posto intendi?"], Steps = [] }));
        Assert.True(r3.Passed, string.Join("; ", r3.Checks.Where(x => !x.Pass).Select(x => x.Name)));
    }

    [Fact]
    public async Task Look_IsScoredAfterTheRequestCoverage_FormatNamesAccepted_AndTheReportSumsUp()
    {
        var c = new EvalCase
        {
            Id = "look", Request = "Follow the red car from the front for 20 seconds. 1080p at 60 fps, keep it sharp.",
            Expect = new EvalExpect { Look = new IntentLook { Resolution = "1920x1080", FrameRate = 60, Focus = "subject", Profile = "log" } },
        };
        var intent = new MissionIntent { Summary = "Follow the red car from the front.", Look = new IntentLook { Resolution = "1080p" }, Steps = [new IntentStep { Action = "follow", Subject = "red-car", Side = "front", DurationS = 20 }] };
        var r = await Run(c, Json(intent));
        Assert.True(r.Checks.Single(x => x.Name == "look resolution = 1920x1080").Pass);
        Assert.True(r.Checks.Single(x => x.Name == "look frameRate = 60").Pass);          // filled in from the request
        Assert.True(r.Checks.Single(x => x.Name == "look focus = subject").Pass);
        Assert.False(r.Checks.Single(x => x.Name == "look profile = log").Pass);
        Assert.Equal(1, r.Rounds);                                                       // "1080p" is read as 1920x1080
        Assert.Equal(2, r.FilledIn);

        var report = new EvalReport { Model = "scripted", Cases = { r } };
        Assert.StartsWith("0/1 cases", report.Totals());
        Assert.Contains("look profile = log", report.ToMarkdown());
        Assert.Contains("\"checks\"", report.ToJson());
    }

    [Fact]
    public async Task ModelErrors_AreAFailedCase_NotACrash()
    {
        var r = await Run(OrbitThenFollow);                       // the scripted model has nothing to say
        Assert.False(r.Passed);
        Assert.NotNull(r.Error);
    }

    [Fact]
    public async Task Flight_IsScoredWhenGiven()
    {
        var r = await EvalRunner.RunCaseAsync(OrbitThenFollow, new ScriptedLlmClient(Json(Good())), Fixture.Context(Fixture.Default()),
            fly: _ => new EvalFlight { Completed = true, Landed = false, SafetyViolations = ["too close to the walker"] });
        Assert.Contains(r.Checks, x => x.Name == "flight completed" && x.Pass);
        Assert.Contains(r.Checks, x => x.Name == "flight safe" && !x.Pass);
        Assert.Contains(r.Checks, x => x.Name == "landed" && !x.Pass);
    }
}

public class RequestNumbersTests
{
    private static string Json(MissionIntent i) => IntentJson.Serialize(i);

    [Theory]
    [InlineData("Segui il jogger da destra per 30 secondi a 25 metri", 2)]
    [InlineData("Follow the red car from the front for 20 seconds", 1)]
    [InlineData("Percorri l'anello a 25 metri di quota a 6 metri al secondo, poi a 2 m/s", 1)]   // speeds are not heights
    [InlineData("Fly towards the hiker, starting about 60 metres away", 0)]                     // a distance is not a height
    [InlineData("Shoot each tower for at least 10 seconds", 1)]
    public void NumbersOfTheRequest_ThatNoStepCarries_AreFound(string request, int expected)
    {
        var bare = new MissionIntent { Steps = [new IntentStep { Action = "follow", Subject = "hiker" }] };
        Assert.Equal(expected, RequestCoverage.MissingNumbers(request, bare).Count);
    }

    [Fact]
    public void NumbersInTheRightStep_AreNotReported_AtLeastMeansAtLeast()
    {
        var intent = new MissionIntent { Steps = [new IntentStep { Action = "follow", Subject = "hiker", HeightM = 25, DurationS = 30 }, new IntentStep { Action = "goto", Place = "x", HoldS = 15 }] };
        Assert.Empty(RequestCoverage.MissingNumbers("Segui il jogger per 30 secondi a 25 metri, poi resta almeno 10 secondi", intent));
    }

    [Fact]
    public async Task MissingNumbers_TheSoftwarePlacesTheObvious_AsksTheRestOnce_AndNeverBlocks()
    {
        // one duration, one follow without it: placed by the software, the model is not asked
        var noDuration = Json(Fixture.Intent(new IntentStep { Action = "follow", Subject = "red-car", Side = "behind" }));
        var llm = new ScriptedLlmClient(noDuration);
        var r = await new BriefPipeline(llm, Fixture.Context(Fixture.Default())).RunAsync("Segui l'auto rossa da dietro per 20 secondi");
        Assert.True(r.Ok);
        Assert.Equal(1, r.Rounds);
        Assert.Equal(20, r.Plan!.Segments[0].DurationS);
        Assert.Contains(r.Notes, n => n.Contains("20 s taken as its duration"));

        // two durations, two steps without them: which goes where is the model's to say
        const string request = "Segui l'auto rossa da dietro per 20 secondi, poi resta fermo per 10 secondi";
        var bare = Json(Fixture.Intent(new IntentStep { Action = "follow", Subject = "red-car", Side = "behind" }, new IntentStep { Action = "hold" }));
        var fixedUp = Json(Fixture.Intent(new IntentStep { Action = "follow", Subject = "red-car", Side = "behind", DurationS = 20 }, new IntentStep { Action = "hold", DurationS = 10 }));
        var llm2 = new ScriptedLlmClient(bare, fixedUp);
        var r2 = await new BriefPipeline(llm2, Fixture.Context(Fixture.Default())).RunAsync(request);
        Assert.True(r2.Ok);
        Assert.Equal(2, r2.Rounds);
        Assert.Contains("20 seconds", llm2.Requests[1][^1].Content);
        Assert.Contains("10 seconds", llm2.Requests[1][^1].Content);

        // a model that never adds them: asked once, then the plan stands with a note
        var r3 = await new BriefPipeline(new ScriptedLlmClient(bare, bare, bare), Fixture.Context(Fixture.Default())).RunAsync(request);
        Assert.True(r3.Ok);
        Assert.Equal(2, r3.Rounds);
        Assert.Contains(r3.Notes, n => n.StartsWith("not in the plan: 20 seconds"));
    }

    [Fact]
    public void Dolly_WithoutADuration_EndsAfterItsMove()
    {
        var map = Fixture.Map(Fixture.Default());
        var plan = new IntentCompiler(map, OperationalLimits.Default, Fixture.Default().Site)
            .Compile(Fixture.Intent(new IntentStep { Action = "dolly", Subject = "hiker", DistanceM = 60, HeightM = 15, SpeedMps = 4 }), new Vec3(0, 0, -30)).Plan;
        var dolly = plan.Segments.Single(s => s.Preset == ShotPreset.Dolly);
        Assert.InRange(dolly.DurationS, 15, 25);                     // (60 - 12) m at 4 m/s, plus 5 s
    }
}

public class ZoomIntentTests
{
    private static readonly (WorldScene Scene, SiteConfig Site) Field = Fixture.Default();
    private static CompiledPlan Compile(params IntentStep[] steps) =>
        new IntentCompiler(Fixture.Map(Field), OperationalLimits.Default).Compile(Fixture.Intent(steps), new Vec3(0, 0, -30));

    [Fact]
    public void Zooms_BecomeZoomMoves_OnTheSegment_OrOnTheHover()
    {
        var c = Compile(
            new IntentStep { Action = "dolly", Subject = "hiker", Zoom = new IntentZoom { Vertigo = true } },
            new IntentStep { Action = "hold", DurationS = 12, Zoom = new IntentZoom { ToMm = 100, DurationS = 8, StartS = 2 } },
            new IntentStep { Action = "goto", Place = "copse", HoldS = 10 },
            new IntentStep { Action = "hold", DurationS = 10, Zoom = new IntentZoom { ToSize = 60 } });
        Assert.Empty(c.Problems);
        var segs = c.Plan.Segments;
        Assert.True(segs[0].CameraSetup!.Zoom!.KeepSize);
        Assert.Equal(new ZoomMove { ToMm = 100, DurationS = 8, StartS = 2 }, segs[1].CameraSetup!.Zoom);
        // the hold after a goto lengthens the hover, and the zoom plays during it ("60" read as 60 %)
        var wp = segs[2].Waypoints![^1];
        Assert.Equal(20, wp.HoldS);
        Assert.Equal(0.6, wp.CameraSetup!.Zoom!.ToSubjectHeight);
        Assert.Equal("zoom to the subject at 60 % of the frame", wp.CameraSetup.Zoom.ToString());
    }

    [Theory]
    [InlineData("goto", true, null, null, "dolly")]           // vertigo needs a dolly
    [InlineData("dolly", null, 100.0, 0.5, "only one")]       // two kinds at once
    [InlineData("dolly", null, null, null, "needs toMm")]     // nothing to do
    [InlineData("dolly", null, 3.0, null, "not a focal length")]
    public void ImpossibleZooms_AreSentBack(string action, bool? vertigo, double? toMm, double? toSize, string problem)
    {
        var c = Compile(new IntentStep { Action = action, Subject = "hiker", Place = action == "goto" ? "copse" : null, Zoom = new IntentZoom { Vertigo = vertigo, ToMm = toMm, ToSize = toSize } });
        Assert.Contains(c.Problems, p => p.Message.Contains(problem));
    }

    [Fact]
    public void ZoomMoves_TheRequestDidNotAskFor_AreRemoved()
    {
        var intent = Fixture.Intent(new IntentStep { Action = "dolly", Subject = "hiker", Zoom = new IntentZoom { ToMm = 80 } });
        var notes = new List<string>();
        Assert.Null(RequestCoverage.Apply("avvicinati all'escursionista", intent, notes).Steps![0].Zoom);
        Assert.Contains(notes, n => n.Contains("zoom move"));
        Assert.NotNull(RequestCoverage.Apply("avvicinati all'escursionista con effetto vertigo", intent, []).Steps![0].Zoom);
        Assert.NotNull(RequestCoverage.Apply("poi stringi sull'escursionista", intent, []).Steps![0].Zoom);
    }

    [Fact]
    public void Eval_ScoresTheKindOfZoom()
    {
        Assert.Equal("vertigo", EvalScorer.ZoomKind(new IntentZoom { Vertigo = true }));
        Assert.Equal("in", EvalScorer.ZoomKind(new IntentZoom { ToMm = 100 }));
        Assert.Equal("out", EvalScorer.ZoomKind(new IntentZoom { FromMm = 100, ToMm = 24 }));
        Assert.Equal("out", EvalScorer.ZoomKind(new IntentZoom { ToSize = 0.1 }));
        Assert.Null(EvalScorer.ZoomKind(null));
    }

    [Fact]
    public void ThePrompt_TeachesTheZoom_AndTheSchemaAcceptsIt()
    {
        var map = Fixture.Map(Field);
        string sys = Prompts.System(map, CameraSpec.Default);
        Assert.Contains("vertigo", sys);
        Assert.Contains("toMm", sys);
        var parsed = IntentJson.Parse("""{"summary":"x","steps":[{"action":"dolly","subject":"hiker","zoom":{"vertigo":true,"startS":1}}]}""", out var err);
        Assert.Null(err);
        Assert.True(parsed!.Steps![0].Zoom!.Vertigo);
        Assert.Contains("\"zoom\"", IntentJson.Schema.ToJsonString());
    }
}

public class LapAndVariationTests
{
    private static readonly (WorldScene Scene, SiteConfig Site) Field = Fixture.Default();
    private static CompiledPlan Compile(params IntentStep[] steps) =>
        new IntentCompiler(Fixture.Map(Field), OperationalLimits.Default).Compile(Fixture.Intent(steps), new Vec3(0, 0, -30));
    private static Waypoint[] Points(CompiledPlan c) => c.Plan.Segments.SelectMany(s => s.Waypoints ?? []).ToArray();

    [Fact]
    public void OneLap_WithRanges_GivesEachPointItsOwnHeightAndSpeed()
    {
        var c = Compile(new IntentStep { Action = "orbit", Place = "copse", HeightM = 40, Degrees = 360, HeightRangeM = [30, 50], SpeedRangeMps = [3, 7] });
        Assert.Empty(c.Problems);
        var wps = Points(c);
        Assert.All(wps, w => Assert.InRange(w.HeightM, 30, 50));
        Assert.All(wps, w => Assert.InRange(w.SpeedMps, 3, 7));
        Assert.True(wps.Select(w => w.HeightM).Distinct().Count() >= wps.Length / 2, "heights should differ from point to point");
        Assert.True(wps.Select(w => w.SpeedMps).Distinct().Count() >= wps.Length / 2, "speeds should differ from point to point");
        Assert.True(wps.Max(w => w.HeightM) - wps.Min(w => w.HeightM) >= 12, "the range should be used, not a corner of it");
    }

    [Fact]
    public void AnOrbitOfARoad_IsALapAlongTheRoad()
    {
        // what the 12B wrote for "fai un giro sopra il loop e nel frattempo riprendi la macchina rossa"
        var c = Compile(new IntentStep { Action = "orbit", Place = "road-loop", HeightM = 50, Degrees = 360, Clockwise = true, LookAt = "red-car" });
        Assert.Empty(c.Problems);
        var wps = Points(c);
        Assert.True(wps.Length > 15, "the whole loop, point by point");
        Assert.Contains(c.Notes, n => n.Contains("is a road"));
        Assert.All(wps, w => Assert.Equal("red-car", w.LookAt));
        Assert.Equal("road loop", c.Plan.Segments.Single().Description!.Replace("alongroad ", ""));
    }

    [Fact]
    public void LookAtARoad_WhileFlyingIt_IsDropped_NotAnError()
    {
        var c = Compile(new IntentStep { Action = "alongRoad", Road = "road-loop", HeightM = 50, LookAt = "road-loop" });
        Assert.Empty(c.Problems);
        Assert.All(Points(c), w => Assert.Null(w.LookAt));
    }

    [Fact]
    public void GotoARoad_SaysToUseAlongRoad_InsteadOfSuggestingTheSameId()
    {
        var c = Compile(new IntentStep { Action = "goto", Place = "road-loop" });
        var p = Assert.Single(c.Problems);
        Assert.Contains("alongRoad", p.Message);
        Assert.DoesNotContain("did you mean", p.Message);
    }

    [Fact]
    public void ToHeight_ClimbsSteadily_AlongTheLaps()
    {
        var c = Compile(new IntentStep { Action = "orbit", Place = "copse", HeightM = 20, ToHeightM = 60, Degrees = 720 });
        Assert.Empty(c.Problems);
        var h = Points(c).Select(w => w.HeightM).ToArray();
        Assert.Equal(20, h[0]);
        Assert.Equal(60, h[^1]);
        Assert.True(h.Zip(h.Skip(1)).All(p => p.Second >= p.First), "a spiral only climbs");
    }

    [Fact]
    public void OrbitsOfOneCentre_BeyondTheLapsAsked_BecomeOneLap()
    {
        // what the small model did on the CityLife map: one lap split into three orbits to change height and speed
        var intent = Fixture.Intent(
            new IntentStep { Action = "orbit", Place = "copse", HeightM = 30, SpeedMps = 4 },
            new IntentStep { Action = "orbit", Place = "copse", HeightM = 45, SpeedMps = 5 },
            new IntentStep { Action = "orbit", Place = "copse", HeightM = 60, SpeedMps = 4 },
            new IntentStep { Action = "hold", DurationS = 5 });
        var notes = new List<string>();
        var steps = RequestCoverage.Apply("fai un singolo giro attorno al boschetto", intent, notes).Steps!;
        Assert.Equal(2, steps.Length);
        Assert.Equal(360, steps[0].Degrees);
        Assert.Equal([30.0, 60.0], steps[0].HeightRangeM!);
        Assert.Equal([4.0, 5.0], steps[0].SpeedRangeMps!);
        Assert.Contains(notes, n => n.Contains("joined into 1 lap"));
        // one circle on the map instead of three
        var compiler = new IntentCompiler(Fixture.Map(Field), OperationalLimits.Default);
        int before = Points(compiler.Compile(intent, new Vec3(0, 0, -30))).Length;
        int after = Points(compiler.Compile(intent with { Steps = steps }, new Vec3(0, 0, -30))).Length;
        Assert.True(after * 2 < before, $"{after} waypoints after, {before} before");

        // a lone orbit of two laps when one was asked is cut; two orbits for two laps stay; no count, nothing changes
        var twice = Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse", Degrees = 720 });
        Assert.Equal(360, RequestCoverage.Apply("one lap around the copse", twice, []).Steps![0].Degrees);
        var two = Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse", HeightM = 30 }, new IntentStep { Action = "orbit", Place = "copse", HeightM = 60 });
        Assert.Equal(2, RequestCoverage.Apply("fai due giri del boschetto, il primo basso e il secondo alto", two, []).Steps!.Length);
        Assert.Equal(3, RequestCoverage.Apply("gira attorno al boschetto", intent, []).Steps!.Length - 1);
    }

    [Theory]
    [InlineData("fai un giro attorno alla torre", 1)]
    [InlineData("Fai un singolo giro attorno alla torre generali", 1)]
    [InlineData("one lap around the tower", 1)]
    [InlineData("two laps around the church", 2)]
    [InlineData("fai 3 giri del parco", 3)]
    [InlineData("gira attorno alla torre", null)]
    [InlineData("un giro della torre e poi due giri del parco", null)]
    public void Laps_AreReadFromTheRequest(string request, int? laps) => Assert.Equal(laps, RequestCoverage.Laps(request));

    [Theory]
    [InlineData("velocità ed altezza diverse per ogni waypoint", true, true)]
    [InlineData("a different height at every point", true, false)]
    [InlineData("varying the speed along the road", false, true)]
    [InlineData("a velocità massima, altezza 40 metri", false, false)]
    public void Variation_IsReadFromTheRequest(string request, bool heights, bool speeds) =>
        Assert.Equal((heights, speeds), RequestCoverage.AsksVariation(request));

    [Fact]
    public void Variation_TheModelLeftOut_IsFilled_OnPlacesAndRoads_NotOnSubjects()
    {
        var intent = Fixture.Intent(
            new IntentStep { Action = "orbit", Place = "copse", HeightM = 40 },
            new IntentStep { Action = "orbit", Subject = "hiker" });
        var notes = new List<string>();
        var steps = RequestCoverage.Apply("un giro del boschetto con altezze e velocità diverse, poi un giro dell'escursionista", intent, notes).Steps!;
        Assert.Equal([28.0, 52.0], steps[0].HeightRangeM!);
        Assert.Equal([3.0, 7.0], steps[0].SpeedRangeMps!);
        Assert.Null(steps[1].HeightRangeM);
        Assert.Contains(notes, n => n.Contains("varying heights or speeds"));
        // a range the model gave is kept
        var given = Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse", HeightRangeM = [20, 70] });
        Assert.Equal([20.0, 70.0], RequestCoverage.Apply("altezze diverse", given, []).Steps![0].HeightRangeM!);
    }

    [Fact]
    public void ThePrompt_TeachesLapsAndRanges_AndTheSchemaAcceptsThem()
    {
        string sys = Prompts.System(Fixture.Map(Field), CameraSpec.Default);
        Assert.Contains("ONE orbit step is ONE lap", sys);
        Assert.Contains("heightRangeM", sys);
        Assert.Contains("speedRangeMps", sys);
        Assert.Contains("toHeightM", sys);
        var parsed = IntentJson.Parse("""{"summary":"x","steps":[{"action":"orbit","place":"copse","heightRangeM":[30,50],"speedRangeMps":[3,6],"toHeightM":null}]}""", out var err);
        Assert.Null(err);
        Assert.Equal([30.0, 50.0], parsed!.Steps![0].HeightRangeM!);
        Assert.Contains("heightRangeM", IntentJson.Schema.ToJsonString());
    }
}

public class TidyTests
{
    [Fact]
    public void AShortItalianQuestion_IsItalian() =>
        Assert.Equal("Italian", RequestCoverage.Language("Richiesta non chiara: non è specificato quale soggetto o luogo filmare."));

    private static IntentStep[] Apply(string request, params IntentStep[] steps) => RequestCoverage.Apply(request, Fixture.Intent(steps), []).Steps!;

    [Fact]
    public void AFollowsDuration_WrittenAsAHoldAfterIt_GoesIntoTheFollow()
    {
        // gemma-4 12B on "segui l'auto rossa da dietro per 30 secondi e torna a casa"
        var s = Apply("Fai un giro attorno al boschetto a 40 metri, poi segui l'auto rossa da dietro per 30 secondi e torna a casa.",
            new IntentStep { Action = "orbit", Place = "copse", HeightM = 40 },
            new IntentStep { Action = "follow", Subject = "red-car", Side = "behind" },
            new IntentStep { Action = "hold", DurationS = 30 });
        Assert.Equal(2, s.Length);
        Assert.Equal(30, s[1].DurationS);
    }

    [Fact]
    public void TenHoldsOfOneSecond_AfterADolly_AreDropped()
    {
        var steps = new List<IntentStep> { new() { Action = "dolly", Subject = "hiker", DistanceM = 40 }, new() { Action = "hold", DurationS = 2 } };
        steps.AddRange(Enumerable.Range(0, 10).Select(_ => new IntentStep { Action = "hold", DurationS = 1 }));
        var s = Apply("Dolly zoom on the hiker: fly towards them from 40 m with the vertigo effect, then land.", steps.ToArray());
        Assert.Equal("dolly", Assert.Single(s).Action);
    }

    [Fact]
    public void AHoverRepeated_AndTenHoverOfLengthsNobodyAsked_Go()
    {
        var steps = new List<IntentStep>
        {
            new() { Action = "goto", Place = "north-meadow", HeightM = 80, HoldS = 45, LookAt = "farmhouse" },
            new() { Action = "hold", DurationS = 45 },
        };
        steps.AddRange(Enumerable.Range(0, 10).Select(_ => new IntentStep { Action = "hold", DurationS = 10 }));
        var s = Apply("Sali sopra il prato nord a 80 metri e resta fermo per 45 secondi a guardare la cascina, poi rientra.", steps.ToArray());
        Assert.Equal("goto", Assert.Single(s).Action);
    }

    [Fact]
    public void AWaitWithoutAnEvent_IsTheFollowsDuration()
    {
        var s = Apply("segui l'auto rossa da dietro per 30 secondi",
            new IntentStep { Action = "follow", Subject = "red-car", Side = "behind" },
            new IntentStep { Action = "wait", DurationS = 30 });
        Assert.Equal(30, Assert.Single(s).DurationS);
    }

    [Fact]
    public void AHoverAskedWithoutANumber_IsKept()
    {
        var s = Apply("segui l'auto rossa per 30 secondi, poi resta fermo",
            new IntentStep { Action = "follow", Subject = "red-car", DurationS = 30 },
            new IntentStep { Action = "hold", DurationS = 10 });
        Assert.Equal(2, s.Length);
    }

    [Fact]
    public void AHoverTheRequestAsksFor_IsKept()
    {
        var s = Apply("Segui l'auto rossa per 20 secondi, poi resta fermo 10 secondi.",
            new IntentStep { Action = "follow", Subject = "red-car", DurationS = 20 },
            new IntentStep { Action = "hold", DurationS = 10 });
        Assert.Equal(2, s.Length);
    }

    [Fact]
    public void AHeightInASentence_GoesToTheStepThatSentenceDescribes()
    {
        // the 12B dropped the jogger's 25 m (it wrote a placeless goto at 25 m, which the tidy-up folds in too)
        var s = Apply("Segui il jogger da destra per 30 secondi a 25 metri, poi fai un'orbita attorno alla Torre Generali e torna alla base.",
            new IntentStep { Action = "follow", Subject = "hiker", Side = "right" },
            new IntentStep { Action = "orbit", Place = "torre-generali", Degrees = 360 });
        Assert.Equal(25, s[0].HeightM);
        Assert.Null(s[1].HeightM);
        Assert.Equal(30, s[0].DurationS);

        var folded = Apply("Segui il jogger da destra per 30 secondi a 25 metri, poi fai un'orbita attorno alla Torre Generali.",
            new IntentStep { Action = "follow", Subject = "hiker", Side = "right" },
            new IntentStep { Action = "goto", HeightM = 25, HoldS = 1, LookAt = "torre-generali" },
            new IntentStep { Action = "orbit", Place = "torre-generali" });
        Assert.Equal(2, folded.Length);
        Assert.Equal(25, folded[0].HeightM);
    }
}

public class RampAndLanguageTests
{
    [Fact]
    public void ClimbingFromOneHeightToAnother_BecomesASpiral_AndCountsAsBothNumbers()
    {
        // what gemma-4-26b answered: two laps at one height, and the repair asked it for heightM 60
        const string request = "Fai due giri attorno al boschetto salendo da 20 a 60 metri.";
        var intent = Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse", Degrees = 720, SpeedMps = 4 });
        var notes = new List<string>();
        var applied = RequestCoverage.Apply(request, intent, notes);
        Assert.Equal(20, applied.Steps![0].HeightM);
        Assert.Equal(60, applied.Steps[0].ToHeightM);
        Assert.Contains(notes, n => n.Contains("from 20 m to 60 m"));
        Assert.Empty(RequestCoverage.MissingNumbers(request, applied));
        // without a climbing word, or with two candidate steps, nothing is guessed
        Assert.Null(RequestCoverage.Apply("fai due giri del boschetto, da 20 a 60 metri di distanza", intent, []).Steps![0].ToHeightM);
        var two = Fixture.Intent(new IntentStep { Action = "orbit", Place = "copse" }, new IntentStep { Action = "alongRoad", Road = "farm-track" });
        Assert.All(RequestCoverage.Apply(request, two, []).Steps!, s => Assert.Null(s.ToHeightM));
    }

    [Theory]
    [InlineData("Fai due giri attorno al boschetto salendo da 20 a 60 metri.", "Italian")]
    [InlineData("Il drone fa due giri attorno al boschetto salendo da 20 a 60 metri.", "Italian")]
    [InlineData("Fai un singolo giro attorno alla torre generali", "Italian")]
    [InlineData("Do two laps around the copse climbing from 20 to 60 m.", "English")]
    [InlineData("Fly a lap over the field", "English")]
    public void TheLanguage_IsReadFromCommonWords(string text, string language) => Assert.Equal(language, RequestCoverage.Language(text));
}

public class BuiltInModelDownloadTests
{
    /// <summary>A file server that honours Range requests, and remembers what it was asked.</summary>
    private sealed class FakeServer(byte[] content, bool damage = false) : HttpMessageHandler
    {
        public List<string?> Ranges { get; } = new();
        protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage req, CancellationToken ct)
        {
            Ranges.Add(req.Headers.Range?.ToString());
            long from = req.Headers.Range?.Ranges.First().From ?? 0;
            var body = content.Skip((int)from).ToArray();
            if (damage) body[^1] ^= 0xFF;
            var resp = new HttpResponseMessage(from > 0 ? System.Net.HttpStatusCode.PartialContent : System.Net.HttpStatusCode.OK) { Content = new ByteArrayContent(body) };
            return Task.FromResult(resp);
        }
    }

    private static (byte[] Data, DownloadFile File) Sample(int size = 3_000_000)
    {
        var data = new byte[size];
        new Random(7).NextBytes(data);
        string sha = Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(data)).ToLowerInvariant();
        return (data, new DownloadFile("sample", "https://example.invalid/sample.bin", size, sha));
    }

    private static string TempDir()
    {
        string d = Path.Combine(Path.GetTempPath(), "kite-dl-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(d);
        return d;
    }

    [Fact]
    public async Task AnInterruptedDownload_ResumesFromItsPart_AndIsChecked()
    {
        var (data, file) = Sample();
        string dir = TempDir(), dest = Path.Combine(dir, "sample.bin");
        File.WriteAllBytes(dest + ".part", data.Take(1_000_000).ToArray());   // what a closed sandbox left behind
        var server = new FakeServer(data);
        using var http = new HttpClient(server);
        await BuiltInModel.DownloadAsync(http, file, dest, (_, _) => { }, default);
        Assert.Equal("bytes=1000000-", Assert.Single(server.Ranges));
        Assert.Equal(data, File.ReadAllBytes(dest));
        Assert.False(File.Exists(dest + ".part"));
        Directory.Delete(dir, true);
    }

    [Fact]
    public async Task ADamagedDownload_IsRefusedAndDeleted()
    {
        var (data, file) = Sample();
        string dir = TempDir(), dest = Path.Combine(dir, "sample.bin");
        using var http = new HttpClient(new FakeServer(data, damage: true));
        var e = await Assert.ThrowsAsync<InvalidDataException>(() => BuiltInModel.DownloadAsync(http, file, dest, (_, _) => { }, default));
        Assert.Contains("damaged", e.Message);
        Assert.False(File.Exists(dest));
        Assert.False(File.Exists(dest + ".part"));
        Directory.Delete(dir, true);
    }

    [Fact]
    public void WhatIsMissing_FollowsTheSettings_AndOnlyFetchesTheBuiltInModel()
    {
        string root = TempDir();
        var cfg = BuiltInModel.Config(root);
        var all = BuiltInModel.Missing(cfg)!;
        Assert.Equal(Path.Combine(root, "vendor", "llama"), all.ServerDir);
        Assert.Equal(Path.Combine(root, "models", BuiltInModel.ModelFile), all.ModelPath);
        Assert.Equal(BuiltInModel.ServerZip.Size + BuiltInModel.Model.Size, all.Bytes);

        Directory.CreateDirectory(Path.Combine(root, "vendor", "llama"));
        File.WriteAllText(Path.Combine(root, "vendor", "llama", "llama-server.exe"), "");
        var onlyModel = BuiltInModel.Missing(cfg)!;
        Assert.Null(onlyModel.ServerDir);
        Assert.NotNull(onlyModel.ModelPath);
        Assert.False(BuiltInModel.Installed(cfg));

        // another model the user configured is theirs to fetch; LM Studio settings need nothing
        var other = cfg with { Server = cfg.Server! with { ModelPath = "models/my-own.gguf" } };
        Assert.True(BuiltInModel.Missing(other)!.Nothing);
        Assert.Null(BuiltInModel.Missing(new LlmConfig()));
        Directory.Delete(root, true);
    }
}

public class UntilAndOverheadTests
{
    private static readonly (WorldScene Scene, SiteConfig Site) Field = Fixture.Default();
    private static CompiledPlan Compile(params IntentStep[] steps) =>
        new IntentCompiler(Fixture.Map(Field), OperationalLimits.Default, Field.Site).Compile(Fixture.Intent(steps), new Vec3(0, 0, -30));

    [Fact]
    public async Task FollowToTheFirstCorner_ThenTheCopseFromAbove_AsTheTesterAsked()
    {
        // what gemma-4 12B wrote on the tester's PC: a 30 s follow, the drone sent to the corner, an orbit of the copse
        const string request = "segui la macchina fino alla prima curva e poi inquadra il centro del boschetto dall'alto";
        var intent = Fixture.Intent(
            new IntentStep { Action = "follow", Subject = "red-car", DurationS = 30 },
            new IntentStep { Action = "goto", Place = "loop-north-west-corner", HeightM = 40 },
            new IntentStep { Action = "orbit", Place = "copse", HeightRangeM = [30, 40], SpeedRangeMps = [4, 8] });
        var r = await new BriefPipeline(new ScriptedLlmClient(IntentJson.Serialize(intent)), Fixture.Context(Field, "red-car")).RunAsync(request);
        Assert.True(r.Ok, string.Join("; ", r.Problems));
        var plan = r.Plan!;
        Assert.Equal(2, plan.Segments.Length);
        var follow = plan.Segments[0];
        Assert.Equal(ShotPreset.Follow, follow.Preset);
        Assert.True(follow.Until is { Next: true, Points.Length: 4 });
        Assert.Equal(0, follow.DurationS);
        // the second step: one point right above the copse, clear of its 10 m trees, camera on it
        var above = Assert.Single(plan.Segments[1].Waypoints!);
        Assert.Equal(85, above.North, 1);
        Assert.Equal(82, above.East, 1);
        Assert.True(above.HeightM >= 25);
        Assert.Equal("copse", above.LookAt);
        Assert.True(above.HoldS >= 5);
        Assert.Empty(ShotPlanJson.Validate(plan));
    }

    [Fact]
    public void WaitAtAPlace_UntilTheCarReachesACorner_ThenFollowForTwoLaps()
    {
        var c = Compile(
            new IntentStep { Action = "wait", Place = "copse", Subject = "red-car", HeightM = 30, Until = new IntentUntil { SubjectReaches = "loop-north-west-corner" } },
            new IntentStep { Action = "follow", Subject = "red-car", Until = new IntentUntil { Laps = 2 } });
        Assert.Empty(c.Problems);
        var wait = c.Plan.Segments[0];
        Assert.Equal(ShotPreset.Route, wait.Preset);
        Assert.Equal("loop north-west corner", Assert.Single(wait.Until!.Points!).Name);
        var wp = wait.Waypoints![^1];
        Assert.Equal("red-car", wp.LookAt);
        Assert.Equal(wait.Until.MaxS, wp.HoldS);
        var follow = c.Plan.Segments[1];
        Assert.Equal(2, follow.Until!.Laps);
        // two laps of the 588 m loop at the car's speed, with margin
        Assert.InRange(follow.Until.MaxS, 60, 1800);
        Assert.Empty(ShotPlanJson.Validate(c.Plan));
    }

    [Fact]
    public void UntilARoad_OrAnUnknownPlace_GoesBackToTheModel()
    {
        Assert.Contains(Compile(new IntentStep { Action = "follow", Subject = "red-car", Until = new IntentUntil { SubjectReaches = "road-loop" } }).Problems, p => p.Message.Contains("is a road"));
        Assert.Contains(Compile(new IntentStep { Action = "follow", Subject = "red-car", Until = new IntentUntil { SubjectReaches = "the-mill" } }).Problems, p => p.Message.Contains("next-corner"));
        Assert.Contains(Compile(new IntentStep { Action = "wait", Subject = "red-car" }).Problems, p => p.Message.Contains("wait needs until"));
    }

    [Fact]
    public void FollowForALap_WithoutUntil_CountsTheCarsLaps()
    {
        var s = RequestCoverage.Apply("segui la macchina rossa per un giro", Fixture.Intent(new IntentStep { Action = "follow", Subject = "red-car", DurationS = 30 }), []).Steps!;
        Assert.Equal(1, s[0].Until!.Laps);
        Assert.Null(s[0].DurationS);
    }

    [Fact]
    public void TheFirstCorner_IsTheNextOneAhead_UnlessTheRequestNamesOne()
    {
        var model = new IntentStep { Action = "follow", Subject = "red-car", Until = new IntentUntil { SubjectReaches = "loop-north-west-corner" } };
        Assert.Equal("next-corner", RequestCoverage.Apply("segui la macchina fino alla prima curva", Fixture.Intent(model), []).Steps![0].Until!.SubjectReaches);
        Assert.Equal("loop-north-west-corner", RequestCoverage.Apply("segui la macchina fino alla prima curva a nord-ovest", Fixture.Intent(model), []).Steps![0].Until!.SubjectReaches);
    }

    [Fact]
    public void TwoLapsOfTheCar_FitABattery()
    {
        // the map's car speed is 0 when the brief is made: two laps were estimated at 30 minutes
        var c = Compile(new IntentStep { Action = "follow", Subject = "red-car", Until = new IntentUntil { Laps = 2 } });
        Assert.InRange(c.Plan.Segments[0].Until!.MaxS, 100, 400);
    }

    [Theory]
    [InlineData("next-corner", true)]
    [InlineData("first corner", true)]
    [InlineData("prossima-curva", true)]
    [InlineData("loop-north-west-corner", false)]
    public void NextCorner_IsRecognised(string key, bool next) => Assert.Equal(next, IntentCompiler.IsNextCorner(key));
}
