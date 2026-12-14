using System.Diagnostics;
using System.Net.Http.Headers;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Text.Json.Serialization;

namespace Kite.Brief.Llm;

/// <summary>One message of a chat with the model.</summary>
public sealed record ChatMessage(string Role, string Content)
{
    public static ChatMessage System(string text) => new("system", text);
    public static ChatMessage User(string text) => new("user", text);
    public static ChatMessage Assistant(string text) => new("assistant", text);
}

/// <summary>What the model answered, with timing and token counts when the server reports them.</summary>
/// <remarks><c>Truncated</c>: the server stopped because the answer reached the token limit (finish reason "length").</remarks>
public sealed record LlmReply(string Content, TimeSpan Elapsed, string? Model = null, int? PromptTokens = null, int? CompletionTokens = null, bool Truncated = false);

/// <summary>A language model the planner can ask. Implementations: <see cref="OpenAiCompatibleClient"/>, <see cref="ScriptedLlmClient"/>.</summary>
public interface ILlmClient
{
    /// <param name="jsonSchema">When given, the answer is constrained to JSON matching this schema (if the server supports it).</param>
    /// <param name="onProgress">Called with the number of characters received so far while the answer streams in.</param>
    Task<LlmReply> CompleteAsync(IReadOnlyList<ChatMessage> messages, JsonNode? jsonSchema, Action<int>? onProgress = null, CancellationToken cancel = default);

    /// <summary>True when the model answers (server up, model loaded).</summary>
    Task<bool> IsReadyAsync(CancellationToken cancel = default);
}

/// <summary>How the answer is constrained to the schema: the OpenAI <c>json_schema</c> response format (LM Studio, Ollama,
/// llama.cpp server), plain JSON mode, or nothing (the schema is then only described in the prompt).</summary>
public enum SchemaMode { JsonSchema, JsonObject, None }

/// <summary>
/// Settings of the local model: where it is served and how it is asked. Defaults suit LM Studio's server
/// (<c>http://127.0.0.1:1234</c>); Ollama listens on 11434, a bundled llama.cpp server on <see cref="LlamaServerConfig.Port"/>.
/// Low temperature and a fixed seed keep plans reproducible.
/// </summary>
public sealed record LlmConfig
{
    public string Endpoint { get; init; } = "http://127.0.0.1:1234";
    /// <summary>Model name as the server knows it; empty = whatever model is loaded.</summary>
    public string Model { get; init; } = "";
    public string? ApiKey { get; init; }
    public double Temperature { get; init; } = 0.2;
    public int Seed { get; init; } = 7;
    public int MaxTokens { get; init; } = 2500;
    public double TimeoutS { get; init; } = 180;
    public bool Stream { get; init; } = true;
    public SchemaMode SchemaMode { get; init; } = SchemaMode.JsonSchema;
    /// <summary>
    /// How much a reasoning model may think before answering (OpenAI <c>reasoning_effort</c>: none, low, medium, high;
    /// empty = the server's default). "none" by default: the software checks the plan, and a thinking model (gemma-4
    /// 12B) can spend the whole token budget reasoning and send no answer. Servers that do not know it ignore it; one
    /// that refuses it is asked again without it.
    /// </summary>
    public string? ReasoningEffort { get; init; } = "none";
    /// <summary>When set, the app starts this llama.cpp server itself and talks to it (a self-contained install).</summary>
    public LlamaServerConfig? Server { get; init; }
    /// <summary>Folder of the settings file: the server's relative paths start there (not read from the file).</summary>
    [JsonIgnore] public string? Directory { get; init; }

    public static readonly JsonSerializerOptions Json = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        ReadCommentHandling = JsonCommentHandling.Skip,
        AllowTrailingCommas = true,
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.CamelCase) },
    };

    /// <summary>Reads a config file (JSON with comments); defaults when the file does not exist.</summary>
    public static LlmConfig Load(string? path)
    {
        if (string.IsNullOrEmpty(path) || !File.Exists(path)) return new LlmConfig();
        var cfg = JsonSerializer.Deserialize<LlmConfig>(File.ReadAllText(path), Json) ?? new LlmConfig();
        return cfg with { Directory = System.IO.Path.GetDirectoryName(System.IO.Path.GetFullPath(path)) };
    }
}

/// <summary>
/// Client for any server with the OpenAI chat-completions API (<c>POST /v1/chat/completions</c>): LM Studio, Ollama,
/// llama.cpp's <c>llama-server</c>, vLLM. Streams the answer (server-sent events) so the UI can show progress, and asks
/// for JSON constrained by a schema so a small model always returns something that parses.
/// </summary>
public sealed class OpenAiCompatibleClient : ILlmClient, IDisposable
{
    private readonly LlmConfig _cfg;
    private readonly HttpClient _http;

    public OpenAiCompatibleClient(LlmConfig config, HttpMessageHandler? handler = null)
    {
        _cfg = config;
        _http = handler is null ? new HttpClient() : new HttpClient(handler);
        _http.BaseAddress = new Uri(config.Endpoint.TrimEnd('/') + "/");
        _http.Timeout = TimeSpan.FromSeconds(System.Math.Max(5, config.TimeoutS));
        if (!string.IsNullOrEmpty(config.ApiKey)) _http.DefaultRequestHeaders.Authorization = new AuthenticationHeaderValue("Bearer", config.ApiKey);
    }

    public LlmConfig Config => _cfg;

    /// <summary>Called (on the network thread) with the whole answer so far each time a piece streams in.</summary>
    public Action<string>? OnContent { get; set; }

    /// <summary>The request body sent to the server (exposed for tests and logs).</summary>
    public JsonObject BuildRequest(IReadOnlyList<ChatMessage> messages, JsonNode? jsonSchema, bool stream)
    {
        var body = new JsonObject
        {
            ["messages"] = new JsonArray(messages.Select(m => (JsonNode)new JsonObject { ["role"] = m.Role, ["content"] = m.Content }).ToArray()),
            ["temperature"] = _cfg.Temperature,
            ["seed"] = _cfg.Seed,
            ["max_tokens"] = _cfg.MaxTokens,
            ["stream"] = stream,
        };
        if (!string.IsNullOrEmpty(_cfg.Model)) body["model"] = _cfg.Model;
        if (!string.IsNullOrWhiteSpace(_cfg.ReasoningEffort) && !_noReasoningField) body["reasoning_effort"] = _cfg.ReasoningEffort.Trim().ToLowerInvariant();
        if (jsonSchema is not null)
        {
            if (_cfg.SchemaMode == SchemaMode.JsonSchema)
                body["response_format"] = new JsonObject
                {
                    ["type"] = "json_schema",
                    ["json_schema"] = new JsonObject { ["name"] = "mission_intent", ["strict"] = true, ["schema"] = jsonSchema.DeepClone() },
                };
            else if (_cfg.SchemaMode == SchemaMode.JsonObject)
                body["response_format"] = new JsonObject { ["type"] = "json_object" };
        }
        return body;
    }

    /// <summary>Set once the server refused <c>reasoning_effort</c>: it is not sent again.</summary>
    private bool _noReasoningField;

    public async Task<LlmReply> CompleteAsync(IReadOnlyList<ChatMessage> messages, JsonNode? jsonSchema, Action<int>? onProgress = null, CancellationToken cancel = default)
    {
        try { return await CompleteOnceAsync(messages, jsonSchema, onProgress, cancel); }
        // the bundled llama.cpp server now and then sent nothing at all (3 of 21 cases in one run, none on the rerun):
        // asked once more before it counts as the model's answer
        catch (LlmException e) when (e.Message == EmptyServerAnswer && !cancel.IsCancellationRequested)
        {
            return await CompleteOnceAsync(messages, jsonSchema, onProgress, cancel);
        }
    }

    private const string EmptyServerAnswer = "the model server sent an empty answer";

    private async Task<LlmReply> CompleteOnceAsync(IReadOnlyList<ChatMessage> messages, JsonNode? jsonSchema, Action<int>? onProgress, CancellationToken cancel)
    {
        bool stream = _cfg.Stream && onProgress is not null;
        var sw = Stopwatch.StartNew();
        HttpResponseMessage resp;
        while (true)
        {
            var body = BuildRequest(messages, jsonSchema, stream);
            using var req = new HttpRequestMessage(HttpMethod.Post, "v1/chat/completions")
            {
                Content = new StringContent(body.ToJsonString(), Encoding.UTF8, "application/json"),
            };
            resp = await _http.SendAsync(req, stream ? HttpCompletionOption.ResponseHeadersRead : HttpCompletionOption.ResponseContentRead, cancel);
            if (resp.IsSuccessStatusCode) break;
            string err = await resp.Content.ReadAsStringAsync(cancel);
            resp.Dispose();
            if ((int)resp.StatusCode == 400 && body.ContainsKey("reasoning_effort") && err.Contains("reason", StringComparison.OrdinalIgnoreCase))
            {
                _noReasoningField = true;   // a server that does not take it: ask again without
                continue;
            }
            throw new LlmException($"the model server answered {(int)resp.StatusCode}: {Trim(err, 400)}");
        }
        using var _ = resp;

        if (!stream)
        {
            var doc = JsonNode.Parse(await resp.Content.ReadAsStringAsync(cancel));
            var msg = doc?["choices"]?[0]?["message"];
            string? content = Str(msg?["content"]);
            var usage = doc?["usage"];
            bool cut = Str(doc?["choices"]?[0]?["finish_reason"]) == "length";
            int thoughtChars = (Str(msg?["reasoning_content"]) ?? Str(msg?["reasoning"]) ?? "").Length;
            if (string.IsNullOrEmpty(content)) throw new LlmException(EmptyAnswer(thoughtChars, cut));
            return new LlmReply(content, sw.Elapsed, doc?["model"]?.GetValue<string>(), Int(usage?["prompt_tokens"]), Int(usage?["completion_tokens"]), cut);
        }

        // server-sent events: "data: {json}" lines, ending with "data: [DONE]"
        var sb = new StringBuilder();
        string? model = null;
        int? promptTokens = null, completionTokens = null;
        bool truncated = false;
        int thought = 0;
        await using var s = await resp.Content.ReadAsStreamAsync(cancel);
        using var reader = new StreamReader(s, Encoding.UTF8);
        while (await reader.ReadLineAsync(cancel) is string line)
        {
            if (!line.StartsWith("data:", StringComparison.Ordinal)) continue;
            string data = line[5..].Trim();
            if (data == "[DONE]") break;
            JsonNode? chunk;
            try { chunk = JsonNode.Parse(data); } catch (JsonException) { continue; }
            model ??= chunk?["model"]?.GetValue<string>();
            if (chunk?["choices"]?[0]?["delta"]?["content"] is JsonNode delta && delta.GetValueKind() == JsonValueKind.String)
            {
                sb.Append(delta.GetValue<string>());
                onProgress?.Invoke(sb.Length);
                OnContent?.Invoke(sb.ToString());
            }
            if ((Str(chunk?["choices"]?[0]?["delta"]?["reasoning_content"]) ?? Str(chunk?["choices"]?[0]?["delta"]?["reasoning"])) is string r) thought += r.Length;
            if (Str(chunk?["choices"]?[0]?["finish_reason"]) == "length") truncated = true;
            if (chunk?["usage"] is JsonNode u && u.GetValueKind() == JsonValueKind.Object)
            {
                promptTokens = Int(u["prompt_tokens"]) ?? promptTokens;
                completionTokens = Int(u["completion_tokens"]) ?? completionTokens;
            }
        }
        if (sb.Length == 0) throw new LlmException(EmptyAnswer(thought, truncated));
        return new LlmReply(sb.ToString(), sw.Elapsed, model, promptTokens, completionTokens, truncated);
    }

    public async Task<bool> IsReadyAsync(CancellationToken cancel = default)
    {
        try
        {
            using var resp = await _http.GetAsync("v1/models", cancel);
            return resp.IsSuccessStatusCode;
        }
        catch (Exception e) when (e is HttpRequestException or TaskCanceledException) { return false; }
    }

    /// <summary>
    /// The chat models the server offers (GET /v1/models), embedding models left out; null when the server cannot be
    /// reached. LM Studio lists every downloaded model and loads the one asked for on the first request.
    /// </summary>
    public async Task<string[]?> ListModelsAsync(CancellationToken cancel = default)
    {
        try
        {
            using var resp = await _http.GetAsync("v1/models", cancel);
            if (!resp.IsSuccessStatusCode) return null;
            var doc = JsonNode.Parse(await resp.Content.ReadAsStringAsync(cancel));
            if (doc?["data"] is not JsonArray data) return [];
            return data.Select(m => Str(m?["id"])).OfType<string>()
                       .Where(id => !id.Contains("embed", StringComparison.OrdinalIgnoreCase))
                       .ToArray();
        }
        catch (Exception e) when (e is HttpRequestException or TaskCanceledException or JsonException) { return null; }
    }

    private string EmptyAnswer(int thought, bool cut) =>
        thought > 0 && cut
            ? $"the model spent its whole budget ({_cfg.MaxTokens} tokens) thinking and wrote no answer: set \"reasoningEffort\": \"none\" in kite-llm.json, or raise maxTokens"
            : thought > 0 ? "the model only thought and wrote no answer" : EmptyServerAnswer;

    private static int? Int(JsonNode? n) => n is not null && n.GetValueKind() == JsonValueKind.Number ? n.GetValue<int>() : null;
    private static string? Str(JsonNode? n) => n is not null && n.GetValueKind() == JsonValueKind.String ? n.GetValue<string>() : null;
    private static string Trim(string s, int n) => s.Length <= n ? s : s[..n] + "...";

    public void Dispose() => _http.Dispose();
}

public sealed class LlmException(string message) : Exception(message);

/// <summary>A stand-in model for tests and demos: answers with prepared replies, in order, and records what it was asked.</summary>
public sealed class ScriptedLlmClient(params string[] replies) : ILlmClient
{
    private readonly Queue<string> _replies = new(replies);
    public List<IReadOnlyList<ChatMessage>> Requests { get; } = new();

    public Task<LlmReply> CompleteAsync(IReadOnlyList<ChatMessage> messages, JsonNode? jsonSchema, Action<int>? onProgress = null, CancellationToken cancel = default)
    {
        Requests.Add(messages.ToList());
        if (_replies.Count == 0) throw new LlmException("the scripted model has no more replies");
        string r = _replies.Dequeue();
        onProgress?.Invoke(r.Length);
        return Task.FromResult(new LlmReply(r, TimeSpan.FromMilliseconds(1), "scripted"));
    }

    public Task<bool> IsReadyAsync(CancellationToken cancel = default) => Task.FromResult(true);
}
