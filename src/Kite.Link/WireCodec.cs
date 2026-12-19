using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using Kite.Core.Messages;

namespace Kite.Link;

/// <summary>JSON settings shared by both ends of the link.</summary>
public static class KiteJson
{
    /// <summary>Strict options for messages coming FROM the laptop (NaN/Infinity rejected).</summary>
    public static readonly JsonSerializerOptions Strict = Create(JsonNumberHandling.Strict);

    /// <summary>Options for messages going TO the laptop (non-finite numbers written as "NaN"/"Infinity").</summary>
    public static readonly JsonSerializerOptions Lenient = Create(JsonNumberHandling.AllowNamedFloatingPointLiterals);

    private static JsonSerializerOptions Create(JsonNumberHandling numbers) => new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        NumberHandling = numbers,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.CamelCase, allowIntegerValues: false) },
    };
}

/// <summary>Message kinds on the wire.</summary>
public enum WireType { Objective, Command, Heartbeat, Telemetry, Verdict, Event, Camera }

/// <summary>Shared secret for HMAC-SHA256 authentication of every datagram.</summary>
public sealed class LinkSecurity
{
    private readonly byte[] _key;

    public LinkSecurity(byte[] key)
    {
        if (key is null || key.Length < 16) throw new ArgumentException("use a key of at least 16 bytes", nameof(key));
        _key = (byte[])key.Clone();
    }

    internal bool Matches(LinkSecurity other) => CryptographicOperations.FixedTimeEquals(_key, other._key);

    public static LinkSecurity FromHex(string hex) => new(Convert.FromHexString(hex));

    public byte[] Mac(ReadOnlySpan<byte> data) => HMACSHA256.HashData(_key, data);

    public bool Verify(ReadOnlySpan<byte> data, ReadOnlySpan<byte> mac) =>
        mac.Length == 32 && CryptographicOperations.FixedTimeEquals(Mac(data), mac);
}

/// <summary>A decoded datagram.</summary>
public sealed record DecodedMessage(
    WireType Type,
    string Source,
    uint Sequence,
    double SentTime,
    double TimeToLive,
    ObjectiveMessage? Objective = null,
    CommandMessage? Command = null,
    HeartbeatMessage? Heartbeat = null,
    Telemetry? Telemetry = null,
    ObjectiveVerdict? Verdict = null,
    FlightEvent? Event = null,
    CameraMessage? Camera = null);

/// <summary>
/// Wire format: one compact UTF-8 JSON object per UDP datagram
/// <c>{"v":1,"type":"objective","src":"ai","seq":42,"t":12.5,"ttl":0.5,"body":{...}}</c>.
/// When a key is configured the datagram is <c>JSON + "\n" + base64(HMAC-SHA256(key, JSON bytes))</c>.
/// See docs/PROTOCOL.md.
/// </summary>
public static class WireCodec
{
    public const int Version = 1;
    public const int MaxDatagramBytes = 8192;

    public static byte[] Encode(ObjectiveMessage m, LinkSecurity? security = null) =>
        Pack("objective", Src(m.Header.Source), m.Header.Sequence, m.Header.SentTime, m.Header.TimeToLive, m.Objective, KiteJson.Strict, security);

    public static byte[] Encode(CommandMessage m, LinkSecurity? security = null) =>
        Pack("command", Src(m.Header.Source), m.Header.Sequence, m.Header.SentTime, m.Header.TimeToLive, m.Command, KiteJson.Strict, security);

    public static byte[] Encode(CameraMessage m, LinkSecurity? security = null) =>
        Pack("camera", Src(m.Header.Source), m.Header.Sequence, m.Header.SentTime, m.Header.TimeToLive, m.Settings, KiteJson.Strict, security);

    public static byte[] Encode(HeartbeatMessage m, LinkSecurity? security = null) =>
        Pack("heartbeat", Src(m.Header.Source), m.Header.Sequence, m.Header.SentTime, m.Header.TimeToLive, new { }, KiteJson.Strict, security);

    public static byte[] EncodeTelemetry(Telemetry t, uint seq, double time, LinkSecurity? security = null) =>
        Pack("telemetry", "drone", seq, time, 0, t, KiteJson.Lenient, security);

    public static byte[] EncodeVerdict(ObjectiveVerdict v, uint seq, double time, LinkSecurity? security = null) =>
        Pack("verdict", "drone", seq, time, 0, v, KiteJson.Lenient, security);

    public static byte[] EncodeEvent(FlightEvent e, uint seq, double time, LinkSecurity? security = null) =>
        Pack("event", "drone", seq, time, 0, e, KiteJson.Lenient, security);

    private static string Src(MessageSource s) => s == MessageSource.Ai ? "ai" : "operator";

    private static byte[] Pack<T>(string type, string src, uint seq, double t, double ttl, T body, JsonSerializerOptions opts, LinkSecurity? security)
    {
        using var ms = new MemoryStream(512);
        using (var w = new Utf8JsonWriter(ms))
        {
            w.WriteStartObject();
            w.WriteNumber("v", Version);
            w.WriteString("type", type);
            w.WriteString("src", src);
            w.WriteNumber("seq", seq);
            w.WriteNumber("t", t);
            w.WriteNumber("ttl", ttl);
            w.WritePropertyName("body");
            JsonSerializer.Serialize(w, body, opts);
            w.WriteEndObject();
        }
        var json = ms.ToArray();
        if (security is null) return json;
        var mac = Encoding.ASCII.GetBytes("\n" + Convert.ToBase64String(security.Mac(json)));
        return [.. json, .. mac];
    }

    /// <summary>Authorize the sender before the receiver changes its reply endpoint.</summary>
    public static bool TryDecodeUplink(ReadOnlySpan<byte> data, LinkSecurity? ai, LinkSecurity? op,
        out DecodedMessage? message, out string? error)
    {
        if (TryDecode(data, ai, out message, out error) && message?.Source == "ai"
            && message.Type is WireType.Command or WireType.Objective or WireType.Camera or WireType.Heartbeat) return true;
        if (op is not null && ai is not null && !ai.Matches(op)
            && TryDecode(data, op, out message, out error) && message?.Source == "operator"
            && message.Type is WireType.Command or WireType.Objective or WireType.Camera or WireType.Heartbeat) return true;
        message = null;
        error ??= "unauthorized uplink role or type";
        return false;
    }

    /// <summary>Validates and decodes a datagram. Returns false with a reason for anything malformed or unauthenticated.</summary>
    public static bool TryDecode(ReadOnlySpan<byte> datagram, LinkSecurity? security, out DecodedMessage? message, out string? error)
    {
        message = null;
        error = null;
        if (datagram.Length == 0 || datagram.Length > MaxDatagramBytes) { error = "empty or oversized datagram"; return false; }

        var json = datagram;
        int nl = datagram.LastIndexOf((byte)'\n');
        if (security is not null)
        {
            if (nl < 0) { error = "missing MAC"; return false; }
            json = datagram[..nl];
            Span<byte> mac = stackalloc byte[64];
            var macText = Encoding.ASCII.GetString(datagram[(nl + 1)..]).Trim();
            if (!Convert.TryFromBase64String(macText, mac, out int macLen) || !security.Verify(json, mac[..macLen]))
            { error = "bad MAC"; return false; }
        }
        else if (nl >= 0 && nl < datagram.Length - 1 && datagram[(nl + 1)..].IndexOf((byte)'}') < 0)
        {
            json = datagram[..nl]; // ignore a MAC trailer when no key is configured
        }

        try
        {
            var reader = new Utf8JsonReader(json);
            using var doc = JsonDocument.ParseValue(ref reader);
            var root = doc.RootElement;
            if (root.ValueKind != JsonValueKind.Object) { error = "not a JSON object"; return false; }
            if (!root.TryGetProperty("v", out var v) || v.GetInt32() != Version) { error = "unsupported version"; return false; }
            string type = root.GetProperty("type").GetString() ?? "";
            string src = root.GetProperty("src").GetString() ?? "";
            uint seq = root.GetProperty("seq").GetUInt32();
            double t = root.GetProperty("t").GetDouble();
            double ttl = root.TryGetProperty("ttl", out var ttlEl) ? ttlEl.GetDouble() : 0;
            var body = root.GetProperty("body");

            MessageSource? source = src switch { "ai" => MessageSource.Ai, "operator" => MessageSource.Operator, _ => null };
            MessageHeader Header() => new(source ?? MessageSource.Ai, seq, t, ttl);

            switch (type)
            {
                case "objective":
                    if (source is null) { error = "unknown source"; return false; }
                    var obj = body.Deserialize<MotionObjective>(KiteJson.Strict) ?? throw new JsonException("empty body");
                    message = new DecodedMessage(WireType.Objective, src, seq, t, ttl, Objective: new ObjectiveMessage(Header(), obj));
                    return true;
                case "command":
                    if (source is null) { error = "unknown source"; return false; }
                    var cmd = body.Deserialize<VehicleCommand>(KiteJson.Strict) ?? throw new JsonException("empty body");
                    message = new DecodedMessage(WireType.Command, src, seq, t, ttl, Command: new CommandMessage(Header(), cmd));
                    return true;
                case "camera":
                    if (source is null) { error = "unknown source"; return false; }
                    var cam = body.Deserialize<Kite.Core.Camera.CameraSettings>(KiteJson.Strict) ?? throw new JsonException("empty body");
                    message = new DecodedMessage(WireType.Camera, src, seq, t, ttl, Camera: new CameraMessage(Header(), cam));
                    return true;
                case "heartbeat":
                    if (source is null) { error = "unknown source"; return false; }
                    message = new DecodedMessage(WireType.Heartbeat, src, seq, t, ttl, Heartbeat: new HeartbeatMessage(Header()));
                    return true;
                case "telemetry":
                    message = new DecodedMessage(WireType.Telemetry, src, seq, t, ttl, Telemetry: body.Deserialize<Telemetry>(KiteJson.Lenient));
                    return true;
                case "verdict":
                    message = new DecodedMessage(WireType.Verdict, src, seq, t, ttl, Verdict: body.Deserialize<ObjectiveVerdict>(KiteJson.Lenient));
                    return true;
                case "event":
                    message = new DecodedMessage(WireType.Event, src, seq, t, ttl, Event: body.Deserialize<FlightEvent>(KiteJson.Lenient));
                    return true;
                default:
                    error = $"unknown type '{type}'";
                    return false;
            }
        }
        catch (Exception ex) when (ex is JsonException or InvalidOperationException or FormatException or KeyNotFoundException or ArgumentException)
        {
            error = "malformed message: " + ex.Message;
            return false;
        }
    }

    internal static string Invariant(double v) => v.ToString("R", CultureInfo.InvariantCulture);
}
