using System.IO.Compression;
using System.Net;
using System.Net.Http.Headers;
using System.Security.Cryptography;

namespace Kite.Brief.Llm;

/// <summary>A file the app can fetch: where from, how big, and the SHA-256 it must have (pinned, so everyone runs the same bits).</summary>
public sealed record DownloadFile(string Name, string Url, long Size, string Sha256);

/// <summary>What is missing for a bundled server: the llama.cpp folder, the model file, or both (full paths).</summary>
public sealed record ModelDownloadPlan(string? ServerDir, string? ModelPath)
{
    public long Bytes => (ServerDir is null ? 0 : BuiltInModel.ServerZip.Size) + (ModelPath is null ? 0 : BuiltInModel.Model.Size);
    public bool Nothing => ServerDir is null && ModelPath is null;
}

/// <summary>Progress of a download: what is being done, bytes so far of the whole job, and the current speed.</summary>
public readonly record struct DownloadProgress(string Stage, long Done, long Total, double BytesPerS)
{
    public double Fraction => Total <= 0 ? 0 : System.Math.Clamp((double)Done / Total, 0, 1);
}

/// <summary>
/// The model Kite ships with, fetched on first use instead of living in git (the model is 7 GB): the llama.cpp server
/// (Vulkan build, AMD/NVIDIA/Intel, CPU without a GPU) from its GitHub release, and gemma-4 12B QAT (Q4_0) from Hugging
/// Face (public, Apache-2.0). Versions and SHA-256 are pinned here; a damaged or tampered download is refused. Files go
/// where the settings' "server" block points (vendor/llama and models/ in the repository, both git-ignored), so with
/// no kite-llm.json a fresh clone gets the same setup as the tester package.
/// </summary>
public static class BuiltInModel
{
    public const string LlamaBuild = "b13171";
    public const string ModelFile = "gemma-4-12B-it-QAT-Q4_0.gguf";
    public const string ModelName = "gemma-4 12B";

    public static readonly DownloadFile ServerZip = new(
        $"llama.cpp {LlamaBuild} server (Vulkan)",
        $"https://github.com/ggml-org/llama.cpp/releases/download/{LlamaBuild}/llama-{LlamaBuild}-bin-win-vulkan-x64.zip",
        39010051, "71436f810fce3195ce5f90603184cc14da31f5401c60d1624ef8c723ff74a0cd");

    /// <summary>llama.cpp's MIT licence (the release zip does not carry it).</summary>
    public static readonly DownloadFile ServerLicense = new(
        "llama.cpp licence", $"https://raw.githubusercontent.com/ggml-org/llama.cpp/{LlamaBuild}/LICENSE",
        1078, "94f29bbed6a22c35b992c5c6ebf0e7c92f13b836b90f36f461c9cf2f0f1d010d");

    public static readonly DownloadFile Model = new(
        $"{ModelName} (QAT, Q4_0)",
        $"https://huggingface.co/lmstudio-community/gemma-4-12B-it-QAT-GGUF/resolve/main/{ModelFile}",
        6975879008, "f568ac5de71c8fcac5d5794494388ad94db9e18b4368ca897e21b30d2448eeec");

    public const string ModelLicenseText =
        "gemma-4-12B-it-QAT-Q4_0.gguf: Google's Gemma 4 12B (instruction-tuned, quantisation-aware trained), GGUF by\n" +
        "lmstudio-community, released under the Apache License 2.0:\n" +
        "  https://huggingface.co/lmstudio-community/gemma-4-12B-it-QAT-GGUF\n" +
        "  https://www.apache.org/licenses/LICENSE-2.0\n";

    /// <summary>Settings when there is no kite-llm.json: the built-in server and model, paths relative to <paramref name="root"/>.</summary>
    public static LlmConfig Config(string root) => new()
    {
        Directory = root,
        Server = new LlamaServerConfig { Executable = "vendor/llama/llama-server.exe", ModelPath = "models/" + ModelFile },
    };

    public static string Resolve(LlmConfig cfg, string path) =>
        Path.GetFullPath(Path.IsPathRooted(path) ? path : Path.Combine(cfg.Directory ?? AppContext.BaseDirectory, path));

    /// <summary>
    /// What the settings' server still needs that can be downloaded here: the llama.cpp folder when its
    /// llama-server.exe is missing, the model when the file is missing and it is the built-in one (by name: another
    /// model the user configured is theirs to fetch). Null when the settings use no bundled server.
    /// </summary>
    public static ModelDownloadPlan? Missing(LlmConfig cfg)
    {
        if (cfg.Server is not { } s) return null;
        string exe = Resolve(cfg, s.Executable), model = Resolve(cfg, s.ModelPath);
        bool needServer = !File.Exists(exe) && Path.GetFileName(exe).Equals("llama-server.exe", StringComparison.OrdinalIgnoreCase);
        bool needModel = !File.Exists(model) && Path.GetFileName(model).Equals(ModelFile, StringComparison.OrdinalIgnoreCase);
        return new ModelDownloadPlan(needServer ? Path.GetDirectoryName(exe) : null, needModel ? model : null);
    }

    public static bool Installed(LlmConfig cfg) => Missing(cfg) is { Nothing: true } && cfg.Server is { } s
        && File.Exists(Resolve(cfg, s.Executable)) && File.Exists(Resolve(cfg, s.ModelPath));

    /// <summary>
    /// Fetches what <paramref name="plan"/> lists: the server zip (checked, unpacked, then deleted) with its licence, and
    /// the model. Interrupted downloads resume from their .part file. Throws with a message for people on failure.
    /// </summary>
    public static async Task InstallAsync(ModelDownloadPlan plan, Action<DownloadProgress>? progress = null, CancellationToken cancel = default, HttpMessageHandler? handler = null)
    {
        long total = plan.Bytes, before = 0;
        CheckSpace(plan);
        using var http = handler is null ? new HttpClient() : new HttpClient(handler);
        http.Timeout = Timeout.InfiniteTimeSpan;                     // a 7 GB file: the read loop has its own stall timeout
        http.DefaultRequestHeaders.UserAgent.ParseAdd("kite-brief/1.0");
        var speed = new Speed();
        void Report(string stage, long fileDone) { progress?.Invoke(new(stage, before + fileDone, total, speed.Update(before + fileDone))); }

        if (plan.ServerDir is string dir)
        {
            Directory.CreateDirectory(dir);
            string zip = Path.Combine(Path.GetDirectoryName(Path.GetFullPath(dir))!, $"llama-{LlamaBuild}.zip");
            await DownloadAsync(http, ServerZip, zip, Report, cancel);
            Report("unpacking the server...", ServerZip.Size);
            ZipFile.ExtractToDirectory(zip, dir, overwriteFiles: true);   // refuses entries that would land outside dir
            File.Delete(zip);
            await DownloadAsync(http, ServerLicense, Path.Combine(dir, "LICENSE-llama.cpp.txt"), (_, _) => { }, cancel);
            before += ServerZip.Size;
        }
        if (plan.ModelPath is string model)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(model)!);
            await DownloadAsync(http, Model, model, Report, cancel);
            File.WriteAllText(Path.Combine(Path.GetDirectoryName(model)!, "MODEL-LICENSE.txt"), ModelLicenseText);
            before += Model.Size;
        }
        progress?.Invoke(new("done", total, total, 0));
    }

    private static void CheckSpace(ModelDownloadPlan plan)
    {
        string? at = plan.ModelPath ?? plan.ServerDir;
        if (at is null) return;
        try
        {
            var drive = new DriveInfo(Path.GetPathRoot(Path.GetFullPath(at))!);
            long need = plan.Bytes + 200_000_000;                    // the zip and its unpacked copy, with a margin
            if (drive.IsReady && drive.AvailableFreeSpace < need)
                throw new IOException($"not enough disk space on {drive.Name}: {need / 1e9:0.0} GB needed, {drive.AvailableFreeSpace / 1e9:0.0} GB free");
        }
        catch (ArgumentException) { }                                // a network path: let the copy find out
    }

    /// <summary>Downloads <paramref name="f"/> to <paramref name="dest"/> through dest.part (resumed with a Range request), then checks its SHA-256.</summary>
    public static async Task DownloadAsync(HttpClient http, DownloadFile f, string dest, Action<string, long> report, CancellationToken cancel)
    {
        if (File.Exists(dest) && new FileInfo(dest).Length == f.Size && await HashAsync(dest, f, report, cancel) == f.Sha256) return;
        string part = dest + ".part";
        long have = File.Exists(part) ? new FileInfo(part).Length : 0;
        if (have > f.Size) { File.Delete(part); have = 0; }
        for (int attempt = 1; have < f.Size; attempt++)
        {
            try
            {
                using var req = new HttpRequestMessage(HttpMethod.Get, f.Url);
                if (have > 0) req.Headers.Range = new RangeHeaderValue(have, null);
                using var resp = await http.SendAsync(req, HttpCompletionOption.ResponseHeadersRead, cancel);
                if (resp.StatusCode == HttpStatusCode.RequestedRangeNotSatisfiable) { File.Delete(part); have = 0; continue; }
                resp.EnsureSuccessStatusCode();
                if (have > 0 && resp.StatusCode != HttpStatusCode.PartialContent) have = 0;   // the server ignored the range
                await using var src = await resp.Content.ReadAsStreamAsync(cancel);
                await using var dst = new FileStream(part, have > 0 ? FileMode.Append : FileMode.Create, FileAccess.Write, FileShare.None, 1 << 20);
                var buf = new byte[1 << 20];
                while (true)
                {
                    // no byte for a minute: the connection is dead, reconnect and resume
                    using var stall = CancellationTokenSource.CreateLinkedTokenSource(cancel);
                    stall.CancelAfter(TimeSpan.FromSeconds(60));
                    int n = await src.ReadAsync(buf, stall.Token);
                    if (n == 0) break;
                    await dst.WriteAsync(buf.AsMemory(0, n), cancel);
                    have += n;
                    report($"downloading {f.Name}", have);
                }
                if (have < f.Size) throw new IOException("the connection closed early");
            }
            catch (Exception e) when (!cancel.IsCancellationRequested && attempt < 5 && e is HttpRequestException or IOException or OperationCanceledException)
            {
                report($"connection lost, resuming ({attempt}/4)...", have);
                await Task.Delay(TimeSpan.FromSeconds(2 * attempt), cancel);
                have = File.Exists(part) ? new FileInfo(part).Length : 0;
            }
        }
        string sha = await HashAsync(part, f, report, cancel);
        if (sha != f.Sha256)
        {
            File.Delete(part);
            throw new InvalidDataException($"{f.Name}: the download is damaged (SHA-256 {sha[..12]}..., expected {f.Sha256[..12]}...). It was deleted: try again.");
        }
        File.Move(part, dest, overwrite: true);
    }

    private static async Task<string> HashAsync(string path, DownloadFile f, Action<string, long> report, CancellationToken cancel)
    {
        using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        await using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20);
        var buf = new byte[1 << 20];
        long done = 0;
        int n;
        while ((n = await fs.ReadAsync(buf, cancel)) > 0)
        {
            hash.AppendData(buf, 0, n);
            done += n;
            if ((done & ((64 << 20) - 1)) < n) report($"checking {f.Name}", done);
        }
        return Convert.ToHexString(hash.GetHashAndReset()).ToLowerInvariant();
    }

    /// <summary>Bytes per second over the last few seconds.</summary>
    private sealed class Speed
    {
        private readonly System.Diagnostics.Stopwatch _w = System.Diagnostics.Stopwatch.StartNew();
        private double _t0;
        private long _b0;
        private double _rate;
        public double Update(long bytes)
        {
            double t = _w.Elapsed.TotalSeconds;
            if (t - _t0 >= 1)
            {
                double r = (bytes - _b0) / (t - _t0);
                _rate = _rate == 0 ? r : 0.6 * _rate + 0.4 * r;
                _t0 = t;
                _b0 = bytes;
            }
            return System.Math.Max(0, _rate);
        }
    }
}
