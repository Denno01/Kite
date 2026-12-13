using System.Diagnostics;
using System.Globalization;
using System.Net;
using System.Net.Sockets;

namespace Kite.Brief.Llm;

/// <summary>
/// A llama.cpp server shipped with the app (<c>llama-server</c>, the Vulkan build runs on AMD and NVIDIA GPUs under
/// Windows 10 and 11) and the model file it loads. With it the app needs nothing else installed.
/// </summary>
public sealed record LlamaServerConfig
{
    /// <summary>Path of <c>llama-server.exe</c>.</summary>
    public string Executable { get; init; } = "llama/llama-server.exe";
    /// <summary>Path of the GGUF model file.</summary>
    public string ModelPath { get; init; } = "models/model.gguf";
    /// <summary>0 = the first free port from 8080.</summary>
    public int Port { get; init; }
    /// <summary>Layers on the GPU (99 = all; 0 = CPU only).</summary>
    public int GpuLayers { get; init; } = 99;
    public int ContextSize { get; init; } = 8192;
    /// <summary>How long loading the model may take (s).</summary>
    public double StartTimeoutS { get; init; } = 180;
    public string? ExtraArguments { get; init; }
}

/// <summary>
/// Starts the bundled llama.cpp server as a child process, waits until the model is loaded (<c>/health</c>), and stops
/// it when disposed. The client then talks to <see cref="Endpoint"/> like to any OpenAI-compatible server.
/// </summary>
public sealed class LlamaServerHost : IDisposable
{
    private readonly Process _process;
    private readonly List<string> _log = new();

    private LlamaServerHost(Process process, int port)
    {
        _process = process;
        Port = port;
        process.OutputDataReceived += (_, e) => Keep(e.Data);
        process.ErrorDataReceived += (_, e) => Keep(e.Data);
        process.BeginOutputReadLine();
        process.BeginErrorReadLine();
    }

    public int Port { get; }
    public string Endpoint => $"http://127.0.0.1:{Port}";
    public bool Running => !_process.HasExited;
    /// <summary>Last lines the server printed (for error messages).</summary>
    public IReadOnlyList<string> Log { get { lock (_log) return _log.ToList(); } }

    private void Keep(string? line)
    {
        if (line is null) return;
        lock (_log)
        {
            _log.Add(line);
            if (_log.Count > 200) _log.RemoveAt(0);
        }
    }

    /// <summary>Starts the server and waits until it answers <c>/health</c> with the model loaded.</summary>
    public static async Task<LlamaServerHost> StartAsync(LlamaServerConfig cfg, string baseDirectory, CancellationToken cancel = default)
    {
        string exe = Path.GetFullPath(Path.Combine(baseDirectory, cfg.Executable));
        string model = Path.GetFullPath(Path.Combine(baseDirectory, cfg.ModelPath));
        if (!File.Exists(exe)) throw new LlmException($"llama.cpp server not found: {exe}");
        if (!File.Exists(model)) throw new LlmException($"model file not found: {model}");
        int port = cfg.Port > 0 ? cfg.Port : FreePort(8080);
        var psi = new ProcessStartInfo(exe)
        {
            UseShellExecute = false,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            CreateNoWindow = true,
            WorkingDirectory = Path.GetDirectoryName(exe)!,
        };
        foreach (var a in new[] { "-m", model, "--host", "127.0.0.1", "--port", port.ToString(CultureInfo.InvariantCulture),
                     "-ngl", cfg.GpuLayers.ToString(CultureInfo.InvariantCulture), "-c", cfg.ContextSize.ToString(CultureInfo.InvariantCulture), "--jinja" })
            psi.ArgumentList.Add(a);
        if (!string.IsNullOrWhiteSpace(cfg.ExtraArguments))
            foreach (var a in cfg.ExtraArguments.Split(' ', StringSplitOptions.RemoveEmptyEntries)) psi.ArgumentList.Add(a);

        var process = Process.Start(psi) ?? throw new LlmException("could not start the llama.cpp server");
        var host = new LlamaServerHost(process, port);
        using var http = new HttpClient { Timeout = TimeSpan.FromSeconds(2) };
        var deadline = DateTime.UtcNow.AddSeconds(cfg.StartTimeoutS);
        while (DateTime.UtcNow < deadline)
        {
            cancel.ThrowIfCancellationRequested();
            if (process.HasExited)
            {
                string tail = string.Join("\n", host.Log.TakeLast(10));
                host.Dispose();
                throw new LlmException($"the llama.cpp server stopped while loading the model:\n{tail}");
            }
            try
            {
                using var r = await http.GetAsync(host.Endpoint + "/health", cancel);
                if (r.StatusCode == HttpStatusCode.OK) return host;        // 503 while the model loads
            }
            catch (Exception e) when (e is HttpRequestException or TaskCanceledException) { }
            await Task.Delay(500, cancel);
        }
        host.Dispose();
        throw new LlmException($"the llama.cpp server did not finish loading within {cfg.StartTimeoutS:0} s");
    }

    private static int FreePort(int from)
    {
        for (int p = from; p < from + 100; p++)
        {
            try
            {
                var l = new TcpListener(IPAddress.Loopback, p);
                l.Start();
                l.Stop();
                return p;
            }
            catch (SocketException) { }
        }
        throw new LlmException("no free port for the llama.cpp server");
    }

    public void Dispose()
    {
        try { if (!_process.HasExited) _process.Kill(entireProcessTree: true); }
        catch (InvalidOperationException) { }
        _process.Dispose();
    }
}
