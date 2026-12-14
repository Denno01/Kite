using System.Diagnostics;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Runtime.InteropServices;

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
    /// <summary>
    /// Layers on the GPU: -1 = automatic (llama.cpp fits as many as the free video memory takes, all of them on a big
    /// enough card), 0 = CPU only, N = that many.
    /// </summary>
    public int GpuLayers { get; init; } = -1;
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

    /// <summary>
    /// Starts the server of <paramref name="llm"/> (its <see cref="LlmConfig.Server"/>; relative paths from the settings
    /// file's folder, else the program's) and waits until it answers <c>/health</c> with the model loaded.
    /// </summary>
    public static Task<LlamaServerHost> StartAsync(LlmConfig llm, CancellationToken cancel = default) =>
        StartAsync(llm.Server ?? throw new LlmException("no bundled server in the settings"), llm.Directory ?? AppContext.BaseDirectory,
                   NoReasoning(llm), cancel);

    /// <summary>"none" turns a thinking model's reasoning off in the server too (the request field may be ignored).</summary>
    private static bool NoReasoning(LlmConfig llm) => string.Equals(llm.ReasoningEffort?.Trim(), "none", StringComparison.OrdinalIgnoreCase);

    /// <summary>The command line of <c>llama-server</c>.</summary>
    public static List<string> Arguments(LlamaServerConfig cfg, string model, int port, bool noReasoning)
    {
        var args = new List<string> { "-m", model, "--host", "127.0.0.1", "--port", port.ToString(CultureInfo.InvariantCulture),
            "-c", cfg.ContextSize.ToString(CultureInfo.InvariantCulture), "--jinja" };
        if (cfg.GpuLayers >= 0) args.AddRange(["-ngl", cfg.GpuLayers.ToString(CultureInfo.InvariantCulture)]);
        if (noReasoning) args.AddRange(["--reasoning", "off"]);
        if (!string.IsNullOrWhiteSpace(cfg.ExtraArguments)) args.AddRange(cfg.ExtraArguments.Split(' ', StringSplitOptions.RemoveEmptyEntries));
        return args;
    }

    /// <summary>Starts the server and waits until it answers <c>/health</c> with the model loaded.</summary>
    public static async Task<LlamaServerHost> StartAsync(LlamaServerConfig cfg, string baseDirectory, bool noReasoning = false, CancellationToken cancel = default)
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
        foreach (var a in Arguments(cfg, model, port, noReasoning)) psi.ArgumentList.Add(a);

        var process = Process.Start(psi) ?? throw new LlmException("could not start the llama.cpp server");
        KillWithThisProcess(process);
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

    // ---- the server dies with the app ---------------------------------------------------------------------------
    // Dispose stops the server on a normal exit. A crash, or the app killed from the Task Manager, would leave it
    // running with the model in video memory (and the next one starting slow, on what is left). A Windows job object
    // that kills its processes when its last handle closes ties the server to this process, however it ends.

    private static IntPtr _job;

    private static void KillWithThisProcess(Process process)
    {
        if (!OperatingSystem.IsWindows()) return;
        try
        {
            if (_job == IntPtr.Zero)
            {
                var job = CreateJobObject(IntPtr.Zero, null);
                var info = new JOBOBJECT_EXTENDED_LIMIT_INFORMATION { BasicLimitInformation = { LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE } };
                int size = Marshal.SizeOf<JOBOBJECT_EXTENDED_LIMIT_INFORMATION>();
                IntPtr ptr = Marshal.AllocHGlobal(size);
                try
                {
                    Marshal.StructureToPtr(info, ptr, false);
                    if (job == IntPtr.Zero || !SetInformationJobObject(job, JobObjectExtendedLimitInformation, ptr, (uint)size)) return;
                }
                finally { Marshal.FreeHGlobal(ptr); }
                _job = job;   // kept open for the life of this process
            }
            AssignProcessToJobObject(_job, process.Handle);
        }
        catch (Exception e) when (e is System.ComponentModel.Win32Exception or InvalidOperationException or EntryPointNotFoundException) { }
    }

    private const int JobObjectExtendedLimitInformation = 9;
    private const uint JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE = 0x2000;

    [StructLayout(LayoutKind.Sequential)]
    private struct JOBOBJECT_BASIC_LIMIT_INFORMATION
    {
        public long PerProcessUserTimeLimit, PerJobUserTimeLimit;
        public uint LimitFlags;
        public UIntPtr MinimumWorkingSetSize, MaximumWorkingSetSize;
        public uint ActiveProcessLimit;
        public UIntPtr Affinity;
        public uint PriorityClass, SchedulingClass;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct IO_COUNTERS
    {
        public ulong ReadOperationCount, WriteOperationCount, OtherOperationCount, ReadTransferCount, WriteTransferCount, OtherTransferCount;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct JOBOBJECT_EXTENDED_LIMIT_INFORMATION
    {
        public JOBOBJECT_BASIC_LIMIT_INFORMATION BasicLimitInformation;
        public IO_COUNTERS IoInfo;
        public UIntPtr ProcessMemoryLimit, JobMemoryLimit, PeakProcessMemoryUsed, PeakJobMemoryUsed;
    }

    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern IntPtr CreateJobObject(IntPtr attributes, string? name);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool SetInformationJobObject(IntPtr job, int infoClass, IntPtr info, uint length);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool AssignProcessToJobObject(IntPtr job, IntPtr process);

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
