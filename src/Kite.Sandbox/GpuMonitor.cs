using System.Runtime.InteropServices;

namespace Kite.Sandbox;

/// <summary>Optional, device-wide NVIDIA counters.</summary>
internal sealed class GpuMonitor : IDisposable
{
    [DllImport("nvml.dll")] private static extern int nvmlInit_v2();
    [DllImport("nvml.dll")] private static extern int nvmlShutdown();
    [DllImport("nvml.dll")] private static extern int nvmlDeviceGetHandleByIndex_v2(uint index, out nint device);
    [DllImport("nvml.dll")] private static extern int nvmlDeviceGetUtilizationRates(nint device, out Utilization utilization);
    [DllImport("nvml.dll")] private static extern int nvmlDeviceGetMemoryInfo(nint device, out Memory memory);
    [StructLayout(LayoutKind.Sequential)] private struct Utilization { public uint Gpu, Memory; }
    [StructLayout(LayoutKind.Sequential)] private struct Memory { public ulong Total, Free, Used; }
    private bool _initialized;
    private long _next;
    public volatile string Text = "GPU counters unavailable";
    public ulong? PeakMiB { get; private set; }
    public uint? PeakUtilization { get; private set; }

    public void Sample()
    {
        if (Environment.TickCount64 < _next) return;
        _next = Environment.TickCount64 + 250;
        try
        {
            if (!_initialized) _initialized = nvmlInit_v2() == 0;
            if (_initialized && nvmlDeviceGetHandleByIndex_v2(0, out var device) == 0 &&
                nvmlDeviceGetUtilizationRates(device, out var load) == 0 && nvmlDeviceGetMemoryInfo(device, out var memory) == 0)
            {
                PeakMiB = Math.Max(PeakMiB ?? 0, memory.Used >> 20);
                PeakUtilization = Math.Max(PeakUtilization ?? 0, load.Gpu);
                Text = $"NVIDIA 0    GPU {load.Gpu}%    VRAM {memory.Used >> 20} / {memory.Total >> 20} MiB";
            }
        }
        catch (Exception ex) when (ex is DllNotFoundException or EntryPointNotFoundException) { _next = long.MaxValue; }
    }

    public void Dispose()
    {
        if (_initialized) nvmlShutdown();
    }
}
