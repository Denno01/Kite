using System.Buffers;
using Kite.Core.Messages;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Vision.Events;

namespace Kite.Vision.Capture;

/// <summary>RGBA8. OpenGL rows start at the bottom, decoded video rows at the top.
/// The producer transfers ownership to the consumer on enqueue.</summary>
public sealed class VideoFrame(double time, long started, int width, int height, bool bottomUp) : IDisposable
{
    private byte[]? _pixels = ArrayPool<byte>.Shared.Rent(checked(width * height * 4));
    public int Width => width;
    public int Height => height;
    public double Time => time;
    public long Started => started;
    public Telemetry? Telemetry { get; init; }
    public double Crop { get; init; } = 1;
    public int Epoch { get; init; }
    public CameraSpec Camera { get; init; } = CameraSpec.Default;
    public Vec3 Mount { get; init; }
    public FramingRequest Request { get; init; } = new(null, null, 0, 0, null);
    public Span<byte> Pixels => _pixels.AsSpan(0, width * height * 4);
    public Span<byte> Row(int y) => Pixels.Slice((bottomUp ? height - 1 - y : y) * width * 4, width * 4);

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _pixels, null) is { } pixels) ArrayPool<byte>.Shared.Return(pixels);
    }
}
