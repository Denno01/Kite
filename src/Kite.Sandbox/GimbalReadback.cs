using System.Runtime.InteropServices;
using Kite.Vision.Capture;
using Raylib_cs;
using static Kite.Sandbox.OpenGl;

namespace Kite.Sandbox;

internal static class OpenGl
{
    [DllImport("opengl32.dll", ExactSpelling = true)]
    internal static extern nint wglGetProcAddress(string name);
    [DllImport("opengl32.dll", ExactSpelling = true)]
    internal static extern void glReadPixels(int x, int y, int w, int h, uint format, uint type, nint offset);
}

/// <summary>OpenGL 3.3, Windows. Only called on Raylib's context thread. Poll fences with zero timeout
/// before copying a completed pixel buffer. A full ring skips capture instead of waiting for the GPU.</summary>
internal sealed unsafe class GimbalReadback<T> : IDisposable
{
    private const uint PixelPack = 0x88EB, StreamRead = 0x88E1, Rgba = 0x1908, UnsignedByte = 0x1401;
    private const uint CommandsComplete = 0x9117, Timeout = 0x911B, WaitFailed = 0x911D;
    private readonly Queue<uint> _free = new();
    private readonly Queue<(uint Buffer, nint Fence, VideoFrame Frame, T Tag)> _pending = new();
    public bool Full => _free.Count == 0;
    public int Pending => _pending.Count;
    public RenderTexture2D Target { get; }

    private static nint Proc(string name)
    {
        nint address = wglGetProcAddress(name);
        return address is 0 or 1 or 2 or 3 or -1 ? throw new NotSupportedException(name) : address;
    }

    private readonly delegate* unmanaged<uint, uint, void> _bind = (delegate* unmanaged<uint, uint, void>)Proc("glBindBuffer");
    private readonly delegate* unmanaged<uint, uint, nint> _fence = (delegate* unmanaged<uint, uint, nint>)Proc("glFenceSync");
    private readonly delegate* unmanaged<nint, uint, ulong, uint> _wait = (delegate* unmanaged<nint, uint, ulong, uint>)Proc("glClientWaitSync");
    private readonly delegate* unmanaged<nint, void> _deleteSync = (delegate* unmanaged<nint, void>)Proc("glDeleteSync");
    private readonly delegate* unmanaged<uint, nint, nint, byte*, void> _copy = (delegate* unmanaged<uint, nint, nint, byte*, void>)Proc("glGetBufferSubData");

    public GimbalReadback(int width, int height)
    {
        var generate = (delegate* unmanaged<int, uint*, void>)Proc("glGenBuffers");
        var allocate = (delegate* unmanaged<uint, nint, nint, uint, void>)Proc("glBufferData");
        Target = Raylib.LoadRenderTexture(width, height);
        for (int i = 0; i < 3; i++)
        {
            uint buffer;
            generate(1, &buffer);
            _bind(PixelPack, buffer);
            allocate(PixelPack, checked(width * height * 4), 0, StreamRead);
            _free.Enqueue(buffer);
        }
        _bind(PixelPack, 0);
    }

    public void Submit(VideoFrame frame, T tag)
    {
        Rlgl.DrawRenderBatchActive();
        uint buffer = _free.Dequeue();
        _bind(PixelPack, buffer);
        glReadPixels(0, 0, frame.Width, frame.Height, Rgba, UnsignedByte, 0);
        _bind(PixelPack, 0);
        _pending.Enqueue((buffer, _fence(CommandsComplete, 0), frame, tag));
    }

    public void Poll(Action<VideoFrame, T> ready)
    {
        while (_pending.TryPeek(out var item))
        {
            uint status = _wait(item.Fence, 1, 0);
            if (status == Timeout) break;
            if (status == WaitFailed) throw new InvalidOperationException("GPU readback failed");
            _pending.Dequeue();
            _deleteSync(item.Fence);
            _bind(PixelPack, item.Buffer);
            fixed (byte* pixels = item.Frame.Pixels) _copy(PixelPack, 0, item.Frame.Pixels.Length, pixels);
            _bind(PixelPack, 0);
            _free.Enqueue(item.Buffer);
            ready(item.Frame, item.Tag);
        }
    }

    public void Dispose()
    {
        var delete = (delegate* unmanaged<int, uint*, void>)Proc("glDeleteBuffers");
        foreach (var item in _pending)
        {
            _deleteSync(item.Fence);
            item.Frame.Dispose();
            _free.Enqueue(item.Buffer);
        }
        while (_free.TryDequeue(out uint buffer)) delete(1, &buffer);
        Raylib.UnloadRenderTexture(Target);
    }
}
