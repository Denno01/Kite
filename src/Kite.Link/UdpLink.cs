using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;

namespace Kite.Link;

/// <summary>A datagram that decoded successfully.</summary>
public sealed record ReceivedMessage(DecodedMessage Message, IPEndPoint From, double ReceivedAt);

/// <summary>
/// UDP endpoint used on both sides of the link. A background thread receives and decodes datagrams into a
/// thread-safe queue; the owner drains it from its own loop with <see cref="TryReceive"/>. Replies go to
/// <c>defaultRemote</c>, or to the last endpoint that sent a valid message.
/// </summary>
public sealed class UdpLink : IDisposable
{
    private readonly UdpClient _udp;
    private readonly LinkSecurity? _security;
    private readonly Func<double> _clock;
    private readonly ConcurrentQueue<ReceivedMessage> _queue = new();
    private readonly CancellationTokenSource _cts = new();
    private readonly Thread _thread;
    private IPEndPoint? _remote;

    public UdpLink(int localPort, IPEndPoint? defaultRemote, LinkSecurity? security, Func<double> clock)
    {
        _udp = new UdpClient(new IPEndPoint(IPAddress.Any, localPort));
        if (OperatingSystem.IsWindows())
        {
            // ignore ICMP "port unreachable" resets when the peer is not running yet
            const int SioUdpConnreset = -1744830452;
            try { _udp.Client.IOControl(SioUdpConnreset, [0, 0, 0, 0], null); } catch (Exception) { /* not supported */ }
        }
        _remote = defaultRemote;
        _security = security;
        _clock = clock;
        _thread = new Thread(ReceiveLoop) { IsBackground = true, Name = "kite-udp-rx" };
        _thread.Start();
    }

    public int LocalPort => ((IPEndPoint)_udp.Client.LocalEndPoint!).Port;
    public IPEndPoint? Remote => _remote;
    public long Received { get; private set; }
    public long Rejected { get; private set; }
    public long Sent { get; private set; }
    public string? LastError { get; private set; }

    public bool TryReceive(out ReceivedMessage? message) => _queue.TryDequeue(out message);

    public void Send(byte[] datagram)
    {
        var to = _remote;
        if (to is null) return;
        try
        {
            _udp.Send(datagram, datagram.Length, to);
            Sent++;
        }
        catch (SocketException ex) { LastError = ex.Message; }
    }

    private void ReceiveLoop()
    {
        var any = new IPEndPoint(IPAddress.Any, 0);
        while (!_cts.IsCancellationRequested)
        {
            try
            {
                var from = any;
                var data = _udp.Receive(ref from);
                if (WireCodec.TryDecode(data, _security, out var msg, out var error) && msg is not null)
                {
                    Received++;
                    _remote = from;
                    _queue.Enqueue(new ReceivedMessage(msg, from, _clock()));
                }
                else
                {
                    Rejected++;
                    LastError = error;
                }
            }
            catch (SocketException) when (!_cts.IsCancellationRequested) { /* transient */ }
            catch (ObjectDisposedException) { return; }
            catch (SocketException) { return; }
        }
    }

    public void Dispose()
    {
        _cts.Cancel();
        _udp.Dispose();
        _thread.Join(500);
        _cts.Dispose();
    }
}
