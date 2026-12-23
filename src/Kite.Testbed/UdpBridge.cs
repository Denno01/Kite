using System.Net;
using Kite.Core.Messages;
using Kite.Link;

namespace Kite.Testbed;

/// <summary>
/// Exposes the simulated drone on UDP exactly as the real drone will be: an external AI process (e.g. the Python
/// tracker on the laptop) sends objectives/commands/heartbeats to <see cref="DronePort"/> and receives telemetry,
/// verdicts and events back. Messages still go through the simulated radio link (latency, loss, cuts).
/// Call <see cref="Pump"/> from the simulation thread.
/// </summary>
public sealed class UdpBridge : IDisposable
{
    public const int DefaultDronePort = 14550;
    public const int DefaultLaptopPort = 14551;

    private readonly SimulationHost _host;
    private readonly UdpLink _link;
    private readonly LinkSecurity? _security;
    private uint _seq;

    public UdpBridge(SimulationHost host, int dronePort = DefaultDronePort, int laptopPort = DefaultLaptopPort, LinkSecurity? security = null,
        LinkSecurity? operatorSecurity = null, IPAddress? bindAddress = null)
    {
        _host = host;
        _security = security;
        _link = new UdpLink(dronePort, new IPEndPoint(IPAddress.Loopback, laptopPort), security, () => host.Time, uplink: true, operatorSecurity: operatorSecurity, bindAddress: bindAddress);
        host.Laptop.ExternalAi = true;
        host.Laptop.DownlinkReceived += OnDownlink;
    }

    public int DronePort => _link.LocalPort;
    public long Received => _link.Received;
    public long Rejected => _link.Rejected;
    public long Sent => _link.Sent;
    public string? LastError => _link.LastError;
    public IPEndPoint? Peer => _link.Remote;

    /// <summary>Moves datagrams received from the external AI into the simulated uplink.</summary>
    public int Pump()
    {
        int n = 0;
        while (_link.TryReceive(out var r) && r is not null)
        {
            object? msg = r.Message.Type switch
            {
                WireType.Objective => r.Message.Objective,
                WireType.Command => r.Message.Command,
                WireType.Heartbeat => r.Message.Heartbeat,
                WireType.Camera => r.Message.Camera,
                _ => null,
            };
            if (msg is not null) { _host.Laptop.SendRaw(msg); n++; }
        }
        return n;
    }

    private void OnDownlink(object m)
    {
        byte[]? data = m switch
        {
            Telemetry t => WireCodec.EncodeTelemetry(t, ++_seq, _host.Time, _security),
            ObjectiveVerdict v => WireCodec.EncodeVerdict(v, ++_seq, _host.Time, _security),
            FlightEvent e => WireCodec.EncodeEvent(e, ++_seq, _host.Time, _security),
            _ => null,
        };
        if (data is not null) _link.Send(data);
    }

    public void Dispose()
    {
        _host.Laptop.DownlinkReceived -= OnDownlink;
        _host.Laptop.ExternalAi = false;
        _link.Dispose();
    }
}
