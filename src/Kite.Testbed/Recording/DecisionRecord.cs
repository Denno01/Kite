using Kite.Core.Messages;
using Kite.FlightControl.Supervisor;

namespace Kite.Testbed.Recording;

/// <summary>One actual delivered FBW request and its synchronous verdict, not AI-generated reasoning.</summary>
public sealed record DecisionRecord(long Id, string MessageType, object Request, ObjectiveVerdict Verdict,
    FlightMode ModeBefore, FlightMode ModeAfter, ConstrainedTarget? AppliedTarget);
