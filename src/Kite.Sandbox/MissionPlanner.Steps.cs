using System.Globalization;
using System.Numerics;
using Kite.Brief.Map;
using Kite.Core.Math;
using Kite.Shots;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// Editing a plan from the written brief (or a multi-step plan from a file) by hand:
/// <list type="bullet">
/// <item>a click on a step in the sidebar selects it: route steps open on the map (or drag one of their waypoints
/// straight away), shots of a subject get steppers for their distance, height and length;</item>
/// <item>steps move up and down or are deleted;</item>
/// <item>once edited, the plan is checked here (route, zones, buildings, battery, camera) instead of trusting the
/// model's verdict, so a problem the model could not fix can be fixed by moving a waypoint.</item>
/// </list>
/// </summary>
internal sealed partial class MissionPlanner
{
    /// <summary>The route step being edited on the map (its waypoints are in <see cref="Waypoints"/>), or -1.</summary>
    private int _editSeg = -1;
    private Vec3 _editStart;
    /// <summary>The step selected in the sidebar, or -1.</summary>
    private int _selStep = -1;
    /// <summary>True once the operator changed the plan: from then on the planner's own check decides.</summary>
    private bool _planEdited;
    private int _planVersion;
    private string _planCheckKey = "";
    private PlanCheck? _planCheck;
    private MapKnowledge? _map;

    /// <param name="Fitted">The plan with each route's curves fitted to the map: what is flown.</param>
    private sealed record PlanCheck(ShotPlan Fitted, List<string> Problems, List<string> Warnings, double DurationS);

    private const double MaxPlanDurationS = 15 * 60;

    private bool EditingStep => _editSeg >= 0 && _asWritten is not null;

    /// <summary>Whether the plan may fly: the model's verdict until the operator edits it, then the planner's check.</summary>
    private bool PlanOk => _planEdited ? _planCheck is { Problems.Count: 0 } : _loaded is null || _loaded.Result?.Ok == true;

    /// <summary>The plan as shown: the step being edited carries its waypoints as they are now.</summary>
    private ShotPlan? ShownPlan => _asWritten is not { } plan ? null
        : !EditingStep ? plan
        : plan with { Segments = plan.Segments.Select((s, i) => i == _editSeg ? s with { Waypoints = Waypoints.ToArray() } : s).ToArray() };

    private MapKnowledge Map => _map ??= MapKnowledge.FromScene(_app.Host.Scene, _app.Host.FlightControlConfig.Site, _app.Host.FlightControlConfig.Limits);

    /// <summary>Opens a plan to edit (not flown): <paramref name="selectStep"/> (0-based, -1 none) is selected, and opened
    /// on the map when it is a route.</summary>
    public void Open(ShotPlan plan, int selectStep = -1)
    {
        Load(plan);
        FitRoute();
        if (_asWritten is not { } p || selectStep < 0 || selectStep >= p.Segments.Length) return;
        _selStep = selectStep;
        if (p.Segments[selectStep].Preset == ShotPreset.Route) BeginStepEdit(selectStep, 0);
    }

    private void ResetSteps()
    {
        _editSeg = -1;
        _selStep = -1;
        _planEdited = false;
        _planCheck = null;
        _planCheckKey = "";
        _planVersion++;
    }

    // ---- where each step starts ------------------------------------------------------------------------------------

    /// <summary>Home (or the drone, in the air), else the end of the last route before the step; a route with a transit
    /// height starts with a straight climb to it.</summary>
    private Vec3 StartOfStep(ShotPlan plan, int step)
    {
        Vec3 at = BriefSession.StartPosition(_app.Host);
        for (int i = 0; i < step && i < plan.Segments.Length; i++)
            if (plan.Segments[i].Preset == ShotPreset.Route && plan.Segments[i].Waypoints is { Length: > 0 } w) at = RoutePlanning.Pos(w[^1]);
        if (step < plan.Segments.Length && plan.Segments[step].TransitHeightM is double th && -at.Z < th) at = new Vec3(at.X, at.Y, -th);
        return at;
    }

    // ---- editing a route step on the map ----------------------------------------------------------------------------

    /// <summary>Opens route step <paramref name="step"/> on the map; <paramref name="selectWp"/> is selected (-1: none).</summary>
    private void BeginStepEdit(int step, int selectWp)
    {
        if (EditingStep && step == _editSeg) { _sel = selectWp; return; }
        if (EditingStep) CommitStepEdit();
        if (_asWritten is not { } plan || step < 0 || step >= plan.Segments.Length || plan.Segments[step].Preset != ShotPreset.Route) return;
        _editStart = StartOfStep(plan, step);
        _editSeg = step;
        _selStep = step;
        Waypoints.Clear();
        Waypoints.AddRange(plan.Segments[step].Waypoints ?? []);
        _sel = selectWp < Waypoints.Count ? selectWp : -1;
        _selTarget = null;
        _checkKey = "";
    }

    /// <summary>Writes the edited waypoints back into their step (a step left without waypoints is removed).</summary>
    private void CommitStepEdit()
    {
        if (!EditingStep) { _editSeg = -1; return; }
        var plan = _asWritten!;
        int step = _editSeg;
        var wps = Waypoints.ToArray();
        _editSeg = -1;
        Waypoints.Clear();
        _sel = -1;
        if (wps.SequenceEqual(plan.Segments[step].Waypoints ?? [])) return;
        var segs = plan.Segments.ToList();
        if (wps.Length == 0) { segs.RemoveAt(step); _selStep = -1; }
        else segs[step] = segs[step] with { Waypoints = wps };
        Changed(plan with { Segments = segs.ToArray() }, undo: false);   // each drag already pushed its own undo step
    }

    // ---- changing steps -----------------------------------------------------------------------------------------------

    private void Changed(ShotPlan plan, bool undo = true)
    {
        if (undo) PushUndo();
        _planEdited = true;
        _planVersion++;
        if (plan.Segments.Length == 0)
        {
            _asWritten = null;
            _loaded = null;
            _selStep = -1;
            Toast("The plan has no steps left");
            return;
        }
        _asWritten = plan;
    }

    private void ReplaceStep(int step, ShotSegment s)
    {
        var plan = _asWritten!;
        if (plan.Segments[step] == s) return;
        Changed(plan with { Segments = plan.Segments.Select((x, i) => i == step ? s : x).ToArray() });
    }

    private void DeleteStep(int step)
    {
        if (EditingStep) CommitStepEdit();
        var plan = _asWritten!;
        if (step >= plan.Segments.Length) return;
        _selStep = -1;
        Changed(plan with { Segments = plan.Segments.Where((_, i) => i != step).ToArray() });
    }

    private void MoveStep(int step, int dir)
    {
        if (EditingStep) CommitStepEdit();
        var plan = _asWritten!;
        int to = step + dir;
        if (to < 0 || to >= plan.Segments.Length) return;
        var segs = plan.Segments.ToArray();
        (segs[step], segs[to]) = (segs[to], segs[step]);
        _selStep = to;
        Changed(plan with { Segments = segs });
    }

    // ---- the planner's own check of an edited plan ------------------------------------------------------------------

    private void RecheckPlan()
    {
        if (!_planEdited || _asWritten is null) { _planCheck = null; return; }
        string key = $"{_planVersion}|{Category}|{EndAction}|{_app.Host.Airborne}|{string.Join(",", Targets.Select(t => t.Id))}";
        if (key == _planCheckKey && _planCheck is not null) return;
        _planCheckKey = key;
        _planCheck = CheckPlan(_asWritten with { Targets = Targets.ToArray(), Category = Category, EndAction = EndAction });
    }

    /// <summary>Fits each route to the map from where its step starts and runs the route, plan, camera and battery checks.</summary>
    private PlanCheck CheckPlan(ShotPlan plan)
    {
        var host = _app.Host;
        var site = host.FlightControlConfig.Site;
        var limits = host.FlightControlConfig.Limits;
        string? ObstacleAt(Vec3 p) => host.Scene.ObstacleNear(p);
        var problems = new List<string>();
        var warnings = new List<string>();
        var segs = plan.Segments.ToArray();
        double duration = 0;
        for (int i = 0; i < segs.Length; i++)
        {
            var s = segs[i];
            if (s.Preset != ShotPreset.Route || s.Waypoints is not { Length: > 0 } wps)
            {
                // a step that ends on an event counts its maximum: the battery must last if the event never comes
                duration += s.Until?.MaxS ?? (s.DurationS > 0 ? s.DurationS : 30);
                continue;
            }
            var start = StartOfStep(plan with { Segments = segs }, i);
            var fitted = RoutePlanning.FitCorners(wps, site, limits, start, ObstacleAt);
            segs[i] = s with { Waypoints = fitted };
            duration += RoutePlanning.Estimate(fitted, limits, start).DurationS;
            foreach (var issue in RoutePlanning.Check(fitted, plan.Targets, site, limits, start, ObstacleAt, host.Scene.LandUse, plan.Category))
            {
                if (issue.Message.Contains("briefed", StringComparison.Ordinal)) continue;   // the operator's checks above
                string where = issue.Waypoint < 0 ? "" : issue.IsLeg ? $"leg to WP{issue.Waypoint + 1}: " : $"WP{issue.Waypoint + 1}: ";
                (issue.Level == RouteIssueLevel.Error ? problems : warnings).Add($"step {i + 1}: {where}{issue.Message}");
            }
        }
        var fittedPlan = plan with { Segments = segs };
        foreach (var e in ShotPlanJson.Validate(fittedPlan))
            if (!problems.Contains(e)) problems.Add(e);
        foreach (var c in CameraPlanning.Check(fittedPlan, host.FlightControlConfig.Camera, host.World.Config.LightEv100))
            (c.Level == RouteIssueLevel.Error ? problems : warnings).Add(c.Message);
        if (duration > MaxPlanDurationS)
            problems.Add($"the plan takes about {duration / 60:0} minutes; one battery allows {MaxPlanDurationS / 60:0}: shorten or delete a step");
        return new PlanCheck(fittedPlan, problems, warnings, duration);
    }

    // ---- map: the plan's waypoints can be grabbed directly ------------------------------------------------------------

    /// <summary>The route step and waypoint under the mouse (not the step being edited: that one is the route).</summary>
    private (int Step, int Wp) HitPlanWaypoint(Vector2 m)
    {
        if (_asWritten is not { } plan || Brief.Busy) return (-1, -1);
        for (int i = plan.Segments.Length - 1; i >= 0; i--)
        {
            if (i == _editSeg || plan.Segments[i].Preset != ShotPreset.Route || plan.Segments[i].Waypoints is not { } w) continue;
            for (int k = w.Length - 1; k >= 0; k--)
                if (Vector2.Distance(View.S(new Vec2(w[k].North, w[k].East)), m) < 11) return (i, k);
        }
        return (-1, -1);
    }

    // ---- sidebar ------------------------------------------------------------------------------------------------------

    /// <summary>The steps of the plan: click one to change it.</summary>
    private int PlanSteps(int x, int y, int cw)
    {
        var plan = ShownPlan!;
        var inv = CultureInfo.InvariantCulture;
        Ui.SectionTitle($"Plan · {plan.Segments.Length} step{(plan.Segments.Length == 1 ? "" : "s")}", x, y, x + cw);
        y += 22;
        for (int i = 0; i < plan.Segments.Length; i++)
        {
            var seg = plan.Segments[i];
            string text = BriefSession.StepText(plan, seg, Map);
            int lines = Ui.WrapLines(text, cw - 34, 12).Count;
            var row = new Rectangle(x, y - 3, cw, System.Math.Max(22, lines * 16 + 6));
            bool sel = i == _selStep;
            if (sel) Ui.Box(row, new Color(34, 52, 84, 255), 0.25f);
            else if (Ui.Hover(row)) Ui.Box(row, new Color(34, 40, 54, 255), 0.25f);
            if (Ui.Hover(row)) Raylib.SetMouseCursor(MouseCursor.PointingHand);
            if (Ui.Clicked(row))
            {
                if (sel && i != _editSeg) _selStep = -1;
                else
                {
                    _selStep = i;
                    if (EditingStep && i != _editSeg) CommitStepEdit();
                }
            }
            Raylib.DrawCircle(x + 12, y + 8, 8, PlanOverlay.SegmentColor(i));
            Ui.TextCentered((i + 1).ToString(inv), new Rectangle(x + 4, y, 16, 16), 11, new Color(12, 16, 24, 255));
            Ui.Wrapped(text, x + 28, y + 1, cw - 34, 12, sel ? Ui.Fg : Ui.Dim, 3);
            y += (int)row.Height + 3;
            if (sel && _asWritten is not null) y = StepEditor(i, x, y, cw);
        }
        y += 2;

        // the planner's verdict on an edited plan (the model's problems no longer apply)
        if (_planEdited && _planCheck is { } pc)
        {
            if (pc.Problems.Count == 0)
            {
                Raylib.DrawCircle(x + 4, y + 8, 4, Ui.Good);
                y += Ui.Wrapped("Your edits check out: inside the area and the VLOS ring, clear of zones and buildings, within one battery.", x + 14, y, cw - 14, 12, Ui.Good, 2) + 4;
            }
            else
            {
                Ui.Text("To fix before flying:", x, y, 12, Ui.Bad); y += 17;
                foreach (var p in pc.Problems.Take(5)) { Raylib.DrawCircle(x + 4, y + 7, 3, Ui.Bad); y += Ui.Wrapped(p, x + 14, y, cw - 14, 12, Ui.Bad, 2) + 3; }
                if (pc.Problems.Count > 5) { Ui.Text($"+{pc.Problems.Count - 5} more", x + 14, y, 11, Ui.Faint); y += 15; }
            }
            if (pc.Warnings.Count > 0) { Ui.Text($"{pc.Warnings.Count} warning{(pc.Warnings.Count == 1 ? "" : "s")} (hover the route on the map)", x, y, 11, Ui.Faint); y += 15; }
        }
        if (!EditingStep)
            y += Ui.Wrapped("Click a step to change it, or drag a waypoint on the map. Undo (Ctrl+Z) takes back any change.", x, y, cw, 11, Ui.Faint, 2) + 4;
        return y + 8;
    }

    /// <summary>The selected step's controls: route steps open on the map; shots of a subject get their numbers.</summary>
    private int StepEditor(int step, int x, int y, int cw)
    {
        var seg = _asWritten!.Segments[step];
        var p = seg.Parameters;
        int ix = x + 12, iw = cw - 12;
        var limits = _app.Host.FlightControlConfig.Limits;
        double maxH = System.Math.Min(115, limits.MaxAltitudeAgl);
        ShotSegment s = seg;

        switch (seg.Preset)
        {
            case ShotPreset.Route when step == _editSeg:
                y += Ui.Wrapped("On the map: drag the waypoints, click a leg to add one (Waypoint tool), Delete removes the selected one. Its height, speed and camera are below.", ix, y, iw, 12, Ui.Dim, 2) + 6;
                break;
            case ShotPreset.Route:
                if (Ui.Button(new Rectangle(ix, y, iw, 26), "Edit on the map", Ui.Style.Primary, true, 13)) BeginStepEdit(step, -1);
                y += 32;
                break;
            case ShotPreset.Follow:
                s = s with { Parameters = p with { DistanceM = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Distance from the subject", p.DistanceM, 5, 5, 120, "{0:F0} m") } }; y += 30;
                s = s with { Parameters = s.Parameters with { HeightM = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Height", p.HeightM, 5, 3, maxH, "{0:F0} m") } }; y += 30;
                break;
            case ShotPreset.Orbit:
                s = s with { Parameters = p with { OrbitRadiusM = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Orbit radius", p.OrbitRadiusM, 5, 10, 200, "{0:F0} m") } }; y += 30;
                s = s with { Parameters = s.Parameters with { HeightM = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Height", p.HeightM, 5, 3, maxH, "{0:F0} m") } }; y += 30;
                break;
            case ShotPreset.Dolly:
                s = s with { Parameters = p with { DollyStartDistanceM = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Starts at", p.DollyStartDistanceM, 5, 10, 200, "{0:F0} m") } }; y += 30;
                s = s with { Parameters = s.Parameters with { DollyEndDistanceM = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Ends at", p.DollyEndDistanceM, 5, 5, 200, "{0:F0} m") } }; y += 30;
                break;
            case ShotPreset.Reveal:
                s = s with { Parameters = p with { RevealStartHeightM = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Starts at height", p.RevealStartHeightM, 5, 3, maxH, "{0:F0} m") } }; y += 30;
                s = s with { Parameters = s.Parameters with { RevealEndHeightM = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Ends at height", p.RevealEndHeightM, 5, 5, maxH, "{0:F0} m") } }; y += 30;
                break;
        }
        // how long it lasts: a fixed time, or the longest wait for its event
        if (seg.Preset != ShotPreset.Route)
        {
            if (seg.Until is { } u)
            {
                s = s with { Until = u with { MaxS = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Ends on its event, at the latest after", u.MaxS, 10, 10, 1800, "{0:F0} s") } };
                y += 30;
            }
            else if (seg.DurationS > 0 || seg.Preset == ShotPreset.Hold)
            {
                s = s with { DurationS = Ui.Stepper(new Rectangle(ix, y, iw, 26), "Duration", seg.DurationS, 5, 5, 900, "{0:F0} s") };
                y += 30;
            }
        }
        if (s != seg) ReplaceStep(step, s);

        float bw = (iw - 16) / 3f;
        int n = _asWritten?.Segments.Length ?? 0;
        bool up = Ui.Button(new Rectangle(ix, y, bw, 24), "Move up", Ui.Style.Normal, step > 0, 12);
        bool down = Ui.Button(new Rectangle(ix + bw + 8, y, bw, 24), "Move down", Ui.Style.Normal, step < n - 1, 12);
        bool del = Ui.Button(new Rectangle(ix + 2 * (bw + 8), y, bw, 24), "Delete step", Ui.Style.Ghost, true, 12);
        if (up) MoveStep(step, -1);
        else if (down) MoveStep(step, 1);
        else if (del) DeleteStep(step);
        return y + 32;
    }
}
