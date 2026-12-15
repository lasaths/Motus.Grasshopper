using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;
using GH_IO.Serialization;
using Motus.Core;
using Motus.GH.Data;
using Motus.GH.Params;
using Motus.GH.Planning;
using Motus.GH.UI;
using Motus.GH.Rhino;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Windows.Forms;

namespace Motus.GH.Components;

public sealed class MotusPlanComponent : MotusAsyncComponentBase, IGH_VariableParameterComponent
{
    internal const double DefaultLinStepMeters = 0.005;
    private const int AutoPlanDebounceMs = 400;
    private const int CoreInputCount = 4;

    private readonly PlanWorker _worker;

    private List<PlanningResult>? _cached;
    private List<TrajectoryGoo>? _cachedGoos;
    private List<string> _pendingRemarks = [];
    private bool _run;
    private bool _autoPlan;
    private string? _lastPlannedFingerprint;
    private string? _lastReachFingerprint;
    private List<string> _lastReachErrors = [];
    private int _debounceGen;
    private bool _planningPending;
    private string? _activeWorkerFingerprint;

    private bool _showCollision = true;
    internal bool BodyPathMode { get; private set; }
    private bool _showGroup;
    private bool _showAttach;
    private bool _showRrtSettings;

    public MotusPlanComponent()
        : base("Motus Plan", "Plan", "Quick planner: plane goals = TCP LIN (serial/Stewart) or body-path gait (Family=legged + Mechanism, ≥2 planes); joint goals = joint-linear or RRT with collision. Click Plan or enable Auto Plan. For PTP/CIRC/SET/WAIT use Motus Move → Motus Program.", "Plan", "flow-arrow")
    {
        _worker = new PlanWorker(this);
        BaseWorker = _worker;
        TaskCreationOptions = System.Threading.Tasks.TaskCreationOptions.LongRunning;
    }

    protected override IReadOnlyList<string> AiKeywords { get; } =
    [
        "Wire: Motus UR10e/Robot Rb; Goal G from Joints Js and/or planes/TCP P",
        "Next: Tr->Motus Preview Tr; Dur->clip length (seconds); Motus Waypoints Tr",
        "Note: click Plan or enable Auto Plan",
        "Note: show Collision pin for obstacle-aware RRT; unwired obstacles are display-only",
    ];

    internal bool AutoPlanEnabled => _autoPlan;

    protected override bool ShouldAbortRunningWorkers() => false;

    protected override bool RetainDownstreamWhileRunning => false;

    protected override void BeforeSolveInstance()
    {
        if (IsReadyToSetData)
            base.BeforeSolveInstance();
    }

    public override void CreateAttributes() =>
        m_attributes = new ButtonAttributes(this, PlanButtonLabel, () => _autoPlan || IsOperationInProgress, RequestRun);

    internal volatile string ActivePlanningStage = "Preparing";
    private long _planningStarted;

    private string PlanButtonLabel() =>
        IsOperationInProgress ? "Cancel" : _autoPlan ? "Replan" : "Plan";

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddParameter(new Param_MotusRobot(), "Robot", "Rb", "Robot model from Motus UR10e or Motus Robot", GH_ParamAccess.item);
        p.AddGenericParameter("Goal", "G", "Planes (TCP LIN; Family=legged+Mechanism ≥2 = body-path gait origins) or Joint States; list = visit order", GH_ParamAccess.list);
        p.AddGenericParameter("Start", "St0", "Start as Plane (IK) or Joint State (defaults to home/zeros)", GH_ParamAccess.item);
        p[p.ParamCount - 1].Optional = true;
        p.AddNumberParameter("Step", "St", "Plane goals only: TCP LIN step size (m)", GH_ParamAccess.item, DefaultLinStepMeters);
        p[p.ParamCount - 1].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddParameter(new Param_MotusTrajectory(), "Trajectory", "Tr", "Planned trajectories → Motus Preview / Motus Waypoints (one per goal)", GH_ParamAccess.list);
        p.AddTextParameter("Status", "Msg", "Status message (read before controller handoff)", GH_ParamAccess.item);
        p.AddTextParameter("Warnings", "W", "Warnings", GH_ParamAccess.list);
        p.AddNumberParameter("Duration", "Dur", "Total planned trajectory length in seconds (same merge as Motus Preview)", GH_ParamAccess.item);
    }

    public override void AddedToDocument(GH_Document doc)
    {
        base.AddedToDocument(doc);
        EnsureAdvancedParams();
        EnsureDurationOutput();
    }

    /// <summary>Old .ghx files serialize three outputs. Append Duration when missing.</summary>
    private void EnsureDurationOutput()
    {
        for (var i = 0; i < Params.Output.Count; i++)
        {
            if (Params.Output[i].Name == "Duration" || Params.Output[i].NickName == "Dur")
                return;
        }

        Params.RegisterOutputParam(new Param_Number
        {
            Name = "Duration",
            NickName = "Dur",
            Description = "Total planned trajectory length in seconds (same merge as Motus Preview)",
            Access = GH_ParamAccess.item,
        });
    }

    internal int DurationOutputIndex()
    {
        for (var i = 0; i < Params.Output.Count; i++)
        {
            if (Params.Output[i].Name == "Duration" || Params.Output[i].NickName == "Dur")
                return i;
        }

        return -1;
    }

    public override void AppendAdditionalMenuItems(ToolStripDropDown menu)
    {
        Menu_AppendItem(menu, "Body-path gait mode (legged robots)", (_, _) =>
        {
            RecordUndoEvent("Planning mode");
            BodyPathMode = !BodyPathMode;
            RequestCancellation();
            InvalidateCachedPlan();
            ExpireSolution(true);
        }, true, BodyPathMode);
        Menu_AppendItem(menu, "Auto Plan", AutoPlanMenuClick, true, _autoPlan);
        if (IsOperationInProgress)
            Menu_AppendItem(menu, "Cancel planning", (_, _) => RequestCancellation());
        Menu_AppendSeparator(menu);
        Menu_AppendItem(menu, "Show Collision input", (_, _) => ToggleAdvanced(MotusPlanInputs.Collision, ref _showCollision), true, _showCollision);
        Menu_AppendItem(menu, "Show Group input", (_, _) => ToggleAdvanced(MotusPlanInputs.Group, ref _showGroup), true, _showGroup);
        Menu_AppendItem(menu, "Show Attach input", (_, _) => ToggleAdvanced(MotusPlanInputs.Attach, ref _showAttach), true, _showAttach);
        Menu_AppendItem(menu, "Show RRT Settings input", (_, _) => ToggleAdvanced(MotusPlanInputs.RrtSettings, ref _showRrtSettings), true, _showRrtSettings);
        base.AppendAdditionalMenuItems(menu);
    }

    public override bool Write(GH_IWriter writer)
    {
        writer.SetBoolean("AutoPlan", _autoPlan);
        writer.SetBoolean("BodyPathMode", BodyPathMode);
        writer.SetBoolean("ShowCollision", _showCollision);
        writer.SetBoolean("ShowGroup", _showGroup);
        writer.SetBoolean("ShowAttach", _showAttach);
        writer.SetBoolean("ShowRrtSettings", _showRrtSettings);
        return base.Write(writer);
    }

    public override bool Read(GH_IReader reader)
    {
        BodyPathMode = reader.ItemExists("BodyPathMode") && reader.GetBoolean("BodyPathMode");
        if (reader.ItemExists("AutoPlan"))
            _autoPlan = reader.GetBoolean("AutoPlan");
        if (reader.ItemExists("ShowCollision"))
            _showCollision = reader.GetBoolean("ShowCollision");
        if (reader.ItemExists("ShowGroup"))
            _showGroup = reader.GetBoolean("ShowGroup");
        if (reader.ItemExists("ShowAttach"))
            _showAttach = reader.GetBoolean("ShowAttach");
        if (reader.ItemExists("ShowRrtSettings"))
            _showRrtSettings = reader.GetBoolean("ShowRrtSettings");

        // Keep Show* flags for CreateParameter during ParameterData hydrate.
        // Sync from actual pins only after base.Read (sparse advanced sets omit Group, etc.).
        var ok = base.Read(reader);
        SyncFlagsFromExistingParams();
        return ok;
    }

    public bool CanInsertParameter(GH_ParameterSide side, int index) =>
        side == GH_ParameterSide.Input && index >= CoreInputCount;

    public bool CanRemoveParameter(GH_ParameterSide side, int index) =>
        side == GH_ParameterSide.Input && index >= CoreInputCount;

    public IGH_Param CreateParameter(GH_ParameterSide side, int index)
    {
        // Honor Show* flags so archives that skip Group (Collision+Attach+Rrt) deserialize cleanly.
        foreach (var (name, show) in new (string, bool)[]
                 {
                     (MotusPlanInputs.Collision, _showCollision),
                     (MotusPlanInputs.Group, _showGroup),
                     (MotusPlanInputs.Attach, _showAttach),
                     (MotusPlanInputs.RrtSettings, _showRrtSettings)
                 })
        {
            if (show && !MotusPlanInputs.Has(this, name))
                return CreateAdvancedParam(name);
        }

        // Legacy docs without Show* flags: next missing pin in canonical order.
        foreach (var name in new[]
                 {
                     MotusPlanInputs.Collision,
                     MotusPlanInputs.Group,
                     MotusPlanInputs.Attach,
                     MotusPlanInputs.RrtSettings
                 })
        {
            if (!MotusPlanInputs.Has(this, name))
                return CreateAdvancedParam(name);
        }
        return CreateAdvancedParam(MotusPlanInputs.Collision);
    }

    public bool DestroyParameter(GH_ParameterSide side, int index) =>
        side == GH_ParameterSide.Input && index >= CoreInputCount;

    public void VariableParameterMaintenance() => SyncFlagsFromExistingParams();

    /// <summary>Enable advanced pins for example generators / document restore.</summary>
    public void EnsureAdvancedInput(string name)
    {
        switch (name)
        {
            case MotusPlanInputs.Collision: _showCollision = true; break;
            case MotusPlanInputs.Group: _showGroup = true; break;
            case MotusPlanInputs.Attach: _showAttach = true; break;
            case MotusPlanInputs.RrtSettings: _showRrtSettings = true; break;
            default: return;
        }
        EnsureAdvancedParams();
    }

    internal bool IsCollisionPortWired() => MotusPlanInputs.IsWired(this, MotusPlanInputs.Collision);

    internal bool HasObstacleAwareInputsWired() =>
        IsCollisionPortWired() || MotusPlanInputs.IsWired(this, MotusPlanInputs.Attach);

    protected override void SolveInstance(IGH_DataAccess da)
    {
        if (IsReadyToSetData)
        {
            // Runtime messages must be added during SolveInstance — GH clears them at solution start,
            // so reporting from CommitWorkerCachedResults (pre-ExpireSolution) never sticks.
            base.SolveInstance(da);
            _activeWorkerFingerprint = null;
            ReportCachedFailuresIfNeeded();
            foreach (var remark in _pendingRemarks)
                AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, remark);
            return;
        }

        if (!PlanInputSnapshot.TryCollect(da, this, out var snapshot, out var collectError) || snapshot is null)
        {
            InvalidateCachedPlan();
            if (collectError is not null)
            {
                AddRuntimeMessage(GH_RuntimeMessageLevel.Error, collectError);
                EmitOutputs(da, GhExtract.PlanStatusKind.Manual, emitCache: false, statusOverride: collectError);
            }
            return;
        }

        if (!double.IsFinite(snapshot.LinStepMeters) || snapshot.LinStepMeters <= 0)
        {
            InvalidateCachedPlan();
            AddRuntimeMessage(GH_RuntimeMessageLevel.Error, "Step must be positive for plane goals.");
            EmitOutputs(da, GhExtract.PlanStatusKind.Manual, emitCache: false, statusOverride: "Fix Step input (must be positive).");
            return;
        }

        if (snapshot.CollisionWarning is not null)
            AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, snapshot.CollisionWarning);

        GhExtract.RemarkIfDefaultStart(this, snapshot.UsedDefaultStart);
        var goals = snapshot.Goals;
        var leggedBodyPath = BodyPathMode && snapshot.Context.Mechanism is not null
            && goals.Count >= 2
            && goals.All(g => g.plane is not null && g.joints is null)
            && (Units.IsLegged(snapshot.Context.EffectiveModel.Preset)
                || Units.IsLegged(snapshot.Context.Model.Preset)
                || snapshot.Context.IsLegged);
        if (goals.Any(g => g.plane is not null))
        {
            AddRuntimeMessage(
                GH_RuntimeMessageLevel.Remark,
                leggedBodyPath
                    ? "Family=legged: ≥2 plane goals = body-path gait (origins, m; orientation ignored) — not TCP LIN."
                    : "Plane goals use TCP LIN. For PTP/CIRC/SET/WAIT use Motus Move → Motus Program.");
        }

        var fingerprint = snapshot.Fingerprint;
        var planningContext = snapshot.PlanningContext;
        var rrtSettings = snapshot.RrtSettings;

        // Immediate reachability for plane goals — do not wait for Plan.
        // Skips tip TCP IK for legged body-path (≥2 planes + Mechanism).
        var reachErrors = ReachErrorsFor(snapshot);
        if (reachErrors.Count > 0)
        {
            _run = false;
            _debounceGen++;
            _planningPending = false;
            InvalidateCachedPlan();
            foreach (var error in reachErrors)
                AddRuntimeMessage(GH_RuntimeMessageLevel.Error, error);
            EmitOutputs(
                da,
                GhExtract.PlanStatusKind.Manual,
                emitCache: false,
                statusOverride: string.Join(" | ", reachErrors));
            return;
        }

        if (IsOperationInProgress && _activeWorkerFingerprint is not null && _activeWorkerFingerprint != fingerprint)
            RequestCancellation();

        var collisionInputWired = snapshot.CollisionInputWired;
        var activity = GhExtract.DescribePlanningActivity(goals, planningContext, collisionInputWired, rrtSettings);

        var planNow = _run;
        if (planNow)
            _run = false;

        if (_autoPlan && !Locked && !planNow && !IsOperationInProgress && fingerprint != _lastPlannedFingerprint)
        {
            _debounceGen++;
            ScheduleDebouncedPlan(fingerprint);
            _planningPending = true;
        }

        if (!ShouldStartPlanning(fingerprint, planNow))
        {
            var idleKind = ResolveIdleStatusKind(fingerprint);
            var idleActivity = idleKind == GhExtract.PlanStatusKind.Planning ? activity : null;
            EmitOutputs(da, idleKind, idleActivity, fingerprint: fingerprint);
            return;
        }

        _planningPending = false;
        _activeWorkerFingerprint = fingerprint;
        ActivePlanningStage = "Preparing";
        _planningStarted = Environment.TickCount64;
        Message = "Preparing";
        OnDisplayExpired(true);
        LaunchWorker(da, snapshot);
        EmitOutputs(da, GhExtract.PlanStatusKind.Planning, activity, fingerprint: fingerprint);
    }

    internal void ApplyWorkerResult(
        string fingerprint,
        IReadOnlyList<PlanningResult> results,
        IReadOnlyList<TrajectoryGoo> goos,
        IReadOnlyList<string> remarks)
    {
        _cached = results.ToList();
        _cachedGoos = goos.ToList();
        _lastPlannedFingerprint = fingerprint;
        // Defer runtime messages until the SetData SolveInstance pass (see SolveInstance).
        _pendingRemarks = remarks.ToList();
    }

    internal void DiscardWorkerResult(IGH_DataAccess da, string? error)
    {
        _cached = null;
        _cachedGoos = null;
        _pendingRemarks = [];
        _lastPlannedFingerprint = null;
        var status = error ?? (_autoPlan
            ? "Inputs changed; result discarded. Replanning."
            : "Inputs changed; result discarded. Click Plan to update.");
        EmitOutputs(da, GhExtract.PlanStatusKind.Manual, emitCache: false, statusOverride: status);
        if (!Locked && (_autoPlan || _run))
            RequestSolutionRefresh();
    }

    internal void ReportCachedFailuresIfNeeded()
    {
        if (_cached is not null)
            ReportPlanningFailures(_cached);
    }

    private void ToggleAdvanced(string name, ref bool flag)
    {
        RecordUndoEvent($"Toggle {name}");
        flag = !flag;
        EnsureAdvancedParams();
        ExpireSolution(true);
    }

    private void EnsureAdvancedParams()
    {
        SetAdvancedPresent(MotusPlanInputs.Collision, _showCollision, CreateAdvancedParam);
        SetAdvancedPresent(MotusPlanInputs.Group, _showGroup, CreateAdvancedParam);
        SetAdvancedPresent(MotusPlanInputs.Attach, _showAttach, CreateAdvancedParam);
        SetAdvancedPresent(MotusPlanInputs.RrtSettings, _showRrtSettings, CreateAdvancedParam);
        Params.OnParametersChanged();
        VariableParameterMaintenance();
    }

    private void SetAdvancedPresent(string name, bool show, Func<string, IGH_Param> factory)
    {
        var existing = MotusPlanInputs.IndexOf(this, name);
        if (show && existing < 0)
            Params.RegisterInputParam(factory(name));
        else if (!show && existing >= 0)
            Params.UnregisterInputParameter(Params.Input[existing]);
    }

    private static IGH_Param CreateAdvancedParam(string name) => name switch
    {
        MotusPlanInputs.Collision => new Param_MotusCollisionScene
        {
            Name = MotusPlanInputs.Collision,
            NickName = "C",
            Description = "Obstacle-aware planning: ColScene → Collision. Joint goals use RRT; plane goals use LIN validate",
            Access = GH_ParamAccess.item,
            Optional = true
        },
        MotusPlanInputs.Group => new Param_GenericObject
        {
            Name = MotusPlanInputs.Group,
            NickName = "Gr",
            Description = "Optional planning group (locks non-group joints)",
            Access = GH_ParamAccess.item,
            Optional = true
        },
        MotusPlanInputs.Attach => new Param_GenericObject
        {
            Name = MotusPlanInputs.Attach,
            NickName = "A",
            Description = "Optional attached bodies list",
            Access = GH_ParamAccess.list,
            Optional = true
        },
        MotusPlanInputs.RrtSettings => new Param_GenericObject
        {
            Name = MotusPlanInputs.RrtSettings,
            NickName = "Rrt",
            Description = "Optional RRT tuning from Motus RRT Settings (joint goals + collision only)",
            Access = GH_ParamAccess.item,
            Optional = true
        },
        _ => new Param_GenericObject { Name = name, NickName = name, Optional = true }
    };

    private void SyncFlagsFromExistingParams()
    {
        _showCollision = MotusPlanInputs.Has(this, MotusPlanInputs.Collision);
        _showGroup = MotusPlanInputs.Has(this, MotusPlanInputs.Group);
        _showAttach = MotusPlanInputs.Has(this, MotusPlanInputs.Attach);
        _showRrtSettings = MotusPlanInputs.Has(this, MotusPlanInputs.RrtSettings);
    }

    private bool ShouldStartPlanning(string fingerprint, bool planNow)
    {
        if (Locked)
            return false;
        if (planNow)
            return true;
        if (_autoPlan && fingerprint != _lastPlannedFingerprint && !IsOperationInProgress)
            return _run;
        return false;
    }

    private void AutoPlanMenuClick(object? sender, EventArgs e)
    {
        RecordUndoEvent("Auto Plan");
        _autoPlan = !_autoPlan;
        _lastPlannedFingerprint = null;
        _debounceGen++;
        _planningPending = false;
        if (_autoPlan && HasObstacleAwareInputsWired())
        {
            AddRuntimeMessage(GH_RuntimeMessageLevel.Remark,
                "Auto Plan enabled with collision — planning is debounced and runs in the background.");
        }

        RequestSolutionRefresh();
    }

    private void RequestRun()
    {
        if (IsOperationInProgress)
            RequestCancellation();
        _run = true;
        _planningPending = false;
        RequestSolutionRefresh();
    }

    private List<string> ReachErrorsFor(PlanInputSnapshot snapshot)
    {
        if (_lastReachFingerprint == snapshot.Fingerprint)
            return _lastReachErrors;

        var errors = GhExtract.CollectPlaneGoalReachErrors(snapshot.Context, snapshot.Start, snapshot.Goals, BodyPathMode);
        _lastReachFingerprint = snapshot.Fingerprint;
        _lastReachErrors = errors;
        return errors;
    }

    private void InvalidateCachedPlan()
    {
        if (IsOperationInProgress)
            RequestCancellation();
        _cached = null;
        _cachedGoos = null;
        _pendingRemarks = [];
        _lastPlannedFingerprint = null;
        _activeWorkerFingerprint = null;
        _planningPending = false;
    }

    private GhExtract.PlanStatusKind ResolveIdleStatusKind(string fingerprint)
    {
        if (IsOperationInProgress || _planningPending || (_autoPlan && fingerprint != _lastPlannedFingerprint))
            return GhExtract.PlanStatusKind.Planning;
        if (_autoPlan)
            return GhExtract.PlanStatusKind.AutoCached;
        return _cached is null ? GhExtract.PlanStatusKind.Manual : GhExtract.PlanStatusKind.ManualCached;
    }

    private void EmitOutputs(
        IGH_DataAccess da,
        GhExtract.PlanStatusKind statusKind,
        string? activity = null,
        bool emitCache = true,
        string? statusOverride = null,
        string? fingerprint = null)
    {
        var isPlanning = statusKind == GhExtract.PlanStatusKind.Planning;
        var publishCache = emitCache &&
            PlanResultFreshness.CanPublish(fingerprint, _lastPlannedFingerprint, isPlanning);
        var goos = publishCache ? _cachedGoos : null;
        var result = publishCache ? _cached : null;
        if (result is not null)
            ReportCachedFailuresIfNeeded();

        if (emitCache && !isPlanning && !publishCache && _lastPlannedFingerprint is not null)
        {
            statusOverride ??= "Inputs changed; click Plan (or enable Auto Plan).";
            AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, statusOverride);
        }

        da.SetDataList(0, goos is null ? Array.Empty<TrajectoryGoo>() : goos);
        da.SetData(1, statusOverride ?? (emitCache
            ? GhExtract.BuildStatusMessage(result, statusKind, activity)
            : "Fix input errors."));
        da.SetDataList(2, result is null ? Array.Empty<string>() : GhExtract.BuildWarnings(result));
        EmitDuration(da, TrajectoryMerge.TotalDurationSeconds(goos));
    }

    private void EmitDuration(IGH_DataAccess da, double seconds)
    {
        var idx = DurationOutputIndex();
        if (idx >= 0)
            da.SetData(idx, seconds);
    }

    private void ScheduleDebouncedPlan(string fingerprint)
    {
        var gen = ++_debounceGen;
        if (OnPingDocument() is not Grasshopper.Kernel.GH_Document doc) return;
        doc.ScheduleSolution(AutoPlanDebounceMs, _ =>
        {
            if (gen != _debounceGen || Locked || !_autoPlan) return;
            _run = true;
            ExpireSolution(false);
        });
    }

    private void RequestSolutionRefresh()
    {
        if (OnPingDocument() is GH_Document doc)
            doc.ScheduleSolution(1, _ => ExpireSolution(false));
        else
            ExpireSolution(true);
    }

    private void ReportPlanningFailures(IReadOnlyList<PlanningResult> results)
    {
        foreach (var pair in results.Select((result, index) => (result, index)))
        {
            if (pair.result.Success) continue;
            var detail = pair.result.Errors.Count > 0
                ? string.Join("; ", pair.result.Errors)
                : "Planning failed.";
            AddRuntimeMessage(GH_RuntimeMessageLevel.Error, $"Goal[{pair.index}]: {detail}");
            if (pair.result.Errors.Any(e =>
                    e.Contains("Start configuration", StringComparison.OrdinalIgnoreCase) &&
                    e.Contains("collision", StringComparison.OrdinalIgnoreCase)))
            {
                AddRuntimeMessage(GH_RuntimeMessageLevel.Remark,
                    "Plan checks URDF collision meshes (often larger than visuals) plus tool collision hull. " +
                    "Right-click the robot component → Preview collision meshes to compare. " +
                    "To see the start ghost, enable ShowStart (SS) on the Motus Preview component (off by default) " +
                    "and confirm Plan Start matches that pose.");
            }
        }
    }

    public override Guid ComponentGuid => new Guid("8bb0bae3-527f-4e80-a8a4-c8a88b7276de");

    protected override string FormatProgressMessage(double fraction) =>
        $"{ActivePlanningStage} · {Math.Min(99, fraction * 100):0}% · {(Environment.TickCount64 - _planningStarted) / 1000.0:0}s";
}
