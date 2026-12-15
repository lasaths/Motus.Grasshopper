using Grasshopper.Kernel;
using Motus.Core;
using Motus.Geometry;
using Motus.GH.Async;
using Motus.GH.Components;
using Motus.GH.Data;
using Motus.GH.Planning;
using Motus.GH.Rhino;
using Rhino.Geometry;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Threading;

namespace Motus.GH.Planning;

internal sealed class PlanWorker : WorkerInstance, IWorkerSkip, IWorkerPreloadedInputs
{
    private readonly MotusPlanComponent _owner;

    public bool SkipWork { get; private set; }

    public RobotContext Context { get; private set; }
    public List<(JointState? joints, Plane? plane)> Goals { get; } = [];
    public JointState Start { get; private set; } = null!;
    public PlanningContext PlanningContext { get; private set; } = null!;
    public double LinStepMeters { get; private set; }
    public RrtPlanSettings RrtSettings { get; private set; } = RrtPlanSettings.Defaults;
    public bool CollisionInputWired { get; private set; }
    public string Fingerprint { get; private set; } = string.Empty;
    public bool IsAutoPlan { get; private set; }
    public bool BodyPathMode { get; private set; }
    public Plane? AerialStartPlane { get; private set; }

    public SerialJointChain? Chain { get; private set; }
    public KinematicTree? Tree { get; private set; }
    public StewartPlatform? Stewart { get; private set; }
    public LeggedMechanism? Mechanism { get; private set; }
    public double HipStanceRadians { get; private set; } = LeggedGait.DefaultHipStanceRadians;
    public double FemurStanceRadians { get; private set; } = LeggedGait.DefaultFemurStanceRadians;
    public double TibiaStanceRadians { get; private set; } = LeggedGait.DefaultTibiaStanceRadians;
    public RobotCollisionModel? PreviewGeometry { get; private set; }
    public Color?[]? PreviewMeshColors { get; private set; }
    public Frame? BaseFrameOverride { get; private set; }
    public MobilityModel? MobilityGoal { get; private set; }
    public ToolDefinition? ToolSnapshot { get; private set; }
    public JointState? TreeDriverHome { get; private set; }
    /// <summary>Set when PlanBodyPath synthesized a full-driver gait (clears tip Chain / TreeDriverHome on goo).</summary>
    public bool LeggedGaitSynthesized { get; private set; }
    public IReadOnlyList<Frame>? LeggedBasePath { get; private set; }

    public PlanExecutionResult? Result { get; private set; }
    public List<string> RuntimeRemarks { get; } = [];
    public PlanPhaseTimings Timings { get; } = new();

    private bool _inputsReady;

    public PlanWorker(MotusPlanComponent owner) => _owner = owner;

    public override WorkerInstance Duplicate() => new PlanWorker(_owner);

    public void ApplySnapshot(object snapshot)
    {
        if (snapshot is not PlanInputSnapshot snap)
            return;

        ApplySnapshot(snap);
    }

    private void ApplySnapshot(PlanInputSnapshot snap)
    {
        Context = snap.Context;
        Goals.Clear();
        Goals.AddRange(snap.Goals);
        Start = snap.Start;
        PlanningContext = snap.PlanningContext;
        LinStepMeters = snap.LinStepMeters;
        RrtSettings = snap.RrtSettings;
        CollisionInputWired = snap.CollisionInputWired;
        Fingerprint = snap.Fingerprint;
        IsAutoPlan = snap.IsAutoPlan;
        BodyPathMode = snap.BodyPathMode;
        AerialStartPlane = snap.AerialStartPlane;
        Chain = snap.Chain;
        Tree = snap.Tree;
        Stewart = snap.Stewart;
        Mechanism = snap.Mechanism;
        HipStanceRadians = snap.HipStanceRadians;
        FemurStanceRadians = snap.FemurStanceRadians;
        TibiaStanceRadians = snap.TibiaStanceRadians;
        PreviewGeometry = snap.PreviewGeometry;
        PreviewMeshColors = snap.PreviewMeshColors;
        BaseFrameOverride = snap.BaseFrameOverride;
        MobilityGoal = snap.MobilityGoal;
        ToolSnapshot = snap.ToolSnapshot;
        TreeDriverHome = snap.TreeDriverHome;
        LeggedGaitSynthesized = false;
        LeggedBasePath = null;
        _inputsReady = true;
    }

    public override void GetData(IGH_DataAccess da, GH_ComponentParamServer parameters)
    {
        SkipWork = false;
        Result = null;
        RuntimeRemarks.Clear();

        if (_inputsReady)
        {
            _inputsReady = false;
            return;
        }

        Goals.Clear();

        if (!PlanInputSnapshot.TryCollect(da, _owner, out var snapshot, out var collectError) || snapshot is null)
        {
            SkipWork = true;
            if (collectError is not null)
                CompletionMessage = collectError;
            return;
        }

        ApplySnapshot(snapshot);
    }

    public override void DoWork(Action<string, double> reportProgress, Action done)
    {
        var lastProgress = 0.0;
        var progressLock = new object();

        void Report(double fraction)
        {
            double publish;
            lock (progressLock)
            {
                if (fraction <= lastProgress)
                    publish = lastProgress;
                else
                {
                    lastProgress = fraction;
                    publish = fraction;
                }
            }

            reportProgress("plan", publish);
        }

        // Refresh elapsed time while native planning is busy; never invent completion progress.
        using var heartbeat = new System.Threading.Timer(_ =>
        {
            if (CancellationToken.IsCancellationRequested) return;
            lock (progressLock) reportProgress("plan", lastProgress);
        }, null, 400, 400);

        try
        {
            Report(0);
            var request = new PlanRequest(Context, Goals, Start, PlanningContext, LinStepMeters, CollisionInputWired, RrtSettings, BodyPathMode, AerialStartPlane);
            Result = PlanExecutor.Execute(request, CancellationToken, Report, Timings,
                stage => _owner.ActivePlanningStage = stage);
            LeggedGaitSynthesized = Result.LeggedGaitSynthesized;
            LeggedBasePath = Result.LeggedBasePath;
            Report(1);

            if (Result.Cancelled)
            {
                CompletionMessage = "Cancelled";
                return;
            }

            foreach (var result in Result.Results)
            {
                if (!result.Success) continue;
                if (result.Warnings.Any(w => w.Contains("RRT joint path", StringComparison.OrdinalIgnoreCase)))
                {
                    RuntimeRemarks.Add("TCP-LIN blocked by collision; RRT joint path used — TCP path is not straight.");
                    break;
                }
                if (result.Warnings.Any(w => w.Contains("TCP-LIN failed; used joint-space", StringComparison.OrdinalIgnoreCase)))
                {
                    RuntimeRemarks.Add("TCP-LIN failed; joint-space fallback used — TCP path is not straight.");
                    break;
                }
            }

            if (LeggedGaitSynthesized)
            {
                RuntimeRemarks.Add(
                    $"Legged body-path ({Goals.Count} planes): gait synthesis, not TCP LIN; " +
                    "Start/Step unused; flat Z=0; Q full-driver radians — not UR MoveJ; SSM hard-fail.");
            }

            RuntimeRemarks.Add(Timings.FormatSummary());
            CompletionMessage = Result.Results.All(r => r.Success) ? "Done" : "Failed";
        }
        finally
        {
            done();
        }
    }

    public override void SetData(IGH_DataAccess da)
    {
        if (Result is null || Result.Cancelled)
            return;

        // Completion can be queued before another input change reaches the
        // component. Re-read the inputs on the GH thread before committing or
        // exposing any result; the pre-solve worker callback must not commit it.
        if (!PlanInputSnapshot.TryCollect(da, _owner, out var current, out var error) ||
            !PlanResultFreshness.CanPublish(current?.Fingerprint, Fingerprint, isPlanning: false))
        {
            CompletionMessage = "Plan not current";
            _owner.DiscardWorkerResult(da, error);
            return;
        }

        var sw = Stopwatch.StartNew();
        var goos = BuildTrajectoryGoos();
        _owner.ApplyWorkerResult(Fingerprint, Result.Results, goos, RuntimeRemarks);
        Timings.CommitMs = sw.ElapsedMilliseconds;
        WriteOutputs(da, Result.Results, goos, IsAutoPlan);
    }

    private List<TrajectoryGoo> BuildTrajectoryGoos()
    {
        var goos = new List<TrajectoryGoo>();
        // A successful subset is diagnostic data, not the requested route.
        if (Result is null || !PlanOutputCompleteness.IsComplete(Result.Results))
            return goos;

        if (Result.ChainedTrajectory is { } chained)
        {
            var diagnostics = Result.Results.SelectMany(r => r.Messages).ToList();
            goos.Add(TrajectoryFrom(chained, diagnostics));
            return goos;
        }

        foreach (var pair in Result.SegmentTrajectories.Select((trajectory, index) => (trajectory, index)))
        {
            var diagnostics = pair.index < Result.Results.Count
                ? Result.Results[pair.index].Messages
                : Array.Empty<PlanningMessage>();
            goos.Add(TrajectoryFrom(pair.trajectory, diagnostics));
        }
        return goos;
    }

    private TrajectoryGoo TrajectoryFrom(Trajectory trajectory, IReadOnlyList<PlanningMessage>? diagnostics = null)
    {
        var robot = trajectory.Robot;
        var gait = LeggedGaitSynthesized;
        return new TrajectoryGoo(trajectory)
        {
            Chain = gait ? null : Chain,
            Tree = Tree,
            Stewart = Stewart,
            Mechanism = Mechanism,
            HipStanceRadians = HipStanceRadians,
            FemurStanceRadians = FemurStanceRadians,
            TibiaStanceRadians = TibiaStanceRadians,
            PreviewGeometry = PreviewGeometry ?? robot.CollisionModel,
            PreviewMeshColors = PreviewMeshColors,
            BaseFrameOverride = BaseFrameOverride,
            MobilityGoal = MobilityGoal,
            ToolSnapshot = ToolSnapshot,
            ToolCapabilitiesSnapshot = ToolSnapshot?.Capabilities,
            DiagnosticsSnapshot = diagnostics,
            TreeDriverHome = gait ? null : TreeDriverHome,
            BasePath = gait ? LeggedBasePath : null,
            ProvenanceSnapshot = BuildProvenance()
        };
    }

    private PlannerProvenance BuildProvenance()
    {
        if (LeggedGaitSynthesized)
        {
            return new PlannerProvenance
            {
                PlannerId = "legged-gait/PlanBodyPath",
                RandomSeed = null
            };
        }

        // Match PlanInputSnapshot / PlanExecutor: mobility joint goals also use sampling.
        var needsSampling = GhExtract.GoalsNeedSamplingPlanner(Goals, PlanningContext)
            || (MobilityGoal is not null && Goals.Any(g => g.joints is not null));
        return new PlannerProvenance
        {
            PlannerId = needsSampling ? RrtSettings.PlannerLabel : "joint-linear/cartesian-lin",
            RandomSeed = needsSampling ? 42 : null
        };
    }

    private void WriteOutputs(
        IGH_DataAccess da,
        IReadOnlyList<PlanningResult> results,
        IReadOnlyList<TrajectoryGoo> goos,
        bool isAutoPlan)
    {
        da.SetDataList(0, goos);

        var statusKind = isAutoPlan ? GhExtract.PlanStatusKind.Auto : GhExtract.PlanStatusKind.Manual;
        da.SetData(1, GhExtract.BuildStatusMessage(results, statusKind));
        da.SetDataList(2, GhExtract.BuildWarnings(results));
        var durIdx = _owner.DurationOutputIndex();
        if (durIdx >= 0)
            da.SetData(durIdx, TrajectoryMerge.TotalDurationSeconds(goos));
    }
}
