using System.Drawing;
using Motus.Core;
using Motus.Geometry;
using Motus.Presets;
using Motus.GH.Preview;

namespace Motus.GH.Data;

/// <summary>
/// GH2 trajectory carrier. Same name, namespace and members as GH1 TrajectoryGoo (src/Motus.GH/Data/MotusGoo.cs)
/// without the GH_Goo base, so the linked Grasshopper-free TrajectoryMerge compiles unchanged. Keep in step.
/// </summary>
public sealed class TrajectoryGoo
{
    public Trajectory Value { get; set; } = null!;
    public SerialJointChain? Chain { get; set; }
    public KinematicTree? Tree { get; set; }
    public StewartPlatform? Stewart { get; set; }
    public LeggedMechanism? Mechanism { get; set; }
    public double HipStanceRadians { get; set; } = LeggedGait.DefaultHipStanceRadians;
    public double FemurStanceRadians { get; set; } = LeggedGait.DefaultFemurStanceRadians;
    public double TibiaStanceRadians { get; set; } = LeggedGait.DefaultTibiaStanceRadians;
    public RobotCollisionModel? PreviewGeometry { get; set; }
    public Color?[]? PreviewMeshColors { get; set; }
    public Frame? BaseFrameOverride { get; set; }
    public MobilityModel? MobilityGoal { get; set; }
    public ToolDefinition? ToolSnapshot { get; set; }
    public ToolCapabilities? ToolCapabilitiesSnapshot { get; set; }
    public IReadOnlyList<PlanningMessage>? DiagnosticsSnapshot { get; set; }
    public PlannerProvenance? ProvenanceSnapshot { get; set; }
    public JointState? TreeDriverHome { get; set; }
    public IReadOnlyList<Frame>? BasePath { get; set; }
    public LeggedGait.TerrainHeight? TerrainSampler { get; set; }

    private IReadOnlyList<AttachPreviewSpan>? _attachSpans;
    public IReadOnlyList<AttachPreviewSpan>? AttachSpans
    {
        get => _attachSpans ?? (Value?.AttachSpans is { Count: > 0 } spans
            ? spans.Select(s => new AttachPreviewSpan
            {
                StartSeconds = s.StartSeconds, EndSeconds = s.EndSeconds,
                Bodies = s.Bodies, ReleaseWorldPose = s.ReleaseWorldPose
            }).ToArray() : null);
        set => _attachSpans = value;
    }

    public IReadOnlyList<TrajectorySequenceAgent>? SequenceAgents { get; set; }

    internal TrajectoryGoo WithTrajectory(Trajectory trajectory)
    {
        var copy = (TrajectoryGoo)MemberwiseClone();
        copy.Value = trajectory;
        copy._attachSpans = null;
        return copy;
    }

    public TrajectoryGoo() { }
    public TrajectoryGoo(Trajectory t) => Value = t;

    public RobotContext Context()
    {
        var model = Value!.Robot;
        var session = ApplyTool(model, ToolSnapshot, BaseFrameOverride);
        var preview = RobotPreviewGeometry.ForViewport(PreviewGeometry, ToolSnapshot);
        return new RobotContext(
            model, session, Chain, session.Preset.BaseFrame, session.Preset.ToolFrame,
            preview, PreviewMeshColors, Tree, Stewart, TreeDriverHome, MobilityGoal,
            Mechanism, HipStanceRadians, FemurStanceRadians, TibiaStanceRadians);
    }

    internal static RobotModel ApplyTool(RobotModel model, ToolDefinition? tool, Frame? baseOverride)
    {
        BaseFrame? baseFrame = baseOverride is { } bf ? new BaseFrame(bf) : null;
        return model.WithTool(tool, baseFrame);
    }

    public override string ToString() => $"Trajectory ({Value?.Points.Count} pts)";
}

/// <summary>GH2 copy of GH1 AttachPreviewSpan (src/Motus.GH/Data/MotusGoo.cs).</summary>
public sealed class AttachPreviewSpan
{
    public double StartSeconds { get; init; }
    public double EndSeconds { get; init; }
    public IReadOnlyList<AttachedBody> Bodies { get; init; } = [];
    public Frame? ReleaseWorldPose { get; init; }
}

/// <summary>GH2 copy of GH1 TrajectorySequenceAgent (src/Motus.GH/Data/MotusGoo.cs).</summary>
public sealed class TrajectorySequenceAgent
{
    public TrajectoryGoo Goo { get; }
    public double StartSeconds { get; }
    public double EndSeconds { get; }

    public TrajectorySequenceAgent(TrajectoryGoo goo, double startSeconds, double endSeconds)
    {
        Goo = goo;
        StartSeconds = startSeconds;
        EndSeconds = endSeconds;
    }
}
