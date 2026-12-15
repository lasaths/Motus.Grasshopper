using Motus.Core;
using Motus.Geometry;
using Motus.GH.Data;
using Motus.GH.Rhino;
using Rhino.Geometry;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;

namespace Motus.GH.Planning;

/// <summary>Immutable plan inputs collected once per solve/launch to avoid duplicate parsing.</summary>
internal sealed partial class PlanInputSnapshot
{
    public RobotContext Context { get; init; } = default!;
    public IReadOnlyList<(JointState? joints, Plane? plane)> Goals { get; init; } = [];
    public JointState Start { get; init; } = null!;
    public bool UsedDefaultStart { get; init; }
    public PlanningContext PlanningContext { get; init; } = null!;
    public double LinStepMeters { get; init; }
    public RrtPlanSettings RrtSettings { get; init; } = RrtPlanSettings.Defaults;
    public bool CollisionInputWired { get; init; }
    public string? CollisionWarning { get; init; }
    public string Fingerprint { get; init; } = string.Empty;
    public bool IsAutoPlan { get; init; }
    public bool BodyPathMode { get; init; }
    /// <summary>HolonomicSE3 Start body plane when Start pin is a Plane (Family=aerial).</summary>
    public Plane? AerialStartPlane { get; init; }

    public SerialJointChain? Chain { get; init; }
    public KinematicTree? Tree { get; init; }
    public StewartPlatform? Stewart { get; init; }
    public LeggedMechanism? Mechanism { get; init; }
    public double HipStanceRadians { get; init; } = LeggedGait.DefaultHipStanceRadians;
    public double FemurStanceRadians { get; init; } = LeggedGait.DefaultFemurStanceRadians;
    public double TibiaStanceRadians { get; init; } = LeggedGait.DefaultTibiaStanceRadians;
    public RobotCollisionModel? PreviewGeometry { get; init; }
    public Color?[]? PreviewMeshColors { get; init; }
    public Frame? BaseFrameOverride { get; init; }
    public MobilityModel? MobilityGoal { get; init; }
    public ToolDefinition? ToolSnapshot { get; init; }
    public JointState? TreeDriverHome { get; init; }

}
