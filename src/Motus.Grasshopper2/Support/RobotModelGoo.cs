using System.Drawing;
using Motus.Core;
using Motus.Geometry;
using Motus.GH.Loaders;
using Motus.GH.Urdf;
using Motus.Presets;

namespace Motus.GH.Data;

/// <summary>
/// GH2 robot carrier. It has the name, namespace and members of the GH1 RobotModelGoo, without the GH_Goo
/// base class and the GH_IO persistence, so the linked Grasshopper-free helpers (UrdfRobotLoad, RobotContext,
/// RobotViewportPreview) compile unchanged. Keep it in step with src/Motus.GH/Data/RobotModelGoo.cs until
/// that file is split like the other mixed helpers.
/// </summary>
public sealed class RobotModelGoo
{
    public RobotModel Value { get; set; } = null!;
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
    public ToolDefinition? Tool { get; set; }
    public string? UrdfSourcePath { get; set; }
    public JointState? PreviewHome { get; set; }
    public JointState? TreeDriverHome { get; set; }

    public RobotModelGoo() { }
    public RobotModelGoo(RobotModel m) => Value = m;

    public void EnsureChainFromPath(string? path = null)
    {
        if (Stewart is not null) return;
        if (Chain is not null) return;
        path = UrdfPathResolver.ResolveUrdfPath(path ?? UrdfSourcePath ?? "");
        if (string.IsNullOrWhiteSpace(path) || !File.Exists(path)) return;
        var urdf = UrdfRobotLoader.Load(path, new UrdfLoadOptions
        {
            BaseLink = "base_link",
            TipLink = "tool0",
            ModelName = Value?.Preset.ModelName ?? Path.GetFileNameWithoutExtension(path)
        });
        Chain = urdf.Chain;
        Tree ??= urdf.Tree;
        if (PreviewGeometry is null)
        {
            var visuals = UrdfRobotLoad.LoadPreviewVisuals(path);
            PreviewGeometry = visuals?.Geometry;
            PreviewMeshColors ??= visuals?.MeshColors;
        }
        UrdfSourcePath ??= path;
    }

    public BaseFrame EffectiveBase() =>
        BaseFrameOverride is { } f ? new BaseFrame(f) : Value!.Preset.BaseFrame;

    public ToolFrame EffectiveTool() => Tool?.ToToolFrame() ?? Value!.Preset.ToolFrame;

    // GH1 calls TrajectoryGoo.ApplyTool, which is this one line.
    public RobotModel EffectiveModel() =>
        Value!.WithTool(Tool, BaseFrameOverride is { } bf ? new BaseFrame(bf) : null);

    public void EnsureBundledTool()
    {
        if (Tool is not null) return;
        var path = UrdfSourcePath;
        if (string.IsNullOrWhiteSpace(path)) return;
        if (BundledToolLoader.TryDefaultForUrdfPath(path) is { } tool)
            Tool = tool;
    }

    public RobotCollisionModel? EffectivePreviewGeometry() =>
        PreviewGeometry ?? Value!.CollisionModel;

    public static RobotModelGoo FromUrdf(UrdfRobot urdf, RobotCollisionModel? previewGeometry = null, Color?[]? previewMeshColors = null) =>
        new(urdf.ToModel())
        {
            Chain = urdf.Chain,
            Tree = urdf.Tree,
            PreviewGeometry = previewGeometry,
            PreviewMeshColors = previewMeshColors
        };

    public override string ToString() => Value?.DisplayName ?? "RobotModel";
}
