using System.Drawing;
using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.GH;
using Motus.GH.Data;
using Motus.GH.Planning;
using Motus.GH.Preview;
using Motus.GH.Rhino;
using Motus.Gh2.Support;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Preview;

/// <summary>
/// GH2 Motus Preview: the robot at one normalized position of a trajectory. GH1 drew the robot itself, had a Play/Stop
/// face button, a play timer and colour/debug menus; GH2 has none of these here. Drive Position with a GH2 slider or
/// Motus Scrub Slider (GH2 animates sliders itself). Meshes carry their preview colour as Display.Colour meta data.
/// </summary>
[IoId("0c46e70b-2c4a-4a08-af64-82be7c9cd26a")]
public sealed class PreviewComponent : MotusComponent
{
    public PreviewComponent()
        : base("Motus Preview", "FK preview of a trajectory at a normalized Position (0–1); drive Position with a slider.", "Preview") { }

    public PreviewComponent(IReader reader) : base(reader) { }

    protected override string IconName => "eye";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Trajectory", "Tr", "Motus trajectory from Motus Plan (list concatenates sequential goals).", Access.Twig);
        inputs.AddBoolean("ShowStart", "SS", "Also output the trajectory start pose on Start Meshes.").Set(false);
        inputs.AddNumber("Position", "P", "Normalized playback position 0–1.").Set(0.0);
        inputs.AddGeneric("Scene", "Sc", "Optional collision scenes; output on Obstacles (GH1 attach-aware obstacle preview is not ported).", Access.Twig, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddMesh("Meshes", "M", "Link meshes at the current frame (with preview colours).", Access.Twig);
        outputs.AddLine("Links", "L", "Link lines at the current frame.", Access.Twig);
        outputs.AddCurve("TCP Path", "Path", "Full TCP polyline via FK.");
        outputs.AddGeneric("State", "Js", "Joint state at the current frame.");
        outputs.AddNumber("Time", "Tm", "Elapsed trajectory time at current frame (seconds).");
        outputs.AddPlane("Plane", "Pl", "TCP plane at the current frame.");
        outputs.AddMesh("Start Meshes", "SM", "Start pose meshes when ShowStart is true.", Access.Twig);
        outputs.AddMesh("Obstacles", "Ob", "Collision scene meshes.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        if (!TrajectoryMerge.TryResolve(access, 0, warn: false, out var trajGoo))
            return;
        var t = trajGoo.Value;
        var ctx = trajGoo.Context();
        if (t.Points.Count == 0)
        {
            access.AddWarning("Empty trajectory", "Trajectory has no points.");
            return;
        }
        access.GetItem(1, out bool showStart);
        access.GetItem(2, out double position);
        position = double.IsFinite(position) ? Math.Clamp(position, 0, 1) : 0;

        if (t.Robot.Preset.AxisCount != ctx.Model.Preset.AxisCount)
            access.AddWarning("Axis count", $"Trajectory axis count ({t.Robot.Preset.AxisCount}) differs from preview robot axis count ({ctx.Model.Preset.AxisCount}).");
        if (ctx.Tree is not null && ctx.Tree.DriverCount > ctx.Model.Preset.AxisCount && ctx.TreeDriverHome is null)
            access.AddWarning("Tree home", $"Tree has {ctx.Tree.DriverCount} drivers but trajectory has {ctx.Model.Preset.AxisCount} axes and TreeDriverHome is missing — TreeFK preview needs full driver home on the robot.");
        if (trajGoo.SequenceAgents is { Count: > 0 })
            access.AddRemark("One agent", "Multi-agent sequences preview the last agent only in GH2.");

        var previewPoints = BuildPreviewPoints(t, ctx.Model);
        var previewTrajectory = new Trajectory(ctx.Model, previewPoints);
        var elapsed = position * t.DurationSeconds;
        var state = TrajectorySampler.AtTime(previewTrajectory, elapsed, out _);
        var toolState = TrajectorySampler.AtTimeToolState(t, elapsed);
        Frame? dynamicBase = null;
        if (trajGoo.BasePath is { Count: > 0 } bp)
            dynamicBase = BasePathSampler.AtTime(bp, previewTrajectory, elapsed);
        else if (TrajectorySampler.AtTimeBaseFrame(t, elapsed) is { } bf)
            dynamicBase = bf.Frame;

        var previewGeometry = RobotPreviewGeometry.ForViewport(ctx.PreviewGeometry ?? ctx.EffectiveModel.CollisionModel, trajGoo.ToolSnapshot);
        using (var cache = previewGeometry is null ? null : KinematicsPreview.PreviewMeshCache.TryCreate(
                   ctx.EffectiveModel, previewGeometry, ctx.Chain, ctx.Base, ctx.Tool, trajGoo.ToolCapabilitiesSnapshot,
                   ctx.PreviewMeshColors, ctx.Tree, ctx.Model.JointNames, trajGoo.ToolSnapshot?.Bindings, ctx.TreeDriverHome))
        {
            List<Mesh> meshes;
            IReadOnlyList<Color?> colours;
            if (cache is not null)
            {
                meshes = cache.MeshesFor(state, toolState, dynamicBase);
                colours = cache.MeshColors;
                if (showStart)
                    access.SetTwig(6, Garden.TwigFromList(cache.MeshesFor(previewPoints[0].JointState, previewPoints[0].ToolState)));
            }
            else if (ctx.Stewart is not null)
            {
                var sp = KinematicsPreview.StewartPreview(ctx.Stewart, state);
                meshes = sp.Meshes.ToList();
                colours = sp.Colors.Select(c => (Color?)c).ToList();
            }
            else
            {
                meshes = KinematicsPreview.LinkMeshes(ctx.EffectiveModel, state, previewGeometry, ctx.Chain, ctx.Base, ctx.Tool).ToList();
                colours = previewGeometry is null ? [] : PreviewColorResolver.AlignMeshColors(previewGeometry, ctx.PreviewMeshColors);
            }
            ColouredMeshes.Set(access, 0, meshes, colours.Select(c => c ?? Color.Empty).ToList());
        }

        access.SetTwig(1, Garden.TwigFromList((ctx.Stewart is not null
            ? KinematicsPreview.StewartLegLines(ctx.Stewart, state)
            : KinematicsPreview.LinkLines(ctx.EffectiveModel, state, ctx.Chain, ctx.Base, ctx.Tool)).ToList()));

        Curve? path;
        if (trajGoo.BasePath is { Count: >= 2 } bodyPath)
            path = new Polyline(bodyPath.Select(KinematicsPreview.ToPoint)).ToNurbsCurve();
        else
        {
            var pl = KinematicsPreview.TcpPath(ctx.EffectiveModel, previewPoints.Select(p => p.JointState), ctx.Chain, ctx.Base, ctx.Tool, ctx.Stewart);
            path = pl.Count >= 2 ? pl.ToNurbsCurve() : null;
        }
        if (path is not null) access.SetItem(2, path);
        access.SetItem(3, state);
        access.SetItem(4, elapsed);
        BaseFrame? baseF = dynamicBase is { } db ? new BaseFrame(db) : ctx.Base;
        var tcp = KinematicsPreview.TcpPlane(ctx.EffectiveModel, state, ctx.Chain, baseF, ctx.Tool, ctx.Stewart);
        if (tcp.IsValid) access.SetItem(5, tcp);

        var scenes = TwigItems.Read<CollisionScene>(access, 3, out _);
        if (scenes.Count > 0)
            access.SetTwig(7, Garden.TwigFromList(scenes.SelectMany(KinematicsPreview.CollisionSceneMeshes).ToList()));
    }

    // Copies of the GH1 Motus Preview BuildPreviewPoints / TryBuildJointRemap.
    private static List<TrajectoryPoint> BuildPreviewPoints(Trajectory sourceTrajectory, RobotModel previewRobot)
    {
        var map = TryBuildJointRemap(sourceTrajectory.Robot, previewRobot);
        var points = new List<TrajectoryPoint>(sourceTrajectory.Points.Count);
        foreach (var src in sourceTrajectory.Points)
        {
            var js = map is null ? src.JointState : new JointState(map.Select(i => src.JointState.Positions[i]).ToArray());
            points.Add(new TrajectoryPoint(src.TimeSeconds, js, src.MotionType, src.SegmentIndex, src.BlendRadiusMeters, src.ToolState));
        }
        return points;
    }

    private static int[]? TryBuildJointRemap(RobotModel sourceRobot, RobotModel targetRobot)
    {
        if (sourceRobot.Preset.AxisCount != targetRobot.Preset.AxisCount) return null;
        var sourceNames = sourceRobot.JointNames;
        var targetNames = targetRobot.JointNames;
        if (sourceNames is null || targetNames is null) return null;
        if (sourceNames.Count != sourceRobot.Preset.AxisCount || targetNames.Count != targetRobot.Preset.AxisCount) return null;
        var sourceIndex = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
        for (var i = 0; i < sourceNames.Count; i++)
            sourceIndex[sourceNames[i]] = i;
        var map = new int[targetNames.Count];
        for (var i = 0; i < targetNames.Count; i++)
        {
            if (!sourceIndex.TryGetValue(targetNames[i], out var idx)) return null;
            map[i] = idx;
        }
        return map;
    }
}
