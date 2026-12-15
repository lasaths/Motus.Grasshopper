using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.GH;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Export;

/// <summary>
/// Reshapes a Motus trajectory into controller-oriented trees: waypoint-major joints and TCP planes.
/// Does not connect to or command robots.
/// </summary>
[IoId("bf9bf13d-030e-474b-b14d-5a26977ccc17")]
public sealed class WaypointsComponent : MotusComponent
{
    public WaypointsComponent()
        : base("Motus Waypoints", "Controller-ready waypoint trees: joints {wp→q}, TCP planes, times. Decimate keeps first and last.", "Export") { }

    public WaypointsComponent(IReader reader) : base(reader) { }

    protected override string IconName => "path";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Trajectory", "Tr", "Motus trajectory (list concatenates sequential goals).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddInteger("Decimate", "D", "Keep every Nth waypoint (always keeps first and last). 1 = all.").Set(1);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddNumber("Joints", "Q", "Joint tree {waypoint→q[n]} for MoveJ-style controllers (primary handoff).", Access.Tree);
        outputs.AddPlane("Planes", "P", "FK TCP planes. Prefer Q→MoveJ for joint paths; P→MoveL only for Cartesian-intent.", Access.Twig);
        outputs.AddNumber("Times", "Tm", "Elapsed time at each waypoint (seconds).", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        if (!TrajectoryMerge.TryResolve(access, 0, warn: false, out var trajGoo, TrajectoryMerge.Use.Handoff))
            return;

        var t = trajGoo.Value;
        var ctx = trajGoo.Context();
        if (t.Points.Count == 0)
        {
            access.AddWarning("Empty trajectory", "Trajectory has no points.");
            return;
        }

        access.GetItem(1, out int decimate);
        if (decimate < 1) decimate = 1;

        var indices = SelectDecimateIndices(t.Points.Count, decimate);
        var axisCount = t.Robot.Preset.AxisCount;
        var treeDrivers = ctx.Tree?.DriverCount ?? 0;
        var tipPathOnly = treeDrivers > axisCount || ctx.TreeDriverHome is not null;
        foreach (var warning in FamilyHandoffWarnings.ForWaypoints(t.Robot.Preset, treeDrivers, tipPathOnly,
                     hasStewartContext: ctx.Stewart is not null,
                     hasMechanism: ctx.Mechanism is not null,
                     mechanismDriverCount: ctx.Mechanism?.DriverCount))
            access.AddWarning("Handoff", warning);

        var joints = new List<Twig<double>>(indices.Count);
        var planes = new List<Plane>(indices.Count);
        var times = new List<double>(indices.Count);
        foreach (var index in indices)
        {
            var pt = t.Points[index];
            var positions = pt.JointState.Positions;
            var n = Math.Min(axisCount, positions.Length);
            joints.Add(Garden.TwigFromList(positions.Take(n).ToList()));
            planes.Add(KinematicsPreview.TcpPlane(ctx.EffectiveModel, pt.JointState, ctx.Chain, ctx.Base, ctx.Tool, ctx.Stewart));
            times.Add(pt.TimeSeconds);
        }

        access.SetTree(0, Garden.TreeFromTwigs(joints));
        access.SetTwig(1, Garden.TwigFromList(planes));
        access.SetTwig(2, Garden.TwigFromList(times));
    }

    /// <summary>Keep every <paramref name="step"/>th index; always include 0 and count-1. Copy of GH1 MotusWaypointsComponent.</summary>
    internal static List<int> SelectDecimateIndices(int count, int step)
    {
        if (count <= 0) return [];
        if (step < 1) step = 1;
        if (step == 1 || count <= 2)
            return Enumerable.Range(0, count).ToList();

        var indices = new List<int>();
        for (var i = 0; i < count; i += step)
            indices.Add(i);
        if (indices[^1] != count - 1)
            indices.Add(count - 1);
        return indices;
    }
}
