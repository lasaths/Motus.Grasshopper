using System;
using System.Linq;
using Grasshopper.Kernel;
using Motus.Core;
using Motus.GH.Data;
using System.Collections.Generic;

namespace Motus.GH;

// GH1-only members of TrajectoryMerge; the Grasshopper-free part is in TrajectoryMerge.cs.
internal static partial class TrajectoryMerge
{
    /// <summary>
    /// Old documents may still serialize Trajectory as item after the list migration.
    /// Call from AddedToDocument so the first solve already uses list access.
    /// </summary>
    public static void EnsureListAccess(GH_Component owner, int index)
    {
        if (index < 0 || index >= owner.Params.Input.Count) return;
        var param = owner.Params.Input[index];
        if (param.Access != GH_ParamAccess.list)
            param.Access = GH_ParamAccess.list;
    }

    public static bool TryResolve(
        IGH_DataAccess da,
        int index,
        GH_Component owner,
        GH_RuntimeMessageLevel multiLevel,
        Use use,
        out TrajectoryGoo goo)
    {
        goo = null!;
        if (index < 0 || index >= owner.Params.Input.Count)
            return false;

        var param = owner.Params.Input[index];

        // Legacy item access: GetDataList would throw. Read once, then migrate.
        if (param.Access == GH_ParamAccess.item)
        {
            TrajectoryGoo? single = null;
            if (!da.GetData(index, ref single) || single?.Value is not { Points.Count: > 0 })
                return false;
            param.Access = GH_ParamAccess.list;
            if (use == Use.Handoff && single.SequenceAgents is { Count: > 0 })
                return Reject(owner, PreviewOnly);
            goo = single;
            return true;
        }

        var list = new List<Grasshopper.Kernel.Types.IGH_Goo>();
        if (!da.GetDataList(index, list) || list.Count == 0)
            return false;

        var valid = new List<TrajectoryGoo>();
        for (var i = 0; i < list.Count; i++)
        {
            if (list[i] is TrajectoryGoo { Value.Points.Count: > 0 } item)
                valid.Add(item);
            else if (use == Use.Handoff)
                return Reject(owner, $"Handoff blocked: Trajectory[{i}] must be a non-empty trajectory.");
        }

        if (valid.Count == 0)
            return false;

        if (use == Use.Handoff)
        {
            if (valid.Any(g => g.SequenceAgents is { Count: > 0 }))
                return Reject(owner, PreviewOnly);
        }

        if (valid.Count == 1)
        {
            goo = valid[0];
            return true;
        }

        if (valid.Any(g => !SameAgent(g, valid[0])))
        {
            if (use == Use.Handoff)
                return Reject(owner, PreviewOnly);
            goo = ConcatenateSequence(valid);
            owner.AddRuntimeMessage(
                multiLevel,
                $"One Play: concatenated {valid.Count} agents (shared scrub; hold outside each window).");
            return true;
        }

        if (use == Use.Handoff)
        {
            for (var i = 1; i < valid.Count; i++)
            {
                var a = valid[i - 1];
                var b = valid[i];
                if (!TrajectoryHandoffPolicy.SameJoinPose(a.Value!.Points[^1], EffectiveBase(a),
                    b.Value!.Points[0], EffectiveBase(b)))
                    return Reject(owner, $"Handoff blocked: trajectories {i} and {i + 1} do not meet at the same joint and base pose. Replan the connection or wire them separately.");
            }
        }

        goo = Concatenate(valid, handoff: use == Use.Handoff);
        owner.AddRuntimeMessage(
            multiLevel,
            $"Concatenated {valid.Count} trajectories from Motus Plan (sequential goals).");
        return true;
    }

    private static bool Reject(GH_Component owner, string reason)
    {
        owner.AddRuntimeMessage(GH_RuntimeMessageLevel.Error, reason);
        return false;
    }

}
