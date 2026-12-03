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
            if (!da.GetData(index, ref single) || single?.Value is null)
                return false;
            param.Access = GH_ParamAccess.list;
            goo = single;
            return true;
        }

        var list = new List<TrajectoryGoo>();
        if (!da.GetDataList(index, list) || list.Count == 0)
            return false;

        var valid = list
            .Where(item => item?.Value is not null && item.Value.Points.Count > 0)
            .ToList();

        if (valid.Count == 0)
            return false;

        if (valid.Count == 1)
        {
            goo = valid[0];
            return true;
        }

        if (valid.Any(g => !SameAgent(g.Value!, valid[0].Value!)))
        {
            goo = ConcatenateSequence(valid);
            owner.AddRuntimeMessage(
                multiLevel,
                $"One Play: concatenated {valid.Count} agents (shared scrub; hold outside each window).");
            return true;
        }

        goo = Concatenate(valid);
        owner.AddRuntimeMessage(
            multiLevel,
            $"Concatenated {valid.Count} trajectories from Motus Plan (sequential goals).");
        return true;
    }

}
