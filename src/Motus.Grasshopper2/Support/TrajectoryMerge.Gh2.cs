using Grasshopper2.Components;
using Motus.GH.Data;
using Motus.Gh2.Support;

namespace Motus.GH;

// GH2 half of the GH1 TrajectoryMerge partial: reads the trajectory list from a GH2 twig input.
internal static partial class TrajectoryMerge
{
    /// <summary>
    /// One trajectory from a twig input: a single item as is, several concatenated (same robot) or sequenced
    /// (different robots), as GH1 TryResolve does. <paramref name="warn"/> picks warning or remark for the merge note.
    /// </summary>
    public static bool TryResolve(IDataAccess access, int index, bool warn, out TrajectoryGoo goo, Use use = Use.Preview)
    {
        goo = null!;
        if (!access.GetITwig(index, out var twig) || twig is null) return false;
        var valid = new List<TrajectoryGoo>();
        for (var i = 0; i < twig.LeafCount; i++)
        {
            if (!twig.NullAt(i) && twig.ItemAt(i) is TrajectoryGoo { Value.Points.Count: > 0 } item)
                valid.Add(item);
            else if (use == Use.Handoff)
                return Reject(access, $"Trajectory[{i}] must be a non-empty trajectory.");
        }
        if (valid.Count == 0)
            return false;

        if (use == Use.Handoff)
        {
            if (valid.Any(g => g.SequenceAgents is { Count: > 0 }))
                return Reject(access, PreviewOnly);
            if (valid.Any(g => !SameAgent(g, valid[0])))
                return Reject(access, PreviewOnly);
            for (var i = 1; i < valid.Count; i++)
            {
                var a = valid[i - 1];
                var b = valid[i];
                if (!TrajectoryHandoffPolicy.SameJoinPose(a.Value!.Points[^1], EffectiveBase(a),
                    b.Value!.Points[0], EffectiveBase(b)))
                    return Reject(access, $"Trajectories {i} and {i + 1} do not meet at the same pose.");
            }
        }

        if (valid.Count == 1)
        {
            goo = valid[0];
            return true;
        }

        string note;
        if (valid.Any(g => !SameAgent(g, valid[0])))
        {
            goo = ConcatenateSequence(valid);
            note = $"One Play: concatenated {valid.Count} agents (shared scrub; hold outside each window).";
        }
        else
        {
            goo = Concatenate(valid, handoff: use == Use.Handoff);
            note = $"Concatenated {valid.Count} trajectories from Motus Plan (sequential goals).";
        }

        if (warn) access.AddWarning("Trajectories merged", note);
        else access.AddRemark("Trajectories merged", note);
        return true;
    }

    private static bool Reject(IDataAccess access, string message)
    {
        access.AddError("Handoff blocked", message);
        return false;
    }
}
