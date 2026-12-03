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
    public static bool TryResolve(IDataAccess access, int index, bool warn, out TrajectoryGoo goo)
    {
        goo = null!;
        var valid = TwigItems.Read<TrajectoryGoo>(access, index, out _)
            .Where(item => item.Value is not null && item.Value.Points.Count > 0)
            .ToList();
        if (valid.Count == 0)
            return false;

        if (valid.Count == 1)
        {
            goo = valid[0];
            return true;
        }

        string note;
        if (valid.Any(g => !SameAgent(g.Value!, valid[0].Value!)))
        {
            goo = ConcatenateSequence(valid);
            note = $"One Play: concatenated {valid.Count} agents (shared scrub; hold outside each window).";
        }
        else
        {
            goo = Concatenate(valid);
            note = $"Concatenated {valid.Count} trajectories from Motus Plan (sequential goals).";
        }

        if (warn) access.AddWarning("Trajectories merged", note);
        else access.AddRemark("Trajectories merged", note);
        return true;
    }
}
