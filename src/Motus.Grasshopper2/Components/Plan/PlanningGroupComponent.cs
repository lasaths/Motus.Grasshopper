using Grasshopper2.Components;
using Grasshopper2.Parameters;
using Grasshopper2.UI;
using GrasshopperIO;
using Motus.Core;

namespace Motus.Gh2.Components.Plan;

[IoId("c64f4bd4-0f30-4123-8349-00e72f90244c")]
public sealed class PlanningGroupComponent : MotusComponent
{
    public PlanningGroupComponent() : base("Motus Planning Group", "Create or pass through a planning group.", "Plan", Rank.Obscure) { }

    public PlanningGroupComponent(IReader reader) : base(reader) { }

    protected override string IconName => "list-plus";

    // GH1 checked SourceCount to tell a wired value from the persistent default. GH2 inputs without a
    // default are simply missing, so a missing input keeps the incoming group's value (or the default).
    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Group", "G", "Optional existing planning group (e.g. from Collision Scene SRDF output).", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("Name", "N", "Group name (default manipulator).", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("BaseLink", "B", "Base link name (default base_link).", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("TipLink", "Tip", "Tip link name (default tool0).", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("Joints", "J", "Joint names (leave empty to use base..tip shorthand).", Access.Twig, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Group", "G", "Planning group.");

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out object? existingValue);
        var existing = existingValue as PlanningGroup;

        var name = access.GetItem(1, out string? n) && n is not null ? n : existing?.Name ?? "manipulator";
        var baseLink = access.GetItem(2, out string? b) && b is not null ? b : existing?.BaseLink ?? "base_link";
        var tipLink = access.GetItem(3, out string? t) && t is not null ? t : existing?.TipLink ?? "tool0";

        var joints = existing?.JointNames.ToList() ?? [];
        if (access.GetTwig(4, out Grasshopper2.Data.Twig<string> twig) && twig is not null)
        {
            var user = new List<string>();
            for (var i = 0; i < twig.LeafCount; i++)
                if (!twig.NullAt(i) && !string.IsNullOrWhiteSpace(twig.ItemAt(i))) user.Add(twig.ItemAt(i));
            if (user.Count > 0) joints = user;
        }

        if (joints.Count == 0)
            joints.Add($"{baseLink}..{tipLink}");

        access.SetItem(0, new PlanningGroup(name, baseLink, tipLink, joints));
    }
}
