using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;

namespace Motus.Gh2.Components.Legged;

[IoId("965bf3d3-d748-443a-8bb4-4c384c4860a9")]
public sealed class LegComponent : MotusComponent
{
    public LegComponent()
        : base("Motus Leg", "Leg lengths (m) → Leg. 3 lengths = LegIk3R; longer = numerical serial IK. Wire → Motus Mechanism.", "Legged") { }

    public LegComponent(IReader reader) : base(reader) { }

    protected override string IconName => "polygon";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddNumber("Lengths", "L", "Link lengths (m). Default 3R: coxa, femur, tibia (0.035, 0.08, 0.10).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Name", "N", "Optional leg name (Mechanism clones / uniquifies).").Set("leg");
        inputs.AddText("Tip", "Tip", "Foot link name (default tibia / tool0).", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Leg", "Leg", "Leg recipe → Motus Mechanism.");

    protected override void Process(IDataAccess access)
    {
        var lengths = TwigItems.Read<double>(access, 0, out _);
        access.GetItem(1, out string? name);
        access.GetItem(2, out string? tip);

        if (lengths.Count == 0)
            lengths.AddRange([0.035, 0.08, 0.10]);

        if (lengths.Any(v => !double.IsFinite(v) || v <= 0))
        {
            access.AddError("Invalid lengths", "Lengths must be finite and > 0 (m).");
            return;
        }

        if (string.IsNullOrWhiteSpace(name))
            name = "leg";

        try
        {
            LegDefinition def;
            if (lengths.Count == 3)
            {
                var foot = string.IsNullOrWhiteSpace(tip) ? "tibia" : tip.Trim();
                var ik = new LegIk3RSolver(lengths[0], lengths[1], lengths[2]);
                def = new LegDefinition(name.Trim(), hipInBody: null, ik, foot, lengths3R: lengths.ToArray());
            }
            else
            {
                var chain = SerialKinematicTrees.FromLengths(lengths, name: name.Trim());
                var foot = string.IsNullOrWhiteSpace(tip) ? "tool0" : tip.Trim();
                var ik = new NumericalLegIkSolver(chain, "base_link", foot);
                def = new LegDefinition(name.Trim(), hipInBody: null, ik, foot, chain: chain);
            }

            if (def.Validate() is { } err)
            {
                access.AddError("Invalid leg", err);
                return;
            }

            access.SetItem(0, def);
        }
        catch (Exception ex)
        {
            access.AddError("Leg failed", ex.Message);
        }
    }
}
