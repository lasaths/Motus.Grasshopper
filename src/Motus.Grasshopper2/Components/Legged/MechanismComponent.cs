using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH.Data;

namespace Motus.Gh2.Components.Legged;

[IoId("ec100425-bdb9-414b-ba30-5d1f9190b9dd")]
public sealed class MechanismComponent : MotusComponent
{
    private static readonly string[] HexNames =
    [
        "right-middle", "right-front", "left-front",
        "left-middle", "left-back", "right-back",
    ];

    public MechanismComponent()
        : base("Motus Mechanism",
            "Assemble Body + Leg (clone to all hips) or Leg list → Mechanism for Motus Walk. Auto gait via GaitSchedule.Auto.",
            "Legged") { }

    public MechanismComponent(IReader reader) : base(reader) { }

    protected override string IconName => "polygon";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Body", "Bdy", "Hip frames from Motus Body.");
        inputs.AddGeneric("Leg", "Leg", "One Leg (cloned) or list matching hip count.", Access.Twig);
        inputs.AddBoolean("AllowDynamicGait", "Dyn", "Allow N≤3 / MinStance<3 gaits.").Set(false);
        inputs.AddText("Tip", "Tip", "Tip leg name (default = first leg).", Access.Item, Requirement.MayBeMissing);
        inputs.AddNumber("HipStance", "Hs", "Coxa stance (rad, signed by leg side).").Set(7.5 * Math.PI / 180.0);
        inputs.AddNumber("FemurStance", "Fs", "Fallback femur (rad).").Set(30.0 * Math.PI / 180.0);
        inputs.AddNumber("TibiaStance", "Ts", "Fallback tibia (rad).").Set(-30.0 * Math.PI / 180.0);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Mechanism", "Mech", "Assembled walker → Motus Walk.");

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out object? bodyValue);
        var recipes = TwigItems.Read<LegDefinition>(access, 1, out _);
        access.GetItem(2, out bool allowDyn);
        access.GetItem(3, out string? tip);
        access.GetItem(4, out double hs);
        access.GetItem(5, out double fs);
        access.GetItem(6, out double ts);

        if (bodyValue is not LeggedBodyGoo body || body.HipFrames.Count < 2)
        {
            access.AddError("Body missing", "Body needs ≥ 2 hip frames (Motus Body).");
            return;
        }
        if (recipes.Count == 0)
        {
            access.AddError("Leg missing", "Wire ≥ 1 Motus Leg.");
            return;
        }
        if (!double.IsFinite(hs) || !double.IsFinite(fs) || !double.IsFinite(ts))
        {
            access.AddError("Invalid stance", "Stance angles must be finite (rad).");
            return;
        }

        try
        {
            var hips = body.HipFrames;
            var n = hips.Count;
            var legs = new LegDefinition[n];

            if (recipes.Count == 1)
            {
                var src = recipes[0];
                for (var i = 0; i < n; i++)
                {
                    var name = n == 6 ? HexNames[i] : n == 1 ? src.Name : $"{src.Name}{i}";
                    // Clone NumericalLegIkSolver: it holds per-run seed state.
                    var ik = src.Ik is NumericalLegIkSolver && src.Chain is not null
                        ? new NumericalLegIkSolver(src.Chain, "base_link", src.FootLink)
                        : src.Ik is LegIk3RSolver s3
                            ? new LegIk3RSolver(s3.Coxa, s3.Femur, s3.Tibia)
                            : src.Ik;
                    legs[i] = new LegDefinition(name, hips[i], ik, src.FootLink, src.Lengths3R, src.Chain);
                }
            }
            else if (recipes.Count == n)
            {
                for (var i = 0; i < n; i++)
                {
                    var src = recipes[i];
                    legs[i] = new LegDefinition(src.Name, hips[i], src.Ik, src.FootLink, src.Lengths3R, src.Chain);
                }
            }
            else
            {
                access.AddError("Leg count", $"Leg list count ({recipes.Count}) must be 1 (clone) or match hips ({n}).");
                return;
            }

            var tipName = string.IsNullOrWhiteSpace(tip) ? legs[0].Name : tip.Trim();
            var yaws = legs.Select((_, i) => Math.Atan2(hips[i].Y, hips[i].X)).ToArray();
            var gait = GaitSchedule.Auto(n, yaws);
            var mech = new LeggedMechanism(legs, gait, tipName, nominalBodyClearance: body.BodyZ, allowDynamicGait: allowDyn);

            if (mech.ValidateAndCalibrate(hs, fs, ts) is { } calErr)
            {
                access.AddError("Calibration failed", calErr);
                return;
            }

            access.SetItem(0, new LeggedMechanismGoo(mech) { HipStance = hs, FemurStance = fs, TibiaStance = ts });
        }
        catch (Exception ex)
        {
            access.AddError("Mechanism failed", ex.Message);
        }
    }
}
