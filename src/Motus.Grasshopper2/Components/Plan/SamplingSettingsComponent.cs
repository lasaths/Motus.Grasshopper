using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.GH.Planning;
using Motus.OMPL.NET;

namespace Motus.Gh2.Components.Plan;

/// <summary>Sampling planner settings. GH1 also drops a Planner Value List on the canvas when placed; GH2 lists the planners in a remark.</summary>
[IoId("802e16ef-0779-4884-bb1a-9ffe8c960699")]
public sealed class SamplingSettingsComponent : MotusComponent
{
    public SamplingSettingsComponent()
        : base("Motus Sampling Settings",
            "Tune sampling planners for collision-aware paths; wire Settings into Motus Plan or Motus Program.", "Plan", 1) { }

    public SamplingSettingsComponent(IReader reader) : base(reader) { }

    protected override string IconName => "gear-six";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddInteger("MaxIter", "Mi", "Max sampling iterations.").Set(4000);
        inputs.AddNumber("TimeLimit", "Lim", "Wall-clock cap in seconds (0 = off; planning stops at MaxIter).").Set(30.0);
        inputs.AddText("Planner", "P", "Sampling planner from registry (see the remark for the planners in this build).").Set("RrtConnect");
        inputs.AddNumber("GoalBias", "Gb", "Goal bias 0–1.").Set(0.08);
        inputs.AddNumber("Step", "St", "Config step (radians for serial/legged; meters for Family=stewart).").Set(0.12);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Settings", "Rrt", "Sampling planner settings for Motus Plan.");

    protected override void Process(IDataAccess access)
    {
        if (!RrtPlanSettings.TryRead(access, 0, 1, 2, 3, 4, out var settings, out var error))
        {
            access.AddError("Invalid settings", error!);
            return;
        }

        var available = SamplingPlannerRegistry.ListAvailable().Select(d => d.ShortName).ToArray();
        access.AddRemark("Planners", "Available: " + (available.Length == 0 ? "RrtConnect" : string.Join(", ", available)) + ".");
        if (settings.MaxPlanTimeSeconds <= 0 && settings.MaxIterations >= 8000)
            access.AddRemark("No time limit", "No time limit — large MaxIter can feel slow. Set TimeLimit (s) for interactive tuning.");

        access.SetItem(0, settings);
    }
}
