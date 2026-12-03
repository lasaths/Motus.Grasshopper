using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Geometry;

namespace Motus.Gh2.Components.Legged;

[IoId("675429a7-8e4e-40a1-bd93-628dac8aa1f9")]
public sealed class BodyPoseComponent : MotusComponent
{
    public BodyPoseComponent()
        : base("Motus Body Pose", "PathFollow or TerrainSupport body-pose policy → Pose for Motus Walk (optional).", "Legged", 1) { }

    public BodyPoseComponent(IReader reader) : base(reader) { }

    protected override string IconName => "path";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Mode", "Mode", "PathFollow | TerrainSupport.").Set("PathFollow");
        inputs.AddNumber("Clearance", "Clr", "Body clearance above support (m); 0 = origin on plane.").Set(0.0);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Pose", "Pose", "Body-pose solver → Motus Walk.");

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out string? mode);
        access.GetItem(1, out double clr);

        if (!double.IsFinite(clr))
        {
            access.AddError("Invalid clearance", "Clearance must be finite (m).");
            return;
        }

        try
        {
            IBodyPoseSolver solver = (mode ?? "").Trim().ToLowerInvariant() switch
            {
                "terrainsupport" or "terrain" or "support" => new TerrainSupportBodyPose(clr),
                "pathfollow" or "path" or "" => new PathFollowBodyPose(clr),
                _ => throw new ArgumentException($"Mode must be PathFollow or TerrainSupport, got '{mode}'."),
            };
            access.SetItem(0, solver);
        }
        catch (Exception ex)
        {
            access.AddError("Body pose failed", ex.Message);
        }
    }
}
