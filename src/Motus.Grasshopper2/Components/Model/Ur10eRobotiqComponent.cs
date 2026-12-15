using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Gh2.Support;
using Motus.GH.Loaders;
using Motus.GH.Urdf;

namespace Motus.Gh2.Components.Model;

[IoId("dcca1008-7f08-47ad-904e-2ffbc87a87c6")]
public sealed class Ur10eRobotiqComponent : MotusComponent
{
    public Ur10eRobotiqComponent() : base("Motus UR10e Robotiq", "Bundled UR10e arm with Robotiq 2F-85 gripper.", "Model") { }

    public Ur10eRobotiqComponent(IReader reader) : base(reader) { }

    protected override string IconName => "robot";

    protected override void AddInputs(InputAdder inputs) { }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Robot", "Rb", "Robot model with URDF kinematics chain.");
        outputs.AddMesh("Mesh", "M", "Robot preview meshes at home pose.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        try
        {
            var path = BundledToolLoader.ResolveBundledPath(BundledToolLoader.Ur10eRobotiqUrdf);
            var goo = UrdfRobotLoad.Load(path, "base_link", "tool0");
            goo.EnsureBundledTool();
            if (goo.Tool?.Geometry is null)
                access.AddWarning("Gripper mesh missing",
                    BundledToolLoader.TryLoadRobotiqFailureReason(path) ?? "Robotiq gripper mesh could not be loaded.");
            access.SetItem(0, goo);
            RobotPreview.SetMeshes(access, 1, goo, path);
        }
        catch (Exception ex)
        {
            access.AddError("Robot load failed", ex.Message);
        }
    }
}
