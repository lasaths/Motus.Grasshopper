using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH.Data;
using Motus.GH.Preview;
using Motus.GH.Rhino;
using Motus.GH.Urdf;
using Motus.Presets;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Urdf;

[IoId("82a8a593-5a6c-4c5a-ad8d-52434162ae21")]
public sealed class RobotFromDescriptionComponent : MotusComponent
{
    public RobotFromDescriptionComponent()
        : base("Motus Robot From Description", "Build a plannable robot directly from URDF Assemble/Attach; no file export required.", "Urdf") { }

    public RobotFromDescriptionComponent(IReader reader) : base(reader) { }

    protected override string IconName => "tree-structure";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Description", "D", "Authored robot description.");
        inputs.AddText("Tip", "Tip", "Tip link; missing uses the description's selected tip.", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("BaseLink", "B", "Root of the planning chain; missing uses the description root.", Access.Item, Requirement.MayBeMissing);
        inputs.AddPlane("Base", "Bf", "Placement in world coordinates; XYZ axes are preserved.", Access.Item, Requirement.MayBeMissing);
        inputs.AddBoolean("AllDrivers", "All", "Include side branches after tip joints; tip-descendant tool joints stay separate.").Set(false);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Robot", "Rb", "Robot for Plan / Program / Robot Info.");
        outputs.AddMesh("Mesh", "M", "Robot preview meshes at home pose.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out object? value) || value is not RobotDescription description)
        {
            access.AddError("Description required", "Wire a Motus Urdf Assemble or Attach description.");
            return;
        }

        access.GetItem(1, out string? tipName);
        access.GetItem(2, out string? baseName);
        var hasPlacement = access.GetItem(3, out Plane placement) && placement.IsValid;
        access.GetItem(4, out bool all);
        try
        {
            var (tree, tipMaybe) = RobotDescriptionSession.Project(description, baseName, tipName);
            if (tipMaybe is not { } tip)
                throw new ArgumentException("Choose a Tip link on Assemble or Robot From Description.");
            var resolvedTip = string.IsNullOrWhiteSpace(tipName) ? description.TipLink! : tipName;
            var layout = PlanDofComposer.TipThenSideBranches(tree, tip.JointNames, resolvedTip);
            var count = all ? layout.JointNames.Count : tip.JointNames.Count;
            var names = layout.JointNames.Take(count).ToArray();
            var preset = new RobotPreset
            {
                Manufacturer = RobotManufacturer.Unknown, ModelName = description.Name, Family = "serial",
                AxisCount = count, JointLimits = layout.Limits.Take(count).ToArray(),
                ToolFrame = tip.TipToolOffset is { } offset ? new ToolFrame(offset, resolvedTip) : ToolFrame.Identity
            };
            var model = new RobotModel(preset, MechanismPreviewGeometry.Build(description, collision: true), names);
            var goo = new RobotModelGoo(model)
            {
                Chain = tip.Chain, Tree = tree, PreviewGeometry = MechanismPreviewGeometry.Build(description),
                BaseFrameOverride = hasPlacement ? FrameConversion.FromPlanePlate(placement) : null,
                TreeDriverHome = new JointState(description.HomeQ?.ToArray() ?? new double[tree.DriverCount])
            };
            var homeByName = tree.DriverJointIndices.Select((ji, i) => (tree.Joints[ji].Name, Value: goo.TreeDriverHome.Positions[i]))
                .ToDictionary(v => v.Name, v => v.Value);
            goo.PreviewHome = new JointState(names.Select(n => homeByName[n]).ToArray());
            access.SetItem(0, goo);
            RobotPreview.SetMeshes(access, 1, goo, $"description:{description.Fingerprint}");
        }
        catch (Exception ex)
        {
            access.AddError("Robot build failed", ex.Message);
        }
    }
}
