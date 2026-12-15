using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH;
using Motus.GH.Data;
using Motus.GH.Preview;
using Motus.GH.Rhino;
using Motus.GH.Urdf;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Model;

[IoId("35cb849a-2fa8-4cb9-beea-320853ed6f03")]
public sealed class RobotComponent : MotusComponent
{
    public RobotComponent()
        : base("Motus Robot", "Load a robot from URDF or .xacro; optional Base, Tool, and AllDrivers (side-branch Plan DOF).", "Model") { }

    public RobotComponent(IReader reader) : base(reader) { }

    protected override string IconName => "file";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Path", "P", "Path to .urdf or .xacro file.", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("BaseLink", "B", "Base link name.").Set("base_link");
        inputs.AddText("TipLink", "Tip", "Tip link name.").Set("tool0");
        inputs.AddPlane("Base", "Bf", "Optional base frame override (TCP goals are in this frame).", Access.Item, Requirement.MayBeMissing);
        inputs.AddGeneric("Tool", "Tl", "Optional Motus Tool (its Description mechanism is grafted at tool0).", Access.Item, Requirement.MayBeMissing);
        inputs.AddBoolean("AllDrivers", "All",
            "When true, Plan/Joint State = tip path + side-branch drivers (e.g. DKP). Tip-descendant tools (Robotiq) stay off Plan. Default tip path only.").Set(false);
        inputs.AddGeneric("Attach", "At", "Optional fixture geometry (Box/Mesh/Brep) grafted onto AttachLink: TreeFK + preview.", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("AttachLink", "Al", "Parent link for Attach (required when Attach is wired).", Access.Item, Requirement.MayBeMissing);
        inputs.AddPoint("AttachOrigin", "Ao", "Attach origin in AttachLink frame (meters; translation only).").Set(Point3d.Origin);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Robot", "Rb", "Robot model with URDF kinematics chain.");
        outputs.AddMesh("Mesh", "M", "Robot preview meshes at home pose.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out string? path) || string.IsNullOrWhiteSpace(path))
        {
            access.AddRemark("No path", "Set Path to a .urdf or .xacro file.");
            return;
        }

        access.GetItem(1, out string? baseLink);
        access.GetItem(2, out string? tipLink);
        baseLink ??= "base_link";
        tipLink ??= "tool0";
        var hasBase = access.GetItem(3, out Plane basePl) && basePl.IsValid;
        access.GetItem(4, out object? toolValue);
        access.GetItem(5, out bool allDrivers);
        access.GetItem(6, out object? attachGeom);
        access.GetItem(7, out string? attachLink);
        access.GetItem(8, out Point3d attachOrigin);

        try
        {
            var goo = UrdfRobotLoad.Load(path, baseLink, tipLink, allDrivers);
            goo.Value = ExperimentalUrdfLoad.PromoteFreeFlyerFamily(goo.Value!, path);
            // PreviewGeometry/Tree come from a shared URDF cache: clone preview before the graft mutates the goo.
            goo.PreviewGeometry = ClonePreview(goo.PreviewGeometry);
            if (hasBase) goo.BaseFrameOverride = FrameConversion.FromPlane(basePl);

            var toolGoo = toolValue switch
            {
                ToolGoo { Value: not null } g => g,
                ToolDefinition definition => new ToolGoo(definition),
                _ => null
            };
            if (toolGoo is not null)
            {
                goo.Tool = toolGoo.Value;
                if (toolGoo.Mechanism is not null)
                {
                    if (goo.Tree is null)
                        access.AddWarning("Tool mechanism not attached",
                            "Tool Description mechanism requires a kinematic tree (URDF/xacro robot) — mechanism was not attached.");
                    else
                        GraftDescription(access, goo, toolGoo.Mechanism, ResolveMechanismMount(access, goo.Tree, tipLink),
                            Frame.Identity, "Tool mechanism");
                }
                else if (toolGoo.Value.Bindings is { Count: > 0 })
                {
                    access.AddWarning("Tool mechanism missing",
                        "Tool has Bindings but no Description (Rd) — re-wire Motus Tool→Tl.");
                }
            }
            else if (toolValue is not null)
            {
                access.AddWarning("Tool ignored", "Tool must be a Motus Tool.");
            }

            if (attachGeom is not null)
            {
                if (string.IsNullOrWhiteSpace(attachLink))
                {
                    access.AddError("AttachLink missing", "AttachLink is required when Attach geometry is wired.");
                    return;
                }

                if (!UrdfGeometryFromObject.TryConvert(attachGeom, out var urdfGeom, out var geomError) || urdfGeom is null)
                {
                    access.AddError("Invalid Attach geometry", geomError ?? "Invalid Attach geometry.");
                    return;
                }

                const string attachPartName = "attach";
                var link = new UrdfLink(attachPartName, [urdfGeom], [urdfGeom]);
                if (!RobotDescription.TryAssemble(attachPartName, [link], [], tipLink: attachPartName,
                        out var attachDesc, out var diagnostics) || attachDesc is null)
                {
                    access.AddError("Attach failed", diagnostics.Errors.Count > 0
                        ? string.Join("; ", diagnostics.Errors)
                        : "Could not assemble Attach geometry.");
                    return;
                }

                var attachFrame = new Frame(attachOrigin.X, attachOrigin.Y, attachOrigin.Z);
                GraftDescription(access, goo, attachDesc, attachLink.Trim(), attachFrame, "Attach");
            }

            if (allDrivers && goo.Tree is not null && goo.Chain is { Joints.Length: var tipN }
                && goo.Value.Preset.AxisCount > tipN)
            {
                access.AddRemark("AllDrivers",
                    $"AllDrivers: Plan has {goo.Value.Preset.AxisCount} axes (tip {tipN} + side branches). Plane/LIN = tip IK (branches held); joint goals move DKP.");
            }

            foreach (var remark in ExperimentalUrdfLoad.RemarksFor(
                         path, goo.Value.Preset.Family, goo.Value.Preset.ModelName, goo.Value.Preset.AxisCount))
                access.AddRemark("Experimental", remark);

            access.SetItem(0, goo);
            RobotPreview.SetMeshes(access, 1, goo, path);
        }
        catch (Exception ex)
        {
            access.AddError("Robot load failed", ex.Message);
        }
    }

    /// <summary>Prefer <c>tool0</c> for the tool mechanism graft when Tip is a different planning tip (same as GH1).</summary>
    private static string ResolveMechanismMount(IDataAccess access, KinematicTree tree, string tipLink)
    {
        const string flange = "tool0";
        if (string.Equals(tipLink, flange, StringComparison.OrdinalIgnoreCase))
            return tipLink;
        try
        {
            _ = tree.IndexOfLink(flange);
            access.AddRemark("Tool mount", $"Tool mechanism mounted at '{flange}' (Tip '{tipLink}' is planning chain only).");
            return flange;
        }
        catch (Exception)
        {
            return tipLink;
        }
    }

    /// <summary>Graft a <see cref="RobotDescription"/> onto the robot tree (TreeFK + preview meshes). Same steps as GH1.</summary>
    private static void GraftDescription(IDataAccess access, RobotModelGoo goo, RobotDescription mechanism,
        string mountLink, Frame attachFrame, string label)
    {
        if (goo.Tree is null)
        {
            access.AddWarning($"{label} not attached", $"{label} requires a kinematic tree (URDF/xacro robot); description was not attached.");
            return;
        }

        try
        {
            goo.Tree = goo.Tree.Attach(mountLink, mechanism.ToKinematicTree(), mechanism.RootLinkName, attachFrame);
        }
        catch (Exception ex)
        {
            access.AddWarning($"{label} not attached", $"Could not attach {label}: {ex.Message}");
            return;
        }

        var n = goo.Tree.DriverCount;
        if (goo.TreeDriverHome is not { } home || home.AxisCount != n)
            goo.TreeDriverHome = new JointState(new double[n]);

        if (MechanismPreviewGeometry.Build(mechanism) is not { } mechanismPreview)
        {
            access.AddRemark($"{label} attached",
                $"{label} attached to tree, but no previewable visuals (need meshable geometry on Motus Urdf Link V).");
            return;
        }

        var mergedLinks = new List<LinkCollisionGeometry>(goo.PreviewGeometry?.Links ?? Array.Empty<LinkCollisionGeometry>());
        mergedLinks.AddRange(mechanismPreview.Links);
        goo.PreviewGeometry = new RobotCollisionModel(
            mergedLinks,
            goo.PreviewGeometry?.ToolGeometry,
            goo.PreviewGeometry?.ToolGeometryInFlangeFrame ?? false,
            goo.PreviewGeometry?.ToolGeometryAttachOffset);

        access.AddRemark($"{label} attached", $"{label} attached at '{mountLink}' (+{mechanismPreview.Links.Count} preview links).");
    }

    private static RobotCollisionModel? ClonePreview(RobotCollisionModel? src) => src is null
        ? null
        : new RobotCollisionModel(src.Links.ToList(), src.ToolGeometry, src.ToolGeometryInFlangeFrame, src.ToolGeometryAttachOffset);
}
