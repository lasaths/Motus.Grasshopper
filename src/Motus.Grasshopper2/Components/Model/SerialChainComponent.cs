using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH.Data;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Model;

[IoId("bfea1972-10dc-482e-88db-24aef81572df")]
public sealed class SerialChainComponent : MotusComponent
{
    public SerialChainComponent()
        : base("Motus Serial Chain", "Build a parametric serial robot from link lengths (optional rail). Outputs the same Robot as Motus Robot.", "Model", 1) { }

    public SerialChainComponent(IReader reader) : base(reader) { }

    protected override string IconName => "path";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddNumber("Lengths", "L", "Link lengths (m). With Rail: first = stroke, rest = arm.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddPlane("Base", "B", "Optional base frame.", Access.Item, Requirement.MayBeMissing);
        inputs.AddNumber("Home", "Q", "Optional home joint values (driver order).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddBoolean("Rail", "Rail", "First length is prismatic stroke (+Z); rest revolute.").Set(false);
        inputs.AddText("Types", "Types", "Optional R/P per joint (ignored when Rail).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddPlane("TCP", "TCP", "Optional tip tool frame in last-link frame.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Robot", "Rb", "Robot model (same as Motus Robot).");
        outputs.AddMesh("Mesh", "M", "Robot preview meshes at home pose.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        var lengths = TwigItems.Read<double>(access, 0, out _);
        if (lengths.Count == 0)
        {
            access.AddRemark("No lengths", "Wire Lengths (L): one number per joint/link.");
            return;
        }

        var hasBase = access.GetItem(1, out Plane basePl) && basePl.IsValid;
        var home = TwigItems.Read<double>(access, 2, out _);
        access.GetItem(3, out bool rail);
        var types = TwigItems.Read<string>(access, 4, out _);
        var hasTcp = access.GetItem(5, out Plane tcpPl) && tcpPl.IsValid;

        if (!rail && types.Count > 0 && types.Count != lengths.Count)
            access.AddWarning("Types count", $"Types count ({types.Count}) ≠ Lengths ({lengths.Count}).");

        try
        {
            var tree = SerialKinematicTrees.FromLengths(lengths, rail, "serial_chain", types.Count > 0 && !rail ? types : null);
            var tip = tree.ExtractSerialTip("base_link", "tool0");
            var limits = new List<JointLimit>(tree.DriverCount);
            for (var i = 0; i < tree.DriverCount; i++)
            {
                var j = tree.Joints[tree.DriverJointIndices[i]];
                var vel = j.Velocity ?? Math.PI;
                limits.Add(new JointLimit(j.Lower, j.Upper, j.Type == KinematicJointType.Prismatic ? JointCoordinateUnit.Meters : JointCoordinateUnit.Radians, vel, vel * 2));
            }

            var toolFrame = ToolFrame.Identity;
            if (hasTcp)
                toolFrame = new ToolFrame(FrameConversion.FromPlane(tcpPl), "tcp");
            else if (tip.TipToolOffset is { } tipOff)
                toolFrame = new ToolFrame(tipOff, "tool0");

            var preset = new RobotPreset
            {
                Manufacturer = RobotManufacturer.Unknown,
                ModelName = "serial_chain",
                Family = "serial",
                AxisCount = tip.Chain.Joints.Length,
                JointLimits = limits,
                BaseFrame = BaseFrame.Identity,
                ToolFrame = toolFrame,
                SourceNote = "Motus Serial Chain",
            };

            var model = new RobotModel(preset, BuildCapsuleCollision(tip.Chain, lengths, rail), tip.JointNames);
            var goo = new RobotModelGoo(model)
            {
                Chain = tip.Chain,
                Tree = tree,
                PreviewGeometry = model.CollisionModel,
            };
            if (hasBase) goo.BaseFrameOverride = FrameConversion.FromPlane(basePl);
            if (home.Count > 0)
            {
                var q = new double[preset.AxisCount];
                for (var i = 0; i < q.Length; i++) q[i] = i < home.Count ? home[i] : 0;
                goo.PreviewHome = new JointState(q);
            }

            access.SetItem(0, goo);
            RobotPreview.SetMeshes(access, 1, goo, $"serial:{tree.Fingerprint}");
        }
        catch (Exception ex)
        {
            access.AddError("Serial chain failed", ex.Message);
        }
    }

    // Copy of the private GH1 MotusSerialChainComponent.BuildCapsuleCollision.
    private static RobotCollisionModel BuildCapsuleCollision(SerialJointChain chain, IReadOnlyList<double> lengths, bool rail)
    {
        var links = new List<LinkCollisionGeometry>(chain.Joints.Length);
        for (var i = 0; i < chain.Joints.Length; i++)
        {
            var len = i < lengths.Count ? Math.Abs(lengths[i]) : 0.2;
            if (rail && i == 0)
                len = Math.Max(len * 0.5, 0.05);
            var half = Math.Max(len * 0.5, 0.02);
            var radius = 0.04;
            var pose = new Frame(0, 0, half, 1, 0, 0, 0);
            if (chain.Joints[i].Motion != JointMotionType.Prismatic && (i > 0 || !rail))
                pose = new Frame(half, 0, 0, 0, 0, 0, 1);

            var name = i == chain.Joints.Length - 1 ? "tool0" : $"link{i + 1}";
            links.Add(new LinkCollisionGeometry(i, name, CollisionObject.Capsule(name, pose, radius, half)));
        }
        return new RobotCollisionModel(links);
    }
}
