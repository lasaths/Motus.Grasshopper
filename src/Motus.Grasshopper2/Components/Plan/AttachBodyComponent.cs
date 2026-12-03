using Grasshopper2.Components;
using Grasshopper2.Parameters;
using Grasshopper2.UI;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Plan;

[IoId("c2f1cbcc-01dd-4ad7-a861-b2cbca22a491")]
public sealed class AttachBodyComponent : MotusComponent
{
    public AttachBodyComponent() : base("Motus Attach Body", "Define an attached body in TCP-local frame.", "Plan", Rank.Obscure) { }

    public AttachBodyComponent(IReader reader) : base(reader) { }

    protected override string IconName => "paperclip";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Object", "O", "Collision object geometry to attach.");
        inputs.AddText("Name", "N", "Attached body name (default: the object name).", Access.Item, Requirement.MayBeMissing);
        inputs.AddPlane("GraspTcp", "G", "Optional TCP plane at grasp: TcpLocal follows from the Object pose (preferred).", Access.Item, Requirement.MayBeMissing);
        inputs.AddPlane("TcpLocal", "P", "Manual TCP-local pose when GraspTcp is missing.").Set(Plane.WorldXY);
        inputs.AddText("SourceName", "Src", "Optional scene object name to hide while attached.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Attach", "A", "Attached body.");

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out object? value) || value is not CollisionObject obj)
        {
            access.AddError("Not a collision object", "Object must be a collision object.");
            return;
        }

        access.GetItem(1, out string? name);
        access.GetItem(3, out Plane tcp);
        access.GetItem(4, out string? sourceName);
        if (string.IsNullOrWhiteSpace(name))
            name = obj.Name;

        Frame tcpLocal;
        if (access.GetItem(2, out Plane graspTcp) && graspTcp.IsValid)
        {
            // WorldXY / body frames (Z ~ +world Z) use plate mapping; serial TCP (Z ~ -world Z) uses tool remap.
            var graspFrame = graspTcp.ZAxis * Vector3d.ZAxis > 0.5
                ? FrameConversion.FromPlanePlate(graspTcp)
                : FrameConversion.FromPlane(graspTcp);
            tcpLocal = AttachBodyGeometry.TcpLocalFromGrasp(graspFrame, obj.Pose);
        }
        else
        {
            // Manual TcpLocal is Motus XYZ (plate); aerial base-local hang uses this.
            tcpLocal = FrameConversion.FromPlanePlate(tcp);
            if (tcp.IsValid && tcp.Origin.DistanceTo(Point3d.Origin) > 1e-6)
                access.AddWarning("World-space TcpLocal?", "TcpLocal looks like a world-space plane: wire GraspTcp (pick TCP) for auto offset.");
        }

        access.SetItem(0, new AttachedBody(
            name,
            tcpLocal,
            AttachBodyGeometry.WithIdentityPose(obj),
            string.IsNullOrWhiteSpace(sourceName) ? null : sourceName));
    }
}

// shortcut: copy of the GH1 AttachBodyGeometry helper (it lives in a Grasshopper-1 file); move both to a shared GH-free file when GH1 may change.
internal static class AttachBodyGeometry
{
    internal static CollisionObject WithIdentityPose(CollisionObject source) =>
        source.Shape switch
        {
            CollisionShape.Box => CollisionObject.Box(source.Name, Frame.Identity, source.ExtentX, source.ExtentY, source.ExtentZ),
            CollisionShape.Sphere => CollisionObject.Sphere(source.Name, Frame.Identity, source.ExtentX),
            CollisionShape.Capsule => CollisionObject.Capsule(source.Name, Frame.Identity, source.ExtentX, source.ExtentY),
            CollisionShape.Mesh when source.MeshVertices is not null && source.MeshIndices is not null =>
                CollisionObject.Mesh(source.Name, Frame.Identity, source.MeshVertices, source.MeshIndices),
            _ => source
        };

    internal static Frame TcpLocalFromGrasp(Frame tcpAtGrasp, Frame boxWorld)
    {
        var invTcp = Transforms.Inverse(Transforms.FromFrame(tcpAtGrasp));
        return Transforms.ToFrame(Transforms.Multiply(invTcp, Transforms.FromFrame(boxWorld)));
    }
}
