using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Components.Collision;
using Motus.GH;
using Motus.GH.Data;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Model;

/// <summary>
/// Motus Tool: TCP + Cap schema + optional G/L or Rd+Bd. GH1 picks Cap on a face dropdown; GH2 has a Cap text
/// input after the GH1 inputs, so GH1 wires keep their order.
/// </summary>
[IoId("599e5d04-1562-439a-a2be-88152ad7cbfb")]
public sealed class ToolComponent : MotusComponent
{
    private const int MaxMeshVertices = 50_000;

    public ToolComponent()
        : base("Motus Tool",
            "Define end-effector TCP and optional gripper geometry or mechanism. Cap is the parameter schema for Tool State / export, not ToolMode, not bindings.",
            "Model") { }

    public ToolComponent(IReader reader) : base(reader) { }

    protected override string IconName => "wrench";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Name", "N", "Tool name.").Set("tool");
        inputs.AddPlane("TCP", "P", "TCP in flange frame (Z = tool axis); missing + Description derives it from TipTcp, else WorldXY.", Access.Item, Requirement.MayBeMissing);
        inputs.AddGeneric("Geometry", "G", "Optional static gripper mesh or brep (TCP-local); ignored when Description wired.", Access.Item, Requirement.MayBeMissing);
        inputs.AddPlane("GeomPlane", "L", "Geometry pose in TCP-local frame.").Set(Plane.WorldXY);
        inputs.AddGeneric("Description", "Rd", "Optional actuated mechanism (RobotDescription, e.g. Motus Urdf Assemble) grafted onto Motus Robot tip.", Access.Item, Requirement.MayBeMissing);
        inputs.AddText("Binding", "Bd", "Driver joint for Cap width when Rd wired (default robotiq_left_knuckle for Cap=Robotiq2F85; required for Cap=Custom).", Access.Item, Requirement.MayBeMissing);
        inputs.AddNumber("WidthMin", "Wmin", "Cap=Custom jaw width min (m).").Set(0.0);
        inputs.AddNumber("WidthMax", "Wmax", "Cap=Custom jaw width max / open (m).").Set(0.085);
        inputs.AddNumber("ClosedDriver", "Cd", "Cap=Custom closed driver value (rad or m) at width=Wmin; default 0.8.").Set(ToolParameterBinding.Robotiq2F85ClosedDriverRadians);
        inputs.AddText("Cap", "Cap", "Parameter schema: None, Robotiq2F85 or Custom (GH1 face dropdown).").Set(ToolCapContract.None);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Tool", "Tl", "Tool definition (with the Description mechanism when wired).");
        outputs.AddMesh("Mesh", "M", "Tool geometry preview.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out string? name);
        var tcpGiven = access.GetItem(1, out Plane tcp);
        access.GetItem(2, out object? geo);
        access.GetItem(3, out Plane geomPlane);
        access.GetItem(4, out object? descValue);
        access.GetItem(5, out string? bindingJoint);
        access.GetItem(6, out double widthMin);
        access.GetItem(7, out double widthMax);
        access.GetItem(8, out double closedDriver);
        access.GetItem(9, out string? cap);
        name ??= "tool";

        if (descValue is not null and not RobotDescription)
        {
            access.AddError("Invalid Description", "Description must be a RobotDescription (e.g. Motus Urdf Assemble).");
            return;
        }
        var mechanism = descValue as RobotDescription;
        var capNorm = ToolCapContract.Normalize(cap);

        if (!ToolCapContract.TryParseSchema(cap ?? ToolCapContract.None, out var caps, widthMin, widthMax, widthMax))
        {
            access.AddError("Invalid Cap",
                "Cap must be None, Robotiq2F85, or Custom with finite Wmin<Wmax (parameter schema for Tool State / export).");
            return;
        }

        Frame tcpFrame;
        if (tcpGiven && tcp.IsValid)
            tcpFrame = FrameConversion.FromPlane(tcp);
        else if (mechanism is not null)
        {
            try
            {
                tcpFrame = mechanism.TipTcp();
            }
            catch (Exception ex)
            {
                access.AddError("TipTcp failed", $"Description TipTcp failed: {ex.Message}");
                return;
            }
        }
        else if (!tcpGiven)
            tcpFrame = FrameConversion.FromPlane(Plane.WorldXY);
        else
        {
            access.AddError("Invalid TCP", "TCP plane must be valid, or wire a Description to derive it from TipTcp.");
            return;
        }

        CollisionObject? geometry = null;
        if (mechanism is not null && geo is not null)
        {
            access.AddWarning("Geometry ignored",
                "Description (Rd) and Geometry (G) both wired — ignoring G. Use Cap+STL (G) or actuated Description (Rd), not both.");
        }
        else if (geo is not null)
        {
            geometry = BuildGeometry(geo, geomPlane, name, out var error);
            if (error is not null)
            {
                access.AddError("Invalid Geometry", error);
                return;
            }
        }

        if (!TryResolveBindings(mechanism, caps, capNorm, bindingJoint, widthMax, closedDriver, out var bindings, out var bindingError))
        {
            access.AddError("Invalid binding", bindingError!);
            return;
        }

        var tool = new ToolDefinition(string.IsNullOrWhiteSpace(name) ? "tool" : name.Trim(), tcpFrame, geometry, caps)
        {
            Bindings = bindings
        };
        access.SetItem(0, new ToolGoo(tool) { Mechanism = mechanism });
        if (geometry is not null)
            CollisionPreview.SetMeshes(access, 1, geometry);
    }

    // Copies of the private GH1 MotusToolComponent helpers (TryResolveBindings, TryDriverUpper, MechanismHasDriver).
    private static bool TryResolveBindings(RobotDescription? mechanism, ToolCapabilities? caps, string capNorm, string? bindingJoint,
        double openWidthMeters, double closedDriverValue, out IReadOnlyList<ToolDriverBinding>? bindings, out string? error)
    {
        bindings = null;
        error = null;
        if (mechanism is null) return true;

        var hasBd = !string.IsNullOrWhiteSpace(bindingJoint);
        if (!ToolCapContract.TryValidateBinding(capNorm, hasBd, hasMechanism: true, out error))
            return false;
        if (capNorm == ToolCapContract.None)
            return true;

        if (hasBd)
        {
            var joint = bindingJoint!.Trim();
            if (!MechanismHasDriver(mechanism, joint))
            {
                error = $"Binding joint '{joint}' is not an actuated (non-mimic) driver on the Description.";
                return false;
            }

            var open = openWidthMeters;
            if (ReferenceEquals(caps, ToolCapabilities.Robotiq2F85))
                open = ToolParameterBinding.Robotiq2F85OpenWidthMeters;
            else if (caps?.Parameters.FirstOrDefault(p => p.Name.Equals("width", StringComparison.Ordinal)) is { } widthParam)
                open = widthParam.Max;

            if (!(open > 1e-12) || double.IsNaN(closedDriverValue) || double.IsInfinity(closedDriverValue))
            {
                error = "Cap width open/closed values must be finite; open width must be > 0.";
                return false;
            }

            var closed = closedDriverValue;
            if (capNorm == ToolCapContract.Custom &&
                Math.Abs(closedDriverValue - ToolParameterBinding.Robotiq2F85ClosedDriverRadians) < 1e-12 &&
                TryDriverUpper(mechanism, joint, out var upper) &&
                Math.Abs(upper) > 1e-9)
                closed = upper;

            bindings = [ToolParameterBinding.WidthBinding(joint, open, closed)];
            return true;
        }

        if (!ReferenceEquals(caps, ToolCapabilities.Robotiq2F85))
            return true;

        foreach (var b in ToolCapabilities.Robotiq2F85DefaultBindings)
        {
            if (!MechanismHasDriver(mechanism, b.DriverJoint))
            {
                error = $"Cap=Robotiq2F85 needs driver '{b.DriverJoint}' on Description (or set Bd to your driver joint).";
                return false;
            }
        }

        bindings = ToolCapabilities.Robotiq2F85DefaultBindings;
        return true;
    }

    private static bool TryDriverUpper(RobotDescription mechanism, string jointName, out double upper)
    {
        if (mechanism.Joints.FirstOrDefault(j => j.IsActuated && j.MimicJoint is null &&
                string.Equals(j.Name, jointName, StringComparison.OrdinalIgnoreCase)) is { } found)
        {
            upper = found.Upper;
            return true;
        }
        upper = 0;
        return false;
    }

    private static bool MechanismHasDriver(RobotDescription mechanism, string jointName) =>
        mechanism.Joints.Any(j => j.IsActuated && j.MimicJoint is null &&
            string.Equals(j.Name, jointName, StringComparison.OrdinalIgnoreCase));

    private static CollisionObject? BuildGeometry(object geo, Plane geomPlane, string name, out string? error)
    {
        error = null;
        var obj = geo switch
        {
            Mesh { IsValid: true } mesh => CollisionMeshBuilder.FromMesh(mesh, geomPlane, $"{name}_geom"),
            Brep { IsValid: true } brep => CollisionMeshBuilder.FromBrep(brep, geomPlane, $"{name}_geom"),
            _ => null
        };

        if (obj is null)
        {
            error = "Geometry must be a valid Mesh or Brep.";
            return null;
        }

        if (obj.MeshVertices is { Count: > MaxMeshVertices } vertices)
        {
            error = $"Tool mesh has {vertices.Count} vertices (max {MaxMeshVertices}).";
            return null;
        }

        return obj;
    }
}
