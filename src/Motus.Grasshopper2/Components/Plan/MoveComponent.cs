using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Plan;

/// <summary>
/// GH2 Motus Move. GH1 morphed its pins per Type through a face dropdown; GH2 shows every pin and reads the ones the Type
/// needs (Step: LIN; Via/Samples: CIRC; Duration: SET/WAIT). Tool Mode is a native GH2 enum input after the GH1 inputs.
/// </summary>
[IoId("9cbc41cd-3903-46a5-9ee1-5b65a0b171d5")]
public sealed class MoveComponent : MotusComponent
{
    public MoveComponent()
        : base("Motus Move", "Build one PTP/LIN/CIRC/SET/WAIT program line. Wire several into Motus Program.", "Plan") { }

    public MoveComponent(IReader reader) : base(reader) { }

    protected override string IconName => "line-segments";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Type", "Ty", "PTP, LIN, CIRC, SET, or WAIT.").Set("PTP");
        inputs.AddGeneric("Goal", "G", "PTP: Joint State; LIN/CIRC: Plane (TCP pose).", requirement: Requirement.MayBeMissing);
        inputs.AddNumber("Blend", "B", "Blend radius (m, default 0).").Set(0.0);
        inputs.AddGeneric("ToolState", "Ts", "Tool state (SET required; optional on arm moves).", requirement: Requirement.MayBeMissing);
        inputs.AddNumber("Step", "St", "LIN only: TCP step size (m).").Set(0.005);
        inputs.AddPlane("Via", "V", "CIRC only: arc via point (TCP plane).", requirement: Requirement.MayBeMissing);
        inputs.AddInteger("Samples", "N", "CIRC only: arc samples (>= 4).").Set(16);
        inputs.AddNumber("Duration", "D", "SET/WAIT timing hint (s); SET ramp time when > 0.").Set(0.0);
        inputs.AddEnum("Tool Mode", "Tm", "Arm moves: Hold, Ramp, or Instant (GH1 face dropdown; GH2 native enum presets).", ToolStateMode.Hold);
        inputs.AddBoolean("GH1 Reviewed", "Rev", "Confirm GH1 settings and wires after migration.").Set(true);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Segment", "Seg", "Motion segment.");

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(9, out bool reviewed) || !reviewed)
        {
            access.AddError("Unsupported GH1 migration", "Check the move type, Step, Via, Samples, Duration and Tool Mode against the GH1 layout. Then set GH1 Reviewed to True.");
            return;
        }

        access.GetItem(0, out string? typeText);
        if (!TryParseSegmentType(typeText ?? "", out var segmentType))
        {
            access.AddError("Invalid type", "Type must be PTP, LIN, CIRC, SET, or WAIT.");
            return;
        }

        access.GetItem(2, out double blend);
        if (blend < 0)
        {
            access.AddError("Invalid blend", "Blend must be >= 0.");
            return;
        }

        var toolState = access.GetItem(3, out object? ts) ? ts as EndEffectorState : null;
        access.GetItem(8, out int toolModeValue);
        var toolMode = (ToolStateMode)toolModeValue;
        if (!Enum.IsDefined(toolMode))
        {
            access.AddError("Invalid tool mode", "ToolMode must be Hold, Ramp, or Instant.");
            return;
        }

        access.GetItem(7, out double duration);
        if (duration < 0)
        {
            access.AddError("Invalid duration", "Duration must be >= 0.");
            return;
        }

        access.GetItem(1, out object? goal);
        MotionSegment segment;
        switch (segmentType)
        {
            case MotionPrimitiveType.Ptp:
                if (goal is not JointState joints)
                {
                    access.AddError("Missing goal", "PTP requires a Joint State goal.");
                    return;
                }
                segment = new PtpSegment(joints, blend) { TargetState = toolState, ToolStateMode = toolMode };
                break;
            case MotionPrimitiveType.Lin:
                if (goal is not Plane plane)
                {
                    access.AddError("Missing goal", "LIN requires a Plane goal (TCP pose).");
                    return;
                }
                access.GetItem(4, out double step);
                if (step <= 0)
                {
                    access.AddError("Invalid step", "Step must be > 0.");
                    return;
                }
                segment = new LinSegment(new CartesianPose(FrameConversion.FromPlane(plane)), step, blend)
                {
                    TargetState = toolState,
                    ToolStateMode = toolMode
                };
                break;
            case MotionPrimitiveType.Circ:
                if (!access.GetItem(5, out Plane via) || !via.IsValid || goal is not Plane goalPlane)
                {
                    access.AddError("Missing planes", "CIRC requires Via and Goal planes.");
                    return;
                }
                access.GetItem(6, out int samples);
                if (samples < 4)
                {
                    access.AddError("Invalid samples", "Samples must be >= 4.");
                    return;
                }
                segment = new CircSegment(
                    new CartesianPose(FrameConversion.FromPlane(via)),
                    new CartesianPose(FrameConversion.FromPlane(goalPlane)),
                    samples,
                    blend)
                {
                    TargetState = toolState,
                    ToolStateMode = toolMode
                };
                break;
            case MotionPrimitiveType.Set:
                if (toolState is null)
                {
                    access.AddError("Missing tool state", "SET requires a ToolState goal.");
                    return;
                }
                segment = new SetToolStateSegment(toolState, duration);
                break;
            default:
                if (duration <= 0)
                {
                    access.AddError("Invalid duration", "WAIT requires Duration > 0.");
                    return;
                }
                segment = new WaitSegment(duration);
                break;
        }

        access.SetItem(0, segment);
    }

    // Copy of the GH1 Motus Move type parser (Type stays text so GH1 text wires migrate).
    private static bool TryParseSegmentType(string raw, out MotionPrimitiveType type)
    {
        switch (raw.Trim().ToUpperInvariant())
        {
            case "PTP": type = MotionPrimitiveType.Ptp; return true;
            case "LIN": type = MotionPrimitiveType.Lin; return true;
            case "CIRC": type = MotionPrimitiveType.Circ; return true;
            case "SET": type = MotionPrimitiveType.Set; return true;
            case "WAIT": type = MotionPrimitiveType.Wait; return true;
            default: type = default; return false;
        }
    }
}
