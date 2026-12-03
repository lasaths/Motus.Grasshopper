using Motus.Core;
using Motus.Geometry;

namespace Motus.GH.Data;

/// <summary>
/// GH2 tool carrier: the GH-free members of GH1 ToolGoo (tool definition + optional actuated mechanism),
/// without the GH_Goo base and its GH_IO persistence. Keep in step with src/Motus.GH/Data/MotusGoo.cs.
/// </summary>
public sealed class ToolGoo
{
    public ToolDefinition Value { get; set; } = null!;

    /// <summary>Optional actuated tool mechanism; Motus Robot grafts it onto the arm tree at the flange.</summary>
    public RobotDescription? Mechanism { get; set; }

    public ToolGoo() { }
    public ToolGoo(ToolDefinition tool) => Value = tool;

    public override string ToString() => Value is null ? "Tool" : $"{Value.Name} ({Value.Tcp})";
}
