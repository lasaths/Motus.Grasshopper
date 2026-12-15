using Motus.Gh2.Support;
using Grasshopper2.UI.Icon;

namespace Motus.Gh2;

/// <summary>
/// Grasshopper 2 plug-in information. Id, version and description come from the assembly attributes
/// (project file and Properties/AssemblyInfo.cs).
/// </summary>
public sealed class MotusPluginInfo : Grasshopper2.Framework.Plugin
{
    public override string Name => "Motus";

    public override IIcon Icon => MotusIcons.Get("robot", "Model")!;
}
