using Grasshopper2.Components;
using Grasshopper2.UI;
using Grasshopper2.UI.Icon;
using GrasshopperIO;
using Motus.Gh2.Support;

namespace Motus.Gh2.Components;

/// <summary>Shared naming and icon for every Motus GH2 component.</summary>
public abstract class MotusComponent : Component
{
    public const string Chapter = "Motus";

    /// <param name="section">GH1 subcategory (Model, Legged, Urdf, Plan, Collision, Preview, Export, Assembly).</param>
    /// <param name="slot">GH1 exposure group: primary 0, secondary 1, tertiary 2.</param>
    protected MotusComponent(string name, string info, string section, int slot = 0)
        : base(new Nomen(name, info, Chapter, section, slot, Rank.Normal)) { }

    protected MotusComponent(IReader reader) : base(reader) { }

    /// <summary>GH1 duotone PNG name, used until a GH2 icon is drawn. A property, so it also works after the IReader constructor.</summary>
    protected abstract string IconName { get; }

    protected override IIcon IconInternal => MotusIcons.Get(IconName, Nomen.Section) ?? base.IconInternal;
}
