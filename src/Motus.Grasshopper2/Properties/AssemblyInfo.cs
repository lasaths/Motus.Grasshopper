using System.Runtime.InteropServices;
using Rhino.PlugIns;

[assembly: PlugInDescription(DescriptionType.Organization, "Motus")]
[assembly: PlugInDescription(DescriptionType.WebSite, "https://github.com/lasaths/Motus.Grasshopper")]
[assembly: PlugInDescription(DescriptionType.Icon, "Motus.Gh2.Resources.motus-rhino.ico")]

// Rhino plug-in id and Grasshopper 2 plug-in id. It differs from the GH1 library id (dc547e55-...) so both
// can load in one session. Do not change it after the first release.
[assembly: Guid("516a2778-90f4-450e-bf55-4ee6048ca058")]
