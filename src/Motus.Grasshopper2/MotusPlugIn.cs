using Rhino.PlugIns;

namespace Motus.Gh2;

/// <summary>Every RhinoCommon .rhp needs exactly one PlugIn class; Rhino creates it.</summary>
public sealed class MotusPlugIn : PlugIn
{
    public MotusPlugIn() => Instance = this;

    public static MotusPlugIn? Instance { get; private set; }
}
