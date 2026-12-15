using Grasshopper.Kernel;
using Motus.Core;
using Motus.GH.Data;
using Motus.GH.Rhino;
using Motus.GH.Urdf;
using Rhino.Display;
using Rhino.Geometry;
using System.Drawing;

namespace Motus.GH.Preview;

// GH1-only members of RobotViewportPreview; the Grasshopper-free part is in RobotViewportPreview.cs.
internal static partial class RobotViewportPreview
{
  // White ghost for robot-source components; Motus Preview keeps its own emerald styling.
  private static readonly Color MeshColor = Color.FromArgb(180, 255, 255, 255);
  private static readonly Color WireColor = Color.FromArgb(200, 255, 255, 255);
  // Under collision overlay so the red hull reads against the visual.
  private static readonly Color GhostMeshColor = Color.FromArgb(70, 255, 255, 255);
  // ponytail: lazy — DisplayMaterial static ctors during GHA type-scan can NRE before Rhino display is ready
  private static DisplayMaterial? _meshMaterial;
  private static DisplayMaterial? _ghostMeshMaterial;
  private static DisplayMaterial MeshMaterial => _meshMaterial ??= new(MeshColor) { Transparency = 0.55 };
  private static DisplayMaterial GhostMeshMaterial =>
      _ghostMeshMaterial ??= new(GhostMeshColor) { Transparency = 0.82 };

  // Planning hull vs visual: dusty red, opaque enough that peach-on-white no longer vanishes.
  private static readonly Color CollisionMeshColor = Color.FromArgb(165, 196, 78, 72);
  private static readonly Color CollisionMeshWireColor = Color.FromArgb(200, 176, 52, 48);
  private static DisplayMaterial? _collisionMeshMaterial;
  private static DisplayMaterial CollisionMeshMaterial =>
      _collisionMeshMaterial ??= new(CollisionMeshColor) { Transparency = 0.38 };

  public static void DrawCollisionMeshes(IGH_PreviewArgs args, IReadOnlyList<Mesh> meshes)
  {
    if (meshes.Count == 0) return;
    foreach (var mesh in meshes)
    {
      args.Display.DrawMeshShaded(mesh, CollisionMeshMaterial);
      args.Display.DrawMeshWires(mesh, CollisionMeshWireColor, 1);
    }
  }

  public static void DrawMeshes(IGH_PreviewArgs args, IReadOnlyList<Mesh> meshes, bool ghost = false)
  {
    if (meshes.Count == 0) return;
    var material = ghost ? GhostMeshMaterial : MeshMaterial;
    foreach (var mesh in meshes)
      args.Display.DrawMeshShaded(mesh, material);
  }

  public static void DrawWires(IGH_PreviewArgs args, IReadOnlyList<Line> wires, bool draw)
  {
    if (!draw || wires.Count == 0) return;
    foreach (var line in wires)
      args.Display.DrawLine(line, WireColor, 2);
  }

  /// <summary>Rhino plane triad at TCP (Z = Motus approach for serial tools).</summary>
  public static void DrawTcp(IGH_PreviewArgs args, Plane plane, double axisMeters = 0.08)
  {
    if (!plane.IsValid || axisMeters <= 0) return;
    var o = plane.Origin;
    args.Display.DrawLine(new Line(o, o + plane.XAxis * axisMeters), Color.FromArgb(220, 220, 60, 60), 2);
    args.Display.DrawLine(new Line(o, o + plane.YAxis * axisMeters), Color.FromArgb(220, 60, 180, 80), 2);
    args.Display.DrawLine(new Line(o, o + plane.ZAxis * axisMeters), Color.FromArgb(230, 60, 120, 220), 3);
    args.Display.DrawPoint(o, PointStyle.RoundSimple, 4, Color.White);
  }
}
