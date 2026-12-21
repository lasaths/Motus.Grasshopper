using Motus.Core;
using Motus.Geometry;
using Rhino.Geometry;
using System.Drawing;

namespace Motus.GH.Rhino;

public static class KinematicsPreview
{
    /// <summary>LinkIndex sentinel: place mesh via TreeFK + LinkName (see UrdfVisualPreviewLoader.TreeLinkIndex).</summary>
    public const int TreeLinkIndex = -2;

    /// <summary>
    /// Memoized static Stewart base-plate slab. The base plate depends only on the platform's
    /// (fixed, world-frame) base anchors, so rebuilding it every 33 ms Play frame is pure waste.
    /// Keyed on a rounded anchor fingerprint so distinct platform geometries do not collide.
    /// </summary>
    private static readonly System.Collections.Concurrent.ConcurrentDictionary<string, Mesh> StewartBasePlateCache = new();

    private static string StewartBasePlateKey(Point3d[] basePts)
    {
        var sb = new System.Text.StringBuilder(basePts.Length * 3 * 14);
        foreach (var p in basePts)
            sb.Append(p.X.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(',')
              .Append(p.Y.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(',')
              .Append(p.Z.ToString("R", System.Globalization.CultureInfo.InvariantCulture)).Append(';');
        return sb.ToString();
    }

    public static IFkSolver? TryFk(RobotModel robot, SerialJointChain? chain = null)
    {
        try
        {
            if (Units.IsStewart(robot.Preset))
                return null;
            if (chain is null &&
                string.Equals(robot.Preset.Family, "urdf", StringComparison.OrdinalIgnoreCase))
                return null;
            return KinematicsResolver.CreateFkSolver(robot.Preset, chain);
        }
        catch (InvalidOperationException) { return null; }
    }

    /// <summary>
    /// Serial tip q when Plan DOF includes side branches (AllDrivers: tip joints first, then branches).
    /// </summary>
    public static IReadOnlyList<double> TipJointPositions(IReadOnlyList<double> q, int tipCount)
    {
        if (tipCount <= 0 || q.Count == tipCount)
            return q;
        if (q.Count < tipCount)
            return q;
        if (q is double[] arr)
            return arr.AsSpan(0, tipCount).ToArray();
        var tip = new double[tipCount];
        for (var i = 0; i < tipCount; i++)
            tip[i] = q[i];
        return tip;
    }

    public static JointState TipJointState(JointState state, int tipCount) =>
        state.AxisCount == tipCount || tipCount <= 0
            ? state
            : new JointState(TipJointPositions(state.Positions, tipCount));

    /// <summary>Stewart leg + platform outline wires at the FK pose for <paramref name="lengths"/>.</summary>
    public static IEnumerable<Line> StewartLegLines(
        StewartPlatform platform,
        JointState lengths,
        CartesianPose? seedPose = null)
    {
        if (!TryStewartPose(platform, lengths, seedPose, out var m, out _))
            yield break;

        for (var i = 0; i < StewartPlatform.LegCount; i++)
        {
            var b = platform.BaseAnchors[i];
            var p = PlatformWorld(m, platform.PlatformAnchors[i]);
            yield return new Line(new Point3d(b.X, b.Y, b.Z), p);
        }

        for (var i = 0; i < StewartPlatform.LegCount; i++)
        {
            var a = PlatformWorld(m, platform.PlatformAnchors[i]);
            var b = PlatformWorld(m, platform.PlatformAnchors[(i + 1) % StewartPlatform.LegCount]);
            yield return new Line(a, b);
        }

        for (var i = 0; i < StewartPlatform.LegCount; i++)
        {
            var a = platform.BaseAnchors[i];
            var b = platform.BaseAnchors[(i + 1) % StewartPlatform.LegCount];
            yield return new Line(new Point3d(a.X, a.Y, a.Z), new Point3d(b.X, b.Y, b.Z));
        }
    }

    /// <summary>
    /// Filled Stewart preview inspired by hex-viz UIs: base plate, platform body, orange legs,
    /// joint balls, COG. Still prismatic Stewart — not a walking coxa/femur/tibia hexapod.
    /// </summary>
    public static StewartPreviewGeometry StewartPreview(
        StewartPlatform platform,
        JointState lengths,
        CartesianPose? seedPose = null)
    {
        var meshes = new List<Mesh>();
        var colors = new List<Color>();
        var wires = StewartLegLines(platform, lengths, seedPose).ToList();
        if (!TryStewartPose(platform, lengths, seedPose, out var m, out var tcp))
            return new StewartPreviewGeometry(meshes, colors, wires);

        var basePts = platform.BaseAnchors.Select(a => new Point3d(a.X, a.Y, a.Z)).ToArray();
        var platPts = platform.PlatformAnchors.Select(a => PlatformWorld(m, a)).ToArray();

        // Filled plates use pair midpoints when anchors are classic close pairs — a 6-gon with
        // ~4 cm pair gaps looks like a triangle and CreateFromClosedPolyline Z-fights on slivers.
        // Joint spheres + legs stay on the true 6 anchors.
        var basePlate = StewartPlateRing(basePts);
        var platPlate = StewartPlateRing(platPts);

        // Support / base plate (ground footprint) — static, memoized per platform.
        if (GetStewartBasePlate(basePlate) is { } baseMesh)
        {
            meshes.Add(baseMesh);
            colors.Add(Color.FromArgb(160, 90, 100, 110));
        }

        // Platform body (pink plate — matches common hex-viz body cue).
        if (PolygonSlab(platPlate, thickness: 0.018, upward: true) is { } platMesh)
        {
            meshes.Add(platMesh);
            colors.Add(Color.FromArgb(200, 255, 105, 180));
        }

        // Prismatic legs + joint spheres.
        const double legR = 0.018;
        const double jointR = 0.028;
        var legColor = Color.FromArgb(220, 255, 140, 40);
        var jointColor = Color.FromArgb(230, 255, 160, 70);
        for (var i = 0; i < StewartPlatform.LegCount; i++)
        {
            var b = new Point3d(platform.BaseAnchors[i].X, platform.BaseAnchors[i].Y, platform.BaseAnchors[i].Z);
            var p = platPts[i];
            if (CylinderMesh(b, p, legR) is { } leg)
            {
                meshes.Add(leg);
                colors.Add(legColor);
            }
            if (Mesh.CreateFromSphere(new Sphere(b, jointR), 10, 8) is { } jb)
            {
                meshes.Add(jb);
                colors.Add(jointColor);
            }
            if (Mesh.CreateFromSphere(new Sphere(p, jointR), 10, 8) is { } jp)
            {
                meshes.Add(jp);
                colors.Add(jointColor);
            }
        }

        // COG / TCP marker at platform origin.
        var cog = new Point3d(tcp.X, tcp.Y, tcp.Z);
        if (Mesh.CreateFromSphere(new Sphere(cog, 0.035), 12, 10) is { } cogMesh)
        {
            meshes.Add(cogMesh);
            colors.Add(Color.FromArgb(230, 0, 200, 100));
        }

        return new StewartPreviewGeometry(meshes, colors, wires);
    }

    public readonly record struct StewartPreviewGeometry(
        IReadOnlyList<Mesh> Meshes,
        IReadOnlyList<Color> Colors,
        IReadOnlyList<Line> Wires);

    private static bool TryStewartPose(
        StewartPlatform platform,
        JointState lengths,
        CartesianPose? seedPose,
        out double[] matrix,
        out Frame tcp)
    {
        matrix = [];
        tcp = default;
        var fk = new StewartForwardKinematics(platform).TrySolve(lengths, seedPose);
        if (!fk.Success || fk.Pose is null)
            return false;
        tcp = fk.Pose.Tcp;
        matrix = Transforms.FromFrame(tcp);
        return true;
    }

    private static Point3d PlatformWorld(double[] m, Vec3 local)
    {
        Transforms.TransformPointInto(m, local.X, local.Y, local.Z, out var wx, out var wy, out var wz);
        return new Point3d(wx, wy, wz);
    }

    /// <summary>
    /// Plate outline for filled preview. Classic CreateClassic packs anchors as three angular
    /// pairs (0–1, 2–3, 4–5); midpoints give a stable triangle. Custom 6-gons keep all vertices
    /// when pair gaps are large.
    /// </summary>
    private static Point3d[] StewartPlateRing(Point3d[] anchors)
    {
        if (anchors.Length != StewartPlatform.LegCount)
            return anchors;

        var mids = new Point3d[3];
        for (var i = 0; i < 3; i++)
        {
            var a = anchors[2 * i];
            var b = anchors[2 * i + 1];
            if (a.DistanceTo(b) > 0.12)
                return anchors;
            mids[i] = new Point3d(
                0.5 * (a.X + b.X),
                0.5 * (a.Y + b.Y),
                0.5 * (a.Z + b.Z));
        }
        return mids;
    }

    private static Mesh? GetStewartBasePlate(Point3d[] basePlateRing)
    {
        var key = StewartBasePlateKey(basePlateRing);
        if (StewartBasePlateCache.TryGetValue(key, out var cached))
            return cached;
        var slab = PolygonSlab(basePlateRing, thickness: 0.012, upward: true);
        if (slab is not null)
            StewartBasePlateCache[key] = slab;
        return slab;
    }

    private static Mesh? PolygonSlab(Point3d[] ring, double thickness, bool upward)
    {
        if (ring.Length < 3) return null;

        // Always fan about centroid — CreateFromClosedPolyline on skinny hex rings produces
        // overlapping sliver faces that Z-fight (viewport flicker).
        var c = Point3d.Origin;
        foreach (var p in ring) c += p;
        c /= ring.Length;
        var mesh = new Mesh();
        mesh.Vertices.Add(c);
        foreach (var p in ring) mesh.Vertices.Add(p);
        for (var i = 0; i < ring.Length; i++)
        {
            var a = i + 1;
            var b = i + 2 <= ring.Length ? i + 2 : 1;
            mesh.Faces.AddFace(0, a, b);
        }
        mesh.Normals.ComputeNormals();
        if (!mesh.IsValid) return null;

        var n = Vector3d.ZAxis;
        if (mesh.Faces.Count > 0)
        {
            var f = mesh.Faces[0];
            var a = mesh.Vertices[f.A];
            var b = mesh.Vertices[f.B];
            var cv = mesh.Vertices[f.C];
            n = Vector3d.CrossProduct(b - a, cv - a);
            if (!n.Unitize()) n = Vector3d.ZAxis;
            if (upward && n.Z < 0) n = -n;
        }

        var top = mesh.DuplicateMesh();
        top.Transform(Transform.Translation(n * (thickness * 0.5)));
        var bottom = mesh.DuplicateMesh();
        bottom.Transform(Transform.Translation(-n * (thickness * 0.5)));
        bottom.Flip(true, true, true);

        var slab = new Mesh();
        slab.Append(top);
        slab.Append(bottom);
        var vCount = top.Vertices.Count;
        // Side walls for outer ring only (skip centroid vertex 0).
        for (var i = 0; i < ring.Length; i++)
        {
            var i0 = 1 + i;
            var i1 = 1 + (i + 1) % ring.Length;
            slab.Faces.AddFace(i0, i1, vCount + i1, vCount + i0);
        }
        slab.Normals.ComputeNormals();
        slab.Compact();
        return slab.IsValid ? slab : null;
    }

    public static Plane TcpPlane(
        RobotModel robot, JointState state, SerialJointChain? chain = null,
        BaseFrame? baseFrame = null, ToolFrame? toolFrame = null,
        StewartPlatform? stewart = null)
    {
        var baseF = baseFrame ?? robot.Preset.BaseFrame;
        if (stewart is not null || Units.IsStewart(robot.Preset))
        {
            if (stewart is null)
                return FrameConversion.ToPlane(baseF.Frame);
            var fk = new StewartForwardKinematics(stewart).TrySolve(state);
            if (!fk.Success || fk.Pose is null)
                return FrameConversion.ToPlanePlate(baseF.Frame);
            return FrameConversion.ToPlanePlate(fk.Pose.Tcp);
        }
        // Free-flyer / aerial: body = plate axes (not serial Z→X remap).
        if (Units.IsAerial(robot.Preset) || robot.Preset.AxisCount == 0)
            return FrameConversion.ToPlanePlate(baseF.Frame);
        if (TryFk(robot, chain) is not { } serialFk)
            return FrameConversion.ToPlane(baseF.Frame);
        var tool = toolFrame ?? robot.Preset.ToolFrame;
        var tipN = chain?.Joints.Length ?? robot.Preset.AxisCount;
        var tipState = TipJointState(state, tipN);
        return FrameConversion.ToPlane(serialFk.ComputeTcp(tipState, baseF, tool).Tcp);
    }

    public static Point3d ToPoint(Frame frame) => new(frame.X, frame.Y, frame.Z);

    public static IEnumerable<Line> LinkLines(
        RobotModel robot, JointState state, SerialJointChain? chain = null,
        BaseFrame? baseFrame = null, ToolFrame? toolFrame = null)
    {
        if (TryFk(robot, chain) is not { } fk) return [];

        var baseF = baseFrame ?? robot.Preset.BaseFrame;
        var tool = toolFrame ?? robot.Preset.ToolFrame;
        var tipN = chain?.Joints.Length ?? robot.Preset.AxisCount;
        var tipQ = TipJointPositions(state.Positions, tipN);
        var tipState = TipJointState(state, tipN);
        var origins = fk.ComputeLinkOrigins(tipQ, baseF.Frame);
        var lines = new List<Line>();
        var prev = ToPoint(baseF.Frame);
        foreach (var origin in origins)
        {
            var pt = ToPoint(origin);
            lines.Add(new Line(prev, pt));
            prev = pt;
        }

        var tcp = ToPoint(fk.ComputeTcp(tipState, baseF, tool).Tcp);
        if (prev.DistanceTo(tcp) > 1e-6)
            lines.Add(new Line(prev, tcp));
        return lines;
    }

    public static IEnumerable<Mesh> LinkMeshes(
        RobotModel robot, JointState state, RobotCollisionModel? geometryOverride,
        SerialJointChain? chain = null, BaseFrame? baseFrame = null, ToolFrame? toolFrame = null)
    {
        if (geometryOverride is null) yield break;
        foreach (var mesh in LinkGeometryMeshes(robot, state, geometryOverride, chain, baseFrame, toolFrame))
            yield return mesh;
    }

    public static IEnumerable<Mesh> LinkMeshes(
        RobotModel robot, JointState state, SerialJointChain? chain = null,
        BaseFrame? baseFrame = null, ToolFrame? toolFrame = null)
    {
        foreach (var mesh in LinkMeshes(robot, state, robot.CollisionModel, chain, baseFrame, toolFrame))
            yield return mesh;
    }

    private static IEnumerable<Mesh> LinkGeometryMeshes(
        RobotModel robot,
        JointState state,
        RobotCollisionModel geometry,
        SerialJointChain? chain,
        BaseFrame? baseFrame,
        ToolFrame? toolFrame)
    {
        if (TryFk(robot, chain) is not { } fk) yield break;

        var baseF = baseFrame ?? robot.Preset.BaseFrame;
        var tool = toolFrame ?? robot.Preset.ToolFrame;
        var tipN = chain?.Joints.Length ?? robot.Preset.AxisCount;
        var tipQ = TipJointPositions(state.Positions, tipN);
        var linkTransforms = fk.ComputeLinkTransforms(tipQ);
        var baseM = Transforms.FromFrame(baseF.Frame);
        foreach (var link in geometry.Links)
        {
            CollisionObject world;
            if (link.LinkIndex < 0)
                world = TransformCollision(link.LocalGeometry, baseM);
            else
            {
                if (link.LinkIndex >= linkTransforms.Count) continue;
                world = TransformCollision(link.LocalGeometry, Transforms.Multiply(baseM, linkTransforms[link.LinkIndex]));
            }
            if (ToRhinoMesh(world) is { } mesh) yield return mesh;
        }

        if (geometry.ToolGeometry is null) yield break;
        var toolM = ToolCollisionPreview.WorldMatrix(fk, tipQ, baseF, tool, geometry);
        var toolWorld = TransformCollision(geometry.ToolGeometry, toolM);
        if (ToRhinoMesh(toolWorld) is { } toolMesh)
            yield return toolMesh;
    }

    /// <summary>Cache link-local meshes; per-frame cost is transform only (TreeFK Into when tree present).</summary>
    public sealed class PreviewMeshCache : IDisposable
    {
        private readonly IFkSolver? _fk;
        private readonly TreeForwardKinematics? _treeFk;
        private readonly KinematicTree? _tree;
        private readonly double[]? _driverQ;
        private readonly double[][]? _treeMats;
        private readonly int[]? _treeLinkOfMesh; // per _links entry, or -1
        private readonly IReadOnlyList<string>? _armJointNames;
        private readonly BaseFrame _baseF;
        private readonly ToolFrame _toolF;
        private readonly double[] _baseMatrix;
        private readonly List<(int LinkIndex, string LinkName, Mesh Mesh)> _links;
        private readonly Mesh? _toolMesh;
        private readonly CollisionObject? _toolGeometry;
        private readonly bool _toolInFlangeFrame;
        private readonly Frame? _toolAttachOffset;
        private readonly double _toolOpenWidth;
        private readonly ToolCapabilities? _toolCapabilities;
        private readonly IReadOnlyList<ToolDriverBinding>? _toolBindings;
        private readonly string[]? _driverNames;
        private readonly IReadOnlyList<Color?> _meshColors;
        private readonly double[]? _treeDriverHome;
        private List<Mesh>? _frameMeshes;
        private Dictionary<string, double>? _toolStateScratch;
        private List<Mesh>? _posedTarget;
        private Transform[]? _lastWorld;

        public IReadOnlyList<Color?> MeshColors => _meshColors;

        private PreviewMeshCache(
            IFkSolver? fk,
            TreeForwardKinematics? treeFk,
            KinematicTree? tree,
            double[]? driverQ,
            double[][]? treeMats,
            int[]? treeLinkOfMesh,
            IReadOnlyList<string>? armJointNames,
            BaseFrame baseF,
            ToolFrame toolF,
            List<(int, string, Mesh)> links,
            Mesh? toolMesh,
            CollisionObject? toolGeometry,
            bool toolInFlangeFrame,
            Frame? toolAttachOffset,
            double toolOpenWidth,
            ToolCapabilities? toolCapabilities,
            IReadOnlyList<ToolDriverBinding>? toolBindings,
            string[]? driverNames,
            IReadOnlyList<Color?> meshColors,
            double[]? treeDriverHome)
        {
            _fk = fk;
            _treeFk = treeFk;
            _tree = tree;
            _driverQ = driverQ;
            _treeMats = treeMats;
            _treeLinkOfMesh = treeLinkOfMesh;
            _armJointNames = armJointNames;
            _baseF = baseF;
            _toolF = toolF;
            _baseMatrix = Transforms.FromFrame(baseF.Frame);
            _links = links;
            _toolMesh = toolMesh;
            _toolGeometry = toolGeometry;
            _toolInFlangeFrame = toolInFlangeFrame;
            _toolAttachOffset = toolAttachOffset;
            _toolOpenWidth = toolOpenWidth > 1e-9 ? toolOpenWidth : Robotiq2F85Kinematics.OpenWidthMeters;
            _toolCapabilities = toolCapabilities;
            _toolBindings = toolBindings;
            _driverNames = driverNames;
            _meshColors = meshColors;
            _treeDriverHome = treeDriverHome;
        }

        public static PreviewMeshCache? TryCreate(
            RobotModel robot,
            RobotCollisionModel geometry,
            SerialJointChain? chain = null,
            BaseFrame? baseFrame = null,
            ToolFrame? toolFrame = null,
            ToolCapabilities? toolCapabilities = null,
            Color?[]? urdfColors = null,
            KinematicTree? tree = null,
            IReadOnlyList<string>? armJointNames = null,
            IReadOnlyList<ToolDriverBinding>? toolBindings = null,
            JointState? treeDriverHome = null)
        {
            var fk = TryFk(robot, chain);
            // Branching trees (walking hex gait = 18-DOF, no serial chain / DH profile) use TreeFK only.
            if (fk is null && tree is null) return null;

            var baseF = baseFrame ?? robot.Preset.BaseFrame;
            var toolF = toolFrame ?? robot.Preset.ToolFrame;
            var links = new List<(int, string, Mesh)>();
            var meshColors = new List<Color?>();

            for (var gi = 0; gi < geometry.Links.Count; gi++)
            {
                var link = geometry.Links[gi];
                // Tessellate Mesh and primitives (box/sphere/capsule) — mechanism tools often use authored boxes.
                var baked = TransformCollision(link.LocalGeometry, Transforms.Identity());
                if (ToRhinoMesh(baked) is { } mesh)
                {
                    links.Add((link.LinkIndex, link.LinkName, mesh));
                    meshColors.Add(urdfColors is not null && gi < urdfColors.Length ? urdfColors[gi] : null);
                }
            }

            Mesh? toolMesh = null;
            if (geometry.ToolGeometry is not null)
            {
                var baked = TransformCollision(geometry.ToolGeometry, Transforms.Identity());
                toolMesh = ToRhinoMesh(baked);
            }

            if (toolMesh is not null)
                meshColors.Add(null);

            TreeForwardKinematics? treeFk = null;
            double[]? driverQ = null;
            double[][]? treeMats = null;
            int[]? treeLinkOfMesh = null;
            string[]? driverNames = null;
            if (tree is not null)
            {
                treeFk = new TreeForwardKinematics(tree);
                driverQ = new double[tree.DriverCount];
                treeMats = new double[tree.Links.Count][];
                for (var i = 0; i < treeMats.Length; i++)
                    treeMats[i] = new double[16];
                treeLinkOfMesh = new int[links.Count];
                for (var i = 0; i < links.Count; i++)
                {
                    try { treeLinkOfMesh[i] = tree.IndexOfLink(links[i].Item2); }
                    catch { treeLinkOfMesh[i] = -1; }
                }

                driverNames = new string[tree.DriverCount];
                for (var di = 0; di < tree.DriverCount; di++)
                    driverNames[di] = tree.Joints[tree.DriverJointIndices[di]].Name;
            }

            return links.Count == 0 && toolMesh is null
                ? null
                : new PreviewMeshCache(
                    fk,
                    treeFk,
                    tree,
                    driverQ,
                    treeMats,
                    treeLinkOfMesh,
                    armJointNames ?? robot.JointNames,
                    baseF,
                    toolF,
                    links,
                    toolMesh,
                    geometry.ToolGeometry,
                    geometry.ToolGeometryInFlangeFrame,
                    geometry.ToolGeometryAttachOffset,
                    toolCapabilities?.Parameters.FirstOrDefault(p =>
                        string.Equals(p.Name, "width", StringComparison.Ordinal))?.Max
                        ?? Robotiq2F85Kinematics.OpenWidthMeters,
                    toolCapabilities,
                    toolBindings,
                    driverNames,
                    meshColors,
                    treeDriverHome?.Positions.ToArray());
        }

        public List<Mesh> MeshesFor(JointState state, EndEffectorState? toolState = null, Frame? dynamicBase = null) =>
            UpdateMeshes(state, _frameMeshes ??= CreateFrameMeshList(), duplicate: true, toolState, dynamicBase);

        public void UpdateMeshes(JointState state, List<Mesh> target, EndEffectorState? toolState = null, Frame? dynamicBase = null)
        {
            UpdateMeshes(state, target, duplicate: false, toolState, dynamicBase);
        }

        /// <summary>Number of local (never-mutated) link/tool meshes, same order as <see cref="LocalMeshAt"/>.</summary>
        public int LinkCount => _links.Count + (_toolMesh is not null && _fk is not null ? 1 : 0);

        /// <summary>Static local-space mesh at draw index i — never mutated, safe to draw repeatedly
        /// via a pushed transform instead of posing a world copy every frame.</summary>
        public Mesh LocalMeshAt(int i) => i < _links.Count ? _links[i].Mesh : _toolMesh!;

        /// <summary>
        /// Computes world transforms without modifying mesh vertices. The Play draw path
        /// uses these with PushModelTransform to avoid per-frame mesh display invalidation.
        /// The effect on the observed native/GPU memory growth requires a Rhino run.
        /// </summary>
        public Transform[] ComputeWorldTransforms(
            Transform[]? reuse, JointState state, EndEffectorState? toolState = null, Frame? dynamicBase = null)
        {
            var baseM = dynamicBase is { } db ? Transforms.FromFrame(db) : _baseMatrix;
            var tipCount = _fk?.LinkRadiiMeters.Length ?? state.AxisCount;
            var tipQ = TipJointPositions(state.Positions, tipCount);
            var linkMats = _treeFk is null && _fk is not null
                ? _fk.ComputeLinkTransforms(tipQ)
                : Array.Empty<double[]>();

            var jawWidth = _toolOpenWidth;
            if (toolState?.Values.TryGetValue("width", out var width) == true)
                jawWidth = width;
            if (_treeFk is not null && _tree is not null && _driverQ is not null && _treeMats is not null)
                FillTreeDriverQ(state.Positions, jawWidth);

            var result = reuse is { Length: var len } && len == LinkCount ? reuse : new Transform[LinkCount];
            for (var i = 0; i < _links.Count; i++)
            {
                var (linkIndex, _, _) = _links[i];
                double[] worldM;
                if (_treeFk is not null && _treeMats is not null && _treeLinkOfMesh is not null
                    && _treeLinkOfMesh[i] >= 0)
                {
                    worldM = Transforms.Multiply(baseM, _treeMats[_treeLinkOfMesh[i]]);
                }
                else if (linkIndex == TreeLinkIndex)
                {
                    worldM = baseM;
                }
                else
                {
                    worldM = linkIndex < 0
                        ? baseM
                        : linkIndex < linkMats.Count
                            ? Transforms.Multiply(baseM, linkMats[linkIndex])
                            : baseM;
                }
                result[i] = ToRhinoTransform(worldM);
            }

            if (_toolMesh is not null && _fk is not null)
            {
                var toolM = ToolCollisionPlacement.WorldMatrix(
                    _fk, tipQ, dynamicBase is { } toolBase ? new BaseFrame(toolBase) : _baseF,
                    _toolF, _toolGeometry, _toolInFlangeFrame, _toolAttachOffset);
                result[_links.Count] = ToRhinoTransform(toolM);
            }

            return result;
        }

        private List<Mesh> CreateFrameMeshList()
        {
            var list = new List<Mesh>(_links.Count + (_toolMesh is null ? 0 : 1));
            foreach (var (_, _, localMesh) in _links)
                list.Add(localMesh.DuplicateMesh());
            if (_toolMesh is not null)
                list.Add(_toolMesh.DuplicateMesh());
            return list;
        }

        private List<Mesh> UpdateMeshes(
            JointState state,
            List<Mesh> target,
            bool duplicate,
            EndEffectorState? toolState = null,
            Frame? dynamicBase = null)
        {
            var baseM = dynamicBase is { } db ? Transforms.FromFrame(db) : _baseMatrix;
            // TreeFK owns placement when present; serial FK only for fallback / tool hull.
            // AllDrivers Plan q is longer than the tip chain — never feed full q into serial FK.
            var tipCount = _fk?.LinkRadiiMeters.Length ?? state.AxisCount;
            var tipQ = TipJointPositions(state.Positions, tipCount);
            var linkMats = _treeFk is null && _fk is not null
                ? _fk.ComputeLinkTransforms(tipQ)
                : Array.Empty<double[]>();
            var meshCount = _links.Count + (_toolMesh is null ? 0 : 1);
            if (!duplicate)
            {
                while (target.Count < meshCount)
                    target.Add(new Mesh());
            }

            var results = duplicate
                ? new List<Mesh>(meshCount)
                : target;

            var jawWidth = _toolOpenWidth;
            if (toolState?.Values.TryGetValue("width", out var width) == true)
                jawWidth = width;

            if (_treeFk is not null && _tree is not null && _driverQ is not null && _treeMats is not null)
                FillTreeDriverQ(state.Positions, jawWidth);

            for (var i = 0; i < _links.Count; i++)
            {
                var (linkIndex, _, localMesh) = _links[i];
                double[] worldM;
                if (_treeFk is not null && _treeMats is not null && _treeLinkOfMesh is not null
                    && _treeLinkOfMesh[i] >= 0)
                {
                    worldM = Transforms.Multiply(baseM, _treeMats[_treeLinkOfMesh[i]]);
                }
                else if (linkIndex == TreeLinkIndex)
                {
                    // Tree missing: leave at base (should not happen for bundled URDF)
                    worldM = baseM;
                }
                else
                {
                    worldM = linkIndex < 0
                        ? baseM
                        : linkIndex < linkMats.Count
                            ? Transforms.Multiply(baseM, linkMats[linkIndex])
                            : baseM;
                }

                var worldX = ToRhinoTransform(worldM);
                if (duplicate)
                {
                    var mesh = localMesh.DuplicateMesh();
                    mesh.Transform(worldX);
                    results.Add(mesh);
                }
                else
                    PoseInPlace(target, i, localMesh, worldX);
            }

            if (_toolMesh is not null && _fk is not null)
            {
                // Planning hull (Robotiq is a merged STL, not per-finger URDF collision).
                var toolM = ToolCollisionPlacement.WorldMatrix(
                    _fk, tipQ, dynamicBase is { } toolBase ? new BaseFrame(toolBase) : _baseF,
                    _toolF, _toolGeometry, _toolInFlangeFrame, _toolAttachOffset);
                var toolXform = ToRhinoTransform(toolM);

                if (duplicate)
                {
                    var mesh = _toolMesh.DuplicateMesh();
                    mesh.Transform(toolXform);
                    results.Add(mesh);
                }
                else
                    PoseInPlace(target, _links.Count, _toolMesh, toolXform);
            }
            else if (!duplicate && target.Count > _links.Count)
                target.RemoveRange(_links.Count, target.Count - _links.Count);

            return results;
        }

        private void FillTreeDriverQ(IReadOnlyList<double> armQ, double jawWidthMeters)
        {
            var tree = _tree!;
            var q = _driverQ!;
            var fillErr = TryFillTreeDriverQ(tree, armQ, _armJointNames, _treeDriverHome, q.AsSpan());
            if (fillErr is not null)
                throw new InvalidOperationException(fillErr);

            // Wave 2/3: Motus.NET ToolParameterBinding owns width→driver (mimic owns fingers).
            if ((_toolCapabilities is not null || _toolBindings is { Count: > 0 }) && _driverNames is not null)
            {
                var scratch = _toolStateScratch ??= new Dictionary<string, double>(1);
                scratch["width"] = jawWidthMeters;
                ToolParameterBinding.ApplyInto(
                    _toolCapabilities,
                    new EndEffectorState(scratch),
                    _driverNames,
                    q.AsSpan(),
                    _toolBindings,
                    _toolOpenWidth);
            }

            _treeFk!.ComputeLinkTransformsInto(q, _treeMats!);
        }

        private void PoseInPlace(List<Mesh> target, int index, Mesh local, Transform world)
        {
            if (!ReferenceEquals(_posedTarget, target) || _lastWorld is null || _lastWorld.Length != target.Count)
            {
                _posedTarget = target;
                _lastWorld = new Transform[target.Count];
                for (var i = 0; i < _lastWorld.Length; i++)
                    _lastWorld[i] = Transform.Unset;
            }

            if (_lastWorld[index].IsValid && _lastWorld[index].TryGetInverse(out var inv))
            {
                target[index].Transform(world * inv);
                _lastWorld[index] = world;
                return;
            }

            target[index].CopyFrom(local);
            target[index].Transform(world);
            _lastWorld[index] = world;
        }

        private static Transform ToRhinoTransform(double[] m) => new()
        {
            M00 = m[0], M01 = m[1], M02 = m[2], M03 = m[3],
            M10 = m[4], M11 = m[5], M12 = m[6], M13 = m[7],
            M20 = m[8], M21 = m[9], M22 = m[10], M23 = m[11],
            M30 = m[12], M31 = m[13], M32 = m[14], M33 = m[15],
        };

        public void Dispose()
        {
            foreach (var (_, _, mesh) in _links)
                mesh.Dispose();
            _links.Clear();
            _toolMesh?.Dispose();
            if (_frameMeshes is not null)
            {
                foreach (var mesh in _frameMeshes)
                    mesh.Dispose();
                _frameMeshes.Clear();
                _frameMeshes = null;
            }
            _posedTarget = null;
            _lastWorld = null;
            GC.SuppressFinalize(this);
        }
    }

    /// <summary>
    /// Fill driver-index-ordered q for TreeFK. Unmatched drivers use <paramref name="treeDriverHome"/>
    /// only when its length equals <see cref="KinematicTree.DriverCount"/> (driver-index order).
    /// </summary>
    public static string? TryFillTreeDriverQ(
        KinematicTree tree,
        IReadOnlyList<double> armQ,
        IReadOnlyList<string>? armJointNames,
        IReadOnlyList<double>? treeDriverHome,
        Span<double> driverQ)
    {
        if (driverQ.Length != tree.DriverCount)
            return $"TreeFK driver buffer length ({driverQ.Length}) != tree driver count ({tree.DriverCount}).";

        if (treeDriverHome is not null && treeDriverHome.Count != tree.DriverCount)
        {
            return $"TreeDriverHome length ({treeDriverHome.Count}) must equal tree driver count ({tree.DriverCount}; driver-index order).";
        }

        var homeComplete = treeDriverHome is not null && treeDriverHome.Count == tree.DriverCount;
        for (var di = 0; di < tree.DriverCount; di++)
        {
            var j = tree.Joints[tree.DriverJointIndices[di]];
            var ai = -1;
            if (armJointNames is not null)
            {
                for (var k = 0; k < armJointNames.Count; k++)
                {
                    if (string.Equals(armJointNames[k], j.Name, StringComparison.OrdinalIgnoreCase))
                    {
                        ai = k;
                        break;
                    }
                }
            }

            // Named Plan q (tip + side branches): never index-fallback — that steals elbow into knuckle/DKP slots.
            if (ai < 0 && armJointNames is null)
                ai = di < armQ.Count ? di : -1;

            if (ai >= 0 && ai < armQ.Count)
                driverQ[di] = armQ[ai];
            else if (homeComplete)
                driverQ[di] = treeDriverHome![di];
            else
            {
                return tree.DriverCount > armQ.Count
                    ? $"TreeFK preview: trajectory has {armQ.Count} joint(s) but tree has {tree.DriverCount} drivers; set TreeDriverHome ({tree.DriverCount} values, driver-index order) on the robot source."
                    : $"TreeFK preview: no value for driver '{j.Name}' (index {di}); provide joint in trajectory or complete TreeDriverHome.";
            }
        }

        return null;
    }

    public static List<Mesh> LinkMeshesCached(
        PreviewMeshCache cache, JointState state) => cache.MeshesFor(state);

    public static Polyline TcpPath(
        RobotModel robot, IEnumerable<JointState> states, SerialJointChain? chain = null,
        BaseFrame? baseFrame = null, ToolFrame? toolFrame = null,
        StewartPlatform? stewart = null)
    {
        if (stewart is not null || Units.IsStewart(robot.Preset))
        {
            if (stewart is null) return new Polyline();
            var fk = new StewartForwardKinematics(stewart);
            var pts = new List<Point3d>();
            foreach (var s in states)
            {
                var r = fk.TrySolve(s);
                if (r.Success && r.Pose is not null)
                    pts.Add(ToPoint(r.Pose.Tcp));
            }
            return pts.Count < 2 ? new Polyline() : new Polyline(pts);
        }

        if (TryFk(robot, chain) is not { } serialFk) return new Polyline();

        var baseF = baseFrame ?? robot.Preset.BaseFrame;
        var tool = toolFrame ?? robot.Preset.ToolFrame;
        var tipN = chain?.Joints.Length ?? robot.Preset.AxisCount;
        var serialPts = states
            .Select(s => ToPoint(serialFk.ComputeTcp(TipJointState(s, tipN), baseF, tool).Tcp))
            .ToList();
        return serialPts.Count < 2 ? new Polyline() : new Polyline(serialPts);
    }

    public static void TrajectorySegments(
        RobotModel robot,
        Trajectory trajectory,
        TrajectoryValidationOptions? validation,
        out List<Line> valid,
        out List<Line> invalid,
        SerialJointChain? chain = null,
        BaseFrame? baseFrame = null,
        ToolFrame? toolFrame = null)
    {
        valid = new List<Line>();
        invalid = new List<Line>();
        if (trajectory.Points.Count < 2 || TryFk(robot, chain) is not { } fk) return;

        var baseF = baseFrame ?? robot.Preset.BaseFrame;
        var tool = toolFrame ?? robot.Preset.ToolFrame;
        var validator = new TrajectoryValidator();
        var opts = validation ?? new TrajectoryValidationOptions();

        Point3d TcpAt(JointState s)
        {
            var tipN = chain?.Joints.Length ?? robot.Preset.AxisCount;
            return ToPoint(fk.ComputeTcp(TipJointState(s, tipN), baseF, tool).Tcp);
        }

        for (var i = 1; i < trajectory.Points.Count; i++)
        {
            var a = trajectory.Points[i - 1].JointState;
            var b = trajectory.Points[i].JointState;
            var seg = new Line(TcpAt(a), TcpAt(b));
            var mini = new Trajectory(robot, new[] { new TrajectoryPoint(0, a), new TrajectoryPoint(1, b) });
            if (validator.Validate(mini, opts).IsValid) valid.Add(seg);
            else invalid.Add(seg);
        }
    }

    private static Mesh? CylinderMesh(Point3d from, Point3d to, double radius)
    {
        var length = from.DistanceTo(to);
        if (length < 1e-6 || radius <= 0) return null;
        var dir = to - from;
        dir.Unitize();
        var plane = new Plane(from, dir);
        return Mesh.CreateFromCylinder(new Cylinder(new Circle(plane, radius), length), 12, 1);
    }

    private static CollisionObject TransformCollision(CollisionObject local, double[] linkWorldMatrix)
    {
        var worldMatrix = Transforms.Multiply(linkWorldMatrix, Transforms.FromFrame(local.Pose));
        var worldFrame = Transforms.ToFrame(worldMatrix);
        return local.Shape switch
        {
            CollisionShape.Sphere => CollisionObject.Sphere(local.Name, worldFrame, local.ExtentX),
            CollisionShape.Box => CollisionObject.Box(local.Name, worldFrame, local.ExtentX, local.ExtentY, local.ExtentZ),
            CollisionShape.Capsule => CollisionObject.Capsule(local.Name, worldFrame, local.ExtentX, local.ExtentY),
            CollisionShape.Mesh when local.MeshVertices is not null && local.MeshIndices is not null =>
                CollisionObject.Mesh(local.Name, Frame.Identity, TransformVertices(local.MeshVertices, worldMatrix), local.MeshIndices),
            _ => local
        };
    }

    private static List<double[]> TransformVertices(List<double[]> vertices, double[] worldMatrix)
    {
        var result = new List<double[]>(vertices.Count);
        foreach (var v in vertices)
        {
            var p = Transforms.TransformPoint(worldMatrix, v[0], v[1], v[2]);
            result.Add(new[] { p[0], p[1], p[2] });
        }
        return result;
    }

    public static Mesh? CollisionObjectMesh(CollisionObject obj) => ToRhinoMesh(obj);

    public static IEnumerable<Mesh> CollisionSceneMeshes(CollisionScene scene)
    {
        foreach (var obj in scene.Objects)
        {
            if (CollisionObjectMesh(obj) is { } mesh)
                yield return mesh;
        }
    }

    /// <summary>TCP world matrix for attach preview — serial FK, else TreeFK at tip link (URDF).</summary>
    public static bool TryComputeTcpTransformMatrix(
        RobotModel model,
        JointState state,
        SerialJointChain? chain,
        BaseFrame baseFrame,
        ToolFrame toolFrame,
        KinematicTree? tree,
        IReadOnlyList<string>? armJointNames,
        IReadOnlyList<double>? treeDriverHome,
        out double[] tcpM)
    {
        var tipN = chain?.Joints.Length ?? model.Preset.AxisCount;
        var tipQ = TipJointPositions(state.Positions, tipN);

        if (TryFk(model, chain) is { } fk)
        {
            tcpM = fk.ComputeTcpTransform(tipQ, baseFrame.Frame, toolFrame.Frame);
            return true;
        }

        if (chain is not null)
        {
            try
            {
                var serialFk = KinematicsResolver.CreateFkSolver(model.Preset, chain);
                tcpM = serialFk.ComputeTcpTransform(tipQ, baseFrame.Frame, toolFrame.Frame);
                return true;
            }
            catch (InvalidOperationException)
            {
                // fall through to TreeFK
            }
        }

        if (tree is null)
        {
            tcpM = null!;
            return false;
        }

        var driverQ = new double[tree.DriverCount];
        if (TryFillTreeDriverQ(tree, state.Positions, armJointNames ?? model.JointNames, treeDriverHome, driverQ.AsSpan()) is not null)
        {
            tcpM = null!;
            return false;
        }

        var treeMats = new double[tree.Links.Count][];
        for (var i = 0; i < treeMats.Length; i++)
            treeMats[i] = new double[16];
        new TreeForwardKinematics(tree).ComputeLinkTransformsInto(driverQ, treeMats);

        var linkIdx = ResolveTipLinkIndex(tree);
        if (linkIdx < 0)
        {
            tcpM = null!;
            return false;
        }

        var baseM = Transforms.FromFrame(baseFrame.Frame);
        var flangeM = Transforms.Multiply(baseM, treeMats[linkIdx]);
        tcpM = Transforms.Multiply(flangeM, Transforms.FromFrame(toolFrame.Frame));
        return true;
    }

    private static int ResolveTipLinkIndex(KinematicTree tree)
    {
        foreach (var name in new[] { "tool0", "ee_link", "tcp", "flange" })
        {
            try { return tree.IndexOfLink(name); }
            catch { /* try next */ }
        }

        return tree.Links.Count > 0 ? tree.Links.Count - 1 : -1;
    }

    public static bool TryAttachedWorldXform(
        AttachedBody body,
        JointState state,
        RobotModel model,
        SerialJointChain? chain,
        BaseFrame baseFrame,
        ToolFrame toolFrame,
        KinematicTree? tree,
        IReadOnlyList<string>? armJointNames,
        IReadOnlyList<double>? treeDriverHome,
        out Transform world,
        Frame? baseFrameOverride = null)
    {
        world = Transform.Unset;
        // Free-flyer / aerial: AttachedBody.TcpLocalPose is base-local (ADR 0002), not TCP-local.
        if (Units.IsAerial(model.Preset) || model.Preset.AxisCount == 0)
        {
            var parent = baseFrameOverride ?? baseFrame.Frame;
            world = ToRhinoXform(Transforms.Multiply(
                Transforms.FromFrame(parent),
                Transforms.FromFrame(body.TcpLocalPose)));
            return true;
        }

        if (!TryComputeTcpTransformMatrix(
                model, state, chain, baseFrameOverride is { } moving ? new BaseFrame(moving) : baseFrame,
                toolFrame, tree, armJointNames, treeDriverHome, out var tcpM))
            return false;
        world = ToRhinoXform(Transforms.Multiply(tcpM, Transforms.FromFrame(body.TcpLocalPose)));
        return true;
    }

    private static Transform ToRhinoXform(double[] m) => new()
    {
        M00 = m[0], M01 = m[1], M02 = m[2], M03 = m[3],
        M10 = m[4], M11 = m[5], M12 = m[6], M13 = m[7],
        M20 = m[8], M21 = m[9], M22 = m[10], M23 = m[11],
        M30 = m[12], M31 = m[13], M32 = m[14], M33 = m[15],
    };

    public static void PoseMesh(Mesh target, Mesh local, Transform world, ref Transform lastWorld)
    {
        if (lastWorld.IsValid && lastWorld.TryGetInverse(out var inv))
        {
            target.Transform(world * inv);
            lastWorld = world;
            return;
        }

        target.CopyFrom(local);
        target.Transform(world);
        lastWorld = world;
    }

    public static Mesh? AttachedBodyMesh(
        AttachedBody body,
        JointState state,
        RobotModel model,
        SerialJointChain? chain,
        BaseFrame baseFrame,
        ToolFrame toolFrame,
        KinematicTree? tree = null,
        IReadOnlyList<string>? armJointNames = null,
        IReadOnlyList<double>? treeDriverHome = null)
    {
        if (!TryComputeTcpTransformMatrix(
                model, state, chain, baseFrame, toolFrame, tree, armJointNames, treeDriverHome, out var tcpM))
            return null;

        var localM = Transforms.Multiply(tcpM, Transforms.FromFrame(body.TcpLocalPose));
        var worldObj = TransformCollision(body.Geometry, localM);
        return CollisionObjectMesh(worldObj);
    }

    /// <summary>Obstacle mesh at an explicit world pose (Detach release preview).</summary>
    public static Mesh? CollisionObjectAtWorldPose(CollisionObject geometry, Frame worldPose)
    {
        var worldObj = TransformCollision(geometry, Transforms.FromFrame(worldPose));
        return CollisionObjectMesh(worldObj);
    }

    public static IEnumerable<Mesh> SceneMeshesExcept(CollisionScene scene, IReadOnlyCollection<string> hiddenNames)
    {
        foreach (var obj in scene.Objects)
        {
            if (hiddenNames.Contains(obj.Name)) continue;
            if (CollisionObjectMesh(obj) is { } mesh)
                yield return mesh;
        }
    }

    private static Mesh? ToRhinoMesh(CollisionObject obj)
    {
        switch (obj.Shape)
        {
            case CollisionShape.Sphere:
                return Mesh.CreateFromSphere(new Sphere(ToPoint(obj.Pose), obj.ExtentX), 16, 12);
            case CollisionShape.Box:
                // Motus/URDF XYZ ≡ Rhino XYZ (not serial tool-approach remap).
                var box = new Box(
                    FrameConversion.ToPlanePlate(obj.Pose),
                    new Interval(-obj.ExtentX, obj.ExtentX),
                    new Interval(-obj.ExtentY, obj.ExtentY),
                    new Interval(-obj.ExtentZ, obj.ExtentZ));
                return Mesh.CreateFromBox(box, 1, 1, 1);
            case CollisionShape.Capsule:
                return CapsuleMesh(obj);
            case CollisionShape.Mesh:
                return RawMesh(obj.MeshVertices, obj.MeshIndices);
            case CollisionShape.Plane:
            {
                // Motus local +X = free normal; ToPlane recovers Rhino Z = Motus X.
                var pl = FrameConversion.ToPlane(obj.Pose);
                var slab = new Box(
                    pl,
                    new Interval(-1, 1),
                    new Interval(-1, 1),
                    new Interval(-0.002, 0));
                return Mesh.CreateFromBox(slab, 1, 1, 1);
            }
            default:
                return null;
        }
    }

    private static Mesh? CapsuleMesh(CollisionObject capsule)
    {
        var radius = capsule.ExtentX;
        var halfLength = capsule.ExtentY;
        if (radius <= 0 || halfLength <= 0) return null;
        // Motus Capsule is local +Z (URDF cylinder); ToPlanePlate keeps Motus Z → Rhino Z.
        var plane = FrameConversion.ToPlanePlate(capsule.Pose);
        var axis = plane.ZAxis;
        if (!axis.Unitize()) return null;

        var lineFrom = plane.Origin - axis * halfLength;
        var lineTo = plane.Origin + axis * halfLength;
        var body = CylinderMesh(lineFrom, lineTo, radius);

        // Short URDF cylinders (free-flyer rotors: R=55 mm, L=8 mm) must not grow sphere caps —
        // those turn a disc into a blob. Draw the cylinder only when 2h << R.
        if (halfLength < radius * 0.5)
            return body;

        var mesh = new Mesh();
        if (body is not null) mesh.Append(body);
        var capA = Mesh.CreateFromSphere(new Sphere(lineFrom, radius), 12, 8);
        var capB = Mesh.CreateFromSphere(new Sphere(lineTo, radius), 12, 8);
        if (capA is not null) mesh.Append(capA);
        if (capB is not null) mesh.Append(capB);
        mesh.Normals.ComputeNormals();
        mesh.Compact();
        return mesh;
    }

    private static Mesh? RawMesh(IReadOnlyList<double[]>? vertices, IReadOnlyList<int>? indices)
    {
        if (vertices is null || indices is null || vertices.Count == 0 || indices.Count < 3) return null;
        var mesh = new Mesh();
        foreach (var v in vertices)
            mesh.Vertices.Add(v[0], v[1], v[2]);
        for (var i = 0; i + 2 < indices.Count; i += 3)
            mesh.Faces.AddFace(indices[i], indices[i + 1], indices[i + 2]);
        mesh.Normals.ComputeNormals();
        mesh.Compact();
        return mesh;
    }
}
