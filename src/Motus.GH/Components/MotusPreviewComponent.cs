using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;
using Grasshopper.Kernel.Types;
using GH_IO.Serialization;
using Motus.Core;
using Motus.Geometry;
using Motus.GH;
using Motus.GH.Data;
using Motus.GH.Params;
using Motus.GH.UI;
using Motus.GH.Planning;
using Motus.GH.Preview;
using Motus.GH.Rhino;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;
using System.Collections.Generic;
using System.Drawing;
using System.Windows.Forms;

namespace Motus.GH.Components;

public sealed class MotusPreviewComponent : MotusComponentBase, IGH_VariableParameterComponent
{
    private const int CustomColorsParamIndex = 4;
    private const int CoreOutputCount = 6;

    private static readonly Color PathColor = Color.FromArgb(180, 255, 255, 255);
    private static readonly Color InvalidColor = Color.FromArgb(220, 220, 60, 60);
    private static readonly Color ContactColor = Color.FromArgb(220, 80, 200, 120);

    private PreviewColorMode _colorMode = PreviewColorMode.Urdf;
    private bool _showCustomColors;
    private bool _showDebugOutputs;
    private List<Color> _customColors = [];
    private IReadOnlyList<Color?>? _drawMeshColors;

    private Trajectory? _trajectory;
    private TrajectoryGoo? _trajGoo;
    private Trajectory? _previewTrajectory;
    private DateTime _playStartUtc;
    private double _playStartPosition;
    private bool _playing;
    private System.Windows.Forms.Timer? _playTimer;
    private double _position;
    private int _index;
    private bool _showStart;
    private bool _lastBuiltShowStart;
    private bool _suppressScrubInput;
    private Trajectory? _staticsFor;
    private global::Rhino.Geometry.Curve? _tcpCurve;
    private List<global::Rhino.Geometry.Line> _invalidSegments = new();
    private List<Circle> _contactCircles = [];
    private List<Mesh> _currentMeshes = new();
    private List<Mesh> _startMeshes = new();
    private List<Mesh> _obstacleMeshes = new();
    private List<Mesh> _sequenceMeshes = new();
    // Draw immutable local meshes with world transforms during Play to avoid
    // invalidating mesh display buffers on every timer tick.
    private Transform[]? _playWorldTransforms;
    private readonly Dictionary<string, Mesh> _sceneMeshesCache = new(StringComparer.Ordinal);
    private int _cachedSceneFp;
    private readonly Dictionary<(int Span, int Body), Mesh> _releasedMeshesCache = new();
    private int _cachedReleasedSpansFp;
    private readonly Dictionary<string, Mesh> _attachedLocalCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly List<Mesh> _activeAttachedMeshes = new();
    private readonly List<Transform> _activeAttachedLast = new();
    private readonly List<string> _activeAttachedNames = new();
    private CollisionScene? _collisionScene;
    private Plane _previewTcp = Plane.Unset;
    private bool _showTcp;
    private bool _showPath = true;
    private KinematicsPreview.PreviewMeshCache? _meshCache;
    private (int linkCount, string? toolName, int jointCount, int capCount, long treeFp, int bindingCount, int homeFp) _cacheSig;
    private StewartPlatform? _playStewart;
    private RobotContext _previewCtx;
    private List<TrajectoryPoint> _previewPoints = [];
    private readonly Dictionary<(Color Color, float Transparency), DisplayMaterial> _materialCache = new();

    public MotusPreviewComponent()
        : base("Motus Preview", "Preview", "Animated FK preview; wire Motus Scrub or click Play/Stop", "Preview", "eye") { }

    protected override IReadOnlyList<string> AiKeywords { get; } =
    [
        "Wire: Motus Plan Tr",
        "Wire: optional Motus Scrub to P for scrubbing",
        "Note: Play/Stop on component; not a controller",
    ];

    public override void CreateAttributes() =>
        m_attributes = new ButtonAttributes(this, () => _playing ? "\u25A0 Stop" : "\u25B6 Play", () => _playing, TogglePlayback);

    protected override void RegisterInputParams(GH_InputParamManager p)
    {
        p.AddParameter(new Param_MotusTrajectory(), "Trajectory", "Tr", "Motus trajectory from Motus Plan (list concatenates sequential goals)", GH_ParamAccess.list);
        p.AddBooleanParameter("ShowStart", "SS", "Also preview the trajectory start pose as a ghost", GH_ParamAccess.item, false);
        p.AddNumberParameter("Position", "P", "Optional normalized playback position 0–1 (Motus Scrub); pauses Play when changed", GH_ParamAccess.item);
        p[p.ParamCount - 1].Optional = true;
        p.AddParameter(new Param_MotusCollisionScene(), "Scene", "Sc", "Optional collision scene — attach-aware obstacle preview when trajectory carries AttachSpans", GH_ParamAccess.list);
        p[p.ParamCount - 1].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager p)
    {
        p.AddMeshParameter("Meshes", "M", "Link meshes at the current frame", GH_ParamAccess.list);
        p.AddLineParameter("Links", "L", "Link lines at the current frame", GH_ParamAccess.list);
        p.AddCurveParameter("TCP Path", "Path", "Full TCP polyline via FK", GH_ParamAccess.item);
        p.AddParameter(new Param_MotusJointState(), "State", "Js", "Joint state at the current frame", GH_ParamAccess.item);
        p.AddNumberParameter("Time", "Tm", "Elapsed trajectory time at current frame (seconds)", GH_ParamAccess.item);
        p.AddPlaneParameter("Plane", "Pl", "TCP plane at the current frame. Viewport preview is hidden.", GH_ParamAccess.item);
        HidePlanePreview();
    }

    public override void AddedToDocument(GH_Document doc)
    {
        base.AddedToDocument(doc);
        TrajectoryMerge.EnsureListAccess(this, 0);
        TrajectoryMerge.EnsureListAccess(this, 3);
        EnsurePlaneOutput();
        HidePlanePreview();
        EnsureCustomColorsParam();
        EnsureDebugOutputs();
    }

    public override void AppendAdditionalMenuItems(ToolStripDropDown menu)
    {
        Menu_AppendSeparator(menu);
        Menu_AppendItem(menu, "Override colours", (_, _) => SetColorMode(PreviewColorMode.Override), true, _colorMode == PreviewColorMode.Override);
        Menu_AppendItem(menu, "URDF colours", (_, _) => SetColorMode(PreviewColorMode.Urdf), true, _colorMode == PreviewColorMode.Urdf);
        Menu_AppendItem(menu, "Custom colours", (_, _) => SetColorMode(PreviewColorMode.Custom), true, _colorMode == PreviewColorMode.Custom);
        Menu_AppendSeparator(menu);
        Menu_AppendItem(menu, "Show custom colours input", (_, _) => ToggleCustomColorsInput(), true, _showCustomColors);
        Menu_AppendItem(menu, "Show debug outputs", (_, _) => ToggleDebugOutputs(), true, _showDebugOutputs);
        Menu_AppendItem(menu, "Show path", (_, _) => ToggleShowPath(), true, _showPath);
        Menu_AppendItem(menu, "Show TCP", (_, _) => ToggleShowTcp(), true, _showTcp);
        base.AppendAdditionalMenuItems(menu);
    }

    public bool CanInsertParameter(GH_ParameterSide side, int index)
    {
        if (side == GH_ParameterSide.Input)
            return index == CustomColorsParamIndex && Params.Input.Count == CustomColorsParamIndex;
        if (side == GH_ParameterSide.Output)
            return index >= CoreOutputCount;
        return false;
    }

    public bool CanRemoveParameter(GH_ParameterSide side, int index)
    {
        if (side == GH_ParameterSide.Input)
            return index == CustomColorsParamIndex && Params.Input.Count > CustomColorsParamIndex;
        if (side == GH_ParameterSide.Output)
            return index >= CoreOutputCount;
        return false;
    }

    public IGH_Param CreateParameter(GH_ParameterSide side, int index)
    {
        if (side == GH_ParameterSide.Input)
        {
            return new Param_Colour
            {
                Name = "Custom Colours",
                NickName = "C",
                Description = "One colour per preview mesh slot (same order as Meshes output)",
                Access = GH_ParamAccess.list,
                Optional = true
            };
        }

        return new Param_Integer
        {
            Name = "Index",
            NickName = "I",
            Description = "Current waypoint index (0-based)",
            Access = GH_ParamAccess.item
        };
    }

    public bool DestroyParameter(GH_ParameterSide side, int index) =>
        (side == GH_ParameterSide.Input && index == CustomColorsParamIndex) ||
        (side == GH_ParameterSide.Output && index >= CoreOutputCount);

    public void VariableParameterMaintenance()
    {
        _showCustomColors = Params.Input.Count > CustomColorsParamIndex;
        _showDebugOutputs = Params.Output.Count > CoreOutputCount;
    }

    public override BoundingBox ClippingBox
    {
        get
        {
            var bb = BoundingBox.Empty;
            if (_playWorldTransforms is { } poses && _meshCache is { } cache)
            {
                for (var i = 0; i < poses.Length; i++)
                {
                    var bounds = cache.LocalMeshAt(i).GetBoundingBox(false);
                    bounds.Transform(poses[i]);
                    bb.Union(bounds);
                }
            }
            else
            {
                foreach (var mesh in _currentMeshes)
                    bb.Union(mesh.GetBoundingBox(false));
            }
            if (_showStart)
            {
                foreach (var mesh in _startMeshes)
                    bb.Union(mesh.GetBoundingBox(false));
            }
            if (_showPath && _tcpCurve is not null)
                bb.Union(_tcpCurve.GetBoundingBox(false));
            if (_previewTcp.IsValid)
                bb.Union(_previewTcp.Origin);
            foreach (var c in _contactCircles)
                bb.Union(c.BoundingBox);
            foreach (var mesh in _obstacleMeshes)
                bb.Union(mesh.GetBoundingBox(false));
            foreach (var mesh in _sequenceMeshes)
                bb.Union(mesh.GetBoundingBox(false));
            return bb.IsValid ? bb : BoundingBox.Unset;
        }
    }

    public override void DrawViewportMeshes(IGH_PreviewArgs args)
    {
        if (Locked) return;
        DrawColoredMeshes(args, _currentMeshes, isStartGhost: false, _playWorldTransforms);
        DrawColoredMeshes(args, _sequenceMeshes, isStartGhost: false);
        if (_showStart)
            DrawColoredMeshes(args, _startMeshes, isStartGhost: true);
        CollisionViewportPreview.DrawMeshes(args, _obstacleMeshes);
    }

    public override void DrawViewportWires(IGH_PreviewArgs args)
    {
        if (Locked) return;
        if (_showPath && _tcpCurve is not null)
            args.Display.DrawCurve(_tcpCurve, PathColor, 2);
        foreach (var line in _invalidSegments)
            args.Display.DrawLine(line, InvalidColor, 3);
        foreach (var c in _contactCircles)
            args.Display.DrawCircle(c, ContactColor, 2);
        if (_showTcp)
            RobotViewportPreview.DrawTcp(args, _previewTcp);
    }

    public override bool Write(GH_IWriter writer)
    {
        writer.SetBoolean("ShowStart", _showStart);
        writer.SetDouble("Position", _position);
        writer.SetInt32("ColorMode", (int)_colorMode);
        writer.SetBoolean("ShowCustomColors", _showCustomColors);
        writer.SetBoolean("ShowDebugOutputs", _showDebugOutputs);
        writer.SetBoolean("ShowTcp", _showTcp);
        writer.SetBoolean("ShowPath", _showPath);
        return base.Write(writer);
    }

    public override bool Read(GH_IReader reader)
    {
        if (reader.ItemExists("ShowStart"))
            _showStart = reader.GetBoolean("ShowStart");
        if (reader.ItemExists("Position"))
            _position = Math.Clamp(reader.GetDouble("Position"), 0, 1);
        if (reader.ItemExists("ColorMode"))
            _colorMode = (PreviewColorMode)reader.GetInt32("ColorMode");
        if (reader.ItemExists("ShowCustomColors"))
            _showCustomColors = reader.GetBoolean("ShowCustomColors");
        if (reader.ItemExists("ShowDebugOutputs"))
            _showDebugOutputs = reader.GetBoolean("ShowDebugOutputs");
        if (reader.ItemExists("ShowTcp"))
            _showTcp = reader.GetBoolean("ShowTcp");
        _showPath = !reader.ItemExists("ShowPath") || reader.GetBoolean("ShowPath");
        // Migrate older documents that always had debug outputs.
        if (HasDebugOutput())
            _showDebugOutputs = true;
        var ok = base.Read(reader);
        HidePlanePreview();
        return ok;
    }

    protected override void ReleasePreviewResources()
    {
        StopPlayTimer();
        _playTimer?.Dispose();
        _playTimer = null;
        _playing = false;
        DisposePreviewGeometry();
        ClearMaterials();
        _trajectory = null;
        _trajGoo = null;
        _previewTrajectory = null;
        _staticsFor = null;
        _previewPoints.Clear();
        _previewCtx = default;
        _playStewart = null;
        _collisionScene = null;
        _drawMeshColors = null;
        _customColors.Clear();
        _invalidSegments.Clear();
        _contactCircles.Clear();
        _previewTcp = Plane.Unset;
        _lastBuiltShowStart = false;
    }

    private void ClearMaterials()
    {
        foreach (var material in _materialCache.Values) material.Dispose();
        _materialCache.Clear();
    }

    private void SetColorMode(PreviewColorMode mode)
    {
        _colorMode = mode;
        ExpireSolution(true);
    }

    private void ToggleCustomColorsInput()
    {
        _showCustomColors = !_showCustomColors;
        if (_showCustomColors)
            EnsureCustomColorsParam();
        else if (Params.Input.Count > CustomColorsParamIndex)
            Params.UnregisterInputParameter(Params.Input[CustomColorsParamIndex]);
        Params.OnParametersChanged();
        ExpireSolution(true);
    }

    private void ToggleDebugOutputs()
    {
        _showDebugOutputs = !_showDebugOutputs;
        EnsureDebugOutputs();
        ExpireSolution(true);
    }

    private void ToggleShowPath()
    {
        RecordUndoEvent("Show path");
        _showPath = !_showPath;
        RedrawPlayFrame();
    }

    private void ToggleShowTcp()
    {
        RecordUndoEvent("Show TCP");
        _showTcp = !_showTcp;
        ExpireSolution(true);
    }

    private void UpdatePreviewTcp(RobotContext ctx, JointState state, Frame? dynamicBase)
    {
        BaseFrame? baseF = dynamicBase is { } db ? new BaseFrame(db) : ctx.Base;
        _previewTcp = KinematicsPreview.TcpPlane(
            ctx.EffectiveModel, state, ctx.Chain, baseF, ctx.Tool, ctx.Stewart);
    }

    private void EnsurePlaneOutput()
    {
        if (OutputIndexOf("Plane") >= 0) return;
        var plane = new Param_Plane
        {
            Name = "Plane",
            NickName = "Pl",
            Description = "TCP plane at the current frame. Viewport preview is hidden.",
            Access = GH_ParamAccess.item
        };
        if (plane is IGH_PreviewObject preview)
            preview.Hidden = true;
        Params.RegisterOutputParam(plane, Math.Min(CoreOutputCount - 1, Params.Output.Count));
    }

    /// <summary>A GH plane preview covers the robot. Motus Preview draws the TCP itself.</summary>
    private void HidePlanePreview()
    {
        var idx = OutputIndexOf("Plane");
        if (idx >= 0 && Params.Output[idx] is IGH_PreviewObject preview)
            preview.Hidden = true;
    }

    private bool HasDebugOutput()
    {
        for (var i = 0; i < Params.Output.Count; i++)
        {
            var name = Params.Output[i].Name;
            if (name is "Index" or "Invalid" or "ToolState" or "Width")
                return true;
        }
        return false;
    }

    private void EnsureCustomColorsParam()
    {
        if (!_showCustomColors || Params.Input.Count > CustomColorsParamIndex) return;
        Params.RegisterInputParam(CreateParameter(GH_ParameterSide.Input, CustomColorsParamIndex), CustomColorsParamIndex);
    }

    private void EnsureDebugOutputs()
    {
        void Ensure(string name, Func<IGH_Param> factory)
        {
            var idx = OutputIndexOf(name);
            if (_showDebugOutputs && idx < 0)
                Params.RegisterOutputParam(factory());
            else if (!_showDebugOutputs && idx >= 0)
                Params.UnregisterOutputParameter(Params.Output[idx]);
        }

        Ensure("Index", () => new Param_Integer
        {
            Name = "Index",
            NickName = "I",
            Description = "Current waypoint index (0-based)",
            Access = GH_ParamAccess.item
        });
        Ensure("Invalid", () => new Param_Line
        {
            Name = "Invalid",
            NickName = "X",
            Description = "Invalid TCP segments (joint/velocity/acceleration limits)",
            Access = GH_ParamAccess.list
        });
        Ensure("ToolState", () => new Param_GenericObject
        {
            Name = "ToolState",
            NickName = "Ts",
            Description = "Tool state at the current frame",
            Access = GH_ParamAccess.item,
            Optional = true
        });
        Ensure("Width", () => new Param_Number
        {
            Name = "Width",
            NickName = "W",
            Description = "Gripper width (m) at playhead when present",
            Access = GH_ParamAccess.item,
            Optional = true
        });
        Params.OnParametersChanged();
        VariableParameterMaintenance();
    }

    private int OutputIndexOf(string name)
    {
        for (var i = 0; i < Params.Output.Count; i++)
        {
            if (string.Equals(Params.Output[i].Name, name, StringComparison.Ordinal))
                return i;
        }
        return -1;
    }

    private void DrawColoredMeshes(IGH_PreviewArgs args, IReadOnlyList<Mesh> meshes, bool isStartGhost, Transform[]? poses = null)
    {
        var transparency = isStartGhost ? PreviewColorResolver.StartTransparency : PreviewColorResolver.CurrentTransparency;
        for (var i = 0; i < (poses?.Length ?? meshes.Count); i++)
        {
            Color color;
            // Baked URDF/Stewart colours only when mode is Urdf — Override must win.
            if (_colorMode == PreviewColorMode.Urdf
                && _drawMeshColors is { Count: > 0 }
                && i < _drawMeshColors.Count
                && _drawMeshColors[i] is { } baked)
            {
                color = isStartGhost
                    ? Color.FromArgb((int)(PreviewColorResolver.StartTransparency * 255), baked)
                    : baked;
            }
            else
            {
                color = PreviewColorResolver.Resolve(i, _colorMode, _drawMeshColors, _customColors, isStartGhost);
            }
            var material = MaterialFor(color, transparency);
            if (poses is not null && _meshCache is { } cache)
            {
                args.Display.PushModelTransform(poses[i]);
                try { args.Display.DrawMeshShaded(cache.LocalMeshAt(i), material); }
                finally { args.Display.PopModelTransform(); }
            }
            else
                args.Display.DrawMeshShaded(meshes[i], material);
        }
    }

    private DisplayMaterial MaterialFor(Color color, float transparency)
    {
        var key = (color, transparency);
        if (!_materialCache.TryGetValue(key, out var mat))
        {
            // Colour sliders can otherwise retain a native material for every value visited.
            if (_materialCache.Count >= 128) ClearMaterials();
            mat = new DisplayMaterial(color) { Transparency = transparency };
            _materialCache[key] = mat;
        }
        return mat;
    }

    private void TogglePlayback()
    {
        if (_playing)
        {
            StopPlayTimer();
            _playing = false;
            LogMemDiagIfEnabled("Play stop");
            if (TryGetWiredScrub(out var scrubStop))
                scrubStop.ClearPlayheadDisplay();
        }
        else if (_trajectory?.Points.Count > 0)
        {
            _position = 0;
            _playing = true;
            _playStartPosition = 0;
            _playStartUtc = DateTime.UtcNow;
            LogMemDiagIfEnabled("Play start");
            // Silent scrub move — never expire from inside the Play mouse-up handler.
            SyncScrubSlider(0, expireDownstream: false);
            StartPlayTimer();
        }

        // Defer solve out of the canvas MouseUp stack (re-entrant NewSolution crashes Rhino).
        var doc = OnPingDocument();
        if (doc is not null)
            doc.ScheduleSolution(1, _ => ExpireSolution(false));
        else
            ExpireSolution(false);
    }

    private void StartPlayTimer()
    {
        _playTimer ??= new System.Windows.Forms.Timer { Interval = 33 };
        _playTimer.Tick -= OnPlayTimerTick;
        _playTimer.Tick += OnPlayTimerTick;
        if (!_playTimer.Enabled)
            _playTimer.Start();
    }

    private void StopPlayTimer()
    {
        _playWorldTransforms = null;
        if (_playTimer is null) return;
        _playTimer.Stop();
        _playTimer.Tick -= OnPlayTimerTick;
    }

    /// <summary>
    /// Play frames on a UI timer — no ScheduleSolution. Document solves freeze the canvas
    /// while wall-clock advances, so the old path jumped straight to the final pose.
    /// </summary>
    private void OnPlayTimerTick(object? sender, EventArgs e)
    {
        if (!_playing || _trajectory is null || _previewPoints.Count == 0)
        {
            StopPlayTimer();
            return;
        }
        LogMemDiagIfEnabled(null);

        ResolveFrame(out var state, out var elapsed, out _, out var toolState);
        Frame? dynamicBase = null;
        if (_trajGoo?.BasePath is { Count: > 0 } bp)
            dynamicBase = BasePathSampler.AtTime(bp, PreviewTrajectory(), elapsed);
        else if (_trajectory is not null && TrajectorySampler.AtTimeBaseFrame(_trajectory, elapsed) is { } bf)
            dynamicBase = bf.Frame;
        var duration = _trajectory!.DurationSeconds;
        if (_trajGoo?.SequenceAgents is { Count: > 0 } agents)
        {
            RebuildSequenceMeshes(agents, elapsed);
            _playWorldTransforms = null;
        }
        if (elapsed >= duration - 1e-6)
        {
            // ponytail: snap to exact end so the last frame is not skipped by timer jitter
            StopPlayTimer();
            _playing = false;
            _position = duration > 0 ? 1 : 0;
            ResolveFrame(out state, out _, out _, out toolState);
            if (_trajGoo?.BasePath is { Count: > 0 } bp2)
                dynamicBase = BasePathSampler.AtTime(bp2, PreviewTrajectory(), duration);
            else if (TrajectorySampler.AtTimeBaseFrame(_trajectory, duration) is { } bfEnd)
                dynamicBase = bfEnd.Frame;
            if (_trajGoo?.SequenceAgents is { Count: > 0 } agentsEnd)
                RebuildSequenceMeshes(agentsEnd, duration);
            if (_meshCache is not null && _currentMeshes.Count > 0)
                _meshCache.UpdateMeshes(state, _currentMeshes, toolState, dynamicBase);
            _playWorldTransforms = null;
            RefreshContactCircles(_previewCtx, state, dynamicBase);
            UpdatePreviewTcp(_previewCtx, state, dynamicBase);
            RefreshObstacleMeshes(_previewCtx, state, duration, dynamicBase);
            if (TryGetWiredScrub(out var scrubEnd))
                scrubEnd.ClearPlayheadDisplay();
            SyncScrubSlider(_position, expireDownstream: false);
            RedrawPlayFrame();
            ExpireSolution(false);
            return;
        }

        if (_meshCache is null)
        {
            if (_playStewart is not null)
            {
                var stewartPrev = KinematicsPreview.StewartPreview(_playStewart, state);
                ReplaceMeshes(ref _currentMeshes, stewartPrev.Meshes.ToList());
                _drawMeshColors = stewartPrev.Colors.Select(c => (Color?)c).ToArray();
                UpdatePreviewTcp(_previewCtx, state, dynamicBase);
                RefreshObstacleMeshes(_previewCtx, state, elapsed, dynamicBase);
                SyncPlayheadDisplay();
                RedrawPlayFrame();
                return;
            }

            SyncScrubSlider(_position, expireDownstream: false);
            var doc = OnPingDocument();
            if (doc is not null)
                doc.ScheduleSolution(1, _ => ExpireSolution(false));
            else
                ExpireSolution(false);
            return;
        }

        _playWorldTransforms = _meshCache.ComputeWorldTransforms(_playWorldTransforms, state, toolState, dynamicBase);
        RefreshContactCircles(_previewCtx, state, dynamicBase);
        UpdatePreviewTcp(_previewCtx, state, dynamicBase);
        RefreshObstacleMeshes(_previewCtx, state, elapsed, dynamicBase);
        SyncPlayheadDisplay();
        RedrawPlayFrame();
    }

    private void EnsureMeshCache(
        RobotContext ctx,
        RobotCollisionModel? previewGeometry,
        ToolCapabilities? toolCapabilities,
        IReadOnlyList<ToolDriverBinding>? toolBindings = null)
    {
        if (previewGeometry is null)
        {
            _meshCache?.Dispose();
            _meshCache = null;
            _drawMeshColors = null;
            return;
        }

        // Include binding identity (not just count) so Cap/Bd edits rebuild the cache.
        var bdSig = 0;
        if (toolBindings is { Count: > 0 })
        {
            foreach (var b in toolBindings)
                bdSig = HashCode.Combine(bdSig, b.Parameter, b.DriverJoint, b.OpenValue, b.ClosedDriverValue);
        }

        var homeFp = 0;
        if (ctx.TreeDriverHome is { Positions: var homePos })
        {
            homeFp = homePos.Length;
            foreach (var v in homePos)
                homeFp = HashCode.Combine(homeFp, v);
        }

        var sig = (previewGeometry.Links.Count, previewGeometry.ToolGeometry?.Name, ctx.Chain?.Joints.Length ?? 0, toolCapabilities?.Parameters.Count ?? 0, ctx.Tree?.Fingerprint ?? 0, bdSig, homeFp);
        if (_meshCache is not null && sig == _cacheSig)
        {
            _drawMeshColors = _meshCache.MeshColors ??
                              PreviewColorResolver.AlignMeshColors(previewGeometry, ctx.PreviewMeshColors);
            return;
        }

        _cacheSig = sig;
        _meshCache?.Dispose();
        DisposeMeshes(_currentMeshes);
        DisposeMeshes(_startMeshes);
        _lastBuiltShowStart = false;
        _meshCache = KinematicsPreview.PreviewMeshCache.TryCreate(
            ctx.EffectiveModel,
            previewGeometry,
            ctx.Chain,
            ctx.Base,
            ctx.Tool,
            toolCapabilities,
            ctx.PreviewMeshColors,
            ctx.Tree,
            ctx.Model.JointNames,
            toolBindings,
            ctx.TreeDriverHome);
        _drawMeshColors = _meshCache?.MeshColors ??
                          PreviewColorResolver.AlignMeshColors(previewGeometry, ctx.PreviewMeshColors);
    }

    protected override void SolveInstance(IGH_DataAccess da)
    {
        _playWorldTransforms = null;
        if (!TrajectoryMerge.TryResolve(da, 0, this, GH_RuntimeMessageLevel.Remark, TrajectoryMerge.Use.Preview, out var trajGoo))
        {
            ReleasePreviewResources();
            return;
        }
        var t = trajGoo.Value!;
        var ctx = trajGoo.Context();
        _previewCtx = ctx;
        _playStewart = ctx.Stewart;
        var previewGeometry = RobotPreviewGeometry.ForViewport(
            ctx.PreviewGeometry ?? ctx.EffectiveModel.CollisionModel,
            trajGoo.ToolSnapshot);
        EnsureMeshCache(ctx, previewGeometry, trajGoo.ToolCapabilitiesSnapshot, trajGoo.ToolSnapshot?.Bindings);
        ReadCustomColors(da);

        if (_colorMode == PreviewColorMode.Custom && _customColors.Count == 0)
        {
            AddRuntimeMessage(
                GH_RuntimeMessageLevel.Remark,
                "Custom colours mode: wire a colour list (Meshes order) or switch to Override.");
        }

        var trajectoryChanged = !SameTrajectoryContent(_trajectory, t);
        if (trajectoryChanged)
        {
            StopPlayTimer();
            _playing = false;
            _position = 0;
            _staticsFor = null;
            _suppressScrubInput = true;
            InvalidateReleasedMeshCache();
            if (TryGetWiredScrub(out var wiredScrub))
            {
                wiredScrub.ClearPlayheadDisplay();
                wiredScrub.InvalidateTimelineCache();
            }
        }
        _trajectory = t;
        _trajGoo = trajGoo;
        _collisionScene = null;
        if (Params.Input.Count > 3)
        {
            TrajectoryMerge.EnsureListAccess(this, 3);
            var sceneGoos = new List<CollisionSceneGoo>();
            if (da.GetDataList(3, sceneGoos) && sceneGoos.Count > 0)
            {
                // Merge if multiple scenes are wired (common mistake: plan+preview ColScenes).
                var objs = new List<CollisionObject>();
                foreach (var goo in sceneGoos)
                {
                    if (goo?.Value is null) continue;
                    objs.AddRange(goo.Value.Objects);
                }

                _collisionScene = objs.Count > 0 ? new CollisionScene(objs) : null;
            }
        }

        if (t.Points.Count == 0)
        {
            ReleasePreviewResources();
            ExpirePreview(true);
            AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "Trajectory has no points.");
            return;
        }
        da.GetData(1, ref _showStart);
        if (trajectoryChanged)
            SyncScrubSlider(0);
        else
            ApplyScrubInput(da);

        if (_suppressScrubInput)
        {
            _position = 0;
            _suppressScrubInput = false;
        }
        if (t.Robot.Preset.AxisCount != ctx.Model.Preset.AxisCount)
        {
            AddRuntimeMessage(
                GH_RuntimeMessageLevel.Warning,
                $"Trajectory axis count ({t.Robot.Preset.AxisCount}) differs from preview robot axis count ({ctx.Model.Preset.AxisCount}).");
        }
        if (ctx.Tree is not null
            && ctx.Tree.DriverCount > ctx.Model.Preset.AxisCount
            && ctx.TreeDriverHome is null)
        {
            AddRuntimeMessage(
                GH_RuntimeMessageLevel.Warning,
                $"Tree has {ctx.Tree.DriverCount} drivers but trajectory has {ctx.Model.Preset.AxisCount} axes and TreeDriverHome is missing — TreeFK preview needs full driver home on the robot source.");
        }
        var previewPoints = BuildPreviewPoints(t, ctx.Model, out _);
        _previewPoints = previewPoints;
        _previewTrajectory = new Trajectory(ctx.Model, previewPoints);
        ResolveFrame(out var state, out var timeSeconds, out _index, out var toolState);
        Frame? dynamicBase = null;
        if (_trajGoo?.SequenceAgents is { Count: > 0 } agents)
        {
            RebuildSequenceMeshes(agents, timeSeconds);
            _playWorldTransforms = null; // multi-agent: skip play transform fast-path
            var last = agents[^1];
            var lastTraj = last.Goo.Value;
            if (lastTraj is not null)
            {
                var local = timeSeconds - last.StartSeconds;
                if (local < 0) local = 0;
                var lastDur = last.EndSeconds - last.StartSeconds;
                if (local > lastDur) local = lastDur;
                if (last.Goo.BasePath is { Count: > 0 } bpLast)
                    dynamicBase = BasePathSampler.AtTime(bpLast, lastTraj, local);
                else if (TrajectorySampler.AtTimeBaseFrame(lastTraj, local) is { } bfLast)
                    dynamicBase = bfLast.Frame;
            }
        }
        else
        {
            DisposeMeshes(_sequenceMeshes);
            if (_trajGoo?.BasePath is { Count: > 0 } bp)
                dynamicBase = BasePathSampler.AtTime(bp, PreviewTrajectory(), timeSeconds);
            else if (TrajectorySampler.AtTimeBaseFrame(_trajectory, timeSeconds) is { } bf)
                dynamicBase = bf.Frame;
        }

        // Concatenate() allocates a new Trajectory each solve — compare content, not reference.
        var staticsDirty = trajectoryChanged || _staticsFor is null;
        if (staticsDirty)
        {
            _tcpCurve?.Dispose();
            if (_trajGoo?.BasePath is { Count: >= 2 } bodyPath)
            {
                var pts = bodyPath.Select(f => KinematicsPreview.ToPoint(f)).ToList();
                _tcpCurve = new Polyline(pts).ToNurbsCurve();
            }
            else
            {
                var pl = KinematicsPreview.TcpPath(
                    ctx.EffectiveModel, previewPoints.Select(p => p.JointState), ctx.Chain, ctx.Base, ctx.Tool, ctx.Stewart);
                _tcpCurve = pl.Count >= 2 ? pl.ToNurbsCurve() : null;
            }
            KinematicsPreview.TrajectorySegments(
                ctx.EffectiveModel,
                PreviewTrajectory(),
                new TrajectoryValidationOptions(),
                out _,
                out var invalid,
                ctx.Chain,
                ctx.Base,
                ctx.Tool);
            _invalidSegments = invalid;
            _staticsFor = t;
        }

        if (staticsDirty || _showStart != _lastBuiltShowStart)
        {
            if (_showStart && _meshCache is not null && previewPoints.Count > 0)
                ReplaceMeshes(ref _startMeshes, _meshCache.MeshesFor(previewPoints[0].JointState, previewPoints[0].ToolState));
            else
                DisposeMeshes(_startMeshes);
            _lastBuiltShowStart = _showStart;
        }
        if (_meshCache is not null)
        {
            try
            {
                // Always update in place — MeshesFor duplicates every link mesh on idle solves.
                if (_currentMeshes.Count == 0)
                    _currentMeshes = _meshCache.MeshesFor(state, toolState, dynamicBase);
                else
                    _meshCache.UpdateMeshes(state, _currentMeshes, toolState, dynamicBase);
            }
            catch (InvalidOperationException ex)
            {
                AddRuntimeMessage(GH_RuntimeMessageLevel.Error, ex.Message);
                DisposeMeshes(_currentMeshes);
            }
        }
        else if (ctx.Stewart is not null)
        {
            var stewartPrev = KinematicsPreview.StewartPreview(ctx.Stewart, state);
            ReplaceMeshes(ref _currentMeshes, stewartPrev.Meshes.ToList());
            _drawMeshColors = stewartPrev.Colors.Select(c => (Color?)c).ToArray();
        }
        else
        {
            ReplaceMeshes(ref _currentMeshes, KinematicsPreview.LinkMeshes(ctx.EffectiveModel, state, previewGeometry, ctx.Chain, ctx.Base, ctx.Tool).ToList());
            _drawMeshColors = PreviewColorResolver.AlignMeshColors(previewGeometry!, ctx.PreviewMeshColors);
        }

        RefreshContactCircles(ctx, state, dynamicBase);
        UpdatePreviewTcp(ctx, state, dynamicBase);
        RefreshObstacleMeshes(ctx, state, timeSeconds, dynamicBase);

        if (_playing)
        {
            StartPlayTimer();
            SyncPlayheadDisplay();
            RedrawPlayFrame();
            return;
        }
        if (IsScrubDragging())
        {
            RedrawPlayFrame();
            return;
        }
        da.SetDataList(0, CloneMeshesForOutput(_currentMeshes));
        if (ctx.Stewart is not null)
            da.SetDataList(1, KinematicsPreview.StewartLegLines(ctx.Stewart, state).ToList());
        else
            da.SetDataList(1, KinematicsPreview.LinkLines(ctx.EffectiveModel, state, ctx.Chain, ctx.Base, ctx.Tool).ToList());
        da.SetData(2, _tcpCurve);
        da.SetData(3, new JointStateGoo(state));
        da.SetData(4, timeSeconds);
        if (_previewTcp.IsValid)
            da.SetData(5, _previewTcp);
        if (_showDebugOutputs)
        {
            var indexOut = OutputIndexOf("Index");
            var invalidOut = OutputIndexOf("Invalid");
            var toolOut = OutputIndexOf("ToolState");
            var widthOut = OutputIndexOf("Width");
            if (indexOut >= 0) da.SetData(indexOut, _index);
            if (invalidOut >= 0) da.SetDataList(invalidOut, _invalidSegments);
            if (toolOut >= 0 && toolState is not null)
                da.SetData(toolOut, new EndEffectorStateGoo(toolState));
            if (widthOut >= 0)
                da.SetData(widthOut, toolState?.GetValueOrDefault("width"));
        }
        ExpirePreview(true);
    }

    private void RefreshObstacleMeshes(RobotContext ctx, JointState state, double timeSeconds, Frame? soloBase = null)
    {
        _obstacleMeshes.Clear();
        var spansFp = _trajGoo?.AttachSpans is { } allSpans ? AttachSpansFingerprint(allSpans) : 0;
        if (spansFp != _cachedReleasedSpansFp)
        {
            InvalidateReleasedMeshCache();
            _cachedReleasedSpansFp = spansFp;
        }
        var previewTraj = _trajectory is null || _previewPoints.Count == 0
            ? null
            : PreviewTrajectory();

        AttachPreviewSpan? activeSpan = null;
        if (_trajGoo?.AttachSpans is { Count: > 0 } spans)
        {
            foreach (var span in spans)
            {
                if (timeSeconds >= span.StartSeconds - 1e-9 &&
                    (span.ReleaseWorldPose is null || timeSeconds < span.EndSeconds - 1e-9))
                {
                    activeSpan = span;
                    break;
                }
            }
        }

        var hidden = new HashSet<string>(StringComparer.Ordinal);
        var activeBodyNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        var attachedCount = 0;
        // One Play: pose aerial carry with the free-flyer's BaseFrameOverride, not the arm TCP.
        Frame? attachParentBase = null;
        RobotContext attachCtx = ctx;
        JointState attachState = state;
        if (_trajGoo?.SequenceAgents is { Count: > 0 } agents)
        {
            foreach (var agent in agents)
            {
                if (timeSeconds + 1e-9 < agent.StartSeconds || timeSeconds > agent.EndSeconds + 1e-9)
                    continue;
                var traj = agent.Goo.Value;
                if (traj is null) break;
                var local = Math.Clamp(timeSeconds - agent.StartSeconds, 0, agent.EndSeconds - agent.StartSeconds);
                attachCtx = agent.Goo.Context();
                attachState = TrajectorySampler.AtTime(traj, local, out _);
                if (TrajectorySampler.AtTimeBaseFrame(traj, local) is { } bf)
                    attachParentBase = bf.Frame;
                break;
            }
        }
        else if (_trajectory is not null)
        {
            // Reuse the caller's per-frame AtTimeBaseFrame sample when it did NOT come from a
            // mobile BasePath (which would diverge from the obstacle attach frame). Guards the
            // same condition the caller used to derive dynamicBase, keeping semantics identical.
            if (soloBase is not null && _trajGoo?.BasePath is not { Count: > 0 })
                attachParentBase = soloBase;
            else if (TrajectorySampler.AtTimeBaseFrame(_trajectory, timeSeconds) is { } bfSolo)
                attachParentBase = bfSolo.Frame;
        }

        if (activeSpan is not null)
        {
            foreach (var body in activeSpan.Bodies)
            {
                activeBodyNames.Add(body.Name);
                if (body.SourceSceneObjectName is { } sourceName)
                    hidden.Add(sourceName);

                if (!KinematicsPreview.TryAttachedWorldXform(
                        body, attachState, attachCtx.EffectiveModel, attachCtx.Chain, attachCtx.Base, attachCtx.Tool,
                        attachCtx.Tree, attachCtx.Model.JointNames, attachCtx.TreeDriverHome?.Positions, out var world,
                        attachParentBase))
                    continue;
                if (!_attachedLocalCache.TryGetValue(body.Name, out var local))
                {
                    local = KinematicsPreview.CollisionObjectMesh(body.Geometry);
                    if (local is null) continue;
                    _attachedLocalCache[body.Name] = local;
                }

                if (attachedCount == _activeAttachedMeshes.Count)
                {
                    _activeAttachedMeshes.Add(local.DuplicateMesh());
                    _activeAttachedLast.Add(Transform.Unset);
                    _activeAttachedNames.Add(body.Name);
                }
                else if (!string.Equals(_activeAttachedNames[attachedCount], body.Name, StringComparison.OrdinalIgnoreCase))
                {
                    _activeAttachedLast[attachedCount] = Transform.Unset;
                    _activeAttachedNames[attachedCount] = body.Name;
                }

                var last = _activeAttachedLast[attachedCount];
                KinematicsPreview.PoseMesh(_activeAttachedMeshes[attachedCount], local, world, ref last);
                _activeAttachedLast[attachedCount] = last;
                _obstacleMeshes.Add(_activeAttachedMeshes[attachedCount]);
                attachedCount++;
            }
        }
        TrimAttachedWorkingMeshes(attachedCount);

        // Always draw already-detached workpieces at ReleaseWorldPose — including while the
        // next brick is attached (else branch alone made placed bricks vanish mid-cycle).
        if (previewTraj is not null && _trajGoo?.AttachSpans is { Count: > 0 } endedSpans)
        {
            for (var i = 0; i < endedSpans.Count; i++)
            {
                var span = endedSpans[i];
                if (span.ReleaseWorldPose is null || timeSeconds < span.EndSeconds - 1e-9) continue;
                for (var bodyIndex = 0; bodyIndex < span.Bodies.Count; bodyIndex++)
                {
                    var body = span.Bodies[bodyIndex];
                    var cacheKey = (i, bodyIndex);
                    if (activeBodyNames.Contains(body.Name)) continue;
                    if (body.SourceSceneObjectName is { } sourceName)
                        hidden.Add(sourceName);

                    if (!_releasedMeshesCache.TryGetValue(cacheKey, out var mesh))
                    {
                        if (span.ReleaseWorldPose is { } release)
                            mesh = KinematicsPreview.CollisionObjectAtWorldPose(body.Geometry, release);
                        else
                        {
                            var releaseState = TrajectorySampler.AtTime(previewTraj, span.EndSeconds, out _);
                            mesh = KinematicsPreview.AttachedBodyMesh(
                                body, releaseState, ctx.EffectiveModel, ctx.Chain, ctx.Base, ctx.Tool,
                                ctx.Tree, ctx.Model.JointNames, ctx.TreeDriverHome?.Positions);
                        }

                        if (mesh is not null)
                            _releasedMeshesCache[cacheKey] = mesh;
                    }

                    if (mesh is not null)
                        _obstacleMeshes.Add(mesh);
                }
            }
        }

        EnsureSceneMeshesCache();
        if (_collisionScene is not null)
        {
            foreach (var obj in _collisionScene.Objects)
            {
                if (hidden.Contains(obj.Name)) continue;
                if (_sceneMeshesCache.TryGetValue(obj.Name, out var mesh))
                    _obstacleMeshes.Add(mesh);
            }
        }
    }

    private void EnsureSceneMeshesCache()
    {
        var fp = SceneFingerprint(_collisionScene);
        if (fp == _cachedSceneFp && _sceneMeshesCache.Count > 0)
            return;
        if (fp == _cachedSceneFp && _collisionScene is null)
            return;
        DisposeMeshValues(_sceneMeshesCache);
        _cachedSceneFp = fp;
        if (_collisionScene is null) return;
        foreach (var obj in _collisionScene.Objects)
        {
            if (KinematicsPreview.CollisionObjectMesh(obj) is { } mesh)
            {
                if (_sceneMeshesCache.Remove(obj.Name, out var previous)) previous.Dispose();
                _sceneMeshesCache[obj.Name] = mesh;
            }
        }
    }

    private void InvalidateReleasedMeshCache()
    {
        // All attachment meshes belong to this set of spans, including their local templates.
        DisposeMeshValues(_releasedMeshesCache);
        DisposeMeshValues(_attachedLocalCache);
        TrimAttachedWorkingMeshes(0);
        _cachedReleasedSpansFp = 0;
    }

    private void TrimAttachedWorkingMeshes(int keep)
    {
        while (_activeAttachedMeshes.Count > keep)
        {
            var last = _activeAttachedMeshes.Count - 1;
            _activeAttachedMeshes[last].Dispose();
            _activeAttachedMeshes.RemoveAt(last);
            _activeAttachedLast.RemoveAt(last);
            _activeAttachedNames.RemoveAt(last);
        }
    }

    private static int SceneFingerprint(CollisionScene? scene)
    {
        if (scene is null) return 0;
        var hash = new HashCode();
        hash.Add(scene.Objects.Count);
        foreach (var obj in scene.Objects)
        {
            hash.Add(obj.Name, StringComparer.Ordinal);
            hash.Add(obj.ContentHash);
            hash.Add(obj.Pose);
        }
        return hash.ToHashCode();
    }

    private static int AttachSpansFingerprint(IReadOnlyList<AttachPreviewSpan> spans)
    {
        var hash = new HashCode();
        hash.Add(spans.Count);
        foreach (var span in spans)
        {
            hash.Add(span.StartSeconds);
            hash.Add(span.EndSeconds);
            hash.Add(span.Bodies.Count);
            hash.Add(span.ReleaseWorldPose);
            foreach (var body in span.Bodies)
            {
                hash.Add(body.Name, StringComparer.OrdinalIgnoreCase);
                hash.Add(body.Geometry.ContentHash);
                hash.Add(body.Geometry.Pose);
                hash.Add(body.SourceSceneObjectName);
                hash.Add(body.TcpLocalPose);
            }
        }
        return hash.ToHashCode();
    }

    private void DisposePreviewGeometry()
    {
        _obstacleMeshes.Clear();
        DisposeMeshes(_currentMeshes);
        DisposeMeshes(_startMeshes);
        DisposeMeshes(_sequenceMeshes);
        DisposeMeshes(_activeAttachedMeshes);
        _activeAttachedLast.Clear();
        _activeAttachedNames.Clear();
        DisposeMeshValues(_sceneMeshesCache);
        DisposeMeshValues(_attachedLocalCache);
        InvalidateReleasedMeshCache();
        _cachedSceneFp = 0;
        _tcpCurve?.Dispose();
        _tcpCurve = null;
        _meshCache?.Dispose();
        _meshCache = null;
    }

    private static void ReplaceMeshes(ref List<Mesh> target, List<Mesh> next)
    {
        if (!ReferenceEquals(target, next))
            DisposeMeshes(target);
        target = next;
    }

    private static void DisposeMeshes(List<Mesh> meshes)
    {
        foreach (var mesh in meshes)
            mesh.Dispose();
        meshes.Clear();
    }

    /// <summary>
    /// GH VolatileData keeps the Mesh refs from SetDataList; later DisposeMeshes/_meshCache.Dispose
    /// must not kill those. Emit duplicates so Cassis/downstream can read outputs safely.
    /// </summary>
    private static List<Mesh> CloneMeshesForOutput(IReadOnlyList<Mesh> source)
    {
        var list = new List<Mesh>(source.Count);
        foreach (var mesh in source)
        {
            if (mesh is null) continue;
            try
            {
                if (!mesh.IsValid) continue;
                list.Add(mesh.DuplicateMesh());
            }
            catch (ObjectDisposedException)
            {
                // Skip already-disposed (should not happen if we own _currentMeshes alone).
            }
        }
        return list;
    }

    private static void DisposeMeshValues<TKey>(Dictionary<TKey, Mesh> dict) where TKey : notnull
    {
        foreach (var mesh in dict.Values)
            mesh.Dispose();
        dict.Clear();
    }

    private void RefreshContactCircles(RobotContext ctx, JointState state, Frame? dynamicBase)
    {
        _contactCircles.Clear();
        if (ctx.Tree is null)
            return;
        if (!Units.IsLegged(ctx.Model.Preset) && !Units.IsLegged(ctx.EffectiveModel.Preset))
            return;

        var previewGeom = ctx.PreviewGeometry ?? ctx.EffectiveModel.CollisionModel;
        LeggedContactPreview.CollectGroundCircles(
            ctx.Tree,
            previewGeom,
            state.Positions,
            ctx.Model.JointNames,
            ctx.TreeDriverHome,
            dynamicBase,
            _contactCircles,
            _trajGoo?.TerrainSampler);
    }

    private void ReadCustomColors(IGH_DataAccess da)
    {
        _customColors = [];
        if (Params.Input.Count <= CustomColorsParamIndex) return;
        var colors = new List<GH_Colour>();
        if (!da.GetDataList(CustomColorsParamIndex, colors)) return;
        _customColors = colors.Select(c => c.Value).ToList();
    }

    private void RebuildSequenceMeshes(IReadOnlyList<TrajectorySequenceAgent> agents, double globalTimeSeconds)
    {
        DisposeMeshes(_sequenceMeshes);
        // Last agent owns _currentMeshes / pin outputs; companions fill _sequenceMeshes.
        for (var i = 0; i < agents.Count - 1; i++)
        {
            var agent = agents[i];
            var traj = agent.Goo.Value;
            if (traj is null || traj.Points.Count == 0) continue;

            var local = globalTimeSeconds - agent.StartSeconds;
            if (local < 0) local = 0;
            var dur = agent.EndSeconds - agent.StartSeconds;
            if (local > dur) local = dur;

            var ctx = agent.Goo.Context();
            var previewGeometry = RobotPreviewGeometry.ForViewport(
                ctx.PreviewGeometry ?? ctx.EffectiveModel.CollisionModel,
                agent.Goo.ToolSnapshot);
            if (previewGeometry is null) continue;

            var state = TrajectorySampler.AtTime(traj, local, out _);
            var toolState = TrajectorySampler.AtTimeToolState(traj, local);
            Frame? dynamicBase = null;
            if (agent.Goo.BasePath is { Count: > 0 } bp)
                dynamicBase = BasePathSampler.AtTime(bp, traj, local);
            else if (TrajectorySampler.AtTimeBaseFrame(traj, local) is { } bf)
                dynamicBase = bf.Frame;

            using var cache = KinematicsPreview.PreviewMeshCache.TryCreate(
                ctx.EffectiveModel,
                previewGeometry,
                ctx.Chain,
                ctx.Base,
                ctx.Tool,
                agent.Goo.ToolCapabilitiesSnapshot,
                ctx.PreviewMeshColors,
                ctx.Tree,
                ctx.Model.JointNames,
                agent.Goo.ToolSnapshot?.Bindings,
                ctx.TreeDriverHome);
            if (cache is null) continue;
            _sequenceMeshes.AddRange(cache.MeshesFor(state, toolState, dynamicBase));
        }
    }

    private void ResolveFrame(out JointState state, out double timeSeconds, out int index, out EndEffectorState? toolState)
    {
        var duration = _trajectory!.DurationSeconds;
        double elapsed;
        if (_playing)
        {
            elapsed = _playStartPosition * duration + (DateTime.UtcNow - _playStartUtc).TotalSeconds;
            elapsed = Math.Clamp(elapsed, 0, duration);
            _position = duration > 0 ? elapsed / duration : 0;
        }
        else
            elapsed = _position * duration;

        // Multi-agent One Play: pin/FK outputs track the last agent (arm), held before its window.
        if (_trajGoo?.SequenceAgents is { Count: > 0 } agents)
        {
            var last = agents[^1];
            var lastTraj = last.Goo.Value ?? _trajectory;
            var local = elapsed - last.StartSeconds;
            if (local < 0) local = 0;
            var lastDur = last.EndSeconds - last.StartSeconds;
            if (local > lastDur) local = lastDur;
            state = TrajectorySampler.AtTime(lastTraj, local, out index);
            toolState = TrajectorySampler.AtTimeToolState(lastTraj, local);
            timeSeconds = elapsed;
            _index = index;
            return;
        }

        state = TrajectorySampler.AtTime(PreviewTrajectory(), elapsed, out index);
        toolState = TrajectorySampler.AtTimeToolState(_trajectory, elapsed);
        timeSeconds = elapsed;
        _index = index;
    }

    private void ApplyScrubInput(IGH_DataAccess da)
    {
        if (_suppressScrubInput) return;
        if (!TryReadWiredPosition(da, out var scrub, out var positionFromWire)) return;
        if (scrub?.IsSyncingFromPreview == true) return;
        positionFromWire = MapScrubToTimeFraction(scrub, positionFromWire);
        if (scrub?.IsDragging == true)
        {
            _playing = false;
            _position = Math.Clamp(positionFromWire, 0, 1);
            return;
        }
        if (!_playing)
            _position = Math.Clamp(positionFromWire, 0, 1);
    }

    /// <summary>
    /// Scrub slider is display-space (even keyframe ticks). Playback position is time-space.
    /// Snap only affects magnetic pull on the slider — mapping always interpolates.
    /// </summary>
    private static double MapScrubToTimeFraction(MotusScrubSlider? scrub, double scrubFraction)
    {
        if (scrub is null) return scrubFraction;
        var timeline = scrub.ResolveTimeline();
        if (timeline.IsEmpty) return scrubFraction;
        return timeline.DisplayToTimeFraction(scrubFraction);
    }

    private static bool SameTrajectoryContent(Trajectory? prior, Trajectory next)
    {
        if (prior is null) return false;
        if (ReferenceEquals(prior, next)) return true;
        if (prior.Points.Count != next.Points.Count) return false;
        if (Math.Abs(prior.DurationSeconds - next.DurationSeconds) > 1e-6) return false;
        if (prior.Points.Count == 0) return true;
        // Cheap fingerprint: endpoints + midpoint time (Concatenate reallocates each solve).
        var a0 = prior.Points[0];
        var b0 = next.Points[0];
        var a1 = prior.Points[^1];
        var b1 = next.Points[^1];
        if (Math.Abs(a0.TimeSeconds - b0.TimeSeconds) > 1e-9 || Math.Abs(a1.TimeSeconds - b1.TimeSeconds) > 1e-9)
            return false;
        return JointsNearlyEqual(a0.JointState, b0.JointState) && JointsNearlyEqual(a1.JointState, b1.JointState);
    }

    private static bool JointsNearlyEqual(JointState a, JointState b)
    {
        if (a.AxisCount != b.AxisCount) return false;
        for (var i = 0; i < a.AxisCount; i++)
        {
            if (Math.Abs(a.Positions[i] - b.Positions[i]) > 1e-6)
                return false;
        }
        return true;
    }

    private bool TryGetWiredScrub(out MotusScrubSlider scrub)
    {
        if (Params.Input[2].Sources.FirstOrDefault() is MotusScrubSlider s)
        {
            scrub = s;
            return true;
        }
        scrub = null!;
        return false;
    }

    private bool TryReadWiredPosition(IGH_DataAccess da, out MotusScrubSlider? scrub, out double position)
    {
        scrub = null;
        position = 0;
        if (Params.Input[2].SourceCount == 0) return false;
        scrub = Params.Input[2].Sources.FirstOrDefault() as MotusScrubSlider;
        return da.GetData(2, ref position);
    }

    private bool IsScrubDragging() =>
        TryGetWiredScrub(out var scrub) && scrub.IsDragging;

    /// <summary>Trajectory currently driving scrub keyframes (may be null before first solve).</summary>
    internal Trajectory? ScrubTrajectory => _trajectory;

    /// <summary>
    /// Preview-only scrub update during slider drag — skips full graph ExpireSolution.
    /// </summary>
    internal static bool TryNotifyScrubDrag(MotusScrubSlider scrub, double scrubFraction)
    {
        var doc = scrub.OnPingDocument();
        if (doc is null) return false;
        foreach (var obj in doc.Objects)
        {
            if (obj is not MotusPreviewComponent preview) continue;
            if (!preview.Params.Input[2].Sources.Any(s => ReferenceEquals(s, scrub))) continue;
            return preview.ApplyScrubDragPreview(scrub, scrubFraction);
        }
        return false;
    }

    private bool ApplyScrubDragPreview(MotusScrubSlider scrub, double scrubFraction)
    {
        if (_trajectory is null || _previewPoints.Count == 0) return false;
        StopPlayTimer();
        _playing = false;
        _position = Math.Clamp(MapScrubToTimeFraction(scrub, scrubFraction), 0, 1);
        ResolveFrame(out var state, out var elapsed, out _, out var toolState);
        Frame? dynamicBase = null;
        if (_trajGoo?.BasePath is { Count: > 0 } bp)
            dynamicBase = BasePathSampler.AtTime(bp, PreviewTrajectory(), elapsed);
        if (_meshCache is not null)
        {
            if (_currentMeshes.Count == 0)
                _currentMeshes = _meshCache.MeshesFor(state, toolState, dynamicBase);
            else
                _meshCache.UpdateMeshes(state, _currentMeshes, toolState, dynamicBase);
        }
        RefreshContactCircles(_previewCtx, state, dynamicBase);
        UpdatePreviewTcp(_previewCtx, state, dynamicBase);
        RefreshObstacleMeshes(_previewCtx, state, elapsed);
        RedrawPlayFrame();
        return true;
    }

    private void SyncPlayheadDisplay()
    {
        if (!TryGetWiredScrub(out var scrub)) return;
        var timeline = scrub.ResolveTimeline();
        var display = timeline.IsEmpty ? _position : timeline.TimeToDisplayFraction(_position);
        scrub.SetPlayheadDisplay(display);
    }

    private void RedrawPlayFrame()
    {
        OnDisplayExpired(false);
        // Redraw only the active viewport, not Views.Redraw() (all open viewports/documents).
        // At the 33ms Play-timer rate this previously repainted every viewport ~30x/sec even
        // when only one is visible — a likely contributor to the GPU memory growth observed
        // via vmmap (IOAccelerator/Metal driver buffers dominated Rhino's RSS, far more than
        // any managed .NET allocation).
        var view = RhinoDoc.ActiveDoc?.Views.ActiveView;
        if (view is not null)
            view.Redraw();
        else
            RhinoDoc.ActiveDoc?.Views.Redraw();
    }

    // Temporary diagnostic (ponytail: remove once the reported Play-time memory growth is
    // root-caused). Logs to Rhino's command line only — no file I/O, so it can never stall
    // the UI thread like the earlier file-based attempt did.
    private int _memDiagTick;

    private void LogMemDiagIfEnabled(string? label)
    {
        var periodic = label is null;
        if (periodic && ++_memDiagTick % 90 != 0) return; // ~1 line per 3s at the 33ms tick rate
        using var proc = System.Diagnostics.Process.GetCurrentProcess();
        proc.Refresh();
        RhinoApp.WriteLine(string.Format(
            System.Globalization.CultureInfo.InvariantCulture,
            "[MotusMemDiag] {0} workingSetMB={1:F1} privateMB={2:F1} gcHeapMB={3:F1}",
            label ?? "tick",
            proc.WorkingSet64 / 1048576.0,
            proc.PrivateMemorySize64 / 1048576.0,
            GC.GetTotalMemory(false) / 1048576.0));
    }

    private void SyncScrubSlider(double position, bool expireDownstream = false)
    {
        if (Params.Input[2].Sources.FirstOrDefault() is not MotusScrubSlider scrub) return;
        var timeline = scrub.ResolveTimeline();
        var display = timeline.IsEmpty ? position : timeline.TimeToDisplayFraction(position);
        scrub.BeginSyncFromPreview();
        try
        {
            scrub.SetScrubValue(display, expireDownstream);
            scrub.OnDisplayExpired(false);
        }
        finally
        {
            scrub.EndSyncFromPreview();
        }
    }

    private Trajectory PreviewTrajectory() =>
        _previewTrajectory ?? new Trajectory(_trajectory!.Robot, _previewPoints);

    private static List<TrajectoryPoint> BuildPreviewPoints(
        Trajectory sourceTrajectory,
        RobotModel previewRobot,
        out bool remapApplied)
    {
        remapApplied = false;
        if (sourceTrajectory.Points.Count == 0) return [];
        var mappedStates = TryBuildJointRemap(sourceTrajectory.Robot, previewRobot, out var map)
            ? sourceTrajectory.Points.Select(p => new JointState(RemapPositions(p.JointState.Positions, map))).ToList()
            : sourceTrajectory.Points.Select(p => p.JointState).ToList();
        remapApplied = map.Length > 0;
        var points = new List<TrajectoryPoint>(sourceTrajectory.Points.Count);
        for (var i = 0; i < sourceTrajectory.Points.Count; i++)
        {
            var src = sourceTrajectory.Points[i];
            points.Add(new TrajectoryPoint(
                src.TimeSeconds,
                mappedStates[i],
                src.MotionType,
                src.SegmentIndex,
                src.BlendRadiusMeters,
                src.ToolState));
        }
        return points;
    }

    private static bool TryBuildJointRemap(RobotModel sourceRobot, RobotModel targetRobot, out int[] map)
    {
        map = [];
        if (sourceRobot.Preset.AxisCount != targetRobot.Preset.AxisCount) return false;
        var sourceNames = sourceRobot.JointNames;
        var targetNames = targetRobot.JointNames;
        if (sourceNames is null || targetNames is null) return false;
        if (sourceNames.Count != sourceRobot.Preset.AxisCount || targetNames.Count != targetRobot.Preset.AxisCount) return false;
        var sourceIndex = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
        for (var i = 0; i < sourceNames.Count; i++)
            sourceIndex[sourceNames[i]] = i;
        map = new int[targetNames.Count];
        for (var i = 0; i < targetNames.Count; i++)
        {
            if (!sourceIndex.TryGetValue(targetNames[i], out var idx))
            {
                map = [];
                return false;
            }
            map[i] = idx;
        }
        return true;
    }

    private static double[] RemapPositions(IReadOnlyList<double> sourcePositions, IReadOnlyList<int> map)
    {
        var remapped = new double[map.Count];
        for (var i = 0; i < map.Count; i++)
            remapped[i] = sourcePositions[map[i]];
        return remapped;
    }

    public override Guid ComponentGuid => new Guid("d4a8f1c2-3e5b-4a7d-9c1e-8f2b6d4e0a91");
}
