using System.Numerics;
using System.Runtime.InteropServices;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility;
using Dalamud.Plugin;
using Dalamud.Plugin.Services;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Models;
using Navex.Core.Geometry;
using Navex.Editor.Draft;
using Navex.Game;
using Navex.Game.Scene;
using Navex.UI.Debug.Collision;
using Navex.UI.Debug.Common;
using Navex.UI.Rendering;
using Ray = SharpDX.Ray;
using BoundingBox = SharpDX.BoundingBox;
using Shape = Navex.Editor.Draft.DraftSceneColliderInsertionKind;
using InstanceKind = Navex.Editor.Draft.DraftSceneInstancePatchKind;

namespace Navex.Editor.View;

internal sealed partial class WorldEditor
(
    DebugDrawer             drawer,
    DebugGameCollision      collision,
    IDalamudPluginInterface pluginInterface,
    IDataManager            dataManager
)
{
    private const uint ACTIVE      = 0xFF55DEFF;
    private const uint PREVIEW     = 0xFFFFE95A;
    private const uint HANDLE_EDGE = 0xFFFFD866;

    private sealed record Drag
    (
        Vector3         Start,
        Vector3         Normal,
        Action<Vector3> Move
    );

    private sealed record HandleCandidate
    (
        Vector3         Point,
        Vector2         Screen,
        Vector3         PlaneNormal,
        Action<Vector3> Move,
        uint            Color,
        string          Label,
        float           Radius
    );

    private readonly SceneExtractor   shapes = new(new(), dataManager);
    private          Action<Vector3>? pick;
    private          object?          tool;
    private          Vector3?         start;
    private          Drag?            drag;
    private          bool             selecting;
    private          bool             selectingScene;
    private          bool             leftDown;
    private          bool             captureOwned;
    private          bool             captureHovered;
    private          bool             captureActive;
    private          bool             captureRendered;
    private          bool             showAll = true;
    private          string           prompt  = "";

    public bool Busy => tool != null   ||
                        selecting      ||
                        selectingScene ||
                        pick != null;

    public bool    Dragging     => drag != null;
    public object? HoveredDraft { private get; set; }
    public string  Prompt       => prompt;
    public bool    ShowAll
    {
        get => showAll;
        set => showAll = value;
    }

    [LibraryImport("user32.dll")]
    private static partial short GetAsyncKeyState(int virtualKey);

    [LibraryImport("user32.dll")]
    private static partial nint GetForegroundWindow();

    public void Cancel()
    {
        tool           = null;
        pick           = null;
        drag           = null;
        start          = null;
        selecting      = false;
        selectingScene = false;
        captureOwned    = false;
        captureHovered  = false;
        captureActive   = false;
        captureRendered = false;
        prompt          = "";
    }

    public void Pick(string title, Action<Vector3> apply)
    {
        Cancel();
        prompt = $"拾取{title}";
        pick   = apply;
    }

    public void SelectScene()
    {
        Cancel();
        selectingScene = true;
        prompt         = "悬停预览碰撞体，单击选中实例和三角形";
    }

    public void SelectDraft()
    {
        Cancel();
        selecting = true;
        prompt    = "单击草稿中的碰撞体、实例或连接线";
    }

    public void DrawPlacementMenuItems()
    {
        foreach (var kind in Enum.GetValues<Shape>())
        {
            if (ImGui.Selectable(DraftInspector.Label(kind)))
                tool = kind;
        }

        ImGui.Separator();

        foreach (var kind in Enum.GetValues<DraftMeshLinkKind>())
        {
            if (ImGui.Selectable(DraftInspector.Label(kind)))
                tool = kind;
        }

        if (ImGui.Selectable("离网连接"))
            tool = "离网连接";

        if (tool != null)
            prompt = $"{DraftInspector.Label(tool)} · 单击起点";
    }

    public void DrawTools(bool scene)
    {
        if (Busy)
        {
            if (ImGui.Button("取消 (Esc)"))
                Cancel();
            ImGui.SameLine();
            ImGui.TextWrapped(prompt);
            return;
        }

        if (!scene)
        {
            if (ImGui.Button("拾取草稿对象"))
            {
                selecting = true;
                prompt    = "单击草稿中的碰撞体、实例或连接线";
            }

            ImGui.SameLine();
            if (ImGui.Button("两点放置"))
                ImGui.OpenPopup("placement");

            if (ImGui.BeginPopup("placement"))
            {
                foreach (var kind in Enum.GetValues<Shape>())
                {
                    if (ImGui.Selectable(DraftInspector.Label(kind)))
                        tool = kind;
                }

                ImGui.Separator();

                foreach (var kind in Enum.GetValues<DraftMeshLinkKind>())
                {
                    if (ImGui.Selectable(DraftInspector.Label(kind)))
                        tool = kind;
                }

                if (ImGui.Selectable("离网连接"))
                    tool = "离网连接";

                if (tool != null)
                    prompt = $"{DraftInspector.Label(tool)} · 单击起点";
                ImGui.EndPopup();
            }
        }

        var remaining = ImGui.GetCursorScreenPos().X + ImGui.GetContentRegionAvail().X - ImGui.GetItemRectMax().X;
        if (remaining > ImGui.CalcTextSize("显示全部草稿").X + (ImGui.GetFrameHeight() * 2))
            ImGui.SameLine();
        ImGui.Checkbox("显示全部草稿", ref showAll);
    }

    public void Draw(DraftDocument document, SceneBrowser? browser, SceneExtractor? scene, bool editing)
    {
        var wasCaptureRendered = captureRendered;
        var down = GetAsyncKeyState(0x01) < 0;
        var pressed = down &&
                      !leftDown;
        leftDown = down;
        var window = pluginInterface.UiBuilder.WindowHandlePtr;
        var focused = window                != 0 &&
                      GetForegroundWindow() == window;

        if (!down ||
            !focused)
            drag = null;

        if (focused &&
            GetAsyncKeyState(0x1B) < 0)
            Cancel();

        var inViewport = DebugGameCollision.TryGetViewportCursorPosition(out var viewport);
        var mouse      = viewport + ImGuiHelpers.MainViewport.Pos;
        var size       = drawer.ViewportSize;
        if (size.X <= 0 ||
            size.Y <= 0 ||
            !Matrix4x4.Invert(drawer.ViewProj, out var inverse))
        {
            captureOwned    = false;
            captureHovered  = false;
            captureActive   = false;
            captureRendered = false;
            return;
        }

        var clip      = new Vector3((2 * viewport.X / size.X) - 1, 1 - (2 * viewport.Y / size.Y), 1);
        var projected = Vector4.Transform(clip, inverse);
        if (MathF.Abs(projected.W) < 0.00001f)
        {
            captureOwned    = false;
            captureHovered  = false;
            captureActive   = false;
            captureRendered = false;
            return;
        }

        var direction = Vector3.Normalize((new Vector3(projected.X, projected.Y, projected.Z) / projected.W) - drawer.Origin);
        var ray       = new Ray(drawer.Origin.AsPoint(), direction.AsPoint());
        var blockedByOtherUi =
            (ImGui.GetIO().WantCaptureMouse && !captureOwned)                       ||
            (ImGui.IsWindowHovered(ImGuiHoveredFlags.AnyWindow) && !captureHovered) ||
            (ImGui.IsAnyItemActive() && !captureActive);
        var allowed = focused    &&
                      inViewport &&
                      !blockedByOtherUi;
        var clicked = allowed &&
                      pressed;
        var canDrag = editing &&
                      !Busy;

        if (selectingScene &&
            allowed        &&
            browser != null)
        {
            var hit = browser.Pick(ray, collision, drawer, clicked);

            if (clicked)
            {
                if (hit)
                    Cancel();
                else
                    prompt = "未命中，请在碰撞渲染距离内重新选择";
            }
        }

        if (drag != null &&
            focused      &&
            inViewport)
        {
            var denominator = Vector3.Dot(direction, drag.Normal);

            if (MathF.Abs(denominator) > 0.001f)
            {
                var distance = Vector3.Dot(drag.Start - drawer.Origin, drag.Normal) / denominator;

                if (distance > 0)
                {
                    document.Edit(drag);
                    drag.Move(drawer.Origin + (direction * distance));
                }
            }
        }

        if (start.HasValue)
            drawer.DrawWorldPointFilled(start.Value, 6, ACTIVE);

        var picking = allowed &&
                      (pick != null ||
                       tool != null);

        if (picking)
        {
            if (!collision.TryPreviewSurface(direction, PREVIEW, out var point))
            {
                if (clicked)
                    prompt = "未命中游戏碰撞，请重新选点或检查碰撞图层和材质过滤";
            }
            else
            {
                drawer.DrawWorldPointFilled(point, 5, PREVIEW);
                drawer.DrawWorldText(point, $"{point:F2}", PREVIEW);

                if (pick != null)
                {
                    if (clicked)
                    {
                        pick(point);
                        Cancel();
                    }
                }
                else if (start is { } first)
                {
                    if (tool is Shape shape)
                    {
                        var item = CreateShape(shape, first, point);
                        DrawShape(item, PREVIEW, null);
                        if (clicked)
                            document.Add(item);
                    }
                    else
                    {
                        drawer.DrawWorldLine(first, point, PREVIEW, 2);

                        if (clicked)
                        {
                            if (tool is DraftMeshLinkKind kind)
                            {
                                document.Add
                                (
                                    new DraftMeshLinkPatch
                                    {
                                        Kind  = kind,
                                        Start = first,
                                        End   = point
                                    }
                                );
                            }
                            else
                            {
                                document.Add
                                (
                                    new DraftOffMeshConnectionPatch
                                    {
                                        Start = first,
                                        End   = point
                                    }
                                );
                            }
                        }
                    }

                    if (clicked)
                        Cancel();
                }
                else if (clicked)
                {
                    start  = point;
                    prompt = $"{DraftInspector.Label(tool!)} · 单击终点";
                }
            }
        }

        var testing = selecting &&
                      allowed;
        var                    nearest         = float.PositiveInfinity;
        DraftDocument.Section? selectedSection = null;
        var                    selectedIndex   = -1;
        var                    current         = document.Selected;
        var                    hoveredBounds   = default(AABB);

        foreach (var section in DraftDocument.Sections)
        {
            var items = section.Items(document.Draft);

            for (var index = 0; index < items.Count; ++index)
            {
                var item     = items[index]!;
                var selected = item == current;
                var preview  = item == HoveredDraft;
                if (!selected &&
                    !preview  &&
                    (!showAll ||
                     !DraftDocument.Enabled(item)))
                    continue;

                var color = item switch
                {
                    _ when preview              => PREVIEW,
                    _ when selected             => ACTIVE,
                    DraftOffMeshConnectionPatch => 0xFFFFAB80u,
                    _                           => 0xFF72DCA2u
                };
                var distance = float.PositiveInfinity;

                switch (item)
                {
                    case DraftSceneColliderInsertion shape:
                        distance = DrawShape
                        (
                            shape,
                            color,
                            testing ?
                                ray :
                                null
                        );
                        break;
                    case DraftMeshLinkPatch link:
                        distance = Segment(link.Start, link.End, link.Bidirectional, color, false);
                        break;
                    case DraftOffMeshConnectionPatch link:
                        distance = Segment(link.Start, link.End, link.Bidirectional, color, true);
                        break;
                    case DraftSceneInstancePatch patch when scene != null &&
                                                            scene.Meshes.TryGetValue(patch.MeshKey, out var mesh):
                        var count = patch.Kind == InstanceKind.Insert ?
                                        Math.Clamp(patch.Count, 1, 1024) :
                                        1;
                        var transform = patch.WorldTransform.ToRuntime();

                        if (patch.Kind is not (InstanceKind.Insert or InstanceKind.Transform))
                        {
                            var target = CustomizationDraftApplier.ResolveInstanceIndex(mesh, patch);
                            if ((uint)target >= mesh.Instances.Count)
                                continue;
                            transform = mesh.Instances[target].WorldTransform;
                        }

                        for (var number = 0; number < count; ++number)
                        {
                            var bounds = CustomizationDraftApplier.TransformBounds(mesh.LocalBounds, transform);
                            transform.Row3 += patch.Offset;
                            if (!collision.IsBoundsWithinEditorRenderDistance(bounds.ToGame()))
                                continue;

                            drawer.DrawWorldAABB(bounds.ToGame(), color, 2);
                            var box = new BoundingBox(bounds.Min.AsPoint(), bounds.Max.AsPoint());

                            if (testing                                  &&
                                ray.Intersects(ref box, out float entry) &&
                                entry < distance                         &&
                                entry < nearest)
                            {
                                distance      = entry;
                                hoveredBounds = bounds;
                            }
                        }

                        break;
                    case DraftScenePartPatch patch when (selected ||
                                                         preview)                                             &&
                                                        scene != null                                         &&
                                                        scene.Meshes.TryGetValue(patch.MeshKey, out var mesh) &&
                                                        (uint)patch.PartIndex < mesh.Parts.Count:
                        HighlightPart(mesh, patch, color);
                        break;
                    case DraftSceneMeshRemoval removal when (selected ||
                                                             preview)     &&
                                                            scene != null &&
                                                            scene.Meshes.TryGetValue(removal.MeshKey, out var mesh):
                        foreach (var instance in mesh.Instances)
                            collision.VisualizeInstance(mesh, instance, new(1, 0.3f, 0.2f, 0.45f));
                        break;
                }

                if (distance >= nearest)
                    continue;

                nearest         = distance;
                selectedSection = section;
                selectedIndex   = index;
            }
        }

        if (testing)
        {
            captureOwned    = false;
            captureHovered  = false;
            captureActive   = false;
            captureRendered = false;

            if (selectedSection == null)
            {
                if (clicked)
                    prompt = "未命中，请重新选择可见的草稿对象";
                return;
            }

            var hovered  = selectedSection.Items(document.Draft)[selectedIndex];
            var position = drawer.Origin + (direction * nearest);

            switch (hovered)
            {
                case DraftSceneColliderInsertion shape:
                    DrawShape(shape, PREVIEW, null);
                    break;
                case DraftMeshLinkPatch link:
                    drawer.DrawWorldLine(link.Start, link.End, PREVIEW, 4);
                    break;
                case DraftOffMeshConnectionPatch link:
                    drawer.DrawWorldLine(link.Start, link.End, PREVIEW, 4);
                    break;
                case DraftSceneInstancePatch:
                    drawer.DrawWorldAABB(hoveredBounds.ToGame(), PREVIEW, 3);
                    break;
            }

            drawer.DrawWorldPointFilled(position, 5, PREVIEW);
            drawer.DrawWorldText(position, $"{selectedSection.Title}  /  #{selectedIndex + 1}", PREVIEW);

            if (clicked)
            {
                document.Select(selectedSection, selectedIndex);
                Cancel();
            }

            return;
        }

        if (!canDrag)
        {
            captureOwned    = false;
            captureHovered  = false;
            captureActive   = false;
            captureRendered = false;
            return;
        }

        HandleCandidate? bestHandle       = null;
        var              bestHandleDistSq = 196f; // 14px hit radius

        switch (current)
        {
            case DraftMeshLinkPatch link:
                Handle(link.Start, point => link.Start = point);
                Handle(link.End,   point => link.End   = point);
                break;
            case DraftOffMeshConnectionPatch link:
                Handle(link.Start, point => link.Start = point);
                Handle(link.End,   point => link.End   = point);
                break;
            case DraftSceneColliderInsertion { Kind: Shape.OrientedCylinder } cylinder:
                Handle(cylinder.Start, point => cylinder.Start = point);
                Handle(cylinder.End,   point => cylinder.End   = point);
                break;
            case DraftSceneColliderInsertion shape:
                var boundsMin = Vector3.Min(shape.Min, shape.Max);
                var boundsMax = Vector3.Max(shape.Min, shape.Max);
                var center    = (boundsMin + boundsMax) * 0.5f;
                var half      = (boundsMax - boundsMin) * 0.5f;
                Handle
                (
                    center,
                    point =>
                    {
                        shape.Min = point - half;
                        shape.Max = point + half;
                    }
                );

                if (shape.Kind is Shape.WalkableFloor or Shape.Wall or Shape.OrientedBox or Shape.Ramp)
                {
                    var (sin, cos)      = MathF.SinCos(float.DegreesToRadians(shape.RotationDegrees));
                    var axisX           = new Vector3(cos, 0f, -sin);
                    var axisZ           = new Vector3(sin, 0f, cos);
                    var horizontalPlane = MathF.Abs(direction.Y) >= 0.15f ? Vector3.UnitY : direction;
                    var minSize         = shape.Kind == Shape.WalkableFloor ? 0.1f : 0.01f;
                    var baseHalf = shape.Kind switch
                    {
                        Shape.WalkableFloor => half with { Y = 0f },
                        Shape.Wall          => half with { Z = 0f },
                        _                   => half
                    };
                    var lengthLabel = shape.Kind == Shape.Wall ? "拖动调整宽度" : "拖动调整长度";

                    EdgeHandle(axisX,  0, baseHalf.X, horizontalPlane, lengthLabel);
                    EdgeHandle(-axisX, 0, baseHalf.X, horizontalPlane, lengthLabel);

                    if (shape.Kind != Shape.Wall)
                    {
                        EdgeHandle(axisZ,  2, baseHalf.Z, horizontalPlane, "拖动调整宽度");
                        EdgeHandle(-axisZ, 2, baseHalf.Z, horizontalPlane, "拖动调整宽度");
                    }

                    if (shape.Kind != Shape.WalkableFloor)
                    {
                        EdgeHandle(Vector3.UnitY,  1, baseHalf.Y, direction, "拖动调整高度");
                        EdgeHandle(-Vector3.UnitY, 1, baseHalf.Y, direction, "拖动调整高度");
                    }

                    void EdgeHandle(Vector3 signedAxis, int axisIndex, float startExtent, Vector3 planeNormal, string label)
                    {
                        var handlePos = center + (signedAxis * startExtent);
                        var anchor    = center - (signedAxis * startExtent);
                        Handle
                        (
                            handlePos,
                            hitPoint =>
                            {
                                var span         = Math.Max(minSize, Vector3.Dot(hitPoint - anchor, signedAxis));
                                var nextHalfAxis = span * 0.5f;
                                var nextCenter   = anchor + (signedAxis * nextHalfAxis);
                                var nextHalf = axisIndex switch
                                {
                                    0 => baseHalf with { X = nextHalfAxis },
                                    1 => baseHalf with { Y = nextHalfAxis },
                                    _ => baseHalf with { Z = nextHalfAxis }
                                };
                                shape.Min = nextCenter - nextHalf;
                                shape.Max = nextCenter + nextHalf;
                            },
                            planeNormal,
                            HANDLE_EDGE,
                            label,
                            4.5f
                        );
                    }
                }

                break;
            case DraftSceneInstancePatch { Kind: InstanceKind.Insert or InstanceKind.Transform } patch:
                Handle(patch.WorldTransform.Row3, point => patch.WorldTransform.Row3 = point);
                break;
        }

        if (drag == null && bestHandle != null)
        {
            drawer.DrawWorldPointFilled(bestHandle.Point, bestHandle.Radius + 2f, bestHandle.Color);
            drawer.DrawWorldText(bestHandle.Point, bestHandle.Label, bestHandle.Color);
        }

        if (drag != null || bestHandle != null)
        {
            var     mainViewport = ImGuiHelpers.MainViewport;
            Vector2 winPos;
            Vector2 winSize;
            if (drag != null)
            {
                winPos  = mainViewport.Pos;
                winSize = mainViewport.Size;
            }
            else
            {
                winSize = new(32f, 32f);
                winPos  = bestHandle!.Screen - (winSize * 0.5f);
            }

            const ImGuiWindowFlags CAPTURE_FLAGS =
                ImGuiWindowFlags.NoDecoration          |
                ImGuiWindowFlags.NoScrollWithMouse     |
                ImGuiWindowFlags.NoMove                |
                ImGuiWindowFlags.NoBackground          |
                ImGuiWindowFlags.NoSavedSettings       |
                ImGuiWindowFlags.NoFocusOnAppearing    |
                ImGuiWindowFlags.NoBringToFrontOnFocus |
                ImGuiWindowFlags.NoNav;

            ImGui.SetNextWindowViewport(mainViewport.ID);
            ImGui.SetNextWindowPos(winPos, ImGuiCond.Always);
            ImGui.SetNextWindowSize(winSize, ImGuiCond.Always);
            ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding,    Vector2.Zero);
            ImGui.PushStyleVar(ImGuiStyleVar.WindowBorderSize, 0f);
            ImGui.PushStyleVar(ImGuiStyleVar.WindowMinSize,    Vector2.Zero);

            var firstCaptureFrame = !wasCaptureRendered;
            captureRendered       = true;

            if (ImGui.Begin("##NavexWorldHandleCapture", CAPTURE_FLAGS))
            {
                ImGui.InvisibleButton("##handle", winSize);
                if (drag == null       &&
                    bestHandle != null &&
                    (ImGui.IsItemActivated() || (ImGui.IsItemHovered() && ImGui.IsMouseClicked(ImGuiMouseButton.Left))))
                    drag = new(bestHandle.Point, bestHandle.PlaneNormal, bestHandle.Move);

                captureHovered = ImGui.IsWindowHovered() || firstCaptureFrame || drag != null;
                captureActive  = ImGui.IsItemActive() || drag != null;
                captureOwned   = captureHovered || captureActive;
            }
            else
            {
                captureHovered = firstCaptureFrame || drag != null;
                captureActive  = drag != null;
                captureOwned   = captureHovered || captureActive;
            }

            ImGui.End();
            ImGui.PopStyleVar(3);
        }
        else
        {
            captureRendered = false;
            captureHovered  = false;
            captureActive   = false;
            captureOwned    = false;
        }

        return;

        void Handle
        (
            Vector3         point,
            Action<Vector3> move,
            Vector3?        planeNormal = null,
            uint            color       = ACTIVE,
            string          label       = "拖动调整位置",
            float           radius      = 5f
        )
        {
            drawer.DrawWorldPointFilled(point, radius, color);
            if (drag != null ||
                !allowed     ||
                !drawer.TryWorldToScreen(point, out var screen))
                return;

            var distSq = Vector2.DistanceSquared(mouse, screen);
            if (distSq > bestHandleDistSq)
                return;

            bestHandleDistSq = distSq;
            bestHandle       = new(point, screen, planeNormal ?? direction, move, color, label, radius);
        }

        float Segment(Vector3 from, Vector3 to, bool both, uint color, bool offMesh)
        {
            if (!collision.IsSegmentWithinEditorRenderDistance(from, to))
                return float.PositiveInfinity;

            drawer.DrawWorldLine(from, to, color, 2);
            if (from == to)
                return float.PositiveInfinity;

            if (offMesh)
                drawer.DrawWorldArc(from, to, 0.15f, 0, 0, color);
            drawer.DrawWorldArrowPoint(to, from, 10, color, 2);
            if (both)
                drawer.DrawWorldArrowPoint(from, to, 10, color, 2);
            if (!testing                                      ||
                !drawer.TryWorldToScreen(from, out var first) ||
                !drawer.TryWorldToScreen(to,   out var last))
                return float.PositiveInfinity;

            var delta = last - first;
            var ratio = Math.Clamp(Vector2.Dot(mouse - first, delta) / Math.Max(delta.LengthSquared(), 0.001f), 0, 1);
            return Vector2.DistanceSquared(mouse, first + (delta * ratio)) <= 64 ?
                       Vector3.Distance(drawer.Origin, Vector3.Lerp(from, to, ratio)) :
                       float.PositiveInfinity;
        }
    }

    private void HighlightPart(Mesh mesh, DraftScenePartPatch patch, uint color)
    {
        var part = mesh.Parts[patch.PartIndex];

        foreach (var instance in mesh.Instances)
        {
            if (!collision.IsBoundsWithinEditorRenderDistance(instance.WorldBounds.ToGame()))
                continue;

            var transform = instance.WorldTransform;

            if (patch.Kind == DraftScenePartPatchKind.Vertex)
            {
                drawer.DrawWorldPointFilled(transform.TransformCoordinate(patch.Position), 6, color);
                continue;
            }

            if ((uint)patch.PrimitiveIndex >= part.Primitives.Count)
                continue;

            var triangle = patch.Kind == DraftScenePartPatchKind.PrimitiveEdit ?
                               new Primitive(patch.V1, patch.V2, patch.V3, patch.Flags) :
                               part.Primitives[patch.PrimitiveIndex];

            if ((uint)triangle.V1 < part.Vertices.Count &&
                (uint)triangle.V2 < part.Vertices.Count &&
                (uint)triangle.V3 < part.Vertices.Count)
            {
                drawer.DrawWorldTriangle
                (
                    transform.TransformCoordinate(part.Vertices[triangle.V1]),
                    transform.TransformCoordinate(part.Vertices[triangle.V2]),
                    transform.TransformCoordinate(part.Vertices[triangle.V3]),
                    color,
                    3
                );
            }
        }
    }

    private float DrawShape(DraftSceneColliderInsertion item, uint color, Ray? ray)
    {
        if (item.Kind is Shape.RemoveInstances or Shape.SetInstanceFlags)
        {
            var bounds = new AABB(Vector3.Min(item.Min, item.Max), Vector3.Max(item.Min, item.Max));
            if (!collision.IsBoundsWithinEditorRenderDistance(bounds.ToGame()))
                return float.PositiveInfinity;

            drawer.DrawWorldAABB(bounds.ToGame(), color, 2);
            var box = new BoundingBox(bounds.Min.AsPoint(), bounds.Max.AsPoint());
            if (ray.HasValue &&
                ray.Value.Intersects(ref box, out float hit))
                return hit;

            return float.PositiveInfinity;
        }

        CustomizationDraftApplier.ApplyCollider(shapes, item);
        var nearest = float.PositiveInfinity;

        foreach (var mesh in shapes.Meshes.Values)
        {
            if (mesh.Instances.Count == 0)
                continue;

            var instance = mesh.Instances[0];
            mesh.Instances.Clear();
            if (!collision.IsBoundsWithinEditorRenderDistance(instance.WorldBounds.ToGame()))
                continue;

            var transform = instance.WorldTransform;

            foreach (var part in mesh.Parts)
            {
                foreach (var primitive in part.PrimitiveSpan)
                {
                    var first  = transform.TransformCoordinate(part.Vertices[primitive.V1]);
                    var second = transform.TransformCoordinate(part.Vertices[primitive.V2]);
                    var third  = transform.TransformCoordinate(part.Vertices[primitive.V3]);
                    drawer.DrawWorldTriangle(first, second, third, color);
                    if (!ray.HasValue)
                        continue;

                    var pointA = first.AsPoint();
                    var pointB = second.AsPoint();
                    var pointC = third.AsPoint();
                    if (ray.Value.Intersects(ref pointA, ref pointB, ref pointC, out float distance))
                        nearest = Math.Min(nearest, distance);
                }
            }
        }

        return nearest;
    }

    public static DraftSceneColliderInsertion CreateShape(Shape shape, Vector3 first, Vector3 last)
    {
        if (shape   == Shape.Ramp &&
            first.Y > last.Y)
            (first, last) = (last, first);

        var center   = (first + last) * 0.5f;
        var delta    = last - first;
        var half     = Vector3.Max(Vector3.Abs(delta)                  * 0.5f, new(0.05f));
        var length   = Math.Max(new Vector2(delta.X, delta.Z).Length() * 0.5f, 0.05f);
        var rotation = 0f;
        if (half.Y < 0.1f)
            half.Y = 1;

        switch (shape)
        {
            case Shape.Wall:
            case Shape.OrientedBox:
            case Shape.Ramp:
            case Shape.WalkableFloor:
                half.X = length;
                half.Z = shape switch
                {
                    Shape.Wall          => 0f,
                    Shape.WalkableFloor => 1f,
                    Shape.Ramp          => 0.75f,
                    _                   => 0.5f
                };

                if (shape == Shape.WalkableFloor)
                {
                    half.Y = 0f;
                }
                else if (shape == Shape.Ramp)
                {
                    half.Y   = Math.Max(0.05f, delta.Y * 0.5f);
                    center.Y = first.Y + half.Y;
                }

                rotation = float.RadiansToDegrees(MathF.Atan2(-delta.Z, delta.X));
                break;
            case Shape.Sphere:
                center = first;
                half   = new(Math.Max(delta.Length(), 0.05f));
                break;
        }

        var walkable = shape is Shape.Ramp or Shape.WalkableFloor;
        return new()
        {
            Kind            = shape,
            Min             = center - half,
            Max             = center + half,
            Start           = first,
            End             = last,
            RotationDegrees = rotation,
            ForceSetPrimFlags = walkable ?
                                    PrimitiveFlags.ForceWalkable :
                                    PrimitiveFlags.ForceUnwalkable,
            ForceClearPrimFlags = walkable ?
                                      PrimitiveFlags.ForceUnwalkable :
                                      PrimitiveFlags.None
        };
    }
}
