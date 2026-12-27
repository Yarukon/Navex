using System.Diagnostics;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Utility.Raii;
using Dalamud.Interface.Windowing;
using Navex.Core.Data;
using Navex.Core.Plan;
using Navex.Core.World;
using Navex.Game;
using Navex.Hosting;
using Navex.Integration;
using Navex.Movement;
using Navex.Runtime;
using Navex.UI.Debug.Collision;
using Navex.UI.Debug.Common;
using Navex.UI.Debug.Common.Components;
using Navex.UI.Debug.Layout;
using Navex.UI.Debug.Mesh;
using Navex.UI.Views;
using TerritoryType = Lumina.Excel.Sheets.TerritoryType;

namespace Navex.UI.Windows;

internal sealed partial class DebugWindow : Window, IDisposable
{
    private enum DebugSection
    {
        PathAndExecution,
        Overview,
        SceneAndMesh,
        IPCMonitor
    }

    private static readonly float[] GroundHorizPresets  = [20f, 60f, 120f, 240f];
    private static readonly float[] GroundVertPresets   = [5f, 15f, 30f, 60f];
    private static readonly float[] OffMeshHorizPresets = [20f, 80f, 160f, 300f];
    private static readonly float[] OffMeshVertPresets  = [10f, 25f, 50f, 100f];
    private static readonly float[] FlightHorizPresets  = [60f, 120f, 250f, 450f];
    private static readonly float[] FlightVertPresets   = [15f, 45f, 90f, 150f];

    private readonly DebugDrawer            debugDrawer;
    private readonly GameWorldState         worldState;
    private readonly NavDataStore           dataStore;
    private readonly NavDataLoader          dataLoader;
    private readonly NavCacheStore          cacheStore;
    private readonly NavigationService      navigationService;
    private readonly NavigationMoveExecutor        moveExecutor;
    private readonly JumpPredictionOverlayRenderer jumpPredictionOverlay;
    private readonly DebugGameCollision            debugGameCollision;
    private readonly DebugLayout            debugLayout;
    private readonly PluginIPC              pluginIPC;
    private readonly UITree                 meshTree = new();

    private NavexTheme.ThemeScope? activeTheme;
    private DebugSection           activeSection = DebugSection.PathAndExecution;
    private bool                   showLayerDrawer;
    private bool                   copyCoordWithoutCommas;
    private int                    sceneTabIndex;

    private DebugDetourNavmesh? detourVisualizer;
    private DebugLinks?         linksVisualizer;
    private DebugFlightGraph?   flightVisualizer;

    private bool  showGroundMeshOverlay;
    private float groundHorizontalDistance = 60f;
    private float groundVerticalDistance   = 15f;

    private bool  showOffMeshLinksOverlay;
    private float offMeshHorizontalDistance = 80f;
    private float offMeshVerticalDistance   = 25f;
    private bool  showOffMeshDropDown       = true;
    private bool  showOffMeshUpwardJump     = true;
    private bool  showOffMeshManual         = true;
    private bool  showOffMeshShortcut       = true;
    private bool  showOffMeshTeleport       = true;
    private bool  showOffMeshClientPath     = true;

    private bool showLogicalLinksOverlay;
    private bool showLinkDrop       = true;
    private bool showLinkJump       = true;
    private bool showLinkShortcut   = true;
    private bool showLinkTeleport   = true;
    private bool showLinkClientPath = true;

    private bool  showFlightNodesOverlay;
    private bool  showFlightPortalsOverlay;
    private float flightHorizontalDistance = 120f;
    private float flightVerticalDistance   = 45f;

    private bool showWalkColliderOverlay;
    private bool showJumpPredictionOverlay;

    private NavCacheSummary cachedSummary;
    private long            nextCacheRefreshTick;
    private string          cacheStatusMessage = string.Empty;

    private bool             ipcPaused;
    private IPCEventRecord[] frozenIPCEvents = [];

    public Action? OnOpenEditor { get; set; }

    public Action? OnOpenMain { get; set; }

    public bool NeedsMeshSurface =>
        showGroundMeshOverlay ||
        (IsOpen && activeSection == DebugSection.SceneAndMesh);

    public bool HasActiveOverlay =>
        showGroundMeshOverlay     ||
        showOffMeshLinksOverlay   ||
        showLogicalLinksOverlay   ||
        showFlightNodesOverlay    ||
        showFlightPortalsOverlay  ||
        showWalkColliderOverlay   ||
        showJumpPredictionOverlay ||
        Volatile.Read(ref sandboxPreview) != null;

    public DebugWindow
    (
        PluginInfo             pluginInfo,
        DebugDrawer            debugDrawer,
        GameWorldState         worldState,
        NavDataStore           dataStore,
        NavDataLoader          dataLoader,
        NavCacheStore          cacheStore,
        NavigationService             navigationService,
        NavigationMoveExecutor        moveExecutor,
        JumpPredictionOverlayRenderer jumpPredictionOverlay,
        DebugGameCollision            debugGameCollision,
        DebugLayout            debugLayout,
        PluginIPC              pluginIPC
    )
        : base($"Navex 调试台 v{pluginInfo.Version}###Navex.DebugWindow")
    {
        this.debugDrawer        = debugDrawer;
        this.worldState         = worldState;
        this.dataStore          = dataStore;
        this.dataLoader         = dataLoader;
        this.cacheStore         = cacheStore;
        this.navigationService     = navigationService;
        this.moveExecutor          = moveExecutor;
        this.jumpPredictionOverlay = jumpPredictionOverlay;
        this.debugGameCollision    = debugGameCollision;
        this.debugLayout        = debugLayout;
        this.pluginIPC          = pluginIPC;

        Flags         = ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse;
        Size          = new(1040f, 700f);
        SizeCondition = ImGuiCond.FirstUseEver;
        SizeConstraints = new WindowSizeConstraints
        {
            MinimumSize = new Vector2(800f,           520f),
            MaximumSize = new Vector2(float.MaxValue, float.MaxValue)
        };

        this.dataStore.Changed += OnNavDataChanged;
        OnNavDataChanged(this.dataStore.Current);
    }

    public void Dispose()
    {
        ResetSandboxState();
        dataStore.Changed -= OnNavDataChanged;
        detourVisualizer?.Dispose();
    }

    public override void PreDraw() =>
        activeTheme = NavexTheme.PushWindowTheme(flush: true);

    public override void PostDraw()
    {
        activeTheme?.Dispose();
        activeTheme = null;
    }

    public void DrawOverlays()
    {
        if (showGroundMeshOverlay)
            detourVisualizer?.DrawPersistentOverlay(groundHorizontalDistance, groundVerticalDistance);

        if (showOffMeshLinksOverlay)
            detourVisualizer?.DrawOffMeshConnectionsOverlay
            (
                offMeshHorizontalDistance,
                offMeshVerticalDistance,
                showOffMeshDropDown,
                showOffMeshUpwardJump,
                showOffMeshManual,
                showOffMeshShortcut,
                showOffMeshTeleport,
                showOffMeshClientPath
            );

        if (showLogicalLinksOverlay)
            linksVisualizer?.DrawOverlay(showLinkDrop, showLinkJump, showLinkShortcut, showLinkTeleport, showLinkClientPath);

        if (showFlightNodesOverlay ||
            showFlightPortalsOverlay)
            flightVisualizer?.DrawOverlay(showFlightNodesOverlay, showFlightPortalsOverlay, flightHorizontalDistance, flightVerticalDistance);

        if (showWalkColliderOverlay)
            DrawWalkColliderOverlay();

        if (showJumpPredictionOverlay)
            DrawJumpPredictionOverlay();

        DrawSandboxPreviewOverlay();
        debugGameCollision.DrawVisualizers();
    }

    private void DrawWalkColliderOverlay()
    {
        var footPos = worldState.LocalPlayer?.Position ?? worldState.ReferencePosition;
        var radius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS;
        var centerY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y;
        var climbY  = WorldCharacterPhysics.MAX_CLIMB_HEIGHT;
        var headY   = WorldCharacterPhysics.CHARACTER_HEIGHT;

        var footDrawPos  = new Vector3(footPos.X, footPos.Y + 0.02f,   footPos.Z);
        var climbPos     = new Vector3(footPos.X, footPos.Y + climbY,  footPos.Z);
        var sphereCenter = new Vector3(footPos.X, footPos.Y + centerY, footPos.Z);
        var headPos      = new Vector3(footPos.X, footPos.Y + headY,   footPos.Z);

        const uint colSphereMain = 0xF02EC7FF;
        const uint colSphereSub  = 0x992EC7FF;
        const uint colFootprint  = 0xE0FFFFFF;
        const uint colClimbRing  = 0xB066EE77;
        const uint colGuide      = 0x66FFFFFF;
        const uint colAxis       = 0x88FFFFFF;

        debugDrawer.DrawWorldSphere(sphereCenter, radius, colSphereMain, 2);

        const float sin45 = 0.70710678f;
        var         latOffset = radius * sin45;
        var         latRadius = radius * sin45;
        debugDrawer.DrawWorldCircleXZ(sphereCenter + new Vector3(0f, latOffset,  0f), latRadius, colSphereSub, 1);
        debugDrawer.DrawWorldCircleXZ(sphereCenter + new Vector3(0f, -latOffset, 0f), latRadius, colSphereSub, 1);

        var numSegments = Math.Max(32, DebugDrawer.CalculateCircleSegments(radius, new(2f * MathF.PI), 0.02f));
        var prevDiagA   = sphereCenter + new Vector3(0f, radius, 0f);
        var prevDiagB   = prevDiagA;

        for (var i = 1; i <= numSegments; ++i)
        {
            var angle = i * (2f * MathF.PI / numSegments);
            var cosA  = MathF.Cos(angle);
            var sinA  = MathF.Sin(angle);
            var currA = sphereCenter + new Vector3(sinA * latRadius, cosA * radius,  sinA * latRadius);
            var currB = sphereCenter + new Vector3(sinA * latRadius, cosA * radius, -sinA * latRadius);
            debugDrawer.DrawWorldLine(prevDiagA, currA, colSphereSub, 1);
            debugDrawer.DrawWorldLine(prevDiagB, currB, colSphereSub, 1);
            prevDiagA = currA;
            prevDiagB = currB;
        }

        debugDrawer.DrawWorldCircleXZ(footDrawPos, radius, colFootprint, 2);
        debugDrawer.DrawWorldCircleXZ(climbPos,    radius, colClimbRing, 1);

        debugDrawer.DrawWorldLine(footDrawPos + new Vector3( radius, 0f, 0f), sphereCenter + new Vector3( radius, 0f, 0f), colGuide, 1);
        debugDrawer.DrawWorldLine(footDrawPos + new Vector3(-radius, 0f, 0f), sphereCenter + new Vector3(-radius, 0f, 0f), colGuide, 1);
        debugDrawer.DrawWorldLine(footDrawPos + new Vector3(0f, 0f,  radius), sphereCenter + new Vector3(0f, 0f,  radius), colGuide, 1);
        debugDrawer.DrawWorldLine(footDrawPos + new Vector3(0f, 0f, -radius), sphereCenter + new Vector3(0f, 0f, -radius), colGuide, 1);

        debugDrawer.DrawWorldLine(footDrawPos, headPos, colAxis, 1);
        debugDrawer.DrawWorldPointFilled(footDrawPos,  3.0f, colFootprint);
        debugDrawer.DrawWorldPointFilled(sphereCenter, 3.5f, colSphereMain);
    }

    public override void Draw()
    {
        NavexTheme.DrawWindowTopAccentBar();
        DrawTelemetryBar();
        DrawLayerQuickBar();

        if (showLayerDrawer)
            DrawLayerDrawer();

        var scale         = ImGuiHelpers.GlobalScale;
        var sidebarWidth  = 166f * scale;
        var contentHeight = MathF.Max(1f, ImGui.GetContentRegionAvail().Y);

        using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, Vector2.Zero);
        using var spacing = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, Vector2.Zero);
        using var table   = ImRaii.Table("##DebugLayout", 2, ImGuiTableFlags.BordersInnerV);

        if (!table)
            return;

        ImGui.TableSetupColumn("Sidebar", ImGuiTableColumnFlags.WidthFixed, sidebarWidth);
        ImGui.TableSetupColumn("Content", ImGuiTableColumnFlags.WidthStretch);

        ImGui.TableNextRow();
        ImGui.TableSetColumnIndex(0);
        DrawSidebar(contentHeight);

        ImGui.TableSetColumnIndex(1);
        DrawMainContent(contentHeight);
    }

    private void DrawTelemetryBar()
    {
        var scale       = ImGuiHelpers.GlobalScale;
        var current     = dataStore.Current;
        var territoryID = worldState.CurrentTerritoryID;
        var territory   = worldState.GetLuminaRow<TerritoryType>(territoryID);
        var zoneName    = territory?.PlaceName.ValueNullable?.Name.ExtractText() ?? "未知区域";
        var pos         = worldState.ReferencePosition;
        var posText     = copyCoordWithoutCommas ?
                              $"{pos.X:F2} {pos.Y:F2} {pos.Z:F2}" :
                              $"{pos.X:F2}, {pos.Y:F2}, {pos.Z:F2}";
        var moveState   = moveExecutor.GetState();

        var padX   = 14f * scale;
        var padY   = 7f * scale;
        var availW = ImGui.GetContentRegionAvail().X;
        var draw   = ImGui.GetWindowDrawList();

        draw.ChannelsSplit(2);
        draw.ChannelsSetCurrent(1);

        var startPos = ImGui.GetCursorScreenPos();
        ImGui.SetCursorScreenPos(new(startPos.X + padX, startPos.Y + padY));
        ImGui.BeginGroup();

        ImGui.AlignTextToFramePadding();
        ImGui.TextUnformatted(zoneName);
        ImGui.SameLine(0f, 6f * scale);

        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted($"ID:{territoryID}");

        ImGui.SameLine(0f, 10f * scale);
        var sepX = ImGui.GetCursorScreenPos().X;
        var sepY = ImGui.GetCursorScreenPos().Y;
        draw.AddLine(new(sepX, sepY + (3f * scale)), new(sepX, sepY + ImGui.GetFrameHeight() - (3f * scale)), ImGui.GetColorU32(NavexTheme.Border), 1f);
        ImGui.Dummy(new(1f, 1f));
        ImGui.SameLine(0f, 10f * scale);

        NavexTheme.DrawCopyButton
        (
            "##copy_pos",
            posText,
            posText,
            copyCoordWithoutCommas ?
                "点击复制当前坐标（空格分隔）" :
                "点击复制当前坐标（逗号分隔）"
        );

        ImGui.SameLine(0f, 6f * scale);
        NavexTheme.DrawToggle("##copy_no_comma", "无逗号", ref copyCoordWithoutCommas);
        if (ImGui.IsItemHovered())
            ImGui.SetTooltip("勾选后复制不含逗号、以空格分隔的坐标");

        ImGui.SameLine(0f, 8f * scale);
        var groundLabel = FormatLayerStatus("地面", current?.HasGround == true, dataLoader.GroundLoadProgress, out var groundColor);
        NavexTheme.DrawStatusPill(groundLabel, groundColor);

        ImGui.SameLine(0f, 5f * scale);
        var flightLabel = FormatLayerStatus("飞行", current?.HasFlight == true, dataLoader.FlightLoadProgress, out var flightColor);
        NavexTheme.DrawStatusPill(flightLabel, flightColor);

        ImGui.SameLine(0f, 5f * scale);
        var moveColor = moveState switch
        {
            NavigationMoveState.Moving   => NavexTheme.Success,
            NavigationMoveState.Paused   => NavexTheme.Warning,
            NavigationMoveState.Planning => NavexTheme.AccentHover,
            _                            => NavexTheme.TextMuted
        };
        NavexTheme.DrawStatusPill($"移动: {moveState}", moveColor);

        // Right-aligned action buttons
        var pauseText  = moveExecutor.MovementAllowed ? "暂停移动" : "恢复移动";
        var stopText   = "停止并清空";
        var reloadText = "重载缓存";
        var btnPadX    = ImGui.GetStyle().FramePadding.X * 2f;
        var gap        = 6f * scale;
        var totalBtnW  = ImGui.CalcTextSize(pauseText).X + btnPadX +
                         ImGui.CalcTextSize(stopText).X + btnPadX +
                         ImGui.CalcTextSize(reloadText).X + btnPadX +
                         (gap * 2f);
        var rightEdge  = startPos.X + availW - padX;
        var curRight   = ImGui.GetItemRectMax().X;

        if (rightEdge - curRight > totalBtnW + (10f * scale))
        {
            ImGui.SameLine();
            ImGui.SetCursorScreenPos(new(rightEdge - totalBtnW, ImGui.GetCursorScreenPos().Y));
        }

        if (ImGui.Button($"{pauseText}##TopBarPause"))
            moveExecutor.MovementAllowed = !moveExecutor.MovementAllowed;

        ImGui.SameLine(0f, gap);

        if (NavexTheme.DrawDangerButton($"{stopText}##TopBarStop"))
            moveExecutor.Stop();

        ImGui.SameLine(0f, gap);

        if (ImGui.Button($"{reloadText}##TopBarReload"))
            dataLoader.Reload(true);

        ImGui.EndGroup();

        var rectMax = new Vector2(startPos.X + availW, ImGui.GetItemRectMax().Y + padY);

        draw.ChannelsSetCurrent(0);
        draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(NavexTheme.SurfaceLow));
        draw.AddLine(new(startPos.X, rectMax.Y), rectMax, ImGui.GetColorU32(NavexTheme.Border), 1f);
        draw.ChannelsMerge();

        ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y + 1f });
    }

    private void DrawLayerQuickBar()
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var padX   = 14f * scale;
        var padY   = 5f * scale;
        var availW = ImGui.GetContentRegionAvail().X;
        var draw   = ImGui.GetWindowDrawList();

        draw.ChannelsSplit(2);
        draw.ChannelsSetCurrent(1);

        var startPos = ImGui.GetCursorScreenPos();
        ImGui.SetCursorScreenPos(new(startPos.X + padX, startPos.Y + padY));
        ImGui.BeginGroup();

        ImGui.AlignTextToFramePadding();
        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted("3D 图层速开:");

        ImGui.SameLine(0f, 8f * scale);
        NavexTheme.DrawLayerToggleChip("ql_detour", "地面网格 (Detour)", ref showGroundMeshOverlay);
        ImGui.SameLine(0f, 4f * scale);
        NavexTheme.DrawLayerToggleChip("ql_offmesh", "离网链接 (Off-Mesh)", ref showOffMeshLinksOverlay);
        ImGui.SameLine(0f, 4f * scale);
        NavexTheme.DrawLayerToggleChip("ql_links", "逻辑链接 (Links)", ref showLogicalLinksOverlay);
        ImGui.SameLine(0f, 4f * scale);
        NavexTheme.DrawLayerToggleChip("ql_fnodes", "飞行高层节点", ref showFlightNodesOverlay);
        ImGui.SameLine(0f, 4f * scale);
        NavexTheme.DrawLayerToggleChip("ql_fportals", "飞行门户连线", ref showFlightPortalsOverlay);
        ImGui.SameLine(0f, 4f * scale);
        NavexTheme.DrawLayerToggleChip("ql_walk_collider", "步行碰撞体", ref showWalkColliderOverlay);
        if (ImGui.IsItemHovered())
            ImGui.SetTooltip("显示步行移动碰撞球（球心 Y+1.01m、半径 0.50m、球底 Y+0.51m 可直爬高度、球顶 Y+1.51m）及脚底投影环");

        ImGui.SameLine(0f, 4f * scale);
        NavexTheme.DrawLayerToggleChip("ql_jump_pred", "跳跃预测", ref showJumpPredictionOverlay);
        if (ImGui.IsItemHovered())
            ImGui.SetTooltip("显示通用跳跃起跳窗口、地面可支撑跑道截止线、前摇离地圆盘、碰撞球预测轨迹、落点范围与实时诊断卡片");

        var drawerText = "图层参数";
        var clearText  = "关闭全部图层";
        var btnPadX    = ImGui.GetStyle().FramePadding.X * 2f;
        var gap        = 6f * scale;
        var rightW     = ImGui.CalcTextSize(drawerText).X + btnPadX + (8f * scale) +
                         ImGui.CalcTextSize(clearText).X + btnPadX + gap;
        var rightEdge  = startPos.X + availW - padX;
        var curRight   = ImGui.GetItemRectMax().X;

        if (rightEdge - curRight > rightW + (10f * scale))
        {
            ImGui.SameLine();
            ImGui.SetCursorScreenPos(new(rightEdge - rightW, ImGui.GetCursorScreenPos().Y));
        }

        NavexTheme.DrawLayerToggleChip("ql_params", drawerText, ref showLayerDrawer);
        ImGui.SameLine(0f, gap);

        if (ImGui.Button($"{clearText}##ql_clear"))
        {
            showGroundMeshOverlay     = false;
            showOffMeshLinksOverlay   = false;
            showLogicalLinksOverlay   = false;
            showFlightNodesOverlay    = false;
            showFlightPortalsOverlay  = false;
            showWalkColliderOverlay   = false;
            showJumpPredictionOverlay = false;
        }

        ImGui.EndGroup();

        var rectMax = new Vector2(startPos.X + availW, ImGui.GetItemRectMax().Y + padY);

        draw.ChannelsSetCurrent(0);
        draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(NavexTheme.SurfaceBg));
        draw.AddLine(new(startPos.X, rectMax.Y), rectMax, ImGui.GetColorU32(NavexTheme.Border), 1f);
        draw.ChannelsMerge();

        ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y + 1f });
    }

    private void DrawLayerDrawer()
    {
        var scale    = ImGuiHelpers.GlobalScale;
        var availW   = ImGui.GetContentRegionAvail().X;
        var draw     = ImGui.GetWindowDrawList();
        var startPos = ImGui.GetCursorScreenPos();

        using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(14f * scale, 10f * scale)))
        using (var grid = ImRaii.Table("##LayerParamsDrawer", 4, ImGuiTableFlags.BordersInnerV | ImGuiTableFlags.PadOuterX))
        {
            if (grid)
            {
                ImGui.TableSetupColumn("Ground", ImGuiTableColumnFlags.WidthStretch, 0.22f);
                ImGui.TableSetupColumn("OffMesh", ImGuiTableColumnFlags.WidthStretch, 0.30f);
                ImGui.TableSetupColumn("Links", ImGuiTableColumnFlags.WidthStretch, 0.24f);
                ImGui.TableSetupColumn("Flight", ImGuiTableColumnFlags.WidthStretch, 0.24f);

                ImGui.TableNextRow();
                ImGui.TableSetBgColor(ImGuiTableBgTarget.RowBg0, ImGui.GetColorU32(NavexTheme.SurfaceLowest));

                // Column 0: Detour ground mesh
                ImGui.TableSetColumnIndex(0);
                ImGui.TextUnformatted("地面网格 (Detour)");
                ImGui.Dummy(new(0f, 3f * scale));
                NavexTheme.DrawGraduatedSliderFloat("##g_horiz", "水平渲染距离 (m)", ref groundHorizontalDistance, 5f, 300f, "%.0f", GroundHorizPresets, "%.0f");
                ImGui.Dummy(new(0f, 3f * scale));
                NavexTheme.DrawGraduatedSliderFloat("##g_vert", "垂直渲染距离 (m)", ref groundVerticalDistance, 2f, 100f, "%.0f", GroundVertPresets, "%.0f");

                // Column 1: Off-mesh links
                ImGui.TableSetColumnIndex(1);
                ImGui.TextUnformatted("离网链接 (Off-Mesh)");
                ImGui.Dummy(new(0f, 3f * scale));
                using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(4f * scale, 0f)))
                using (var sub = ImRaii.Table("##offmesh_sliders", 2, ImGuiTableFlags.None))
                {
                    if (sub)
                    {
                        ImGui.TableNextRow();
                        ImGui.TableSetColumnIndex(0);
                        NavexTheme.DrawGraduatedSliderFloat("##o_horiz", "水平 (m)", ref offMeshHorizontalDistance, 10f, 300f, "%.0f", OffMeshHorizPresets, "%.0f");
                        ImGui.TableSetColumnIndex(1);
                        NavexTheme.DrawGraduatedSliderFloat("##o_vert", "垂直 (m)", ref offMeshVerticalDistance, 5f, 100f, "%.0f", OffMeshVertPresets, "%.0f");
                    }
                }

                ImGui.Dummy(new(0f, 3f * scale));
                NavexTheme.DrawToggle("##om_drop", "下落", ref showOffMeshDropDown);
                ImGui.SameLine(0f, 8f * scale);
                NavexTheme.DrawToggle("##om_jump", "向上跳", ref showOffMeshUpwardJump);
                ImGui.SameLine(0f, 8f * scale);
                NavexTheme.DrawToggle("##om_manual", "手工", ref showOffMeshManual);
                NavexTheme.DrawToggle("##om_short", "捷径", ref showOffMeshShortcut);
                ImGui.SameLine(0f, 8f * scale);
                NavexTheme.DrawToggle("##om_tp", "传送", ref showOffMeshTeleport);
                ImGui.SameLine(0f, 8f * scale);
                NavexTheme.DrawToggle("##om_cp", "客户端路径", ref showOffMeshClientPath);

                // Column 2: Logical links
                ImGui.TableSetColumnIndex(2);
                ImGui.TextUnformatted("逻辑链接 (Links)");
                ImGui.Dummy(new(0f, 3f * scale));
                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                    ImGui.TextUnformatted("显示链接子类型");
                ImGui.Dummy(new(0f, 2f * scale));
                NavexTheme.DrawToggle("##lk_drop", "下落", ref showLinkDrop);
                ImGui.SameLine(0f, 8f * scale);
                NavexTheme.DrawToggle("##lk_jump", "跳跃", ref showLinkJump);
                ImGui.SameLine(0f, 8f * scale);
                NavexTheme.DrawToggle("##lk_short", "捷径", ref showLinkShortcut);
                NavexTheme.DrawToggle("##lk_tp", "传送", ref showLinkTeleport);
                ImGui.SameLine(0f, 8f * scale);
                NavexTheme.DrawToggle("##lk_cp", "客户端路径", ref showLinkClientPath);

                // Column 3: Flight graph
                ImGui.TableSetColumnIndex(3);
                ImGui.TextUnformatted("飞行高层图 & 门户");
                ImGui.Dummy(new(0f, 3f * scale));
                NavexTheme.DrawGraduatedSliderFloat("##f_horiz", "飞行水平渲染距离 (m)", ref flightHorizontalDistance, 20f, 500f, "%.0f", FlightHorizPresets, "%.0f");
                ImGui.Dummy(new(0f, 3f * scale));
                NavexTheme.DrawGraduatedSliderFloat("##f_vert", "飞行垂直渲染距离 (m)", ref flightVerticalDistance, 5f, 150f, "%.0f", FlightVertPresets, "%.0f");
            }
        }

        var lineY = ImGui.GetCursorScreenPos().Y;
        draw.AddLine(new(startPos.X, lineY), new(startPos.X + availW, lineY), ImGui.GetColorU32(NavexTheme.Border), 1f);
        ImGui.SetCursorScreenPos(new(startPos.X, lineY + 1f));
    }

    private void DrawSidebar
    (
        float height
    )
    {
        var       scale   = ImGuiHelpers.GlobalScale;
        using var bg      = ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.SurfaceLow);
        using var pad     = ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(8f * scale, 10f * scale));
        using var spacing = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 4f * scale));

        if (ImGui.BeginChild("##DebugSidebar", new(0f, height), false, ImGuiWindowFlags.AlwaysUseWindowPadding))
        {
            if (NavexTheme.DrawNavButton("##dbg_path_exec", FontAwesomeIcon.Compass, "寻路与执行", activeSection == DebugSection.PathAndExecution))
                activeSection = DebugSection.PathAndExecution;

            if (NavexTheme.DrawNavButton("##dbg_overview", FontAwesomeIcon.TachometerAlt, "总览与缓存", activeSection == DebugSection.Overview))
                activeSection = DebugSection.Overview;

            if (NavexTheme.DrawNavButton("##dbg_scene", FontAwesomeIcon.Cubes, "场景与网格检视", activeSection == DebugSection.SceneAndMesh))
                activeSection = DebugSection.SceneAndMesh;

            if (NavexTheme.DrawNavButton("##dbg_ipc", FontAwesomeIcon.ExchangeAlt, "IPC 监控", activeSection == DebugSection.IPCMonitor))
                activeSection = DebugSection.IPCMonitor;

            var itemSpacingY    = ImGui.GetStyle().ItemSpacing.Y;
            var navButtonHeight = 32f * scale;
            var footerHeight    = (navButtonHeight * 2f) + (itemSpacingY * 4f) + (4f * scale);
            var remainY         = ImGui.GetContentRegionAvail().Y - footerHeight;

            if (remainY > 0f)
                ImGui.Dummy(new(0f, remainY));

            using (ImRaii.PushColor(ImGuiCol.Separator, NavexTheme.Divider))
                ImGui.Separator();

            ImGui.Dummy(new(0f, 2f * scale));

            if (NavexTheme.DrawNavButton("##dbg_open_editor", FontAwesomeIcon.DraftingCompass, "打开区域编辑器", false))
                OnOpenEditor?.Invoke();

            if (NavexTheme.DrawNavButton("##dbg_open_main", FontAwesomeIcon.SlidersH, "主设置窗口", false))
                OnOpenMain?.Invoke();
        }

        ImGui.EndChild();
    }

    private void DrawMainContent
    (
        float height
    )
    {
        var isSplit = activeSection == DebugSection.PathAndExecution;
        var scale   = ImGuiHelpers.GlobalScale;

        using var bg  = ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.WindowBg);
        using var pad = ImRaii.PushStyle
        (
            ImGuiStyleVar.WindowPadding,
            isSplit ?
                Vector2.Zero :
                new Vector2(20f * scale, 16f * scale)
        );
        using var flagsSpacing = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 6f * scale));

        var childFlags = isSplit ?
                             ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse :
                             ImGuiWindowFlags.AlwaysUseWindowPadding;

        if (ImGui.BeginChild("##DebugContent", new(0f, height), false, childFlags))
        {
            switch (activeSection)
            {
                case DebugSection.PathAndExecution:
                    DrawPathAndExecutionSection();
                    break;

                case DebugSection.Overview:
                    DrawOverviewSection();
                    break;

                case DebugSection.SceneAndMesh:
                    DrawSceneAndMeshSection();
                    break;

                case DebugSection.IPCMonitor:
                    DrawIPCMonitorSection();
                    break;
            }
        }

        ImGui.EndChild();
    }

    private void DrawOverviewSection()
    {
        var scale       = ImGuiHelpers.GlobalScale;
        var current     = dataStore.Current;
        var territoryID = worldState.CurrentTerritoryID;
        var territory   = worldState.GetLuminaRow<TerritoryType>(territoryID);
        var zoneName    = territory?.PlaceName.ValueNullable?.Name.ExtractText() ?? "未知区域";
        var sceneKey = string.IsNullOrEmpty(dataStore.CurrentSceneKey) ?
                           "<无>" :
                           dataStore.CurrentSceneKey;
        var orphans = navigationService.OrphanedQueryCount;
        var orphanText = orphans > 0 ?
                             $" · 滞留线程：{orphans}" :
                             string.Empty;
        var meta = $"并发算路：{navigationService.ActiveQueryCount}{orphanText} · 移动状态：{moveExecutor.GetState()}";

        NavexTheme.DrawSectionHeader("当前区域与导航数据", meta);
        ImGui.Dummy(new(0f, 6f * scale));

        // Key-value bordered table
        using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(10f * scale, 6f * scale)))
        using (var kv = ImRaii.Table("##OverviewKV", 2, ImGuiTableFlags.Borders | ImGuiTableFlags.RowBg))
        {
            if (kv)
            {
                ImGui.TableSetupColumn("Key", ImGuiTableColumnFlags.WidthFixed, 170f * scale);
                ImGui.TableSetupColumn("Value", ImGuiTableColumnFlags.WidthStretch);

                DrawKVRow("当前区域", $"{zoneName} (TerritoryID = {territoryID})", NavexTheme.TextPrimary);
                DrawKVRow("场景键 (Scene Key)", sceneKey, NavexTheme.AccentHover);
            }
        }

        ImGui.Dummy(new(0f, 8f * scale));

        // 3-column metric cards
        using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(4f * scale, 0f)))
        using (var cards = ImRaii.Table("##OverviewMetrics", 3, ImGuiTableFlags.None))
        {
            if (cards)
            {
                ImGui.TableNextRow();

                ImGui.TableSetColumnIndex(0);
                NavexTheme.DrawMetricCard
                (
                    "地面链接 (Off-Mesh)",
                    () =>
                    {
                        if (current?.Ground is { } ground)
                        {
                            ImGui.TextUnformatted($"下落 {ground.GeneratedDropDownLinkCount:N0} · 向上跳 {ground.GeneratedUpwardJumpLinkCount:N0}");
                            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.AccentHover))
                                ImGui.TextUnformatted($"逻辑边：{current.Links.Count:N0}");
                        }
                        else
                        {
                            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                                ImGui.TextUnformatted("地面导航未就绪");
                        }
                    }
                );

                ImGui.TableSetColumnIndex(1);
                NavexTheme.DrawMetricCard
                (
                    "飞行体素 (Voxel)",
                    () =>
                    {
                        if (current?.Flight is { } flight)
                        {
                            ImGui.TextUnformatted($"L0: {flight.Volume.L0Cells.Length:N0} · L1: {flight.Volume.L1Cells.Length:N0}");
                            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextSecondary))
                                ImGui.TextUnformatted($"L2Words: {flight.Volume.L2Bits.Length:N0}");
                        }
                        else
                        {
                            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                                ImGui.TextUnformatted("飞行导航未就绪");
                        }
                    }
                );

                ImGui.TableSetColumnIndex(2);
                NavexTheme.DrawMetricCard
                (
                    "飞行高层图 (High-Level)",
                    () =>
                    {
                        if (current?.Flight is { } flight)
                        {
                            ImGui.TextUnformatted($"节点 {flight.Graph.Nodes.Length:N0} · 门户 {flight.Graph.Portals.Length:N0}");
                            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.Success))
                                ImGui.TextUnformatted($"连通分量：{flight.Graph.ComponentCount:N0}");
                        }
                        else
                        {
                            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                                ImGui.TextUnformatted("飞行导航未就绪");
                        }
                    }
                );
            }
        }

        ImGui.Dummy(new(0f, 8f * scale));

        if (NavexTheme.DrawAccentButton("重载缓存##DbgReload"))
            dataLoader.Reload(true);

        ImGui.SameLine();

        if (ImGui.Button("强制重建##DbgRebuild"))
            dataLoader.Reload(false);

        ImGui.SameLine();

        if (NavexTheme.DrawDangerButton("停止移动##DbgStop"))
            moveExecutor.Stop();

        ImGui.SameLine();

        if (ImGui.Button("取消全部算路##DbgCancelQueries"))
            navigationService.CancelAll();

        ImGui.Dummy(new(0f, 14f * scale));
        RefreshCacheSummaryIfNeeded();

        NavexTheme.DrawSectionHeader("导航缓存管理");
        ImGui.Dummy(new(0f, 6f * scale));

        using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(10f * scale, 6f * scale)))
        using (var kv = ImRaii.Table("##CacheKV", 2, ImGuiTableFlags.Borders | ImGuiTableFlags.RowBg))
        {
            if (kv)
            {
                ImGui.TableSetupColumn("Key", ImGuiTableColumnFlags.WidthFixed, 170f * scale);
                ImGui.TableSetupColumn("Value", ImGuiTableColumnFlags.WidthStretch);

                DrawKVRow("缓存目录", cacheStore.CacheDirectory.FullName, NavexTheme.TextSecondary);
                DrawKVRow("缓存文件统计", $"{cachedSummary.FileCount} 个 · 共 {FormatBytes(cachedSummary.TotalBytes)}", NavexTheme.TextPrimary);
            }
        }

        if (cacheStatusMessage.Length > 0)
        {
            ImGui.Dummy(new(0f, 4f * scale));
            NavexTheme.DrawCalloutBox(cacheStatusMessage, NavexTheme.AccentHover);
        }

        ImGui.Dummy(new(0f, 8f * scale));

        if (ImGui.Button("打开缓存目录##DbgOpenCache"))
            OpenDirectory(cacheStore.CacheDirectory);

        ImGui.SameLine();

        if (ImGui.Button("刷新统计##DbgRefreshCache"))
        {
            nextCacheRefreshTick = 0;
            RefreshCacheSummaryIfNeeded();
        }

        ImGui.SameLine();

        if (ImGui.Button("清理过期缓存##DbgPruneCache"))
        {
            var removed = cacheStore.RemoveExpired();
            cacheStatusMessage   = $"已清理 {removed} 个过期缓存文件。";
            nextCacheRefreshTick = 0;
            RefreshCacheSummaryIfNeeded();
        }

        ImGui.SameLine();

        if (NavexTheme.DrawDangerButton("清空全部缓存##DbgClearAllCache"))
        {
            var removed = cacheStore.RemoveAll();
            cacheStatusMessage   = $"已清空全部 {removed} 个缓存文件。";
            nextCacheRefreshTick = 0;
            RefreshCacheSummaryIfNeeded();
        }
    }

    private void DrawSceneAndMeshSection()
    {
        var scale = ImGuiHelpers.GlobalScale;
        ReadOnlySpan<string> tabs = ["游戏碰撞体 (BGCollision)", "场景布局 (Layout)", "导航网格树 (Detour/Links)"];

        NavexTheme.DrawSegmentedControl("##scene_tabs", tabs, ref sceneTabIndex, MathF.Min(560f * scale, ImGui.GetContentRegionAvail().X));
        ImGui.Dummy(new(0f, 6f * scale));

        switch (sceneTabIndex)
        {
            case 0:
                debugGameCollision.Draw();
                break;

            case 1:
                debugLayout.Draw();
                break;

            case 2:
                if (detourVisualizer == null && linksVisualizer == null)
                {
                    NavexTheme.DrawCalloutBox("当前区域尚未加载导航数据。", NavexTheme.Warning);
                    break;
                }

                detourVisualizer?.Draw();
                linksVisualizer?.Draw();
                break;
        }
    }

    private void DrawIPCMonitorSection()
    {
        var scale          = ImGuiHelpers.GlobalScale;
        var capturePolling = pluginIPC.CapturePollingQueries;

        if (NavexTheme.DrawToggle("##ipc_poll", "记录高频状态轮询 (IsReady / GetState 等)", ref capturePolling))
            pluginIPC.CapturePollingQueries = capturePolling;

        ImGui.SameLine(0f, 14f * scale);

        if (NavexTheme.DrawToggle("##ipc_pause", "暂停列表刷新", ref ipcPaused) &&
            ipcPaused)
            frozenIPCEvents = pluginIPC.GetRecentEvents();

        var totalText = $"累计 IPC 调用次数：{pluginIPC.TotalCallCount}";
        var clearText = "清空记录";
        var rightW    = ImGui.CalcTextSize(totalText).X + (12f * scale) + ImGui.CalcTextSize(clearText).X + (ImGui.GetStyle().FramePadding.X * 2f);
        var avail     = ImGui.GetContentRegionAvail().X;

        if (avail > rightW + (20f * scale))
        {
            ImGui.SameLine();
            ImGui.SetCursorPosX(ImGui.GetCursorPosX() + ImGui.GetContentRegionAvail().X - rightW);
        }

        ImGui.AlignTextToFramePadding();
        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextSecondary))
            ImGui.TextUnformatted(totalText);

        ImGui.SameLine(0f, 10f * scale);

        if (ImGui.Button($"{clearText}##ipc_clear"))
        {
            pluginIPC.ClearEvents();
            frozenIPCEvents = [];
        }

        ImGui.Dummy(new(0f, 6f * scale));

        var events = ipcPaused ?
                         frozenIPCEvents :
                         pluginIPC.GetRecentEvents();
        var tableH = MathF.Max(140f * scale, ImGui.GetContentRegionAvail().Y);

        using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(8f * scale, 5f * scale));
        using var table   = ImRaii.Table
        (
            "##IPCEventsTable",
            5,
            ImGuiTableFlags.Borders | ImGuiTableFlags.RowBg | ImGuiTableFlags.ScrollY | ImGuiTableFlags.Resizable,
            new(0f, tableH)
        );

        if (!table)
            return;

        ImGui.TableSetupScrollFreeze(0, 1);
        ImGui.TableSetupColumn("时间", ImGuiTableColumnFlags.WidthFixed, 92f * scale);
        ImGui.TableSetupColumn("方法", ImGuiTableColumnFlags.WidthFixed, 200f * scale);
        ImGui.TableSetupColumn("耗时", ImGuiTableColumnFlags.WidthFixed, 76f * scale);
        ImGui.TableSetupColumn("结果", ImGuiTableColumnFlags.WidthFixed, 54f * scale);
        ImGui.TableSetupColumn("摘要", ImGuiTableColumnFlags.WidthStretch);
        ImGui.TableHeadersRow();

        for (var i = events.Length - 1; i >= 0; --i)
        {
            ref readonly var item = ref events[i];
            ImGui.TableNextRow();

            ImGui.TableSetColumnIndex(0);
            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                ImGui.TextUnformatted(item.Timestamp.ToString("HH:mm:ss.fff"));

            ImGui.TableSetColumnIndex(1);
            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.AccentHover))
                ImGui.TextUnformatted(item.Method);

            ImGui.TableSetColumnIndex(2);
            ImGui.TextUnformatted($"{item.ElapsedMs:f2} ms");

            ImGui.TableSetColumnIndex(3);
            using (ImRaii.PushColor(ImGuiCol.Text, item.Succeeded ? NavexTheme.Success : NavexTheme.Danger))
                ImGui.TextUnformatted(item.Succeeded ? "OK" : "ERR");

            ImGui.TableSetColumnIndex(4);
            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextSecondary))
                ImGui.TextUnformatted(item.Summary);
        }
    }

    private static void DrawKVRow
    (
        string  label,
        string  value,
        Vector4 valueColor
    )
    {
        ImGui.TableNextRow();
        ImGui.TableSetColumnIndex(0);

        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted(label);

        ImGui.TableSetColumnIndex(1);

        using (ImRaii.PushColor(ImGuiCol.Text, valueColor))
            ImGui.TextWrapped(value);
    }

    private void OnNavDataChanged
    (
        NavData? data
    )
    {
        detourVisualizer?.Dispose();
        detourVisualizer = data?.Ground is { } ground ?
                               new DebugDetourNavmesh(ground.Mesh, null, [], meshTree, debugDrawer) :
                               null;
        linksVisualizer = data != null ?
                              new DebugLinks(data.Links, debugDrawer) :
                              null;
        flightVisualizer = data?.Flight is { } flight ?
                               new DebugFlightGraph(flight, debugDrawer) :
                               null;

        ClearSandboxPreview();
    }

    private void RefreshCacheSummaryIfNeeded()
    {
        var now = Environment.TickCount64;

        if (now < nextCacheRefreshTick)
            return;

        cachedSummary        = cacheStore.GetSummary();
        nextCacheRefreshTick = now + 3000;
    }

    private static string FormatLayerStatus
    (
        string      prefix,
        bool        ready,
        float       progress,
        out Vector4 color
    )
    {
        if (progress >= 0f)
        {
            color = NavexTheme.Warning;
            return $"{prefix} {progress * 100f:f0}%";
        }

        if (ready)
        {
            color = NavexTheme.Success;
            return $"{prefix} 就绪";
        }

        color = NavexTheme.TextMuted;
        return $"{prefix} 未就绪";
    }

    private static string FormatBytes
    (
        long bytes
    ) => bytes switch
    {
        < 1024L         => $"{bytes} B",
        < 1024L * 1024L => $"{bytes / 1024d:f1} KB",
        _               => $"{bytes / (1024d * 1024d):f1} MB"
    };

    private static void OpenDirectory
    (
        DirectoryInfo directory
    )
    {
        try
        {
            directory.Create();
            Process.Start
            (
                new ProcessStartInfo(directory.FullName)
                {
                    UseShellExecute = true
                }
            );
        }
        catch
        {
            // ignored
        }
    }
}
