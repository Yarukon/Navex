using System.Diagnostics;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Utility.Raii;
using Dalamud.Interface.Windowing;
using Navex.Core.Data;
using Navex.Game;
using Navex.Integration;
using Navex.Runtime;
using Navex.UI.Debug.Collision;
using Navex.UI.Debug.Common;
using Navex.UI.Debug.Common.Components;
using Navex.UI.Debug.Layout;
using Navex.UI.Debug.Mesh;
using TerritoryType = Lumina.Excel.Sheets.TerritoryType;

namespace Navex.UI.Windows;

internal sealed partial class DebugWindow : Window, IDisposable
{
    private enum DebugSection
    {
        Overview,
        Visualization,
        PathSandbox,
        MoveMonitor,
        SceneAndCollision,
        IPCMonitor
    }

    private readonly DebugDrawer            debugDrawer;
    private readonly GameWorldState         worldState;
    private readonly NavDataStore           dataStore;
    private readonly NavDataLoader          dataLoader;
    private readonly NavCacheStore          cacheStore;
    private readonly NavigationService      navigationService;
    private readonly NavigationMoveExecutor moveExecutor;
    private readonly DebugGameCollision     debugGameCollision;
    private readonly DebugLayout            debugLayout;
    private readonly PluginIPC              pluginIPC;
    private readonly UITree                 meshTree = new();

    private NavexTheme.ThemeScope? activeTheme;
    private DebugSection           activeSection = DebugSection.Overview;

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

    private NavCacheSummary cachedSummary;
    private long            nextCacheRefreshTick;
    private string          cacheStatusMessage = string.Empty;

    private bool             ipcPaused;
    private IPCEventRecord[] frozenIPCEvents = [];

    public Action? OnOpenEditor { get; set; }

    public bool NeedsMeshSurface =>
        showGroundMeshOverlay ||
        (IsOpen &&
         activeSection is DebugSection.Visualization or DebugSection.SceneAndCollision);

    public bool HasActiveOverlay =>
        showGroundMeshOverlay    ||
        showOffMeshLinksOverlay  ||
        showLogicalLinksOverlay  ||
        showFlightNodesOverlay   ||
        showFlightPortalsOverlay ||
        Volatile.Read(ref sandboxPreview) != null;

    public DebugWindow
    (
        DebugDrawer            debugDrawer,
        GameWorldState         worldState,
        NavDataStore           dataStore,
        NavDataLoader          dataLoader,
        NavCacheStore          cacheStore,
        NavigationService      navigationService,
        NavigationMoveExecutor moveExecutor,
        DebugGameCollision     debugGameCollision,
        DebugLayout            debugLayout,
        PluginIPC              pluginIPC
    )
        : base("Navex 调试台###Navex.DebugWindow")
    {
        this.debugDrawer        = debugDrawer;
        this.worldState         = worldState;
        this.dataStore          = dataStore;
        this.dataLoader         = dataLoader;
        this.cacheStore         = cacheStore;
        this.navigationService  = navigationService;
        this.moveExecutor       = moveExecutor;
        this.debugGameCollision = debugGameCollision;
        this.debugLayout        = debugLayout;
        this.pluginIPC          = pluginIPC;

        Flags         = ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse;
        Size          = new(880f, 580f);
        SizeCondition = ImGuiCond.FirstUseEver;
        SizeConstraints = new WindowSizeConstraints
        {
            MinimumSize = new Vector2(680f,           420f),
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
        activeTheme = NavexTheme.PushWindowTheme();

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

        DrawSandboxPreviewOverlay();
        debugGameCollision.DrawVisualizers();
    }

    public override void Draw()
    {
        var scale         = ImGuiHelpers.GlobalScale;
        var sidebarWidth  = 158f * scale;
        var contentHeight = MathF.Max(1f, ImGui.GetContentRegionAvail().Y);

        using var table = ImRaii.Table("##DebugLayout", 2, ImGuiTableFlags.None);

        if (!table)
            return;

        ImGui.TableSetupColumn("Sidebar", ImGuiTableColumnFlags.WidthFixed, sidebarWidth);
        ImGui.TableSetupColumn("Content", ImGuiTableColumnFlags.WidthStretch);

        ImGui.TableNextRow();
        ImGui.TableSetColumnIndex(0);
        DrawSidebar(contentHeight);

        ImGui.TableSetColumnIndex(1);

        if (ImGui.BeginChild("##DebugContent", new(0f, contentHeight)))
        {
            switch (activeSection)
            {
                case DebugSection.Overview:
                    DrawOverviewSection();
                    break;

                case DebugSection.Visualization:
                    DrawVisualizationSection();
                    break;

                case DebugSection.PathSandbox:
                    DrawPathSandboxSection();
                    break;

                case DebugSection.MoveMonitor:
                    DrawMoveMonitorSection();
                    break;

                case DebugSection.SceneAndCollision:
                    DrawSceneAndCollisionSection();
                    break;

                case DebugSection.IPCMonitor:
                    DrawIPCMonitorSection();
                    break;
            }
        }

        ImGui.EndChild();
    }

    private void DrawSidebar
    (
        float height
    )
    {
        var       scale  = ImGuiHelpers.GlobalScale;
        using var bg     = ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.SidebarBg);
        using var border = ImRaii.PushColor(ImGuiCol.Border,  NavexTheme.Border);
        using var round  = ImRaii.PushStyle(ImGuiStyleVar.ChildRounding, 8f * scale);
        using var pad    = ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(8f * scale, 10f * scale));

        if (ImGui.BeginChild("##DebugSidebar", new(0f, height), true))
        {
            if (NavexTheme.DrawNavButton("##dbg_overview", FontAwesomeIcon.TachometerAlt, "总览与缓存", activeSection == DebugSection.Overview))
                activeSection = DebugSection.Overview;

            if (NavexTheme.DrawNavButton("##dbg_vis", FontAwesomeIcon.LayerGroup, "可视化图层", activeSection == DebugSection.Visualization))
                activeSection = DebugSection.Visualization;

            if (NavexTheme.DrawNavButton("##dbg_sandbox", FontAwesomeIcon.Compass, "寻路沙盒", activeSection == DebugSection.PathSandbox))
                activeSection = DebugSection.PathSandbox;

            if (NavexTheme.DrawNavButton("##dbg_move", FontAwesomeIcon.Running, "移动监视器", activeSection == DebugSection.MoveMonitor))
                activeSection = DebugSection.MoveMonitor;

            if (NavexTheme.DrawNavButton("##dbg_scene", FontAwesomeIcon.Cubes, "场景与碰撞", activeSection == DebugSection.SceneAndCollision))
                activeSection = DebugSection.SceneAndCollision;

            if (NavexTheme.DrawNavButton("##dbg_ipc", FontAwesomeIcon.ExchangeAlt, "IPC 监控", activeSection == DebugSection.IPCMonitor))
                activeSection = DebugSection.IPCMonitor;

            var itemSpacingY    = ImGui.GetStyle().ItemSpacing.Y;
            var navButtonHeight = 34f * scale;
            var footerHeight    = navButtonHeight                 + (itemSpacingY * 3f) + (2f * scale);
            var remainY         = ImGui.GetContentRegionAvail().Y - footerHeight;

            if (remainY > 0f)
                ImGui.Dummy(new(0f, remainY));

            using (ImRaii.PushColor(ImGuiCol.Separator, NavexTheme.Divider))
                ImGui.Separator();

            ImGui.Spacing();

            if (NavexTheme.DrawNavButton("##dbg_open_editor", FontAwesomeIcon.DraftingCompass, "打开区域编辑器", false))
                OnOpenEditor?.Invoke();
        }

        ImGui.EndChild();
    }

    private void DrawOverviewSection()
    {
        var current     = dataStore.Current;
        var territoryID = worldState.CurrentTerritoryID;
        var territory   = worldState.GetLuminaRow<TerritoryType>(territoryID);
        var zoneName    = territory?.PlaceName.ValueNullable?.Name.ExtractText() ?? "未知区域";
        var sceneKey = string.IsNullOrEmpty(dataStore.CurrentSceneKey) ?
                           "<无>" :
                           dataStore.CurrentSceneKey;

        NavexTheme.DrawCard
        (
            "当前区域与导航数据",
            () =>
            {
                ImGui.TextUnformatted($"区域：{zoneName} (TerritoryID = {territoryID})");
                ImGui.TextUnformatted($"场景键：{sceneKey}");
                var orphans = navigationService.OrphanedQueryCount;
                var orphanText = orphans > 0 ?
                                     $" | 滞留线程：{orphans}" :
                                     string.Empty;
                ImGui.TextUnformatted
                (
                    $"参考坐标：{worldState.ReferencePosition:f2} | 并发算路：{navigationService.ActiveQueryCount}{orphanText} | 移动状态：{moveExecutor.GetState()}"
                );

                ImGui.Spacing();

                var groundLabel = FormatLayerStatus("地面", current?.HasGround == true, dataLoader.GroundLoadProgress, out var groundColor);
                NavexTheme.DrawStatusPill(groundLabel, groundColor);

                ImGui.SameLine();

                var flightLabel = FormatLayerStatus("飞行", current?.HasFlight == true, dataLoader.FlightLoadProgress, out var flightColor);
                NavexTheme.DrawStatusPill(flightLabel, flightColor);

                ImGui.Spacing();

                if (current?.Ground is { } ground)
                {
                    ImGui.TextUnformatted
                    (
                        $"地面链接：下落 {ground.GeneratedDropDownLinkCount} | 向上跳 {ground.GeneratedUpwardJumpLinkCount} | 逻辑边 {current.Links.Count}"
                    );
                }

                if (current?.Flight is { } flight)
                {
                    ImGui.TextUnformatted
                    (
                        $"飞行体素：L0={flight.Volume.L0Cells.Length} | L1={flight.Volume.L1Cells.Length} | L2Words={flight.Volume.L2Bits.Length}"
                    );
                    ImGui.TextUnformatted
                    (
                        $"飞行高层图：节点 {flight.Graph.Nodes.Length} | 门户 {flight.Graph.Portals.Length} | 连通分量 {flight.Graph.ComponentCount}"
                    );
                }

                ImGui.Spacing();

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
            }
        );

        RefreshCacheSummaryIfNeeded();

        NavexTheme.DrawCard
        (
            "导航缓存管理",
            () =>
            {
                ImGui.TextUnformatted($"缓存目录：{cacheStore.CacheDirectory.FullName}");
                ImGui.TextUnformatted($"缓存文件：{cachedSummary.FileCount} 个，共 {FormatBytes(cachedSummary.TotalBytes)}");

                if (cacheStatusMessage.Length > 0)
                {
                    using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.AccentHover))
                        ImGui.TextUnformatted(cacheStatusMessage);
                }

                ImGui.Spacing();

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
        );
    }

    private void DrawVisualizationSection()
    {
        var scale = ImGuiHelpers.GlobalScale;

        NavexTheme.DrawCard
        (
            "常驻 3D 可视化图层",
            () =>
            {
                ImGui.Checkbox("常驻显示地面导航网格 (Detour)", ref showGroundMeshOverlay);

                if (showGroundMeshOverlay)
                {
                    using var indent = ImRaii.PushIndent();
                    ImGui.SetNextItemWidth(220f * scale);
                    ImGui.SliderFloat("地面水平渲染距离", ref groundHorizontalDistance, 5f, 300f, "%.0f m");
                    ImGui.SetNextItemWidth(220f * scale);
                    ImGui.SliderFloat("地面垂直渲染距离", ref groundVerticalDistance, 2f, 100f, "%.0f m");
                }

                ImGui.Spacing();
                ImGui.Checkbox("常驻显示离网链接 (Recast Off-Mesh)", ref showOffMeshLinksOverlay);

                if (showOffMeshLinksOverlay)
                {
                    using var indent = ImRaii.PushIndent();
                    ImGui.SetNextItemWidth(220f * scale);
                    ImGui.SliderFloat("离网水平渲染距离", ref offMeshHorizontalDistance, 10f, 300f, "%.0f m");
                    ImGui.SetNextItemWidth(220f * scale);
                    ImGui.SliderFloat("离网垂直渲染距离", ref offMeshVerticalDistance, 5f, 100f, "%.0f m");
                    ImGui.Checkbox("下落##OffMeshDrop", ref showOffMeshDropDown);
                    ImGui.SameLine();
                    ImGui.Checkbox("向上跳##OffMeshJump", ref showOffMeshUpwardJump);
                    ImGui.SameLine();
                    ImGui.Checkbox("手工##OffMeshManual", ref showOffMeshManual);
                    ImGui.SameLine();
                    ImGui.Checkbox("捷径##OffMeshShort", ref showOffMeshShortcut);
                    ImGui.SameLine();
                    ImGui.Checkbox("传送##OffMeshTp", ref showOffMeshTeleport);
                    ImGui.SameLine();
                    ImGui.Checkbox("客户端路径##OffMeshCp", ref showOffMeshClientPath);
                }

                ImGui.Spacing();
                ImGui.Checkbox("常驻显示逻辑链接 (Links)", ref showLogicalLinksOverlay);

                if (showLogicalLinksOverlay)
                {
                    using var indent = ImRaii.PushIndent();
                    ImGui.Checkbox("下落##LinkDrop", ref showLinkDrop);
                    ImGui.SameLine();
                    ImGui.Checkbox("跳跃##LinkJump", ref showLinkJump);
                    ImGui.SameLine();
                    ImGui.Checkbox("捷径##LinkShort", ref showLinkShortcut);
                    ImGui.SameLine();
                    ImGui.Checkbox("传送##LinkTp", ref showLinkTeleport);
                    ImGui.SameLine();
                    ImGui.Checkbox("客户端路径##LinkCp", ref showLinkClientPath);
                }

                ImGui.Spacing();
                ImGui.Checkbox("常驻显示飞行高层图节点", ref showFlightNodesOverlay);
                ImGui.SameLine();
                ImGui.Checkbox("常驻显示飞行门户连线", ref showFlightPortalsOverlay);

                if (showFlightNodesOverlay ||
                    showFlightPortalsOverlay)
                {
                    using var indent = ImRaii.PushIndent();
                    ImGui.SetNextItemWidth(220f * scale);
                    ImGui.SliderFloat("飞行水平渲染距离", ref flightHorizontalDistance, 20f, 500f, "%.0f m");
                    ImGui.SetNextItemWidth(220f * scale);
                    ImGui.SliderFloat("飞行垂直渲染距离", ref flightVerticalDistance, 5f, 150f, "%.0f m");
                }

                ImGui.Spacing();

                if (ImGui.Button("关闭全部常驻图层"))
                {
                    showGroundMeshOverlay    = false;
                    showOffMeshLinksOverlay  = false;
                    showLogicalLinksOverlay  = false;
                    showFlightNodesOverlay   = false;
                    showFlightPortalsOverlay = false;
                }
            }
        );

        NavexTheme.DrawCard
        (
            "底层网格与逻辑边树状检视",
            () =>
            {
                if (detourVisualizer == null &&
                    linksVisualizer  == null)
                {
                    NavexTheme.DrawHelpText("当前区域尚未加载导航数据。");
                    return;
                }

                detourVisualizer?.Draw();
                linksVisualizer?.Draw();
            }
        );
    }

    private void DrawSceneAndCollisionSection()
    {
        using var tabs = ImRaii.TabBar("##SceneCollisionTabs");

        if (!tabs)
            return;

        using (var tab = ImRaii.TabItem("游戏碰撞体 (BGCollision)"))
        {
            if (tab)
                debugGameCollision.Draw();
        }

        using (var tab = ImRaii.TabItem("场景布局 (Layout)"))
        {
            if (tab)
                debugLayout.Draw();
        }
    }

    private void DrawIPCMonitorSection() =>
        NavexTheme.DrawCard
        (
            "IPC 调用监控",
            () =>
            {
                var capturePolling = pluginIPC.CapturePollingQueries;

                if (ImGui.Checkbox("记录高频状态轮询 (IsReady / GetState 等)", ref capturePolling))
                    pluginIPC.CapturePollingQueries = capturePolling;

                ImGui.SameLine();

                if (ImGui.Checkbox("暂停列表刷新", ref ipcPaused) &&
                    ipcPaused)
                    frozenIPCEvents = pluginIPC.GetRecentEvents();

                ImGui.SameLine();

                if (ImGui.Button("清空记录"))
                {
                    pluginIPC.ClearEvents();
                    frozenIPCEvents = [];
                }

                ImGui.TextUnformatted($"累计 IPC 调用次数：{pluginIPC.TotalCallCount}");
                ImGui.Spacing();

                var events = ipcPaused ?
                                 frozenIPCEvents :
                                 pluginIPC.GetRecentEvents();

                using var table = ImRaii.Table
                (
                    "##IPCEventsTable",
                    5,
                    ImGuiTableFlags.Borders | ImGuiTableFlags.RowBg | ImGuiTableFlags.ScrollY | ImGuiTableFlags.Resizable,
                    new(0f, 340f * ImGuiHelpers.GlobalScale)
                );

                if (!table)
                    return;

                ImGui.TableSetupScrollFreeze(0, 1);
                ImGui.TableSetupColumn("时间", ImGuiTableColumnFlags.WidthFixed, 78f  * ImGuiHelpers.GlobalScale);
                ImGui.TableSetupColumn("方法", ImGuiTableColumnFlags.WidthFixed, 170f * ImGuiHelpers.GlobalScale);
                ImGui.TableSetupColumn("耗时", ImGuiTableColumnFlags.WidthFixed, 68f  * ImGuiHelpers.GlobalScale);
                ImGui.TableSetupColumn("结果", ImGuiTableColumnFlags.WidthFixed, 54f  * ImGuiHelpers.GlobalScale);
                ImGui.TableSetupColumn("摘要", ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableHeadersRow();

                for (var i = events.Length - 1; i >= 0; --i)
                {
                    ref readonly var item = ref events[i];
                    ImGui.TableNextRow();

                    ImGui.TableSetColumnIndex(0);
                    ImGui.TextUnformatted(item.Timestamp.ToString("HH:mm:ss"));

                    ImGui.TableSetColumnIndex(1);
                    ImGui.TextUnformatted(item.Method);

                    ImGui.TableSetColumnIndex(2);
                    ImGui.TextUnformatted($"{item.ElapsedMs:f2} ms");

                    ImGui.TableSetColumnIndex(3);

                    using (ImRaii.PushColor
                           (
                               ImGuiCol.Text,
                               item.Succeeded ?
                                   NavexTheme.Success :
                                   NavexTheme.Danger
                           ))
                    {
                        ImGui.TextUnformatted
                        (
                            item.Succeeded ?
                                "成功" :
                                "失败"
                        );
                    }

                    ImGui.TableSetColumnIndex(4);
                    ImGui.TextUnformatted(item.Summary);
                }
            }
        );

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

        color = NavexTheme.TextSecondary;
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
