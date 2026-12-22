using System.Diagnostics;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Utility.Raii;
using Navex.Game;
using Navex.Hosting;
using Navex.Movement;
using Navex.Runtime;
using TerritoryType = Lumina.Excel.Sheets.TerritoryType;

namespace Navex.UI.Views;

internal sealed class SettingsView
(
    PluginConfigStore      configStore,
    GameWorldState         worldState,
    NavDataLoader          dataLoader,
    NavCacheStore          cacheStore,
    NavigationMoveExecutor moveExecutor
)
{
    private enum Section
    {
        General,
        Movement,
        DisplayAndDTR,
        Help
    }

    private static readonly DTRClickAction[] IdleClickActions =
    [
        DTRClickAction.None,
        DTRClickAction.ToggleMainWindow,
        DTRClickAction.TogglePause,
        DTRClickAction.StopMovement,
        DTRClickAction.ReloadNavmesh,
        DTRClickAction.MoveToFlag
    ];

    private static readonly DTRClickAction[] MovingClickActions =
    [
        DTRClickAction.None,
        DTRClickAction.ToggleMainWindow,
        DTRClickAction.TogglePause,
        DTRClickAction.StopMovement,
        DTRClickAction.ReloadNavmesh
    ];

    private static readonly int[]   CacheRetentionPresets = [0, 7, 30];
    private static readonly float[] TolerancePresets      = [0.05f, 0.25f, 0.50f, 1.00f];
    private static readonly float[] StuckPresets          = [1.0f, 2.5f, 5.0f, 8.0f];
    private static readonly float[] LineWidthPresets      = [1.0f, 2.5f, 4.0f, 6.0f];

    private Section         activeSection = Section.General;
    private NavCacheSummary cachedSummary;
    private long            nextCacheRefreshTick;

    public void Draw
    (
        Action onOpenDebug,
        Action onOpenEditor
    )
    {
        var config = configStore.Current;
        var loc    = new Localization(config.UILanguage);

        NavexTheme.DrawWindowTopAccentBar();
        DrawTopStatusBar(loc);

        var scale         = ImGuiHelpers.GlobalScale;
        var sidebarWidth  = MathF.Min(CalculateSidebarWidth(loc, scale), ImGui.GetContentRegionAvail().X * 0.38f);
        var contentHeight = MathF.Max(1f, ImGui.GetContentRegionAvail().Y);

        using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, Vector2.Zero);
        using var spacing = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, Vector2.Zero);
        using var table   = ImRaii.Table("##MainLayout", 2, ImGuiTableFlags.BordersInnerV);

        if (!table)
            return;

        ImGui.TableSetupColumn("Sidebar", ImGuiTableColumnFlags.WidthFixed, sidebarWidth);
        ImGui.TableSetupColumn("Content", ImGuiTableColumnFlags.WidthStretch);

        ImGui.TableNextRow();
        ImGui.TableSetColumnIndex(0);
        DrawSidebar(loc, contentHeight, onOpenDebug, onOpenEditor);

        ImGui.TableSetColumnIndex(1);
        DrawContentArea(config, loc, contentHeight);
    }

    private void DrawTopStatusBar
    (
        Localization loc
    )
    {
        var scale       = ImGuiHelpers.GlobalScale;
        var territoryID = worldState.CurrentTerritoryID;
        var territory   = worldState.GetLuminaRow<TerritoryType>(territoryID);
        var zoneName    = territory?.PlaceName.ValueNullable?.Name.ExtractText();

        if (string.IsNullOrWhiteSpace(zoneName))
            zoneName = loc.UnknownZone;

        var groundProgress = dataLoader.GroundLoadProgress;
        var flightProgress = dataLoader.FlightLoadProgress;
        var moveState      = moveExecutor.GetState();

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

        if (ImGui.IsItemHovered())
            ImGui.SetTooltip($"{loc.ZoneLabel} ID: {territoryID}");

        ImGui.SameLine(0f, 10f * scale);

        var groundLabel = FormatStatusBadge(loc, loc.GroundLabel, dataLoader.IsGroundReady, groundProgress, out var groundColor);
        NavexTheme.DrawStatusPill(groundLabel, groundColor);

        ImGui.SameLine(0f, 6f * scale);

        var flightLabel = FormatStatusBadge(loc, loc.FlightLabel, dataLoader.IsFlightReady, flightProgress, out var flightColor);
        NavexTheme.DrawStatusPill(flightLabel, flightColor);

        if (moveState != NavigationMoveState.Idle)
        {
            ImGui.SameLine(0f, 6f * scale);
            var (moveLabel, moveColor) = moveState switch
            {
                NavigationMoveState.Paused   => (loc.Paused, NavexTheme.Warning),
                NavigationMoveState.Planning => (loc.Planning, NavexTheme.AccentHover),
                _                            => (loc.Moving, NavexTheme.Success)
            };
            NavexTheme.DrawStatusPill(moveLabel, moveColor);
        }

        DrawTopActionButtons(loc, moveState, startPos.X + availW - padX);

        ImGui.EndGroup();

        var rectMax = new Vector2
        (
            startPos.X + availW,
            ImGui.GetItemRectMax().Y + padY
        );

        draw.ChannelsSetCurrent(0);
        draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(NavexTheme.SurfaceLow));
        draw.AddLine(new(startPos.X, rectMax.Y), rectMax, ImGui.GetColorU32(NavexTheme.Border), 1f);
        draw.ChannelsMerge();

        ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y + 1f });
    }

    private void DrawTopActionButtons
    (
        Localization        loc,
        NavigationMoveState moveState,
        float               rightEdgeScreenX
    )
    {
        var scale     = ImGuiHelpers.GlobalScale;
        var spacing   = ImGui.GetStyle().ItemSpacing.X;
        var framePadX = ImGui.GetStyle().FramePadding.X * 2f;

        var reloadText = loc.ReloadAction;
        var totalWidth = CalcIconButtonWidth(FontAwesomeIcon.SyncAlt, reloadText, framePadX, scale);

        string? pauseText = null;
        string? stopText  = null;

        if (moveState != NavigationMoveState.Idle)
        {
            pauseText = moveState == NavigationMoveState.Paused ?
                            loc.ResumeAction :
                            loc.PauseAction;
            stopText   =  loc.StopAction;
            totalWidth += ImGui.CalcTextSize(pauseText).X + framePadX + spacing;
            totalWidth += ImGui.CalcTextSize(stopText).X + framePadX + spacing;
        }

        var currentRightX = ImGui.GetItemRectMax().X;

        if (rightEdgeScreenX - currentRightX > totalWidth + (12f * scale))
        {
            ImGui.SameLine();
            ImGui.SetCursorScreenPos(new(rightEdgeScreenX - totalWidth, ImGui.GetCursorScreenPos().Y));
        }

        if (DrawIconButton("##TopReload", FontAwesomeIcon.SyncAlt, reloadText))
            dataLoader.Reload(true);

        if (pauseText != null &&
            stopText  != null)
        {
            ImGui.SameLine();

            if (ImGui.Button($"{pauseText}##TopPause"))
                moveExecutor.MovementAllowed = !moveExecutor.MovementAllowed;

            ImGui.SameLine();

            if (NavexTheme.DrawDangerButton($"{stopText}##TopStop"))
                moveExecutor.Stop();
        }
    }

    private void DrawSidebar
    (
        Localization loc,
        float        height,
        Action       onOpenDebug,
        Action       onOpenEditor
    )
    {
        var       scale   = ImGuiHelpers.GlobalScale;
        using var bg      = ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.SurfaceLow);
        using var pad     = ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(8f * scale, 10f * scale));
        using var spacing = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 4f * scale));

        if (ImGui.BeginChild("##Sidebar", new(0f, height), false, ImGuiWindowFlags.AlwaysUseWindowPadding))
        {
            if (NavexTheme.DrawNavButton("##nav_general", FontAwesomeIcon.SlidersH, loc.NavGeneral, activeSection == Section.General))
                activeSection = Section.General;

            if (NavexTheme.DrawNavButton("##nav_movement", FontAwesomeIcon.Route, loc.NavMovement, activeSection == Section.Movement))
                activeSection = Section.Movement;

            if (NavexTheme.DrawNavButton("##nav_display", FontAwesomeIcon.Eye, loc.NavDisplayAndDTR, activeSection == Section.DisplayAndDTR))
                activeSection = Section.DisplayAndDTR;

            if (NavexTheme.DrawNavButton("##nav_help", FontAwesomeIcon.QuestionCircle, loc.NavHelp, activeSection == Section.Help))
                activeSection = Section.Help;

            var itemSpacingY    = ImGui.GetStyle().ItemSpacing.Y;
            var navButtonHeight = 32f * scale;
            var footerHeight    = (navButtonHeight * 2f) + ImGui.GetTextLineHeight() + (itemSpacingY * 5f) + (6f * scale);
            var remainY         = ImGui.GetContentRegionAvail().Y - footerHeight;

            if (remainY > 0f)
                ImGui.Dummy(new(0f, remainY));

            using (ImRaii.PushColor(ImGuiCol.Separator, NavexTheme.Divider))
                ImGui.Separator();

            ImGui.Dummy(new(0f, 2f * scale));
            ImGui.SetCursorPosX(ImGui.GetCursorPosX() + (8f * scale));

            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                ImGui.TextUnformatted(loc.DeveloperTools);

            ImGui.Dummy(new(0f, 2f * scale));

            if (NavexTheme.DrawNavButton("##nav_debug", FontAwesomeIcon.Terminal, loc.OpenDebugWindow, false))
                onOpenDebug();

            if (NavexTheme.DrawNavButton("##nav_editor", FontAwesomeIcon.DraftingCompass, loc.OpenEditorWindow, false))
                onOpenEditor();
        }

        ImGui.EndChild();
    }

    private void DrawContentArea
    (
        PluginConfig config,
        Localization loc,
        float        height
    )
    {
        var       scale   = ImGuiHelpers.GlobalScale;
        using var bg      = ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.WindowBg);
        using var pad     = ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(22f * scale, 18f * scale));
        using var spacing = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 6f * scale));

        if (ImGui.BeginChild("##SettingsContent", new(0f, height), false, ImGuiWindowFlags.AlwaysUseWindowPadding))
        {
            switch (activeSection)
            {
                case Section.General:
                    DrawGeneralSection(config, loc);
                    break;

                case Section.Movement:
                    DrawMovementSection(config, loc);
                    break;

                case Section.DisplayAndDTR:
                    DrawDisplayAndDTRSection(config, loc);
                    break;

                case Section.Help:
                    DrawHelpSection(loc);
                    break;
            }
        }

        ImGui.EndChild();
    }

    private void DrawGeneralSection
    (
        PluginConfig config,
        Localization loc
    )
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var labelW = MathF.Min(160f * scale, ImGui.GetContentRegionAvail().X * 0.30f);

        NavexTheme.DrawSectionHeader(loc.CardGeneral);
        ImGui.Dummy(new(0f, 6f * scale));

        DrawFormRow
        (
            "##row_lang",
            loc.LanguageLabel,
            labelW,
            () =>
            {
                ReadOnlySpan<string> primaryNames = [Localization.LanguageNames[0], Localization.LanguageNames[1], Localization.LanguageNames[2]];
                var langIdx   = loc.LanguageIndex;
                var segIdx    = langIdx <= 2 ? langIdx : -1;
                var availW    = ImGui.GetContentRegionAvail().X;
                var moreW     = MathF.Min(110f * scale, availW * 0.32f);
                var segW      = MathF.Max(180f * scale, availW - moreW - (8f * scale));

                if (NavexTheme.DrawSegmentedControl("##lang_seg", primaryNames, ref segIdx, segW) &&
                    segIdx >= 0 && segIdx < 3)
                {
                    config.UILanguage = Localization.Languages[segIdx];
                    configStore.Save();
                }

                ImGui.SameLine(0f, 8f * scale);
                ImGui.SetNextItemWidth(moreW);

                var preview = langIdx >= 3 ?
                                  Localization.LanguageNames[langIdx] :
                                  loc.MoreLanguages;

                using var combo = ImRaii.Combo("##lang_more", preview);
                if (combo)
                {
                    for (var i = 0; i < Localization.Languages.Length; ++i)
                    {
                        var selected = i == langIdx;
                        if (ImGui.Selectable(Localization.LanguageNames[i], selected) && !selected)
                        {
                            config.UILanguage = Localization.Languages[i];
                            configStore.Save();
                        }
                    }
                }
            }
        );

        DrawFormRow
        (
            "##row_autoload",
            loc.AutoLoadStrategy,
            labelW,
            () =>
            {
                var autoLoad = config.AutoLoadNavmesh;
                if (NavexTheme.DrawToggle("##toggle_autoload", loc.AutoLoadNavmesh, ref autoLoad))
                {
                    config.AutoLoadNavmesh = autoLoad;
                    configStore.Save();
                }

                NavexTheme.DrawHelpText(loc.AutoLoadNavmeshHelp);
            }
        );

        DrawSectionDivider();
        RefreshCacheSummaryIfNeeded();

        NavexTheme.DrawSectionHeader(loc.CardCache);
        ImGui.Dummy(new(0f, 6f * scale));

        DrawFormRow
        (
            "##row_cache_days",
            loc.CacheRetentionDays,
            labelW,
            () =>
            {
                var days = config.CacheRetentionDays;
                string[] presetLabels = [loc.PermanentOption, "7", "30"];
                var (changed, deactivated) = NavexTheme.DrawGraduatedSliderInt
                (
                    "##cache_days",
                    loc.RetentionLimit,
                    ref days,
                    0,
                    90,
                    CacheRetentionPresets,
                    presetLabels
                );

                if (changed)
                    config.CacheRetentionDays = days;

                if (deactivated)
                    configStore.Save();

                ImGui.Dummy(new(0f, 2f * scale));
                NavexTheme.DrawHelpText(loc.CacheRetentionDaysHelp);
            }
        );

        DrawFormRow
        (
            "##row_cache_sum",
            loc.CacheSummary,
            labelW,
            () =>
            {
                ImGui.AlignTextToFramePadding();
                ImGui.TextUnformatted($"{cachedSummary.FileCount} · {FormatBytes(cachedSummary.TotalBytes)}");
            }
        );

        DrawFormRow
        (
            "##row_cache_act",
            loc.CacheActions,
            labelW,
            () =>
            {
                if (DrawIconButton("##OpenCache", FontAwesomeIcon.FolderOpen, loc.OpenCacheFolder))
                    OpenDirectory(cacheStore.CacheDirectory);

                ImGui.SameLine(0f, 8f * scale);

                if (DrawIconButton("##PruneCache", FontAwesomeIcon.Broom, loc.ClearExpiredCache))
                {
                    cacheStore.RemoveExpired();
                    nextCacheRefreshTick = 0;
                    RefreshCacheSummaryIfNeeded();
                }
            }
        );
    }

    private void DrawMovementSection
    (
        PluginConfig config,
        Localization loc
    )
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var labelW = MathF.Min(160f * scale, ImGui.GetContentRegionAvail().X * 0.30f);

        NavexTheme.DrawSectionHeader(loc.CardMovementControl);
        ImGui.Dummy(new(0f, 6f * scale));

        DrawFormRow
        (
            "##row_cancel",
            loc.CancelStrategy,
            labelW,
            () =>
            {
                var cancel = config.CancelMoveOnUserInput;
                if (NavexTheme.DrawToggle("##toggle_cancel", loc.CancelMoveOnUserInput, ref cancel))
                {
                    config.CancelMoveOnUserInput = cancel;
                    configStore.Save();
                }

                NavexTheme.DrawHelpText(loc.CancelMoveOnUserInputHelp);
            }
        );

        DrawFormRow
        (
            "##row_tol",
            loc.PathTolerance,
            labelW,
            () =>
            {
                var tol = config.PathTolerance;
                var (changed, deactivated) = NavexTheme.DrawGraduatedSliderFloat
                (
                    "##path_tol",
                    loc.ArrivalDistance,
                    ref tol,
                    0.01f,
                    1.00f,
                    "%.2f",
                    TolerancePresets,
                    "%.2f"
                );

                if (changed)
                    config.PathTolerance = tol;

                if (deactivated)
                    configStore.Save();

                ImGui.Dummy(new(0f, 2f * scale));
                NavexTheme.DrawHelpText(loc.PathToleranceHelp);
            }
        );

        DrawSectionDivider();

        NavexTheme.DrawSectionHeader(loc.CardStuckRecovery);
        ImGui.Dummy(new(0f, 6f * scale));

        DrawFormRow
        (
            "##row_stuck",
            loc.StuckSwitch,
            labelW,
            () =>
            {
                var handle = config.HandlePlayerStuck;
                if (NavexTheme.DrawToggle("##toggle_stuck", loc.HandlePlayerStuck, ref handle))
                {
                    config.HandlePlayerStuck = handle;
                    configStore.Save();
                }

                NavexTheme.DrawHelpText(loc.HandlePlayerStuckHelp);
            }
        );

        if (config.HandlePlayerStuck)
        {
            DrawFormRow
            (
                "##row_stuck_sec",
                loc.UnstuckDetectionSeconds,
                labelW,
                () =>
                {
                    var sec = config.UnstuckDetectionSeconds;
                    var (changed, deactivated) = NavexTheme.DrawGraduatedSliderFloat
                    (
                        "##stuck_sec",
                        loc.StuckThreshold,
                        ref sec,
                        0.5f,
                        10.0f,
                        "%.1f",
                        StuckPresets,
                        "%.1f"
                    );

                    if (changed)
                        config.UnstuckDetectionSeconds = sec;

                    if (deactivated)
                        configStore.Save();

                    ImGui.Dummy(new(0f, 2f * scale));
                    NavexTheme.DrawHelpText(loc.UnstuckDetectionSecondsHelp);
                }
            );
        }
    }

    private void DrawDisplayAndDTRSection
    (
        PluginConfig config,
        Localization loc
    )
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var labelW = MathF.Min(160f * scale, ImGui.GetContentRegionAvail().X * 0.30f);

        NavexTheme.DrawSectionHeader(loc.CardPathOverlay);
        ImGui.Dummy(new(0f, 6f * scale));

        DrawFormRow
        (
            "##row_path_overlay",
            loc.PathDrawing,
            labelW,
            () =>
            {
                var show = config.ShowWaypoints;
                if (NavexTheme.DrawToggle("##toggle_waypoints", loc.ShowWaypoints, ref show))
                {
                    config.ShowWaypoints = show;
                    configStore.Save();
                }

                NavexTheme.DrawHelpText(loc.ShowWaypointsHelp);

                if (config.ShowWaypoints)
                {
                    ImGui.Dummy(new(0f, 4f * scale));
                    DrawAccentIndentedBlock
                    (
                        () =>
                        {
                            var colorByAction = config.ColorWaypointsByAction;
                            if (NavexTheme.DrawToggle("##toggle_color_action", loc.ColorWaypointsByAction, ref colorByAction))
                            {
                                config.ColorWaypointsByAction = colorByAction;
                                configStore.Save();
                            }

                            NavexTheme.DrawHelpText(loc.ColorWaypointsByActionHelp);

                            ImGui.Dummy(new(0f, 2f * scale));

                            var showNodes = config.ShowWaypointNodes;
                            if (NavexTheme.DrawToggle("##toggle_wp_nodes", loc.ShowWaypointNodes, ref showNodes))
                            {
                                config.ShowWaypointNodes = showNodes;
                                configStore.Save();
                            }

                            ImGui.Dummy(new(0f, 4f * scale));

                            var thickness = config.WaypointLineThickness;
                            var (changed, deactivated) = NavexTheme.DrawGraduatedSliderFloat
                            (
                                "##wp_thickness",
                                loc.WaypointLineThickness,
                                ref thickness,
                                1.0f,
                                6.0f,
                                "%.1f",
                                LineWidthPresets,
                                "%.1f"
                            );

                            if (changed)
                                config.WaypointLineThickness = thickness;

                            if (deactivated)
                                configStore.Save();
                        }
                    );
                }
            }
        );

        DrawFormRow
        (
            "##row_hidden_ui",
            loc.HiddenUILabel,
            labelW,
            () =>
            {
                var renderHidden = config.RenderWhenGameUIHidden;
                if (NavexTheme.DrawToggle("##toggle_hidden_ui", loc.RenderWhenGameUIHidden, ref renderHidden))
                {
                    config.RenderWhenGameUIHidden = renderHidden;
                    configStore.Save();
                }

                NavexTheme.DrawHelpText(loc.RenderWhenGameUIHiddenHelp);
            }
        );

        DrawSectionDivider();

        NavexTheme.DrawSectionHeader(loc.CardDTR);
        ImGui.Dummy(new(0f, 6f * scale));

        DrawFormRow
        (
            "##row_dtr_enable",
            loc.EntryToggle,
            labelW,
            () =>
            {
                var enabled = config.EnableDTR;
                if (NavexTheme.DrawToggle("##toggle_dtr", loc.EnableDTR, ref enabled))
                {
                    config.EnableDTR = enabled;
                    configStore.Save();
                }

                NavexTheme.DrawHelpText(loc.EnableDTRHelp);

                if (config.EnableDTR)
                {
                    ImGui.Dummy(new(0f, 4f * scale));
                    var prefix = config.ShowDTRPrefix;
                    if (NavexTheme.DrawToggle("##toggle_dtr_prefix", loc.ShowDTRPrefix, ref prefix))
                    {
                        config.ShowDTRPrefix = prefix;
                        configStore.Save();
                    }
                }
            }
        );

        if (config.EnableDTR)
        {
            DrawFormRow
            (
                "##row_dtr_clicks",
                loc.QuickClickActions,
                labelW,
                () =>
                {
                    using var gridPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(6f * scale, 5f * scale));
                    using var grid    = ImRaii.Table("##DTRClickGrid", 2, ImGuiTableFlags.None);

                    if (!grid)
                        return;

                    ImGui.TableSetupColumn("Left", ImGuiTableColumnFlags.WidthStretch);
                    ImGui.TableSetupColumn("Right", ImGuiTableColumnFlags.WidthStretch);

                    ImGui.TableNextRow();
                    ImGui.TableSetColumnIndex(0);
                    DrawLabeledDTRClickCombo(loc, loc.DTRIdleLeftClick, config.DTRIdleLeftClick, IdleClickActions, value => config.DTRIdleLeftClick = value);
                    ImGui.TableSetColumnIndex(1);
                    DrawLabeledDTRClickCombo(loc, loc.DTRIdleRightClick, config.DTRIdleRightClick, IdleClickActions, value => config.DTRIdleRightClick = value);

                    ImGui.TableNextRow();
                    ImGui.TableSetColumnIndex(0);
                    DrawLabeledDTRClickCombo(loc, loc.DTRMovingLeftClick, config.DTRMovingLeftClick, MovingClickActions, value => config.DTRMovingLeftClick = value);
                    ImGui.TableSetColumnIndex(1);
                    DrawLabeledDTRClickCombo(loc, loc.DTRMovingRightClick, config.DTRMovingRightClick, MovingClickActions, value => config.DTRMovingRightClick = value);
                }
            );
        }
    }

    private static void DrawHelpSection
    (
        Localization loc
    )
    {
        var scale = ImGuiHelpers.GlobalScale;

        NavexTheme.DrawSectionHeader(loc.CardCommands, loc.CommandPrefixHint);
        ImGui.Dummy(new(0f, 8f * scale));

        var lines    = loc.CommandHelp.Split('\n', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
        var notes    = new List<string>();
        var commands = new List<(string Command, string Description)>();

        foreach (var line in lines)
        {
            if (line.StartsWith('/'))
            {
                var colonIdx = line.IndexOfAny(['：', ':']);
                if (colonIdx > 0)
                    commands.Add((line[..colonIdx].Trim(), line[(colonIdx + 1)..].Trim()));
                else
                    commands.Add((line.Trim(), string.Empty));
            }
            else
                notes.Add(line);
        }

        if (commands.Count > 0)
        {
            using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(8f * scale, 5f * scale));
            using var table   = ImRaii.Table("##CommandsTable", 3, ImGuiTableFlags.Borders | ImGuiTableFlags.RowBg);

            if (table)
            {
                var copyBtnW = ImGui.CalcTextSize(loc.CopyAction).X + (22f * scale);
                ImGui.TableSetupColumn("Copy", ImGuiTableColumnFlags.WidthFixed, copyBtnW);
                ImGui.TableSetupColumn("Command", ImGuiTableColumnFlags.WidthStretch, 0.44f);
                ImGui.TableSetupColumn("Desc", ImGuiTableColumnFlags.WidthStretch, 0.56f);

                for (var i = 0; i < commands.Count; ++i)
                {
                    var (cmd, desc) = commands[i];
                    var primary     = ExtractPrimaryCommand(cmd);

                    ImGui.TableNextRow();
                    ImGui.TableSetColumnIndex(0);
                    if (ImGui.SmallButton($"{loc.CopyAction}##cmd{i}"))
                        ImGui.SetClipboardText(primary);

                    ImGui.TableSetColumnIndex(1);
                    using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.AccentHover))
                        ImGui.TextWrapped(cmd);

                    ImGui.TableSetColumnIndex(2);
                    using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextSecondary))
                        ImGui.TextWrapped(desc);
                }
            }
        }

        foreach (var note in notes)
        {
            ImGui.Dummy(new(0f, 8f * scale));
            NavexTheme.DrawCalloutBox(note);
        }
    }

    private static void DrawFormRow
    (
        string id,
        string label,
        float  labelWidth,
        Action drawControl
    )
    {
        var scale = ImGuiHelpers.GlobalScale;

        using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(0f, 6f * scale));
        using var table   = ImRaii.Table(id, 2, ImGuiTableFlags.None);

        if (!table)
            return;

        ImGui.TableSetupColumn("Label", ImGuiTableColumnFlags.WidthFixed, labelWidth);
        ImGui.TableSetupColumn("Control", ImGuiTableColumnFlags.WidthStretch);

        ImGui.TableNextRow();
        ImGui.TableSetColumnIndex(0);
        ImGui.AlignTextToFramePadding();

        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextSecondary))
            ImGui.TextWrapped(label);

        ImGui.TableSetColumnIndex(1);
        var indentW = 12f * scale;
        ImGui.Indent(indentW);
        drawControl();
        ImGui.Unindent(indentW);
    }

    private static void DrawAccentIndentedBlock
    (
        Action drawBody
    )
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var draw   = ImGui.GetWindowDrawList();
        var startP = ImGui.GetCursorScreenPos();
        var padX   = 12f * scale;

        ImGui.SetCursorScreenPos(new(startP.X + padX, startP.Y));
        ImGui.BeginGroup();
        drawBody();
        ImGui.EndGroup();

        var endY = ImGui.GetItemRectMax().Y;
        draw.AddRectFilled(startP, new(startP.X + (2f * scale), endY), ImGui.GetColorU32(NavexTheme.Border));
        ImGui.SetCursorScreenPos(new(startP.X, endY));
        ImGui.Dummy(new(0f, 2f * scale));
    }

    private static void DrawSectionDivider()
    {
        var scale = ImGuiHelpers.GlobalScale;
        ImGui.Dummy(new(0f, 10f * scale));

        using (ImRaii.PushColor(ImGuiCol.Separator, NavexTheme.Divider))
            ImGui.Separator();

        ImGui.Dummy(new(0f, 10f * scale));
    }

    private void DrawLabeledDTRClickCombo
    (
        Localization           loc,
        string                 label,
        DTRClickAction         current,
        DTRClickAction[]       options,
        Action<DTRClickAction> setter
    )
    {
        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted(label);

        ImGui.SetNextItemWidth(-1f);

        using var combo = ImRaii.Combo($"##{label}", loc.FormatDTRClickAction(current));

        if (!combo)
            return;

        foreach (var candidate in options)
        {
            var selected = candidate == current;

            if (ImGui.Selectable(loc.FormatDTRClickAction(candidate), selected) &&
                !selected)
            {
                setter(candidate);
                configStore.Save();
            }
        }
    }

    private static float CalcIconButtonWidth
    (
        FontAwesomeIcon icon,
        string          text,
        float           framePadX,
        float           scale
    )
    {
        float iconW;
        using (ImRaii.PushFont(UiBuilder.IconFont))
            iconW = ImGui.CalcTextSize(icon.ToIconString()).X;

        return iconW + (6f * scale) + ImGui.CalcTextSize(text).X + framePadX;
    }

    private static bool DrawIconButton
    (
        string          id,
        FontAwesomeIcon icon,
        string          text
    )
    {
        var scale    = ImGuiHelpers.GlobalScale;
        var framePad = ImGui.GetStyle().FramePadding;
        var iconText = icon.ToIconString();
        float iconW;

        using (ImRaii.PushFont(UiBuilder.IconFont))
            iconW = ImGui.CalcTextSize(iconText).X;

        var textSize = ImGui.CalcTextSize(text);
        var gap      = 6f * scale;
        var width    = iconW + gap + textSize.X + (framePad.X * 2f);
        var height   = ImGui.GetFrameHeight();

        var pos     = ImGui.GetCursorScreenPos();
        var clicked = ImGui.InvisibleButton(id, new(width, height));
        var hovered = ImGui.IsItemHovered();
        var active  = ImGui.IsItemActive();
        var draw    = ImGui.GetWindowDrawList();
        var max     = new Vector2(pos.X + width, pos.Y + height);

        var bg = active ?
                     NavexTheme.Accent :
                     hovered ?
                         NavexTheme.SurfaceHighest :
                         NavexTheme.SurfaceHigh;
        var fg = active ?
                     NavexTheme.OnAccent :
                     NavexTheme.TextPrimary;

        draw.AddRectFilled(pos, max, ImGui.GetColorU32(bg), 2f * scale);
        draw.AddRect(pos, max, ImGui.GetColorU32(hovered ? NavexTheme.AccentHover : NavexTheme.Border), 2f * scale, ImDrawFlags.None, 1f);

        using (ImRaii.PushFont(UiBuilder.IconFont))
        {
            var iconSize = ImGui.CalcTextSize(iconText);
            draw.AddText(new(pos.X + framePad.X, pos.Y + ((height - iconSize.Y) * 0.5f)), ImGui.GetColorU32(fg), iconText);
        }

        draw.AddText(new(pos.X + framePad.X + iconW + gap, pos.Y + ((height - textSize.Y) * 0.5f)), ImGui.GetColorU32(fg), text);
        return clicked;
    }

    private void RefreshCacheSummaryIfNeeded()
    {
        var now = Environment.TickCount64;

        if (now < nextCacheRefreshTick)
            return;

        cachedSummary        = cacheStore.GetSummary();
        nextCacheRefreshTick = now + 3000;
    }

    private static float CalculateSidebarWidth
    (
        Localization loc,
        float        scale
    )
    {
        var maxNavLabelWidth = 0f;
        maxNavLabelWidth = MathF.Max(maxNavLabelWidth, ImGui.CalcTextSize(loc.NavGeneral).X);
        maxNavLabelWidth = MathF.Max(maxNavLabelWidth, ImGui.CalcTextSize(loc.NavMovement).X);
        maxNavLabelWidth = MathF.Max(maxNavLabelWidth, ImGui.CalcTextSize(loc.NavDisplayAndDTR).X);
        maxNavLabelWidth = MathF.Max(maxNavLabelWidth, ImGui.CalcTextSize(loc.NavHelp).X);
        maxNavLabelWidth = MathF.Max(maxNavLabelWidth, ImGui.CalcTextSize(loc.OpenDebugWindow).X);
        maxNavLabelWidth = MathF.Max(maxNavLabelWidth, ImGui.CalcTextSize(loc.OpenEditorWindow).X);

        var navContentWidth    = maxNavLabelWidth + (46f * scale);
        var headerContentWidth = ImGui.CalcTextSize(loc.DeveloperTools).X + (16f * scale);
        var desiredWidth       = MathF.Max(navContentWidth, headerContentWidth) + (20f * scale);

        return MathF.Max(170f * scale, MathF.Ceiling(desiredWidth));
    }

    private static string FormatStatusBadge
    (
        Localization loc,
        string       prefix,
        bool         ready,
        float        progress,
        out Vector4  color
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
            return $"{prefix} {loc.Ready}";
        }

        color = NavexTheme.TextMuted;
        return $"{prefix} {loc.NotReady}";
    }

    private static string ExtractPrimaryCommand
    (
        string line
    )
    {
        var colonIdx = line.IndexOfAny(['：', ':']);
        var prefix = colonIdx > 0 ?
                         line[..colonIdx] :
                         line;
        var orIdx = prefix.IndexOf('或');

        if (orIdx > 0)
            prefix = prefix[..orIdx];

        return prefix.Trim();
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
