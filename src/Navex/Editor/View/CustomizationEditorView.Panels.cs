using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Utility.Raii;
using Navex.Editor.Draft;
using Navex.UI;
using Operation = Navex.Editor.Draft.CustomizationPreviewBuilder.Operation;

namespace Navex.Editor.View;

internal sealed partial class CustomizationEditorView
{
    private void DrawTopToolbar(DraftDocument? active, System.Action? onOpenDebug, System.Action? onOpenMain)
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var availW = ImGui.GetContentRegionAvail().X;
        var draw   = ImGui.GetWindowDrawList();
        var padX   = 12f * scale;
        var padY   = 6f * scale;

        draw.ChannelsSplit(2);
        draw.ChannelsSetCurrent(1);

        var startPos = ImGui.GetCursorScreenPos();
        ImGui.SetCursorScreenPos(new(startPos.X + padX, startPos.Y + padY));
        ImGui.BeginGroup();

        // Shortcuts
        var shortcuts = ImGui.IsWindowFocused(ImGuiFocusedFlags.RootAndChildWindows) &&
                        !ImGui.GetIO().WantTextInput                                 &&
                        ImGui.GetIO().KeyCtrl;

        if (active != null && shortcuts && ImGui.IsKeyPressed(ImGuiKey.S))
            Save();

        if (active != null && shortcuts && ImGui.IsKeyPressed(ImGuiKey.Z) && active.UndoCount > 0)
        {
            world.Cancel();
            active.Restore(false);
            focusSelection = true;
        }

        if (active != null && shortcuts && ImGui.IsKeyPressed(ImGuiKey.Y) && active.RedoCount > 0)
        {
            world.Cancel();
            active.Restore(true);
            focusSelection = true;
        }

        // Zone label
        ImGui.AlignTextToFramePadding();
        ImGui.TextUnformatted(store.TerritoryName);
        if (ImGui.IsItemHovered())
            ImGui.SetTooltip(store.TerritoryKey);

        ImGui.SameLine(0f, 5f * scale);
        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted($"{store.TerritoryID}");

        ImGui.SameLine(0f, 8f * scale);
        ImGui.SetNextItemWidth(Math.Clamp(availW * 0.13f, 100f * scale, 160f * scale));

        if (ImGui.BeginCombo("##workspace", active?.Workspace.WorkspaceName ?? "选择工作区..."))
        {
            foreach (var workspace in store.Workspaces)
            {
                if (ImGui.Selectable($"{workspace.WorkspaceName}##{workspace.WorkspaceId}", active?.Workspace == workspace) &&
                    active?.Workspace != workspace)
                {
                    SelectWorkspace(workspace);
                    Save();
                }
            }

            ImGui.EndCombo();
        }

        ImGui.SameLine(0f, 5f * scale);

        if (active == null ? NavexTheme.DrawAccentButton("+ 新建工作区##new_ws") : ImGui.Button("+ 新建##new_ws"))
            ImGui.OpenPopup("new-workspace");

        if (ImGui.BeginPopup("new-workspace"))
        {
            if (ImGui.Selectable("空白工作区"))
                AddWorkspace(new(), "工作区");
            if (active != null && ImGui.Selectable("复制当前草稿"))
                AddWorkspace(active.Draft.Clone(), "副本");
            if (!builder.Running && ImGui.Selectable("从区域定制导入"))
                Start(Operation.Import);
            ImGui.EndPopup();
        }

        if (active != null)
        {
            ImGui.SameLine(0f, 4f * scale);

            var saveLabel = dirty ? "保存 *" : "保存";
            if (dirty ? NavexTheme.DrawAccentButton($"{saveLabel}##ed_save") : ImGui.Button($"{saveLabel}##ed_save"))
                Save();

            ImGui.SameLine(0f, 4f * scale);
            if (ImGui.Button("工作区与导出##ws_popup_btn"))
                ImGui.OpenPopup("workspace-popup");

            using (ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(14f * scale, 12f * scale)))
            {
                if (ImGui.BeginPopup("workspace-popup"))
                {
                    DrawWorkspacePopupContent(active);
                    ImGui.EndPopup();
                }
            }

            // Tools cluster
            ImGui.SameLine(0f, 12f * scale);

            if (world.Busy)
            {
                if (NavexTheme.DrawDangerButton("取消 (Esc)##ed_cancel_tool"))
                    world.Cancel();
                ImGui.SameLine(0f, 6f * scale);
                ImGui.AlignTextToFramePadding();
                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.Warning))
                    ImGui.TextUnformatted(world.Prompt);
            }
            else
            {
                using (ImRaii.Disabled(builder.Running))
                {
                    if (ImGui.Button("拾取碰撞体##ed_pick_scene"))
                    {
                        page = Page.Scene;
                        if (browser == null)
                            Start(Operation.Original);
                        if (browser != null || builder.Running)
                            world.SelectScene();
                    }
                }

                ImGui.SameLine(0f, 4f * scale);

                if (ImGui.Button("拾取草稿##ed_pick_draft"))
                {
                    page = Page.Draft;
                    world.SelectDraft();
                }

                ImGui.SameLine(0f, 4f * scale);

                if (ImGui.Button("两点放置##ed_place"))
                    ImGui.OpenPopup("placement");

                if (ImGui.BeginPopup("placement"))
                {
                    world.DrawPlacementMenuItems();
                    ImGui.EndPopup();
                }

                ImGui.SameLine(0f, 8f * scale);
                var showAll = world.ShowAll;
                if (NavexTheme.DrawToggle("##ed_show_all", "显示草稿", ref showAll))
                    world.ShowAll = showAll;
            }

            // Right-side actions (row 1 keeps it clean, wraps naturally if narrow)
            var undoLabel   = $"撤销 {active.UndoCount}";
            var redoLabel   = $"重做 {active.RedoCount}";
            var buildLabel  = "构建预览";
            var exportLabel = "导出 C#";
            var debugLabel  = "调试台";
            var mainLabel   = "主设置";
            var btnPadX     = ImGui.GetStyle().FramePadding.X * 2f;
            var gap         = 4f * scale;

            var rightW = ImGui.CalcTextSize(undoLabel).X + btnPadX +
                         ImGui.CalcTextSize(redoLabel).X + btnPadX +
                         ImGui.CalcTextSize(buildLabel).X + btnPadX +
                         ImGui.CalcTextSize(exportLabel).X + btnPadX +
                         (onOpenDebug != null ? ImGui.CalcTextSize(debugLabel).X + btnPadX + gap : 0f) +
                         (onOpenMain != null ? ImGui.CalcTextSize(mainLabel).X + btnPadX + gap : 0f) +
                         (gap * 4f);
            var rightEdge = startPos.X + availW - padX;
            var curRight  = ImGui.GetItemRectMax().X;

            if (rightEdge - curRight > rightW + (10f * scale))
            {
                ImGui.SameLine();
                ImGui.SetCursorScreenPos(new(rightEdge - rightW, ImGui.GetCursorScreenPos().Y));
            }

            using (ImRaii.Disabled(active.UndoCount == 0))
            {
                if (ImGui.Button($"{undoLabel}###undo"))
                {
                    world.Cancel();
                    active.Restore(false);
                    focusSelection = true;
                }
            }

            ImGui.SameLine(0f, gap);

            using (ImRaii.Disabled(active.RedoCount == 0))
            {
                if (ImGui.Button($"{redoLabel}###redo"))
                {
                    world.Cancel();
                    active.Restore(true);
                    focusSelection = true;
                }
            }

            ImGui.SameLine(0f, gap);

            using (ImRaii.Disabled(builder.Running))
            {
                if (ImGui.Button($"{buildLabel}##ed_build"))
                    Start(Operation.Build);
            }

            ImGui.SameLine(0f, gap);

            using (ImRaii.PushId("ed_export"))
            {
                if (NavexTheme.DrawAccentButton(exportLabel))
                    ExportDraft(active);
            }

            if (onOpenDebug != null)
            {
                ImGui.SameLine(0f, gap);
                if (ImGui.Button($"{debugLabel}##ed_open_dbg"))
                    onOpenDebug();
            }

            if (onOpenMain != null)
            {
                ImGui.SameLine(0f, gap);
                if (ImGui.Button($"{mainLabel}##ed_open_main"))
                    onOpenMain();
            }
        }
        else
        {
            var statusLabel = "工作区未初始化";
            var debugLabel  = "调试台";
            var mainLabel   = "主设置";
            var btnPadX     = ImGui.GetStyle().FramePadding.X * 2f;
            var rightW      = ImGui.CalcTextSize(statusLabel).X + (24f * scale) +
                              (onOpenDebug != null ? ImGui.CalcTextSize(debugLabel).X + btnPadX + (6f * scale) : 0f) +
                              (onOpenMain != null ? ImGui.CalcTextSize(mainLabel).X + btnPadX + (6f * scale) : 0f);
            var rightEdge = startPos.X + availW - padX;
            var curRight  = ImGui.GetItemRectMax().X;

            if (rightEdge - curRight > rightW + (10f * scale))
            {
                ImGui.SameLine();
                ImGui.SetCursorScreenPos(new(rightEdge - rightW, ImGui.GetCursorScreenPos().Y));
            }

            NavexTheme.DrawStatusPill(statusLabel, NavexTheme.TextMuted);

            if (onOpenDebug != null)
            {
                ImGui.SameLine(0f, 6f * scale);
                if (ImGui.Button($"{debugLabel}##ed_open_dbg0"))
                    onOpenDebug();
            }

            if (onOpenMain != null)
            {
                ImGui.SameLine(0f, 6f * scale);
                if (ImGui.Button($"{mainLabel}##ed_open_main0"))
                    onOpenMain();
            }
        }

        ImGui.EndGroup();

        var rectMax = new Vector2(startPos.X + availW, ImGui.GetItemRectMax().Y + padY);

        draw.ChannelsSetCurrent(0);
        draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(NavexTheme.SurfaceLow));
        draw.AddLine(new(startPos.X, rectMax.Y), rectMax, ImGui.GetColorU32(NavexTheme.Border), 1f);
        draw.ChannelsMerge();

        ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y + 1f });
    }

    private void DrawStatusBanners()
    {
        var scale = ImGuiHelpers.GlobalScale;

        if (saveError != null)
        {
            using var pad = ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(12f * scale, 6f * scale));
            NavexTheme.DrawCalloutBox(saveError, NavexTheme.Danger);
            if (ImGui.SmallButton("重新保存##ed_resave"))
                Save();
        }

        if (builder.Running)
        {
            var title = operation switch
            {
                Operation.Build   => "构建导航预览",
                Operation.Import  => "导入区域定制",
                Operation.Extract => "提取草稿场景",
                _                 => "提取原始场景"
            };

            var draw     = ImGui.GetWindowDrawList();
            var startPos = ImGui.GetCursorScreenPos();
            var availW   = ImGui.GetContentRegionAvail().X;
            var padX     = 12f * scale;
            var padY     = 4f * scale;

            draw.ChannelsSplit(2);
            draw.ChannelsSetCurrent(1);
            ImGui.SetCursorScreenPos(new(startPos.X + padX, startPos.Y + padY));
            ImGui.BeginGroup();

            if (ImGui.SmallButton("取消任务##ed_cancel_build"))
            {
                builder.Cancel();
                if (browser == null && page == Page.Scene)
                    world.Cancel();
                status = "任务已取消";
            }

            ImGui.SameLine(0f, 8f * scale);
            ImGui.ProgressBar(builder.Progress, new(MathF.Max(120f * scale, availW - (120f * scale)), ImGui.GetTextLineHeight()), $"{title} · {builder.Progress:P0}");
            ImGui.EndGroup();

            var rectMax = new Vector2(startPos.X + availW, ImGui.GetItemRectMax().Y + padY);
            draw.ChannelsSetCurrent(0);
            draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(NavexTheme.SurfaceLowest));
            draw.AddLine(new(startPos.X, rectMax.Y), rectMax, ImGui.GetColorU32(NavexTheme.Border), 1f);
            draw.ChannelsMerge();
            ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y + 1f });
        }

        if (error != null)
        {
            var draw     = ImGui.GetWindowDrawList();
            var startPos = ImGui.GetCursorScreenPos();
            var availW   = ImGui.GetContentRegionAvail().X;
            var padX     = 12f * scale;
            var padY     = 4f * scale;

            draw.ChannelsSplit(2);
            draw.ChannelsSetCurrent(1);
            ImGui.SetCursorScreenPos(new(startPos.X + padX, startPos.Y + padY));
            ImGui.BeginGroup();

            if (ImGui.SmallButton("关闭提示##ed_dismiss_err"))
                error = null;

            if (error != null)
            {
                ImGui.SameLine(0f, 8f * scale);
                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.Danger))
                    ImGui.TextWrapped(error);
            }

            ImGui.EndGroup();

            var rectMax = new Vector2(startPos.X + availW, ImGui.GetItemRectMax().Y + padY);
            draw.ChannelsSetCurrent(0);
            draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(NavexTheme.DangerContainer with { W = 0.55f }));
            draw.AddLine(new(startPos.X, rectMax.Y), rectMax, ImGui.GetColorU32(NavexTheme.Danger with { W = 0.5f }), 1f);
            draw.ChannelsMerge();
            ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y + 1f });
        }
    }

    private void DrawEmptyWorkspaceOnboarding(float bodyHeight)
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var availW = ImGui.GetContentRegionAvail().X;

        if (ImGui.BeginChild("##editor_onboarding", new(availW, bodyHeight), false, ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse))
        {
            var cardW   = MathF.Min(600f * scale, MathF.Max(360f * scale, availW - (40f * scale)));
            var minH    = 220f * scale;
            var maxH    = MathF.Max(minH, bodyHeight - (16f * scale));
            var estH    = onboardingCardHeight > 0f ? onboardingCardHeight : 270f * scale;
            var cardH   = Math.Clamp(estH, minH, maxH);
            var offsetX = MathF.Max(0f, (availW - cardW) * 0.5f);
            var offsetY = MathF.Max(16f * scale, (bodyHeight - cardH) * 0.42f);

            ImGui.SetCursorPos(new(offsetX, offsetY));

            using var cardBg  = ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.SurfaceBg);
            using var cardBd  = ImRaii.PushColor(ImGuiCol.Border, NavexTheme.Border);
            using var cardPad = ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(20f * scale, 18f * scale));
            using var cardSp  = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 6f * scale));

            if (ImGui.BeginChild("##OnboardingCard", new(cardW, cardH), true, ImGuiWindowFlags.AlwaysUseWindowPadding | ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse))
            {
                NavexTheme.DrawSectionHeader("此区域暂无工作区", $"{store.TerritoryName} · TerritoryID {store.TerritoryID}");
                ImGui.Dummy(new(0f, 4f * scale));
                ImGui.Separator();
                ImGui.Dummy(new(0f, 6f * scale));

                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextSecondary))
                    ImGui.TextWrapped("初始化工作区后即可解锁左侧大纲树（草稿对象与场景网格）、属性检视器及实时构建预览。请选择一种起步方式：");

                ImGui.Dummy(new(0f, 10f * scale));

                var subCardH = 128f * scale;
                using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(6f * scale, 0f)))
                using (var cards = ImRaii.Table("##OnboardingCards", 2, ImGuiTableFlags.None))
                {
                    if (cards)
                    {
                        ImGui.TableSetupColumn("Blank", ImGuiTableColumnFlags.WidthStretch, 0.5f);
                        ImGui.TableSetupColumn("Import", ImGuiTableColumnFlags.WidthStretch, 0.5f);
                        ImGui.TableNextRow();

                        ImGui.TableSetColumnIndex(0);
                        DrawOnboardingOptionCard
                        (
                            "##ob_card_blank",
                            "创建空白工作区",
                            "从零开始直接在当前场景中手动放置碰撞盒、区域体积与离网连接。",
                            subCardH,
                            () =>
                            {
                                if (NavexTheme.DrawAccentButton("创建空白工作区##ob_blank", new(-1f, 0f)))
                                    AddWorkspace(new(), "工作区");
                            }
                        );

                        ImGui.TableSetColumnIndex(1);
                        DrawOnboardingOptionCard
                        (
                            "##ob_card_import",
                            "从区域定制导入",
                            "读取当前场景已有的定制并构建网格，完成后自动生成可编辑的独立草稿。",
                            subCardH,
                            () =>
                            {
                                using (ImRaii.Disabled(builder.Running))
                                {
                                    if (ImGui.Button("从区域定制导入##ob_import", new(-1f, 0f)))
                                        Start(Operation.Import);
                                }
                            }
                        );
                    }
                }

                onboardingCardHeight = ImGui.GetCursorPosY() + (18f * scale);
            }

            ImGui.EndChild();
        }

        ImGui.EndChild();
    }

    private static void DrawOnboardingOptionCard
    (
        string        id,
        string        title,
        string        description,
        float         height,
        System.Action drawButton
    )
    {
        var       scale = ImGuiHelpers.GlobalScale;
        using var bg    = ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.SurfaceLow);
        using var bd    = ImRaii.PushColor(ImGuiCol.Border, NavexTheme.Border);
        using var pad   = ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(14f * scale, 12f * scale));
        using var sp    = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(6f * scale, 5f * scale));

        if (ImGui.BeginChild(id, new(0f, height), true, ImGuiWindowFlags.AlwaysUseWindowPadding | ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse))
        {
            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.AccentHover))
                ImGui.TextUnformatted(title);

            NavexTheme.DrawHelpText(description);

            var remainY = ImGui.GetContentRegionAvail().Y - ImGui.GetFrameHeight();
            if (remainY > 0f)
                ImGui.Dummy(new(0f, remainY));

            drawButton();
        }

        ImGui.EndChild();
    }

    private void DrawThreeColumnWorkspace(DraftDocument active, float bodyHeight)
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var availW = ImGui.GetContentRegionAvail().X;
        var leftW  = Math.Clamp(availW * 0.23f, 220f * scale, 290f * scale);
        var rightW = Math.Clamp(availW * 0.24f, 230f * scale, 300f * scale);

        world.HoveredDraft = null;

        using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, Vector2.Zero);
        using var spacing = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, Vector2.Zero);
        using var grid    = ImRaii.Table("##EditorThreeCol", 3, ImGuiTableFlags.BordersInnerV | ImGuiTableFlags.Resizable);

        if (!grid)
            return;

        ImGui.TableSetupColumn("Outliner", ImGuiTableColumnFlags.WidthFixed, leftW);
        ImGui.TableSetupColumn("Inspector", ImGuiTableColumnFlags.WidthStretch);
        ImGui.TableSetupColumn("BuildPreview", ImGuiTableColumnFlags.WidthFixed, rightW);

        ImGui.TableNextRow();

        // Left: Outliner / Scene Browser
        ImGui.TableSetColumnIndex(0);
        using (ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.SurfaceLow))
        using (ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(10f * scale, 10f * scale)))
        using (ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(6f * scale, 5f * scale)))
        {
            if (ImGui.BeginChild("##ed_left_pane", new(0f, bodyHeight), false, ImGuiWindowFlags.AlwaysUseWindowPadding))
            {
                ImGui.PushID(active.Workspace.WorkspaceId);
                DrawLeftOutliner(active);
                ImGui.PopID();
            }

            ImGui.EndChild();
        }

        // Center: Inspector / Scene Details
        ImGui.TableSetColumnIndex(1);
        using (ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.WindowBg))
        using (ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(16f * scale, 14f * scale)))
        using (ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 6f * scale)))
        {
            if (ImGui.BeginChild("##ed_center_pane", new(0f, bodyHeight), false, ImGuiWindowFlags.AlwaysUseWindowPadding))
            {
                ImGui.PushID(active.Workspace.WorkspaceId);
                DrawCenterInspector(active);
                ImGui.PopID();
            }

            ImGui.EndChild();
        }

        // Right: Build Overrides + Validation & Preview
        ImGui.TableSetColumnIndex(2);
        using (ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.SurfaceLow))
        using (ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(12f * scale, 12f * scale)))
        using (ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 6f * scale)))
        {
            if (ImGui.BeginChild("##ed_right_pane", new(0f, bodyHeight), false, ImGuiWindowFlags.AlwaysUseWindowPadding))
            {
                ImGui.PushID(active.Workspace.WorkspaceId);
                DrawRightBuildPanel(active);
                ImGui.PopID();
            }

            ImGui.EndChild();
        }
    }

    private void DrawLeftOutliner(DraftDocument active)
    {
        var scale      = ImGuiHelpers.GlobalScale;
        var totalDraft = 0;

        foreach (var sec in DraftDocument.Sections)
            totalDraft += sec.Items(active.Draft).Count;

        var sceneCountText = scene != null ?
                                 $"场景网格 ({scene.Meshes.Count:N0})" :
                                 "场景网格";
        ReadOnlySpan<string> tabs = [$"草稿对象 ({totalDraft})", sceneCountText];
        var tabIdx = (int)page;

        if (NavexTheme.DrawSegmentedControl("##ed_left_tabs", tabs, ref tabIdx))
        {
            world.Cancel();
            page = (Page)tabIdx;
            if (page == Page.Scene && browser == null)
                Start(Operation.Original);
        }

        ImGui.Dummy(new(0f, 3f * scale));

        if (page == Page.Scene)
        {
            using (ImRaii.Disabled(builder.Running))
            {
                if (ImGui.SmallButton("提取原始##sc_orig"))
                    Start(Operation.Original);
                ImGui.SameLine(0f, 4f * scale);
                if (ImGui.SmallButton("提取草稿##sc_draft"))
                    Start(Operation.Extract);
            }

            if (browser == null)
            {
                ImGui.Dummy(new(0f, 4f * scale));
                NavexTheme.DrawHelpText("提取场景后可以浏览网格、拾取三角形并创建补丁。仅提取几何，不构建导航网格。");
                return;
            }

            ImGui.Dummy(new(0f, 2f * scale));
            if (originalScene)
                NavexTheme.DrawStatusPill("原始场景", NavexTheme.AccentHover);
            else if (sceneRevision == active.Revision)
                NavexTheme.DrawStatusPill("草稿场景", NavexTheme.Success);
            else
                NavexTheme.DrawStatusPill("草稿已更改，请重新提取", NavexTheme.Warning);

            ImGui.Dummy(new(0f, 2f * scale));
            browser.DrawList(collision);
            return;
        }

        // Draft mode: filter + add button
        var addW    = 52f * scale;
        var filterW = MathF.Max(60f * scale, ImGui.GetContentRegionAvail().X - addW - (4f * scale));
        ImGui.SetNextItemWidth(filterW);
        ImGui.InputTextWithHint("##ed_search", "筛选类型、备注或键...", ref search, 128);
        ImGui.SameLine(0f, 4f * scale);

        if (ImGui.Button("新增##ed_add_item", new(addW, 0f)))
        {
            world.Cancel();
            search         = "";
            focusSelection = true;
            AddDefaultItemToSection(active, active.Current);
        }

        ImGui.Dummy(new(0f, 2f * scale));
        ImGui.Separator();
        ImGui.Dummy(new(0f, 2f * scale));

        if (focusSelection && search.Length > 0)
            search = "";

        if (ImGui.BeginChild("##ed_outline_tree", Vector2.Zero, false))
        {
            for (var sIdx = 0; sIdx < DraftDocument.Sections.Length; ++sIdx)
            {
                var section = DraftDocument.Sections[sIdx];
                var items   = section.Items(active.Draft);

                if (focusSelection && active.Current == section)
                    sectionExpanded[sIdx] = true;

                // Section header row
                var expanded  = sectionExpanded[sIdx];
                var isCurSec  = active.Current == section;
                var rowStart  = ImGui.GetCursorScreenPos();
                var rowAvailW = ImGui.GetContentRegionAvail().X;
                var rowH      = MathF.Max(24f * scale, ImGui.GetTextLineHeight() + (6f * scale));
                var draw      = ImGui.GetWindowDrawList();

                var clicked = ImGui.InvisibleButton($"##sec_hdr_{sIdx}", new(rowAvailW, rowH));
                var hovered = ImGui.IsItemHovered();

                if (clicked)
                {
                    sectionExpanded[sIdx] = !expanded;
                    expanded              = !expanded;
                    if (!isCurSec)
                        active.Select(section, items.Count > 0 ? 0 : -1);
                }

                if (hovered)
                    draw.AddRectFilled(rowStart, new(rowStart.X + rowAvailW, rowStart.Y + rowH), ImGui.GetColorU32(NavexTheme.SurfaceHigh), 2f * scale);

                var headerColor = isCurSec ? NavexTheme.AccentHover : NavexTheme.TextSecondary;
                var headerColU32 = ImGui.GetColorU32(headerColor);
                var triCenter   = new Vector2(rowStart.X + (9f * scale), rowStart.Y + (rowH * 0.5f));
                var triHalf     = 3.5f * scale;

                if (expanded)
                {
                    draw.AddTriangleFilled
                    (
                        new(triCenter.X - triHalf, triCenter.Y - (triHalf * 0.55f)),
                        new(triCenter.X + triHalf, triCenter.Y - (triHalf * 0.55f)),
                        new(triCenter.X, triCenter.Y + (triHalf * 0.75f)),
                        headerColU32
                    );
                }
                else
                {
                    draw.AddTriangleFilled
                    (
                        new(triCenter.X - (triHalf * 0.55f), triCenter.Y - triHalf),
                        new(triCenter.X + (triHalf * 0.75f), triCenter.Y),
                        new(triCenter.X - (triHalf * 0.55f), triCenter.Y + triHalf),
                        headerColU32
                    );
                }

                var textY = rowStart.Y + ((rowH - ImGui.GetTextLineHeight()) * 0.5f);
                draw.AddText(new(rowStart.X + (18f * scale), textY), headerColU32, section.Title);

                var countText = items.Count.ToString();
                var countW    = ImGui.CalcTextSize(countText).X;
                draw.AddText(new(rowStart.X + rowAvailW - countW - (6f * scale), textY), ImGui.GetColorU32(items.Count > 0 ? NavexTheme.AccentHover : NavexTheme.TextMuted), countText);

                if (!expanded)
                    continue;

                for (var index = 0; index < items.Count; ++index)
                {
                    var item  = items[index]!;
                    var label = FormatItemTitle(item);
                    if (search.Length > 0 && !label.Contains(search, StringComparison.OrdinalIgnoreCase))
                        continue;

                    var isSelected = active.Current == section && index == active.Index;
                    var isEnabled  = DraftDocument.Enabled(item);
                    var itemStart  = ImGui.GetCursorScreenPos();
                    var itemH      = MathF.Max(22f * scale, ImGui.GetTextLineHeight() + (5f * scale));

                    ImGui.PushID((sIdx * 10000) + index);
                    var itemClicked = ImGui.InvisibleButton("##item", new(rowAvailW, itemH));
                    var itemHovered = ImGui.IsItemHovered();

                    if (itemClicked)
                    {
                        world.Cancel();
                        active.Select(section, index);
                    }

                    if (itemHovered)
                    {
                        world.HoveredDraft = item;
                        ImGui.SetTooltip($"#{index + 1} {label}");
                    }

                    if (isSelected)
                        draw.AddRectFilled(itemStart, new(itemStart.X + rowAvailW, itemStart.Y + itemH), ImGui.GetColorU32(NavexTheme.Accent), 2f * scale);
                    else if (itemHovered)
                        draw.AddRectFilled(itemStart, new(itemStart.X + rowAvailW, itemStart.Y + itemH), ImGui.GetColorU32(NavexTheme.SurfaceHighest), 2f * scale);

                    var statusTag = isEnabled ? "ON" : "OFF";
                    var tagW      = ImGui.CalcTextSize(statusTag).X;
                    var tagX      = itemStart.X + rowAvailW - tagW - (6f * scale);
                    var itemTextY = itemStart.Y + ((itemH - ImGui.GetTextLineHeight()) * 0.5f);
                    var dispText  = $"#{index + 1} {label}";

                    draw.PushClipRect(itemStart, new(tagX - (4f * scale), itemStart.Y + itemH), true);
                    draw.AddText
                    (
                        new(itemStart.X + (14f * scale), itemTextY),
                        ImGui.GetColorU32(isSelected ? NavexTheme.OnAccent : isEnabled ? NavexTheme.TextPrimary : NavexTheme.TextMuted),
                        dispText
                    );
                    draw.PopClipRect();

                    draw.AddText
                    (
                        new(tagX, itemTextY),
                        ImGui.GetColorU32(isSelected ? NavexTheme.OnAccent : isEnabled ? NavexTheme.Success : NavexTheme.TextMuted),
                        statusTag
                    );

                    if (focusSelection && isSelected)
                        ImGui.SetScrollHereY(0.5f);

                    ImGui.PopID();
                }
            }
        }

        focusSelection = false;
        ImGui.EndChild();
    }

    private void DrawCenterInspector(DraftDocument active)
    {
        var scale = ImGuiHelpers.GlobalScale;

        if (page == Page.Scene)
        {
            if (browser == null)
            {
                NavexTheme.DrawCalloutBox("尚未提取场景几何。请点击左侧「提取原始」或「提取草稿」。", NavexTheme.TextMuted);
                return;
            }

            if (browser.DrawDetails(active, drawer, collision))
            {
                world.Cancel();
                page           = Page.Draft;
                search         = "";
                focusSelection = true;
            }

            return;
        }

        if (active.Selected is not { } selected)
        {
            NavexTheme.DrawSectionHeader("开始编辑");
            ImGui.Dummy(new(0f, 8f * scale));
            NavexTheme.DrawCalloutBox
            (
                "在左侧大纲树中选择或新增对象，或使用顶部工具栏：\n- 两点放置：在游戏画面中依次单击两个位置创建几何或连接。\n- 拾取碰撞体：直接在世界中选中已有实例和三角形。\n- 快捷键：Ctrl+Z 撤销 · Ctrl+Y 重做 · Ctrl+S 保存",
                NavexTheme.Accent
            );
            return;
        }

        // Inspector header row with right-aligned action buttons
        var btnPadX = ImGui.GetStyle().FramePadding.X * 2f;
        var gap     = 4f * scale;
        var rightW  = ImGui.CalcTextSize("复制").X + btnPadX +
                      ImGui.CalcTextSize("上移").X + btnPadX +
                      ImGui.CalcTextSize("下移").X + btnPadX +
                      ImGui.CalcTextSize("移除").X + btnPadX +
                      (gap * 3f);

        using (var hdr = ImRaii.Table("##InspectorHeader", 2, ImGuiTableFlags.None))
        {
            if (hdr)
            {
                ImGui.TableSetupColumn("Title", ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableSetupColumn("Actions", ImGuiTableColumnFlags.WidthFixed, rightW);
                ImGui.TableNextRow();

                ImGui.TableSetColumnIndex(0);
                NavexTheme.DrawSectionHeader($"属性检视 · {active.Current.Title} #{active.Index + 1}", alignToFrame: true);

                ImGui.TableSetColumnIndex(1);
                if (ImGui.Button("复制##ins_dup"))
                {
                    world.Cancel();
                    active.Duplicate();
                    focusSelection = true;
                }

                ImGui.SameLine(0f, gap);

                var up   = false;
                var down = false;

                using (ImRaii.Disabled(active.Index == 0))
                    up = ImGui.Button("上移##ins_up");

                ImGui.SameLine(0f, gap);

                using (ImRaii.Disabled(active.Index == active.Items.Count - 1))
                    down = ImGui.Button("下移##ins_down");

                ImGui.SameLine(0f, gap);
                var remove = NavexTheme.DrawDangerButton("移除##ins_rm");

                if (up || down || remove)
                {
                    world.Cancel();
                    active.Edit();
                    var index = active.Index;
                    active.Items.RemoveAt(index);

                    if (!remove)
                    {
                        index += up ? -1 : 1;
                        active.Items.Insert(index, selected);
                    }

                    active.Select(active.Current, Math.Min(index, active.Items.Count - 1));
                    focusSelection = true;
                }
            }
        }

        ImGui.Dummy(new(0f, 4f * scale));
        ImGui.Separator();
        ImGui.Dummy(new(0f, 6f * scale));

        if (active.Selected is { } target)
        {
            ImGui.PushID(active.Index);
            inspector.Draw(active, target, world);
            ImGui.PopID();
        }
    }

    private void DrawRightBuildPanel(DraftDocument active)
    {
        var scale = ImGuiHelpers.GlobalScale;
        var draft = active.Draft;

        // Build parameter overrides
        using (var hdr = ImRaii.Table("##BuildOvHdr", 2, ImGuiTableFlags.None))
        {
            if (hdr)
            {
                ImGui.TableSetupColumn("Title", ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableSetupColumn("Reset", ImGuiTableColumnFlags.WidthFixed, ImGui.CalcTextSize("重置").X + (14f * scale));
                ImGui.TableNextRow();

                ImGui.TableSetColumnIndex(0);
                NavexTheme.DrawSectionHeader("构建参数覆写", alignToFrame: true);

                ImGui.TableSetColumnIndex(1);
                if (ImGui.SmallButton("重置##ov_reset"))
                {
                    active.Edit();
                    draft.FlyingSupportedOverride         = null;
                    draft.GenerateUpwardJumpLinksOverride = null;
                    draft.GenerateDropDownLinksOverride   = null;
                }
            }
        }

        ImGui.Dummy(new(0f, 4f * scale));
        DrawNullableBoolOverride(active, "飞行支持", ref draft.FlyingSupportedOverride, "允许飞行", "禁止飞行");
        DrawNullableBoolOverride(active, "自动向上跳跃连接", ref draft.GenerateUpwardJumpLinksOverride, "启用", "禁用");
        DrawNullableBoolOverride(active, "自动高差下落连接", ref draft.GenerateDropDownLinksOverride, "启用", "禁用");

        ImGui.Dummy(new(0f, 8f * scale));
        ImGui.Separator();
        ImGui.Dummy(new(0f, 8f * scale));

        // Validation & Preview
        var issues = active.Validate();
        var (badgeText, badgeColor) = issues.Count != 0 ?
                                          ($"{issues.Count} 项待处理", NavexTheme.Warning) :
                                          preview == null ?
                                              ("尚未构建", NavexTheme.TextMuted) :
                                              previewRevision != active.Revision ?
                                                  ("预览已过期", NavexTheme.Warning) :
                                                  ("预览就绪", NavexTheme.Success);

        using (var hdr = ImRaii.Table("##PreviewHdr", 2, ImGuiTableFlags.None))
        {
            if (hdr)
            {
                ImGui.TableSetupColumn("Title", ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableSetupColumn("Badge", ImGuiTableColumnFlags.WidthFixed, ImGui.CalcTextSize(badgeText).X + (26f * scale));
                ImGui.TableNextRow();

                ImGui.TableSetColumnIndex(0);
                NavexTheme.DrawSectionHeader("检查与导航预览", alignToFrame: true);

                ImGui.TableSetColumnIndex(1);
                NavexTheme.DrawStatusPill(badgeText, badgeColor);
            }
        }

        ImGui.Dummy(new(0f, 4f * scale));

        if (issues.Count == 0)
            NavexTheme.DrawCalloutBox("基础参数检查通过。构建时将核对场景网格与索引。", NavexTheme.Success);
        else
        {
            var summary = string.Join("\n", issues.Take(6));
            if (issues.Count > 6)
                summary += $"\n… 以及其余 {issues.Count - 6} 项问题";
            NavexTheme.DrawCalloutBox(summary, NavexTheme.Warning);
        }

        ImGui.Dummy(new(0f, 4f * scale));
        NavexTheme.DrawHelpText("应用会临时替换当前区域导航网格，重载区域后恢复插件定制。");

        var unavailable = builder.Running                         ||
                          dataLoader.GroundLoadProgress >= 0f     ||
                          navigationService.HasActiveQueries      ||
                          dataLoader.ActiveLayoutKey != layoutKey ||
                          dataStore.Current          == null;

        ImGui.Dummy(new(0f, 4f * scale));

        using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(3f * scale, 0f)))
        using (var btns = ImRaii.Table("##ApplyBtns", 2, ImGuiTableFlags.None))
        {
            if (btns)
            {
                ImGui.TableNextRow();
                ImGui.TableSetColumnIndex(0);

                using (ImRaii.Disabled(unavailable || preview == null || previewRevision != active.Revision))
                {
                    if (NavexTheme.DrawAccentButton("应用到导航##ed_apply", new(-1f, 0f)) && preview != null)
                    {
                        var navigation = preview;
                        preview = null;
                        ReleasePreview();
                        dataStore.Publish(navigation);
                        status = "已将预览应用到当前导航";
                    }
                }

                ImGui.TableSetColumnIndex(1);

                using (ImRaii.Disabled(unavailable))
                {
                    if (ImGui.Button("恢复区域导航##ed_restore", new(-1f, 0f)))
                    {
                        dataLoader.Reload(true);
                        status = "正在重新加载区域导航";
                    }
                }
            }
        }

        if (unavailable)
        {
            ImGui.Dummy(new(0f, 2f * scale));
            NavexTheme.DrawHelpText("应用和恢复需要当前区域已加载导航，且无正在进行的构建或算路任务。");
        }

        if (preview == null)
            return;

        ImGui.Dummy(new(0f, 8f * scale));
        ImGui.Separator();
        ImGui.Dummy(new(0f, 6f * scale));

        if (preview.Ground is { } ground)
        {
            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextSecondary))
                ImGui.TextWrapped($"逻辑连接 {preview.Links.Count} · 下落 {ground.GeneratedDropDownLinkCount} · 向上跳 {ground.GeneratedUpwardJumpLinkCount}");
        }

        NavexTheme.DrawHelpText
        (
            preview.Flight == null ?
                "无飞行导航" :
                $"已生成飞行导航（节点 {preview.Flight.Graph.Nodes.Length}，分量 {preview.Flight.Graph.ComponentCount}）"
        );
        ImGui.Dummy(new(0f, 4f * scale));
        visualization?.Draw();
        links?.Draw();
    }

    private void DrawBottomStatusBar(DraftDocument? active)
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var availW = ImGui.GetContentRegionAvail().X;
        var barH   = MathF.Max(26f * scale, ImGui.GetTextLineHeight() + (10f * scale));
        var pos    = ImGui.GetCursorScreenPos();
        var max    = new Vector2(pos.X + availW, pos.Y + barH);
        var draw   = ImGui.GetWindowDrawList();

        draw.AddRectFilled(pos, max, ImGui.GetColorU32(NavexTheme.SurfaceLowest));
        draw.AddLine(pos, new(max.X, pos.Y), ImGui.GetColorU32(NavexTheme.Border), 1f);

        var textY = pos.Y + ((barH - ImGui.GetTextLineHeight()) * 0.5f);
        var leftX = pos.X + (12f * scale);

        var leftMsg = status.Length > 0 ?
                          status :
                          scene != null ?
                              $"已提取 {scene.Meshes.Count:N0} 个场景网格" :
                              active != null ?
                                  "就绪" :
                                  "等待初始化当前区域工作区";
        draw.AddText(new(leftX, textY), ImGui.GetColorU32(NavexTheme.TextSecondary), leftMsg);

        if (active != null)
        {
            var issues    = active.Validate();
            var checkText = issues.Count == 0 ? "检查: 通过" : $"检查: {issues.Count} 项待处理";
            var checkCol  = issues.Count == 0 ? NavexTheme.Success : NavexTheme.Warning;
            var msgW      = ImGui.CalcTextSize(leftMsg).X;
            draw.AddText(new(leftX + msgW + (14f * scale), textY), ImGui.GetColorU32(checkCol), checkText);
        }

        var rightMsg = active != null ?
                           $"自动保存: {(active.Workspace.Settings.AutoSave ? "开启" : "关闭")} · 模式: {(originalScene ? "原始场景" : scene != null ? "草稿场景" : "未提取")} · TerritoryID = {store.TerritoryID}" :
                           $"TerritoryID = {store.TerritoryID}";
        var rightW = ImGui.CalcTextSize(rightMsg).X;

        if (pos.X + availW - rightW - (12f * scale) > leftX + (180f * scale))
            draw.AddText(new(max.X - rightW - (12f * scale), textY), ImGui.GetColorU32(NavexTheme.TextMuted), rightMsg);

        ImGui.Dummy(new(availW, barH));
    }

    private void AddDefaultItemToSection(DraftDocument active, DraftDocument.Section section)
    {
        active.Select(section, active.Index);
        var position = worldState.ReferencePosition;

        switch (section.Items(active.Draft))
        {
            case List<DraftSceneColliderInsertion>:
                active.Add(WorldEditor.CreateShape(DraftSceneColliderInsertionKind.Aabb, position - Vector3.One, position + Vector3.One));
                break;
            case List<DraftMeshLinkPatch>:
                active.Add
                (
                    new DraftMeshLinkPatch
                    {
                        Start = position,
                        End   = position + Vector3.UnitX
                    }
                );
                break;
            case List<DraftOffMeshConnectionPatch>:
                active.Add
                (
                    new DraftOffMeshConnectionPatch
                    {
                        Start = position,
                        End   = position + Vector3.UnitX
                    }
                );
                break;
            case List<DraftSceneMeshRemoval>:
                active.Add(new DraftSceneMeshRemoval());
                break;
            case List<DraftSceneInstancePatch>:
                active.Add
                (
                    new DraftSceneInstancePatch
                    {
                        Kind           = DraftSceneInstancePatchKind.Insert,
                        WorldTransform = new(Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ, position)
                    }
                );
                break;
            case List<DraftScenePartPatch>:
                active.Add(new DraftScenePartPatch());
                break;
        }
    }

    private static string FormatItemTitle(object item) => item switch
    {
        DraftSceneColliderInsertion shape => $"{DraftInspector.Label(shape.Kind)} {shape.Note} {shape.MeshKeyContains}".Trim(),
        DraftMeshLinkPatch link           => $"{DraftInspector.Label(link.Kind)} {link.Note}".Trim(),
        DraftOffMeshConnectionPatch link  => $"{DraftInspector.Label(link.Kind)} {link.Note} {link.UserId}".Trim(),
        DraftSceneInstancePatch patch     => $"{DraftInspector.Label(patch.Kind)} {patch.Note} [{patch.InstanceIndex}] {patch.MeshKey}".Trim(),
        DraftScenePartPatch patch         => $"{DraftInspector.Label(patch.Kind)} {patch.Note} [{patch.PartIndex}] {patch.MeshKey}".Trim(),
        DraftSceneMeshRemoval removal     => $"{removal.Note} {removal.MeshKey}".Trim(),
        _                                 => ""
    };

    private static void DrawNullableBoolOverride
    (
        DraftDocument active,
        string        label,
        ref bool?     field,
        string        trueLabel,
        string        falseLabel
    )
    {
        var current = field;

        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted(label);

        ImGui.SetNextItemWidth(-1f);

        if (ImGui.BeginCombo
            (
                $"##ov_{label}",
                current switch
                {
                    null  => "区域默认",
                    true  => trueLabel,
                    false => falseLabel
                }
            ))
        {
            if (ImGui.Selectable("区域默认", current == null))
                current = null;
            if (ImGui.Selectable(trueLabel, current == true))
                current = true;
            if (ImGui.Selectable(falseLabel, current == false))
                current = false;
            ImGui.EndCombo();
        }

        if (current != field)
        {
            active.Edit();
            field = current;
        }
    }
}
