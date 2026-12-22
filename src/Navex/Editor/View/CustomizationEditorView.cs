using System.Diagnostics;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Utility.Raii;
using Dalamud.Plugin.Services;
using Lumina.Excel.Sheets;
using Navex.Core.Data;
using Navex.Customization.Abstractions;
using Navex.Editor.Draft;
using Navex.Game;
using Navex.Game.Scene;
using Navex.Hosting;
using Navex.Runtime;
using Navex.UI;
using Navex.UI.Debug.Collision;
using Navex.UI.Debug.Common;
using Navex.UI.Debug.Mesh;
using Operation = Navex.Editor.Draft.CustomizationPreviewBuilder.Operation;

namespace Navex.Editor.View;

internal sealed partial class CustomizationEditorView
(
    PluginPaths                 paths,
    DebugDrawer                 drawer,
    DebugGameCollision          collision,
    NavDataStore                dataStore,
    NavDataLoader               dataLoader,
    NavigationService           navigationService,
    GameLayoutService           layoutService,
    GameWorldState              worldState,
    INavmeshCustomizationSource customizationSource,
    CustomizationPreviewBuilder builder,
    WorldEditor                 world,
    DraftInspector              inspector,
    IPluginLog                  log
)
    : IDisposable
{
    private enum Page
    {
        Draft,
        Scene
    }

    private readonly CustomizationDraftPersistence persistence   = new(paths.CustomizationEditorDirectory);
    private readonly string                        defaultExport = Path.Combine(paths.CustomizationEditorDirectory.FullName, "generated");

    private CustomizationEditorTerritoryStore store = new();
    private DraftDocument?                    document;
    private string                            layoutKey = "";
    private string                            status    = "";
    private string?                           error;
    private string?                           saveError;
    private uint                              failedTerritory;
    private bool                              dirty;
    private long                              saveAt;
    private int                               observedRevision;
    private bool                              visible;
    private Page                              page;

    private SceneBrowser?       browser;
    private SceneExtractor?     scene;
    private NavData?            preview;
    private DebugDetourNavmesh? visualization;
    private DebugLinks?         links;
    private Operation           operation;
    private int                 buildRevision;
    private int                 previewRevision = -1;
    private int                 sceneRevision   = -1;
    private bool                originalScene;

    private          string search = "";
    private          bool   confirmRemoval;
    private          bool   focusSelection;
    private          float  onboardingCardHeight;
    private readonly bool[] sectionExpanded = [true, true, true, true, true, true];

    public void Dispose()
    {
        builder.Dispose();
        ReleasePreview();
        if (dirty)
            Save();
    }

    public void Update()
    {
        if (store.TerritoryID == 0)
            return;

        if (!visible)
        {
            world.Cancel();
            document?.EndGesture();

            if (!builder.Running &&
                !dirty           &&
                scene == null)
            {
                layoutKey = "";
                return;
            }
        }

        visible = false;
        if (layoutKey.Length == 0)
            return;
        if (dirty                                         &&
            saveError                             == null &&
            document?.Workspace.Settings.AutoSave == true &&
            Environment.TickCount64               >= saveAt)
            Save();

        if (worldState.CurrentTerritoryID != store.TerritoryID ||
            !worldState.IsTerritoryFullyLoaded                 ||
            (dataLoader.ActiveLayoutKey.Length > 0 ?
                 dataLoader.ActiveLayoutKey :
                 layoutService.GetCurrentLayoutKey()) !=
            layoutKey)
        {
            builder.Cancel();
            ReleasePreview();
            world.Cancel();
            browser   = null;
            scene     = null;
            layoutKey = "";
            if (dirty)
                Save();

            return;
        }

        if (!builder.Running)
            return;

        try
        {
            if (builder.Poll() is not { } result)
                return;

            if (result.Imported != null)
            {
                AddWorkspace(result.Imported, "区域定制");
                status = "已导入当前场景的定制，构建草稿后可检查结果";
                return;
            }

            scene         = result.Extractor;
            browser       = new(scene, worldState);
            sceneRevision = buildRevision;
            originalScene = result.Mode == Operation.Original;

            if (result.Navigation != null)
            {
                ReleasePreview();
                preview = result.Navigation;
                visualization = preview.Ground is { } ground ?
                                    new DebugDetourNavmesh(ground.Mesh, null, [], new(), drawer) :
                                    null;
                links           = new(preview.Links, drawer);
                previewRevision = buildRevision;
                status          = "构建完成，可在右侧面板检查导航网格";
            }
            else
                status = $"提取完成，共 {scene.Meshes.Count} 个网格";
        }
        catch (Exception exception)
        {
            if (browser == null &&
                page    == Page.Scene)
                world.Cancel();
            if (operation == Operation.Build)
                ReleasePreview();
            error = exception.GetBaseException().Message;
            log.Error(exception, "编辑器后台任务失败");
        }
    }

    private void ReleasePreview()
    {
        visualization?.Dispose();
        preview?.Release();
        visualization   = null;
        preview         = null;
        links           = null;
        previewRevision = -1;
    }

    private bool LoadTerritory()
    {
        var territory = worldState.CurrentTerritoryID;
        if (territory == 0                     ||
            !worldState.IsTerritoryFullyLoaded ||
            worldState.IsInCutscene)
            return false;

        if (layoutKey.Length  != 0 &&
            store.TerritoryID == territory)
            return true;

        var key = layoutService.GetCurrentLayoutKey();
        if (key.Length      == 0 ||
            failedTerritory == territory)
            return false;

        if (store.TerritoryID != territory)
        {
            if (dirty &&
                (saveError != null ||
                 !Save()))
                return false;

            try
            {
                var loaded = persistence.Load(territory);
                var row    = worldState.GetLuminaRow<TerritoryType>(territory);
                loaded.TerritoryName = row?.PlaceName.Value.Name.ToString() ?? territory.ToString();
                loaded.TerritoryKey  = row?.Bg.ToString()                   ?? territory.ToString();

                if (loaded.SchemaVersion    == 0 &&
                    loaded.Workspaces.Count != 0)
                {
                    var layout        = layoutService.CaptureActiveScene();
                    var customization = customizationSource.ResolveForScene(layout);
                    var draft         = loaded.Workspaces[0].Draft;
                    var flying        = customization.IsFlyingSupported(layout);
                    if (flying != customizationSource.Default.IsFlyingSupported(layout))
                        draft.FlyingSupportedOverride ??= flying;
                    loaded.SchemaVersion = 1;
                    dirty                = true;
                }

                store           = loaded;
                failedTerritory = 0;
                SelectWorkspace(store.Workspaces.Find(workspace => workspace.WorkspaceId == store.CurrentWorkspaceId));
            }
            catch (Exception exception)
            {
                failedTerritory = territory;
                error           = $"工作区读取失败，原文件已保留。{exception.Message}";
                return false;
            }
        }

        layoutKey = key;
        return true;
    }

    private void AddWorkspace(CustomizationDraft draft, string name)
    {
        var created = new CustomizationEditorWorkspace
        {
            WorkspaceId   = Guid.NewGuid().ToString("N"),
            WorkspaceName = $"{name} {store.Workspaces.Count + 1}",
            Draft         = draft,
            Settings = new()
            {
                AutoSave        = document?.Workspace.Settings.AutoSave        ?? true,
                ExportDirectory = document?.Workspace.Settings.ExportDirectory ?? defaultExport
            }
        };
        store.Workspaces.Add(created);
        SelectWorkspace(created);
        Save();
    }

    private void SelectWorkspace(CustomizationEditorWorkspace? workspace)
    {
        builder.Cancel();
        ReleasePreview();
        world.Cancel();
        browser                  = null;
        scene                    = null;
        sceneRevision            = -1;
        observedRevision         = 0;
        focusSelection           = false;
        confirmRemoval           = false;
        search                   = "";
        error                    = null;
        status                   = "";
        page                     = Page.Draft;
        store.CurrentWorkspaceId = workspace?.WorkspaceId ?? "";
        document                 = null;
        if (workspace == null)
            return;

        workspace.Draft.TerritoryID   = store.TerritoryID;
        workspace.Draft.TerritoryName = store.TerritoryName;
        if (string.IsNullOrWhiteSpace(workspace.Settings.ExportDirectory))
            workspace.Settings.ExportDirectory = defaultExport;
        document = new(workspace);
    }

    private bool Save()
    {
        try
        {
            persistence.Save(store);
            dirty     = false;
            saveError = null;
            status    = "工作区已保存";
            return true;
        }
        catch (Exception exception)
        {
            dirty     = true;
            saveError = $"保存失败，改动仍保留在内存中。{exception.Message}";
            log.Error(exception, "编辑器保存失败");
            return false;
        }
    }

    private void Start(Operation mode)
    {
        if (builder.Running)
            return;

        if (mode is Operation.Build or Operation.Extract &&
            document!.Validate().Count > 0)
        {
            error = "请先处理草稿检查中的问题";
            return;
        }

        try
        {
            var layout = layoutService.CaptureActiveScene();
            if (layout.TerritoryID != store.TerritoryID)
                throw new InvalidOperationException("场景与当前区域不一致，请等待加载结束");

            world.Cancel();
            operation     = mode;
            buildRevision = document?.Revision ?? 0;
            builder.Start(mode, layout, document?.Draft ?? new());
            error  = null;
            status = "";
        }
        catch (Exception exception)
        {
            error = exception.Message;
        }
    }

    private void ExportDraft(DraftDocument active)
    {
        try
        {
            if (active.Validate().Count != 0)
            {
                error = "请先处理草稿检查中的问题";
                return;
            }

            var result = CustomizationDraftExporter.Export(active.Draft, new(active.Workspace.Settings.ExportDirectory));
            error  = null;
            status = $"已导出 {result.File.FullName}";
        }
        catch (Exception exception)
        {
            error = exception.Message;
        }
    }

    public void Draw(System.Action? onOpenDebug = null, System.Action? onOpenMain = null)
    {
        visible = true;
        var scale = ImGuiHelpers.GlobalScale;

        NavexTheme.DrawWindowTopAccentBar();

        if (!LoadTerritory())
        {
            var pad = new Vector2(24f * scale, 20f * scale);
            using (ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, pad))
            {
                if (ImGui.BeginChild("##editor_wait", ImGui.GetContentRegionAvail(), false, ImGuiWindowFlags.AlwaysUseWindowPadding))
                {
                    if (failedTerritory != 0)
                    {
                        NavexTheme.DrawCalloutBox(error ?? "工作区读取失败", NavexTheme.Danger);
                        ImGui.Dummy(new(0f, 6f * scale));
                        if (ImGui.Button("重新读取"))
                            failedTerritory = 0;
                    }
                    else
                        NavexTheme.DrawCalloutBox("等待区域和场景加载完成...", NavexTheme.TextMuted);
                }

                ImGui.EndChild();
            }

            return;
        }

        DrawTopToolbar(document, onOpenDebug, onOpenMain);
        DrawStatusBanners();

        var footerH = MathF.Max(26f * scale, ImGui.GetTextLineHeight() + (10f * scale));
        var bodyH   = MathF.Max(1f, ImGui.GetContentRegionAvail().Y - footerH - 1f);

        if (document is not { } active)
        {
            DrawEmptyWorkspaceOnboarding(bodyH);
            DrawBottomStatusBar(null);
            return;
        }

        DrawThreeColumnWorkspace(active, bodyH);
        DrawBottomStatusBar(active);

        if (active != document)
            return;

        if (page is Page.Draft or Page.Scene)
        {
            var selection = active.Selected;
            world.Draw(active, browser, scene, page == Page.Draft);

            if (active.Selected != selection)
            {
                search         = "";
                focusSelection = true;
            }
        }

        if (!ImGui.IsAnyItemActive() &&
            !world.Dragging)
            active.EndGesture();

        if (observedRevision != active.Revision)
        {
            observedRevision = active.Revision;
            dirty            = true;
            status           = "";
            saveAt           = Environment.TickCount64 + 650;
        }
    }

    private void DrawWorkspacePopupContent(DraftDocument active)
    {
        var scale     = ImGuiHelpers.GlobalScale;
        var workspace = active.Workspace;
        var settings  = workspace.Settings;

        NavexTheme.DrawSectionHeader("工作区设置");
        ImGui.Dummy(new(0f, 4f * scale));

        ImGui.SetNextItemWidth(260f * scale);
        var changed = ImGui.InputText("名称", ref workspace.WorkspaceName);
        changed |= NavexTheme.DrawToggle("##ws_autosave", "自动保存", ref settings.AutoSave);
        NavexTheme.DrawHelpText("切换工作区、离开区域或卸载插件时会保存全部改动。切换工作区会清空撤销记录。");

        ImGui.Dummy(new(0f, 6f * scale));
        ImGui.Separator();
        ImGui.Dummy(new(0f, 6f * scale));

        NavexTheme.DrawSectionHeader("导出区域定制");
        ImGui.Dummy(new(0f, 4f * scale));

        ImGui.SetNextItemWidth(260f * scale);
        changed |= ImGui.InputText("输出目录", ref settings.ExportDirectory);

        if (ImGui.SmallButton("使用默认目录"))
        {
            settings.ExportDirectory = defaultExport;
            changed                  = true;
        }

        if (changed)
        {
            dirty  = true;
            saveAt = Environment.TickCount64 + 650;
        }

        NavexTheme.DrawHelpText("导出的 C# 文件使用项目内的草稿执行器。同一区域的工作区使用相同文件名，导出会覆盖已有文件。");
        ImGui.Dummy(new(0f, 4f * scale));

        using (ImRaii.PushId("ws_export"))
        {
            if (NavexTheme.DrawAccentButton("导出 C#"))
                ExportDraft(active);
        }

        ImGui.SameLine();

        if (ImGui.Button("打开目录##ws_open_dir"))
        {
            try
            {
                var directory = Directory.CreateDirectory(settings.ExportDirectory);
                Process.Start
                (
                    new ProcessStartInfo(directory.FullName)
                    {
                        UseShellExecute = true
                    }
                );
            }
            catch (Exception exception)
            {
                error = exception.Message;
            }
        }

        ImGui.Dummy(new(0f, 6f * scale));
        ImGui.Separator();
        ImGui.Dummy(new(0f, 6f * scale));

        NavexTheme.DrawSectionHeader("移除工作区");
        NavexTheme.DrawHelpText("移除会同时清除该工作区的草稿和撤销记录，已导出的文件会保留。");
        NavexTheme.DrawToggle("##ws_confirm_remove", $"确认移除 {workspace.WorkspaceName}", ref confirmRemoval);

        if (confirmRemoval &&
            NavexTheme.DrawDangerButton("移除当前工作区##ws_remove"))
        {
            store.Workspaces.Remove(workspace);
            SelectWorkspace(store.Workspaces.FirstOrDefault());
            Save();
            ImGui.CloseCurrentPopup();
        }
    }
}
