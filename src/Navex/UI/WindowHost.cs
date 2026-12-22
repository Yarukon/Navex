using Dalamud.Interface.Windowing;
using Dalamud.Plugin;
using Navex.Hosting;
using Navex.UI.Debug.Common;
using Navex.UI.Views;
using Navex.UI.Windows;

namespace Navex.UI;

internal sealed class WindowHost
(
    IDalamudPluginInterface   pluginInterface,
    PluginConfigStore         configStore,
    UIFontService             fontService,
    DebugDrawer               debugDrawer,
    WaypointOverlayRenderer   waypointOverlay,
    MainWindow                mainWindow,
    DebugWindow               debugWindow,
    CustomizationEditorWindow editorWindow
)
    : IPluginLifecycle
{
    private readonly WindowSystem windowSystem = new("Navex");

    public bool IsOpen
    {
        get => mainWindow.IsOpen;
        set => mainWindow.IsOpen = value;
    }

    public bool IsDebugOpen
    {
        get => debugWindow.IsOpen;
        set => debugWindow.IsOpen = value;
    }

    public bool IsEditorOpen
    {
        get => editorWindow.IsOpen;
        set => editorWindow.IsOpen = value;
    }

    public void Start()
    {
        mainWindow.OnOpenDebug   = () => IsDebugOpen  = true;
        mainWindow.OnOpenEditor  = () => IsEditorOpen = true;
        debugWindow.OnOpenEditor = () => IsEditorOpen = true;
        debugWindow.OnOpenMain   = () => IsOpen       = true;
        editorWindow.OnOpenDebug = () => IsDebugOpen  = true;
        editorWindow.OnOpenMain  = () => IsOpen       = true;

        windowSystem.AddWindow(mainWindow);
        windowSystem.AddWindow(debugWindow);
        windowSystem.AddWindow(editorWindow);

        pluginInterface.UiBuilder.Draw         += Draw;
        pluginInterface.UiBuilder.OpenConfigUi += OpenConfigUi;
        configStore.Changed                    += OnConfigChanged;
        ApplyUIBuilderVisibilityOptions();
    }

    public void Stop()
    {
        configStore.Changed                    -= OnConfigChanged;
        pluginInterface.UiBuilder.OpenConfigUi -= OpenConfigUi;
        pluginInterface.UiBuilder.Draw         -= Draw;
        windowSystem.RemoveAllWindows();
    }

    private void OpenConfigUi() =>
        IsOpen = true;

    private void OnConfigChanged
    (
        PluginConfig config
    ) =>
        ApplyUIBuilderVisibilityOptions();

    private void Draw()
    {
        using var font = fontService.UIFont.Push();

        editorWindow.Tick();

        var needsMeshSurface = debugWindow.NeedsMeshSurface ||
                               editorWindow.IsOpen;
        var needsOverlayFrame = needsMeshSurface              ||
                                debugWindow.HasActiveOverlay  ||
                                waypointOverlay.HasActivePath ||
                                debugWindow.IsOpen;

        if (needsOverlayFrame)
            debugDrawer.StartFrame(needsMeshSurface);

        windowSystem.Draw();

        if (needsOverlayFrame)
        {
            debugWindow.DrawOverlays();
            waypointOverlay.Draw();
            debugDrawer.EndFrame();
        }
    }

    private void ApplyUIBuilderVisibilityOptions() =>
        pluginInterface.UiBuilder.DisableUserUiHide = configStore.Current.RenderWhenGameUIHidden;
}
