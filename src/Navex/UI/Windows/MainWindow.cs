using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Windowing;
using Navex.Hosting;
using Navex.UI.Views;

namespace Navex.UI.Windows;

internal sealed class MainWindow : Window
{
    private readonly SettingsView settingsView;

    private NavexTheme.ThemeScope? activeTheme;

    public Action? OnOpenDebug { get; set; }

    public Action? OnOpenEditor { get; set; }

    public MainWindow
    (
        PluginInfo   pluginInfo,
        SettingsView settingsView
    )
        : base($"Navex {pluginInfo.Version}###Navex.MainWindow")
    {
        this.settingsView = settingsView;
        Flags             = ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse;
        Size              = new(820f, 600f);
        SizeCondition     = ImGuiCond.FirstUseEver;
        SizeConstraints = new WindowSizeConstraints
        {
            MinimumSize = new Vector2(640f,           440f),
            MaximumSize = new Vector2(float.MaxValue, float.MaxValue)
        };
    }

    public override void PreDraw() =>
        activeTheme = NavexTheme.PushWindowTheme(flush: true);

    public override void PostDraw()
    {
        activeTheme?.Dispose();
        activeTheme = null;
    }

    public override void Draw() =>
        settingsView.Draw
        (
            () => OnOpenDebug?.Invoke(),
            () => OnOpenEditor?.Invoke()
        );
}
