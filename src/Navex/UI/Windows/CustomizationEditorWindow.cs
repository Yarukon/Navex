using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Windowing;
using Navex.Editor.View;

namespace Navex.UI.Windows;

internal sealed class CustomizationEditorWindow : Window
{
    private readonly CustomizationEditorView editorView;

    private NavexTheme.ThemeScope? activeTheme;

    public Action? OnOpenDebug { get; set; }

    public Action? OnOpenMain { get; set; }

    public CustomizationEditorWindow
    (
        CustomizationEditorView editorView
    )
        : base("Navex 区域自定义编辑器###Navex.CustomizationEditorWindow")
    {
        this.editorView = editorView;
        Flags           = ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse;
        Size            = new(1180f, 740f);
        SizeCondition   = ImGuiCond.FirstUseEver;
        SizeConstraints = new WindowSizeConstraints
        {
            MinimumSize = new Vector2(860f,           540f),
            MaximumSize = new Vector2(float.MaxValue, float.MaxValue)
        };
    }

    public void Tick() =>
        editorView.Update();

    public override void PreDraw() =>
        activeTheme = NavexTheme.PushWindowTheme(flush: true);

    public override void PostDraw()
    {
        activeTheme?.Dispose();
        activeTheme = null;
    }

    public override void Draw() =>
        editorView.Draw(OnOpenDebug, OnOpenMain);
}
