using System.Globalization;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Utility.Raii;

namespace Navex.UI;

internal static class NavexTheme
{
    // Stitch industrial/tactical dark palette tokens
    public static readonly Vector4 WindowBg       = new(0.0627f, 0.0784f, 0.0902f, 0.97f); // #101417
    public static readonly Vector4 SurfaceLowest  = new(0.0431f, 0.0588f, 0.0706f, 1.00f); // #0B0F12
    public static readonly Vector4 SurfaceLow     = new(0.0941f, 0.1098f, 0.1216f, 1.00f); // #181C1F
    public static readonly Vector4 SurfaceBg      = new(0.1098f, 0.1255f, 0.1373f, 1.00f); // #1C2023
    public static readonly Vector4 SurfaceHigh    = new(0.1490f, 0.1647f, 0.1804f, 1.00f); // #262A2E
    public static readonly Vector4 SurfaceHighest = new(0.1922f, 0.2078f, 0.2235f, 1.00f); // #313539

    public static readonly Vector4 Border  = new(0.2471f, 0.2824f, 0.3098f, 1.00f); // #3F484F
    public static readonly Vector4 Divider = new(0.2471f, 0.2824f, 0.3098f, 0.70f); // #3F484F @ 70%

    public static readonly Vector4 TextPrimary   = new(0.8784f, 0.8902f, 0.9059f, 1.00f); // #E0E3E7
    public static readonly Vector4 TextSecondary = new(0.7490f, 0.7843f, 0.8157f, 1.00f); // #BFC8D0
    public static readonly Vector4 TextMuted     = new(0.5373f, 0.5725f, 0.6039f, 1.00f); // #89929A

    public static readonly Vector4 Accent          = new(0.2627f, 0.6157f, 0.8157f, 1.00f); // #439DD0
    public static readonly Vector4 AccentHover     = new(0.5216f, 0.8118f, 1.0000f, 1.00f); // #85CFFF
    public static readonly Vector4 AccentActive    = new(0.1804f, 0.5255f, 0.7294f, 1.00f); // #2E86BA
    public static readonly Vector4 OnAccent        = new(0.0000f, 0.1922f, 0.2824f, 1.00f); // #003148
    public static readonly Vector4 AccentSoft      = new(0.1843f, 0.2980f, 0.3765f, 0.45f); // #2F4C60 @ 45%
    public static readonly Vector4 AccentSoftHover = new(0.1843f, 0.2980f, 0.3765f, 0.70f); // #2F4C60 @ 70%

    public static readonly Vector4 Success            = new(0.2902f, 0.8706f, 0.5020f, 1.00f); // #4ADE80
    public static readonly Vector4 SuccessContainer   = new(0.0745f, 0.2275f, 0.1412f, 1.00f); // #133A24
    public static readonly Vector4 OnSuccessContainer = new(0.7333f, 0.9686f, 0.8157f, 1.00f); // #BBF7D0

    public static readonly Vector4 Warning          = new(1.0000f, 0.7255f, 0.3686f, 1.00f); // #FFB95E
    public static readonly Vector4 WarningContainer = new(0.7843f, 0.5294f, 0.1647f, 0.25f); // #C8872A @ 25%

    public static readonly Vector4 Danger               = new(1.0000f, 0.7059f, 0.6706f, 1.00f); // #FFB4AB
    public static readonly Vector4 DangerContainer      = new(0.5765f, 0.0000f, 0.0392f, 1.00f); // #93000A
    public static readonly Vector4 DangerContainerHover = new(0.7020f, 0.0000f, 0.0549f, 1.00f); // #B3000E
    public static readonly Vector4 OnDangerContainer    = new(1.0000f, 0.8549f, 0.8392f, 1.00f); // #FFDAD6

    // Compatibility aliases for existing call sites
    public static readonly Vector4 SidebarBg         = SurfaceLow;
    public static readonly Vector4 SurfaceElevatedBg = SurfaceHigh;
    public static readonly Vector4 InputBg           = SurfaceLowest;
    public static readonly Vector4 InputHoverBg      = SurfaceLow;
    public static readonly Vector4 DangerSoft        = DangerContainer;
    public static readonly Vector4 DangerSoftHover   = DangerContainerHover;

    public static ThemeScope PushWindowTheme(bool flush = false) =>
        new(flush);

    public static void DrawWindowTopAccentBar()
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var barH   = MathF.Max(2f, 3f * scale);
        var availW = MathF.Max(1f, ImGui.GetContentRegionAvail().X);
        var pos    = ImGui.GetCursorScreenPos();
        var draw   = ImGui.GetWindowDrawList();

        draw.AddRectFilled(pos, new(pos.X + availW, pos.Y + barH), ImGui.GetColorU32(Accent));
        ImGui.Dummy(new(availW, barH));
    }

    public static void DrawStatusPill
    (
        string  text,
        Vector4 color
    )
    {
        var scale    = ImGuiHelpers.GlobalScale;
        var textSize = ImGui.CalcTextSize(text);
        var padX     = 8f * scale;
        var padY     = 2.5f * scale;
        var dotR     = 3f * scale;
        var gap      = 6f * scale;
        var width    = (padX * 2f) + (dotR * 2f) + gap + textSize.X;
        var height   = MathF.Max(textSize.Y + (padY * 2f), ImGui.GetFrameHeight() * 0.86f);
        var rounding = 2f * scale;

        var pos  = ImGui.GetCursorScreenPos();
        var draw = ImGui.GetWindowDrawList();
        var max  = new Vector2(pos.X + width, pos.Y + height);

        Vector4 bg;
        Vector4 bd;
        Vector4 fg;

        if (color == Success)
        {
            bg = SuccessContainer;
            bd = Success with { W = 0.35f };
            fg = OnSuccessContainer;
        }
        else if (color == Warning)
        {
            bg = WarningContainer;
            bd = Warning with { W = 0.45f };
            fg = Warning;
        }
        else if (color == Danger)
        {
            bg = DangerContainer;
            bd = Danger with { W = 0.45f };
            fg = OnDangerContainer;
        }
        else if (color == Accent || color == AccentHover)
        {
            bg = AccentSoft;
            bd = AccentHover with { W = 0.45f };
            fg = AccentHover;
        }
        else
        {
            bg = SurfaceHigh;
            bd = Border;
            fg = TextSecondary;
        }

        draw.AddRectFilled(pos, max, ImGui.GetColorU32(bg), rounding);
        draw.AddRect(pos, max, ImGui.GetColorU32(bd), rounding, ImDrawFlags.None, 1f);
        draw.AddCircleFilled(new(pos.X + padX + dotR, pos.Y + (height * 0.5f)), dotR, ImGui.GetColorU32(color));
        draw.AddText(new(pos.X + padX + (dotR * 2f) + gap, pos.Y + ((height - textSize.Y) * 0.5f)), ImGui.GetColorU32(fg), text);

        ImGui.Dummy(new(width, height));
    }

    public static bool DrawNavButton
    (
        string          id,
        FontAwesomeIcon icon,
        string          label,
        bool            selected,
        float           width = -1f
    )
    {
        var scale    = ImGuiHelpers.GlobalScale;
        var height   = 32f * scale;
        var rounding = 2f * scale;
        var availW = width > 0f ?
                         width :
                         ImGui.GetContentRegionAvail().X;

        var pos     = ImGui.GetCursorScreenPos();
        var clicked = ImGui.InvisibleButton(id, new(availW, height));
        var hovered = ImGui.IsItemHovered();
        var draw    = ImGui.GetWindowDrawList();
        var max     = new Vector2(pos.X + availW, pos.Y + height);

        if (selected)
            draw.AddRectFilled(pos, max, ImGui.GetColorU32(Accent), rounding);
        else if (hovered)
            draw.AddRectFilled(pos, max, ImGui.GetColorU32(SurfaceHighest), rounding);

        var iconColor = selected ?
                            OnAccent :
                            hovered ?
                                TextPrimary :
                                TextMuted;
        var textColor = selected ?
                            OnAccent :
                            hovered ?
                                TextPrimary :
                                TextSecondary;

        var iconText = icon.ToIconString();

        using (ImRaii.PushFont(UiBuilder.IconFont))
        {
            var iconSize = ImGui.CalcTextSize(iconText);
            var iconPos  = new Vector2(pos.X + (11f * scale), pos.Y + ((height - iconSize.Y) * 0.5f));
            draw.AddText(iconPos, ImGui.GetColorU32(iconColor), iconText);
        }

        var textSize     = ImGui.CalcTextSize(label);
        var textPos      = new Vector2(pos.X + (36f * scale), pos.Y + ((height - textSize.Y) * 0.5f));
        var textClipMaxX = max.X - (8f * scale);

        draw.PushClipRect(pos, max with { X = textClipMaxX }, true);
        draw.AddText(textPos, ImGui.GetColorU32(textColor), label);
        draw.PopClipRect();

        if (hovered &&
            textPos.X + textSize.X > textClipMaxX)
            ImGui.SetTooltip(label);

        return clicked;
    }

    public static void DrawSectionHeader
    (
        string  title,
        string? rightMeta    = null,
        bool    alignToFrame = false
    )
    {
        var scale    = ImGuiHelpers.GlobalScale;
        var availW   = ImGui.GetContentRegionAvail().X;
        var pos      = ImGui.GetCursorScreenPos();
        var draw     = ImGui.GetWindowDrawList();
        var textSize = ImGui.CalcTextSize(title);
        var barW     = 3f * scale;
        var gap      = 8f * scale;
        var rowH     = alignToFrame ?
                           MathF.Max(ImGui.GetFrameHeight(), textSize.Y) :
                           textSize.Y;
        var textY    = pos.Y + ((rowH - textSize.Y) * 0.5f);

        // Compensate for UIFontService merged font top bearing (~0.555 visual center)
        var barH = MathF.Round(MathF.Max(11f * scale, textSize.Y * 0.74f));
        var barY = MathF.Round(textY + (textSize.Y * 0.555f) - (barH * 0.5f));

        draw.AddRectFilled(new(pos.X, barY), new(pos.X + barW, barY + barH), ImGui.GetColorU32(Accent));
        draw.AddText(new(pos.X + barW + gap, textY), ImGui.GetColorU32(TextPrimary), title);

        if (!string.IsNullOrEmpty(rightMeta))
        {
            var metaSize = ImGui.CalcTextSize(rightMeta);
            var metaX    = pos.X + availW - metaSize.X;

            if (metaX > pos.X + barW + gap + textSize.X + (12f * scale))
                draw.AddText(new(metaX, textY), ImGui.GetColorU32(TextMuted), rightMeta);
        }

        ImGui.Dummy(new(availW, rowH));
    }

    public static bool DrawToggle
    (
        string   id,
        string   label,
        ref bool value
    )
    {
        var scale    = ImGuiHelpers.GlobalScale;
        var r        = 5f * scale;
        var diameter = r * 2f;
        var gap      = 8f * scale;
        var textSize = ImGui.CalcTextSize(label);
        var height   = MathF.Max(ImGui.GetFrameHeight() * 0.90f, textSize.Y + (4f * scale));
        var width    = diameter + gap + textSize.X + (4f * scale);

        var pos     = ImGui.GetCursorScreenPos();
        var clicked = ImGui.InvisibleButton(id, new(width, height));
        var hovered = ImGui.IsItemHovered();

        if (clicked)
            value = !value;

        var draw   = ImGui.GetWindowDrawList();
        var center = new Vector2(pos.X + r + 1f, pos.Y + (height * 0.5f));

        if (value)
            draw.AddCircleFilled(center, r, ImGui.GetColorU32(hovered ? AccentHover : Accent));
        else
            draw.AddCircle(center, r, ImGui.GetColorU32(hovered ? TextPrimary : TextMuted), 0, 1.5f * scale);

        var textColor = value || hovered ?
                            TextPrimary :
                            TextSecondary;
        draw.AddText(new(pos.X + diameter + gap + 1f, pos.Y + ((height - textSize.Y) * 0.5f)), ImGui.GetColorU32(textColor), label);

        return clicked;
    }

    public static bool DrawSegmentedControl
    (
        string               id,
        ReadOnlySpan<string> labels,
        ref int              selectedIndex,
        float                width = -1f
    )
    {
        if (labels.Length == 0)
            return false;

        var scale  = ImGuiHelpers.GlobalScale;
        var availW = width > 0f ?
                         width :
                         ImGui.GetContentRegionAvail().X;
        var height  = ImGui.GetFrameHeight();
        var segW    = MathF.Max(1f, availW / labels.Length);
        var startP  = ImGui.GetCursorScreenPos();
        var draw    = ImGui.GetWindowDrawList();
        var changed = false;

        using var scope = ImRaii.PushId(id);

        for (var i = 0; i < labels.Length; ++i)
        {
            var isSelected = i == selectedIndex;
            var segPos     = new Vector2(startP.X + (i * segW), startP.Y);
            var w          = i == labels.Length - 1 ? availW - (i * segW) : segW;
            var segMax     = new Vector2(segPos.X + w, segPos.Y + height);

            ImGui.SetCursorScreenPos(segPos);
            var clicked = ImGui.InvisibleButton($"##seg_{i}", new(w, height));
            var hovered = ImGui.IsItemHovered();

            if (clicked && !isSelected)
            {
                selectedIndex = i;
                isSelected    = true;
                changed       = true;
            }

            var bg = isSelected ?
                         Accent :
                         hovered ?
                             SurfaceHigh :
                             SurfaceLowest;
            var fg = isSelected ?
                         OnAccent :
                         hovered ?
                             TextPrimary :
                             TextSecondary;

            draw.AddRectFilled(segPos, segMax, ImGui.GetColorU32(bg), 0f);
            draw.AddRect(segPos, segMax, ImGui.GetColorU32(isSelected ? Accent : Border), 0f, ImDrawFlags.None, 1f);

            var label    = labels[i];
            var textSize = ImGui.CalcTextSize(label);
            var textPos  = new Vector2(segPos.X + ((w - textSize.X) * 0.5f), segPos.Y + ((height - textSize.Y) * 0.5f));

            draw.PushClipRect(segPos, segMax, true);
            draw.AddText(textPos, ImGui.GetColorU32(fg), label);
            draw.PopClipRect();

            if (hovered && textSize.X > w - (4f * scale))
                ImGui.SetTooltip(label);
        }

        // Restore cursor to next line cleanly
        ImGui.SetCursorScreenPos(startP);
        ImGui.Dummy(new(availW, height));

        return changed;
    }

    public static (bool Changed, bool DeactivatedAfterEdit) DrawGraduatedSliderFloat
    (
        string              id,
        string?             subLabel,
        ref float           value,
        float               min,
        float               max,
        string              format,
        ReadOnlySpan<float> presets      = default,
        string?             presetFormat = null
    )
    {
        var scale       = ImGuiHelpers.GlobalScale;
        var availW      = MathF.Max(80f * scale, ImGui.GetContentRegionAvail().X);
        var changed     = false;
        var deactivated = false;
        var inputW      = MathF.Min(82f * scale, availW * 0.42f);

        using var scope = ImRaii.PushId(id);

        // Top row: sub-label + numeric input box
        var headerStart = ImGui.GetCursorScreenPos();

        if (!string.IsNullOrEmpty(subLabel))
        {
            ImGui.AlignTextToFramePadding();
            using (ImRaii.PushColor(ImGuiCol.Text, TextMuted))
                ImGui.TextUnformatted(subLabel);

            ImGui.SameLine();
            ImGui.SetCursorScreenPos(new(headerStart.X + availW - inputW, headerStart.Y));
        }
        else
            ImGui.SetCursorScreenPos(new(headerStart.X + availW - inputW, headerStart.Y));

        ImGui.SetNextItemWidth(inputW);
        var inputVal = value;

        if (ImGui.InputFloat("##num", ref inputVal, 0f, 0f, format))
        {
            inputVal = Math.Clamp(inputVal, min, max);

            if (MathF.Abs(inputVal - value) > 1e-6f)
            {
                value   = inputVal;
                changed = true;
            }
        }

        if (ImGui.IsItemDeactivatedAfterEdit())
            deactivated = true;

        // Track row with graduated ticks
        var trackH = 18f * scale;
        var pos    = ImGui.GetCursorScreenPos();
        var draw   = ImGui.GetWindowDrawList();
        var trMax  = new Vector2(pos.X + availW, pos.Y + trackH);

        ImGui.InvisibleButton("##track", new(availW, trackH));
        var active  = ImGui.IsItemActive();
        var hovered = ImGui.IsItemHovered();

        if (active && max > min)
        {
            var ratio   = Math.Clamp((ImGui.GetMousePos().X - pos.X) / availW, 0f, 1f);
            var dragged = min + ((max - min) * ratio);

            if (MathF.Abs(dragged - value) > 1e-6f)
            {
                value   = dragged;
                changed = true;
            }
        }

        if (ImGui.IsItemDeactivatedAfterEdit())
            deactivated = true;

        var fillRatio = max > min ? Math.Clamp((value - min) / (max - min), 0f, 1f) : 0f;
        var fillX     = pos.X + (availW * fillRatio);

        draw.AddRectFilled(pos, trMax, ImGui.GetColorU32(SurfaceLowest), 0f);

        if (fillRatio > 0f)
            draw.AddRectFilled(pos, new(fillX, trMax.Y), ImGui.GetColorU32(active || hovered ? AccentHover : Accent), 0f);

        // Graduated bottom ticks
        const int tickCount = 24;
        for (var i = 1; i < tickCount; ++i)
        {
            var tx      = pos.X + (availW * (i / (float)tickCount));
            var isMajor = (i % 6) == 0;
            var tickH   = isMajor ? 5f * scale : 3f * scale;
            var onFill  = tx <= fillX;
            var tickCol = onFill ?
                              OnAccent with { W = 0.50f } :
                              Border with { W = isMajor ? 0.95f : 0.60f };

            draw.AddLine(new(tx, trMax.Y - tickH), new(tx, trMax.Y), ImGui.GetColorU32(tickCol), 1f);
        }

        draw.AddRect(pos, trMax, ImGui.GetColorU32(hovered || active ? AccentHover : Border), 0f, ImDrawFlags.None, 1f);

        // Optional preset chips row
        if (presets.Length > 0)
        {
            ImGui.Dummy(new(0f, 2f * scale));
            var pFmt = presetFormat ?? format;

            for (var i = 0; i < presets.Length; ++i)
            {
                if (i > 0)
                    ImGui.SameLine(0f, 4f * scale);

                var preset   = presets[i];
                var isMatch  = MathF.Abs(value - preset) <= MathF.Max(0.005f, (max - min) * 0.005f);
                var pLabel   = preset.ToString(pFmt.TrimStart('%').TrimEnd('f', 'm', 's', ' '), CultureInfo.InvariantCulture);

                if (pLabel.Length == 0 || pFmt.Contains('f'))
                {
                    var decIdx = pFmt.IndexOf('.');
                    var digits = 2;
                    if (decIdx >= 0 && decIdx + 1 < pFmt.Length && char.IsDigit(pFmt[decIdx + 1]))
                        digits = pFmt[decIdx + 1] - '0';
                    pLabel = preset.ToString($"F{digits}", CultureInfo.InvariantCulture);
                }

                using var bg     = ImRaii.PushColor(ImGuiCol.Button, isMatch ? Accent : SurfaceHigh);
                using var bgH    = ImRaii.PushColor(ImGuiCol.ButtonHovered, isMatch ? AccentHover : SurfaceHighest);
                using var bgA    = ImRaii.PushColor(ImGuiCol.ButtonActive, AccentActive);
                using var fg     = ImRaii.PushColor(ImGuiCol.Text, isMatch ? OnAccent : TextSecondary);
                using var bd     = ImRaii.PushColor(ImGuiCol.Border, isMatch ? Accent : Border);
                using var pad    = ImRaii.PushStyle(ImGuiStyleVar.FramePadding, new Vector2(7f * scale, 2f * scale));

                if (ImGui.Button($"{pLabel}##pre_{i}"))
                {
                    value       = Math.Clamp(preset, min, max);
                    changed     = true;
                    deactivated = true;
                }
            }
        }

        return (changed, deactivated);
    }

    public static (bool Changed, bool DeactivatedAfterEdit) DrawGraduatedSliderInt
    (
        string                      id,
        string?                     subLabel,
        ref int                     value,
        int                         min,
        int                         max,
        ReadOnlySpan<int>           presets      = default,
        ReadOnlySpan<string>        presetLabels = default
    )
    {
        var scale       = ImGuiHelpers.GlobalScale;
        var availW      = MathF.Max(80f * scale, ImGui.GetContentRegionAvail().X);
        var changed     = false;
        var deactivated = false;
        var inputW      = MathF.Min(82f * scale, availW * 0.42f);

        using var scope = ImRaii.PushId(id);

        // Top row: sub-label + numeric input box
        var headerStart = ImGui.GetCursorScreenPos();

        if (!string.IsNullOrEmpty(subLabel))
        {
            ImGui.AlignTextToFramePadding();
            using (ImRaii.PushColor(ImGuiCol.Text, TextMuted))
                ImGui.TextUnformatted(subLabel);

            ImGui.SameLine();
            ImGui.SetCursorScreenPos(new(headerStart.X + availW - inputW, headerStart.Y));
        }
        else
            ImGui.SetCursorScreenPos(new(headerStart.X + availW - inputW, headerStart.Y));

        ImGui.SetNextItemWidth(inputW);
        var inputVal = value;

        if (ImGui.InputInt("##num", ref inputVal, 0, 0))
        {
            inputVal = Math.Clamp(inputVal, min, max);

            if (inputVal != value)
            {
                value   = inputVal;
                changed = true;
            }
        }

        if (ImGui.IsItemDeactivatedAfterEdit())
            deactivated = true;

        // Track row with graduated ticks
        var trackH = 18f * scale;
        var pos    = ImGui.GetCursorScreenPos();
        var draw   = ImGui.GetWindowDrawList();
        var trMax  = new Vector2(pos.X + availW, pos.Y + trackH);

        ImGui.InvisibleButton("##track", new(availW, trackH));
        var active  = ImGui.IsItemActive();
        var hovered = ImGui.IsItemHovered();

        if (active && max > min)
        {
            var ratio   = Math.Clamp((ImGui.GetMousePos().X - pos.X) / availW, 0f, 1f);
            var dragged = (int)MathF.Round(min + ((max - min) * ratio));

            if (dragged != value)
            {
                value   = dragged;
                changed = true;
            }
        }

        if (ImGui.IsItemDeactivatedAfterEdit())
            deactivated = true;

        var fillRatio = max > min ? Math.Clamp((value - min) / (float)(max - min), 0f, 1f) : 0f;
        var fillX     = pos.X + (availW * fillRatio);

        draw.AddRectFilled(pos, trMax, ImGui.GetColorU32(SurfaceLowest), 0f);

        if (fillRatio > 0f)
            draw.AddRectFilled(pos, new(fillX, trMax.Y), ImGui.GetColorU32(active || hovered ? AccentHover : Accent), 0f);

        const int tickCount = 24;
        for (var i = 1; i < tickCount; ++i)
        {
            var tx      = pos.X + (availW * (i / (float)tickCount));
            var isMajor = (i % 6) == 0;
            var tickH   = isMajor ? 5f * scale : 3f * scale;
            var onFill  = tx <= fillX;
            var tickCol = onFill ?
                              OnAccent with { W = 0.50f } :
                              Border with { W = isMajor ? 0.95f : 0.60f };

            draw.AddLine(new(tx, trMax.Y - tickH), new(tx, trMax.Y), ImGui.GetColorU32(tickCol), 1f);
        }

        draw.AddRect(pos, trMax, ImGui.GetColorU32(hovered || active ? AccentHover : Border), 0f, ImDrawFlags.None, 1f);

        if (presets.Length > 0)
        {
            ImGui.Dummy(new(0f, 2f * scale));

            for (var i = 0; i < presets.Length; ++i)
            {
                if (i > 0)
                    ImGui.SameLine(0f, 4f * scale);

                var preset  = presets[i];
                var isMatch = value == preset;
                var pLabel  = i < presetLabels.Length ?
                                  presetLabels[i] :
                                  preset.ToString(CultureInfo.InvariantCulture);

                using var bg  = ImRaii.PushColor(ImGuiCol.Button, isMatch ? Accent : SurfaceHigh);
                using var bgH = ImRaii.PushColor(ImGuiCol.ButtonHovered, isMatch ? AccentHover : SurfaceHighest);
                using var bgA = ImRaii.PushColor(ImGuiCol.ButtonActive, AccentActive);
                using var fg  = ImRaii.PushColor(ImGuiCol.Text, isMatch ? OnAccent : TextSecondary);
                using var bd  = ImRaii.PushColor(ImGuiCol.Border, isMatch ? Accent : Border);
                using var pad = ImRaii.PushStyle(ImGuiStyleVar.FramePadding, new Vector2(7f * scale, 2f * scale));

                if (ImGui.Button($"{pLabel}##pre_{i}"))
                {
                    value       = Math.Clamp(preset, min, max);
                    changed     = true;
                    deactivated = true;
                }
            }
        }

        return (changed, deactivated);
    }

    public static bool DrawLayerToggleChip
    (
        string   id,
        string   label,
        ref bool active
    )
    {
        var scale = ImGuiHelpers.GlobalScale;

        using var bg  = ImRaii.PushColor(ImGuiCol.Button, active ? Accent : SurfaceHigh);
        using var bgH = ImRaii.PushColor(ImGuiCol.ButtonHovered, active ? AccentHover : SurfaceHighest);
        using var bgA = ImRaii.PushColor(ImGuiCol.ButtonActive, AccentActive);
        using var fg  = ImRaii.PushColor(ImGuiCol.Text, active ? OnAccent : TextSecondary);
        using var bd  = ImRaii.PushColor(ImGuiCol.Border, active ? Accent : Border);
        using var pad = ImRaii.PushStyle(ImGuiStyleVar.FramePadding, new Vector2(9f * scale, 3.5f * scale));

        if (ImGui.Button($"{label}##{id}"))
        {
            active = !active;
            return true;
        }

        return false;
    }

    public static bool DrawCopyButton
    (
        string  id,
        string  displayText,
        string  copyValue,
        string? tooltip = null
    )
    {
        var scale    = ImGuiHelpers.GlobalScale;
        var textSize = ImGui.CalcTextSize(displayText);
        var iconW    = 9.5f * scale;
        var iconH    = 11f * scale;

        var padX   = 8f * scale;
        var gap    = 6f * scale;
        var width  = (padX * 2f) + textSize.X + gap + iconW;
        var height = MathF.Max(textSize.Y + (6f * scale), ImGui.GetFrameHeight() * 0.90f);

        var pos     = ImGui.GetCursorScreenPos();
        var clicked = ImGui.InvisibleButton(id, new(width, height));
        var hovered = ImGui.IsItemHovered();
        var draw    = ImGui.GetWindowDrawList();
        var max     = new Vector2(pos.X + width, pos.Y + height);

        draw.AddRectFilled(pos, max, ImGui.GetColorU32(SurfaceLowest), 2f * scale);
        draw.AddRect(pos, max, ImGui.GetColorU32(hovered ? AccentHover : Border), 2f * scale, ImDrawFlags.None, 1f);
        draw.AddText(new(pos.X + padX, pos.Y + ((height - textSize.Y) * 0.5f)), ImGui.GetColorU32(TextPrimary), displayText);

        var iconCol = ImGui.GetColorU32(hovered ? AccentHover : TextMuted);
        var ix      = max.X - padX - iconW;
        var iy      = pos.Y + ((height - iconH) * 0.5f);
        var offset  = 2.2f * scale;
        var boxW    = iconW - offset;
        var boxH    = iconH - offset;

        // Back page (top-left L-shape outline)
        draw.AddLine(new(ix, iy), new(ix + boxW, iy), iconCol, 1f);
        draw.AddLine(new(ix, iy), new(ix, iy + boxH), iconCol, 1f);

        // Front page rectangle
        draw.AddRect
        (
            new(ix + offset, iy + offset),
            new(ix + offset + boxW, iy + offset + boxH),
            iconCol,
            1f * scale,
            ImDrawFlags.None,
            1f
        );

        if (clicked)
            ImGui.SetClipboardText(copyValue);

        if (hovered && !string.IsNullOrEmpty(tooltip))
            ImGui.SetTooltip(tooltip);

        return clicked;
    }

    public static void DrawCalloutBox
    (
        string   text,
        Vector4? accentColor = null
    )
    {
        var scale     = ImGuiHelpers.GlobalScale;
        var barCol    = accentColor ?? Accent;
        var padX      = 12f * scale;
        var padY      = 8f * scale;
        var padTop    = MathF.Max(4f * scale, padY - (1.5f * scale));
        var padBottom = padY + (1.5f * scale);
        var barW      = 3f * scale;
        var availW    = MathF.Max(80f * scale, ImGui.GetContentRegionAvail().X);
        var draw      = ImGui.GetWindowDrawList();

        draw.ChannelsSplit(2);
        draw.ChannelsSetCurrent(1);

        var startPos = ImGui.GetCursorScreenPos();
        ImGui.SetCursorScreenPos(new(startPos.X + barW + padX, startPos.Y + padTop));
        ImGui.BeginGroup();
        ImGui.PushTextWrapPos(ImGui.GetCursorPosX() + MathF.Max(availW - barW - (padX * 2f), 60f * scale));

        using (ImRaii.PushColor(ImGuiCol.Text, TextSecondary))
            ImGui.TextUnformatted(text);

        ImGui.PopTextWrapPos();
        ImGui.EndGroup();

        var rectMax = new Vector2(startPos.X + availW, ImGui.GetItemRectMax().Y + padBottom);

        draw.ChannelsSetCurrent(0);
        draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(SurfaceLow), 0f);
        draw.AddRect(startPos, rectMax, ImGui.GetColorU32(Border), 0f, ImDrawFlags.None, 1f);
        draw.AddRectFilled(startPos, new(startPos.X + barW, rectMax.Y), ImGui.GetColorU32(barCol), 0f);
        draw.ChannelsMerge();

        ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y });
        ImGui.Dummy(new(0f, 1f * scale));
    }

    public static void DrawMetricCard
    (
        string title,
        Action drawBody
    )
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var padX   = 12f * scale;
        var padY   = 9f * scale;
        var availW = MathF.Max(80f * scale, ImGui.GetContentRegionAvail().X);
        var draw   = ImGui.GetWindowDrawList();

        using var id = ImRaii.PushId(title);

        draw.ChannelsSplit(2);
        draw.ChannelsSetCurrent(1);

        var startPos = ImGui.GetCursorScreenPos();
        ImGui.SetCursorScreenPos(new(startPos.X + padX, startPos.Y + padY));
        ImGui.BeginGroup();
        ImGui.PushTextWrapPos(ImGui.GetCursorPosX() + MathF.Max(availW - (padX * 2f), 60f * scale));

        using (ImRaii.PushColor(ImGuiCol.Text, TextMuted))
            ImGui.TextUnformatted(title);

        ImGui.Dummy(new(0f, 2f * scale));
        drawBody();

        ImGui.PopTextWrapPos();
        ImGui.EndGroup();

        var rectMax = new Vector2(startPos.X + availW, ImGui.GetItemRectMax().Y + padY);

        draw.ChannelsSetCurrent(0);
        draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(SurfaceLow), 2f * scale);
        draw.AddRect(startPos, rectMax, ImGui.GetColorU32(Border), 2f * scale, ImDrawFlags.None, 1f);
        draw.ChannelsMerge();

        ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y });
        ImGui.Dummy(new(0f, 1f * scale));
    }

    public static void DrawCard
    (
        string title,
        Action drawContent
    )
    {
        var scale  = ImGuiHelpers.GlobalScale;
        var padX   = 14f * scale;
        var padY   = 11f * scale;
        var availW = MathF.Max(80f * scale, ImGui.GetContentRegionAvail().X);
        var draw   = ImGui.GetWindowDrawList();

        using var id = ImRaii.PushId(title);

        draw.ChannelsSplit(2);
        draw.ChannelsSetCurrent(1);

        var startPos = ImGui.GetCursorScreenPos();
        ImGui.SetCursorScreenPos(new(startPos.X + padX, startPos.Y + padY));
        ImGui.BeginGroup();
        ImGui.PushTextWrapPos(ImGui.GetCursorPosX() + MathF.Max(availW - (padX * 2f), 100f * scale));

        DrawSectionHeader(title);

        ImGui.Dummy(new(0f, 3f * scale));
        var sepY = ImGui.GetCursorScreenPos().Y;
        draw.AddLine
        (
            new(startPos.X + padX, sepY),
            new(startPos.X + availW - padX, sepY),
            ImGui.GetColorU32(Divider),
            1f
        );
        ImGui.Dummy(new(0f, 6f * scale));

        drawContent();

        ImGui.PopTextWrapPos();
        ImGui.EndGroup();

        var rectMax = new Vector2
        (
            startPos.X + availW,
            ImGui.GetItemRectMax().Y + padY
        );

        draw.ChannelsSetCurrent(0);
        draw.AddRectFilled(startPos, rectMax, ImGui.GetColorU32(SurfaceBg), 2f * scale);
        draw.AddRect(startPos, rectMax, ImGui.GetColorU32(Border), 2f * scale, ImDrawFlags.None, 1f);
        draw.ChannelsMerge();

        ImGui.SetCursorScreenPos(startPos with { Y = rectMax.Y });
        ImGui.Dummy(new(0f, 2f * scale));
    }

    public static bool DrawAccentButton
    (
        string  label,
        Vector2 size = default
    )
    {
        using var normal = ImRaii.PushColor(ImGuiCol.Button,        Accent);
        using var hover  = ImRaii.PushColor(ImGuiCol.ButtonHovered, AccentHover);
        using var active = ImRaii.PushColor(ImGuiCol.ButtonActive,  AccentActive);
        using var text   = ImRaii.PushColor(ImGuiCol.Text,          OnAccent);
        using var border = ImRaii.PushColor(ImGuiCol.Border,        Accent);
        return ImGui.Button(label, size);
    }

    public static bool DrawDangerButton
    (
        string  label,
        Vector2 size = default
    )
    {
        using var normal = ImRaii.PushColor(ImGuiCol.Button,        DangerContainer);
        using var hover  = ImRaii.PushColor(ImGuiCol.ButtonHovered, DangerContainerHover);
        using var active = ImRaii.PushColor(ImGuiCol.ButtonActive,  DangerContainerHover);
        using var text   = ImRaii.PushColor(ImGuiCol.Text,          OnDangerContainer);
        using var border = ImRaii.PushColor(ImGuiCol.Border,        Danger with { W = 0.45f });
        return ImGui.Button(label, size);
    }

    public static void DrawHelpText
    (
        string? text
    )
    {
        if (string.IsNullOrWhiteSpace(text))
            return;

        using var color = ImRaii.PushColor(ImGuiCol.Text, TextMuted);
        ImGui.TextWrapped(text);
    }

    public readonly struct ThemeScope : IDisposable
    {
        private readonly int colorCount;
        private readonly int styleCount;

        public ThemeScope(bool flush = false)
        {
            var scale = ImGuiHelpers.GlobalScale;

            ImGui.PushStyleColor(ImGuiCol.WindowBg,             WindowBg);
            ImGui.PushStyleColor(ImGuiCol.ChildBg,              Vector4.Zero);
            ImGui.PushStyleColor(ImGuiCol.PopupBg,              SurfaceHigh);
            ImGui.PushStyleColor(ImGuiCol.Border,               Border);
            ImGui.PushStyleColor(ImGuiCol.Separator,            Divider);
            ImGui.PushStyleColor(ImGuiCol.Text,                 TextPrimary);
            ImGui.PushStyleColor(ImGuiCol.TextDisabled,         TextMuted);
            ImGui.PushStyleColor(ImGuiCol.TitleBg,              SurfaceLowest);
            ImGui.PushStyleColor(ImGuiCol.TitleBgActive,        SurfaceLowest);
            ImGui.PushStyleColor(ImGuiCol.TitleBgCollapsed,     SurfaceLowest);
            ImGui.PushStyleColor(ImGuiCol.FrameBg,              SurfaceLowest);
            ImGui.PushStyleColor(ImGuiCol.FrameBgHovered,       SurfaceLow);
            ImGui.PushStyleColor(ImGuiCol.FrameBgActive,        SurfaceHigh);
            ImGui.PushStyleColor(ImGuiCol.CheckMark,            AccentHover);
            ImGui.PushStyleColor(ImGuiCol.SliderGrab,           Accent);
            ImGui.PushStyleColor(ImGuiCol.SliderGrabActive,     AccentHover);
            ImGui.PushStyleColor(ImGuiCol.Button,               SurfaceHigh);
            ImGui.PushStyleColor(ImGuiCol.ButtonHovered,        SurfaceHighest);
            ImGui.PushStyleColor(ImGuiCol.ButtonActive,         Accent);
            ImGui.PushStyleColor(ImGuiCol.Header,               AccentSoft);
            ImGui.PushStyleColor(ImGuiCol.HeaderHovered,        AccentSoftHover);
            ImGui.PushStyleColor(ImGuiCol.HeaderActive,         Accent);
            ImGui.PushStyleColor(ImGuiCol.Tab,                  SurfaceLow);
            ImGui.PushStyleColor(ImGuiCol.TabHovered,           AccentSoftHover);
            ImGui.PushStyleColor(ImGuiCol.TabActive,            Accent);
            ImGui.PushStyleColor(ImGuiCol.PlotHistogram,        Accent);
            ImGui.PushStyleColor(ImGuiCol.ScrollbarBg,          SurfaceLowest);
            ImGui.PushStyleColor(ImGuiCol.ScrollbarGrab,        Border);
            ImGui.PushStyleColor(ImGuiCol.ScrollbarGrabHovered, TextMuted);
            ImGui.PushStyleColor(ImGuiCol.ScrollbarGrabActive,  AccentHover);
            ImGui.PushStyleColor(ImGuiCol.TableHeaderBg,        SurfaceLowest);
            ImGui.PushStyleColor(ImGuiCol.TableBorderStrong,    Border);
            ImGui.PushStyleColor(ImGuiCol.TableBorderLight,     Divider);
            ImGui.PushStyleColor(ImGuiCol.TableRowBg,           SurfaceLow);
            ImGui.PushStyleColor(ImGuiCol.TableRowBgAlt,        WindowBg);
            colorCount = 35;

            ImGui.PushStyleVar(ImGuiStyleVar.WindowRounding,    0f);
            ImGui.PushStyleVar(ImGuiStyleVar.ChildRounding,     0f);
            ImGui.PushStyleVar(ImGuiStyleVar.FrameRounding,     2f * scale);
            ImGui.PushStyleVar(ImGuiStyleVar.PopupRounding,     2f * scale);
            ImGui.PushStyleVar(ImGuiStyleVar.GrabRounding,      0f);
            ImGui.PushStyleVar(ImGuiStyleVar.TabRounding,       0f);
            ImGui.PushStyleVar(ImGuiStyleVar.ScrollbarRounding, 0f);
            ImGui.PushStyleVar(ImGuiStyleVar.WindowBorderSize,  1f);
            ImGui.PushStyleVar(ImGuiStyleVar.FrameBorderSize,   1f);
            ImGui.PushStyleVar(ImGuiStyleVar.ChildBorderSize,   1f);
            ImGui.PushStyleVar
            (
                ImGuiStyleVar.WindowPadding,
                flush ?
                    Vector2.Zero :
                    new Vector2(12f * scale, 10f * scale)
            );
            ImGui.PushStyleVar(ImGuiStyleVar.FramePadding,  new Vector2(8f * scale, 4f * scale));
            ImGui.PushStyleVar(ImGuiStyleVar.ItemSpacing,   new Vector2(8f * scale, 6f * scale));
            ImGui.PushStyleVar(ImGuiStyleVar.ScrollbarSize, 9f * scale);
            styleCount = 14;
        }

        public void Dispose()
        {
            if (styleCount > 0)
                ImGui.PopStyleVar(styleCount);

            if (colorCount > 0)
                ImGui.PopStyleColor(colorCount);
        }
    }
}
