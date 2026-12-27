using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Text.RegularExpressions;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Utility.Raii;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Movement;
using Navex.Runtime;
using Navex.UI.Views;

namespace Navex.UI.Windows;

internal sealed partial class DebugWindow
{
    private enum SandboxPlanMode
    {
        GroundOnly,
        Hybrid,
        FlightOnly
    }

    private sealed record SandboxPreviewResult
    (
        NavigationPath Path,
        double         ElapsedMs
    );

    private static readonly float[] SandboxTolerancePresets = [0.05f, 0.50f, 1.50f];

    private Vector3         sandboxStart;
    private Vector3         sandboxTarget;
    private bool            sandboxUsePlayerStart = true;
    private bool            sandboxPreferFlight;
    private float           sandboxTolerance    = 0.05f;
    private SandboxPlanMode sandboxMode         = SandboxPlanMode.Hybrid;
    private string          sandboxNotice       = string.Empty;
    private int             selectedPreviewStep = -1;
    private int             stepsViewSelection; // 0 = active path, 1 = preview path (when both exist)

    private SandboxPreviewResult?    sandboxPreview;
    private CancellationTokenSource? sandboxCancelSource;
    private long                     sandboxEpoch;
    private long                     sandboxRunID;
    private bool                     sandboxRunning;

    private void SyncSandboxSession()
    {
        var currentEpoch = dataStore.SessionEpoch;

        if (sandboxEpoch == currentEpoch)
            return;

        sandboxEpoch = currentEpoch;
        ResetSandboxState();
    }

    private void ResetSandboxState()
    {
        Interlocked.Increment(ref sandboxRunID);
        Volatile.Write(ref sandboxRunning, false);

        var cts = Interlocked.Exchange(ref sandboxCancelSource, null);

        if (cts != null)
        {
            cts.Cancel();
            cts.Dispose();
        }

        ClearSandboxPreview();
        sandboxNotice = string.Empty;
    }

    private void ClearSandboxPreview()
    {
        Volatile.Write(ref sandboxPreview, null);
        selectedPreviewStep = -1;
    }

    private void DrawJumpPredictionOverlay()
    {
        if (moveExecutor.GetActiveJumpPrediction() is { } activeSnapshot)
        {
            jumpPredictionOverlay.Draw(activeSnapshot);
            return;
        }

        // When paused, walking toward a jump, or previewing a sandbox path, evaluate live from player state.
        var activePath = moveExecutor.GetActivePath();

        if (activePath is { Steps.Count: > 0 })
        {
            var startIdx = Math.Clamp(moveExecutor.GetActiveStepIndex(), 0, activePath.Steps.Count - 1);

            for (var i = startIdx; i < activePath.Steps.Count; ++i)
            {
                if (activePath.Steps[i].Action == NavigationActionKind.Jump)
                {
                    var snapshot = moveExecutor.BuildPreviewJumpPrediction
                    (
                        activePath.Steps[i],
                        i,
                        activePath.Steps,
                        statusDetail: i == startIdx ? "已暂停 / 待执行当前跳跃" : $"预瞄后续跳跃 (第 #{i + 1:D2} 步)"
                    );
                    jumpPredictionOverlay.Draw(snapshot);
                    return;
                }
            }
        }

        var preview = Volatile.Read(ref sandboxPreview);

        if (preview is not { Path.Steps.Count: > 0 })
            return;

        var previewSteps = preview.Path.Steps;

        if (selectedPreviewStep >= 0 &&
            selectedPreviewStep < previewSteps.Count &&
            previewSteps[selectedPreviewStep].Action == NavigationActionKind.Jump)
        {
            var selectedSnap = moveExecutor.BuildPreviewJumpPrediction
            (
                previewSteps[selectedPreviewStep],
                selectedPreviewStep,
                previewSteps,
                statusDetail: $"沙盒选中步骤 #{selectedPreviewStep + 1:D2}"
            );
            jumpPredictionOverlay.Draw(selectedSnap);
            return;
        }

        var playerPos = worldState.ReferencePosition;
        var bestIdx   = -1;
        var bestDist2 = float.PositiveInfinity;

        for (var i = 0; i < previewSteps.Count; ++i)
        {
            if (previewSteps[i].Action != NavigationActionKind.Jump)
                continue;

            var d2 = Vector3.DistanceSquared(playerPos, previewSteps[i].Start);

            if (d2 < bestDist2)
            {
                bestDist2 = d2;
                bestIdx   = i;
            }
        }

        if (bestIdx >= 0)
        {
            var nearestSnap = moveExecutor.BuildPreviewJumpPrediction
            (
                previewSteps[bestIdx],
                bestIdx,
                previewSteps,
                statusDetail: $"沙盒预览最近跳跃 (第 #{bestIdx + 1:D2} 步)"
            );
            jumpPredictionOverlay.Draw(nearestSnap);
        }
    }

    private void DrawSandboxPreviewOverlay()
    {
        SyncSandboxSession();

        var result = Volatile.Read(ref sandboxPreview);

        if (result == null)
            return;

        var steps = result.Path.Steps;

        for (var i = 0; i < steps.Count; ++i)
        {
            var step       = steps[i];
            var isSelected = i == selectedPreviewStep;
            var color = isSelected ?
                            0xFFFFFFFFu :
                            WaypointOverlayRenderer.GetActionColor(step.Action);
            var thickness = isSelected ?
                                5 :
                                2;

            debugDrawer.DrawWorldLine(step.Start, step.End, color, thickness);
            debugDrawer.DrawWorldPointFilled
            (
                step.End,
                isSelected ?
                    5.5f :
                    3f,
                color
            );
        }
    }

    private void DrawPathAndExecutionSection()
    {
        SyncSandboxSession();

        var scale  = ImGuiHelpers.GlobalScale;
        var availH = MathF.Max(1f, ImGui.GetContentRegionAvail().Y);

        using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, Vector2.Zero);
        using var spacing = ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, Vector2.Zero);
        using var split   = ImRaii.Table("##PathExecSplit", 2, ImGuiTableFlags.BordersInnerV | ImGuiTableFlags.Resizable);

        if (!split)
            return;

        ImGui.TableSetupColumn("Sandbox", ImGuiTableColumnFlags.WidthStretch, 0.44f);
        ImGui.TableSetupColumn("Monitor", ImGuiTableColumnFlags.WidthStretch, 0.56f);

        ImGui.TableNextRow();
        ImGui.TableSetColumnIndex(0);

        using (ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.WindowBg))
        using (ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(16f * scale, 14f * scale)))
        using (ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 6f * scale)))
        {
            if (ImGui.BeginChild("##SandboxPane", new(0f, availH), false, ImGuiWindowFlags.AlwaysUseWindowPadding))
                DrawSandboxPane();

            ImGui.EndChild();
        }

        ImGui.TableSetColumnIndex(1);

        using (ImRaii.PushColor(ImGuiCol.ChildBg, NavexTheme.WindowBg))
        using (ImRaii.PushStyle(ImGuiStyleVar.WindowPadding, new Vector2(16f * scale, 14f * scale)))
        using (ImRaii.PushStyle(ImGuiStyleVar.ItemSpacing, new Vector2(8f * scale, 6f * scale)))
        {
            if (ImGui.BeginChild("##MonitorPane", new(0f, availH), false, ImGuiWindowFlags.AlwaysUseWindowPadding | ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse))
                DrawMonitorPane();

            ImGui.EndChild();
        }
    }

    private void DrawSandboxPane()
    {
        var scale     = ImGuiHelpers.GlobalScale;
        var isRunning = Volatile.Read(ref sandboxRunning);

        NavexTheme.DrawSectionHeader("算路参数与快捷坐标", "SANDBOX");
        ImGui.Dummy(new(0f, 6f * scale));

        NavexTheme.DrawToggle("##sb_use_player", "起点始终使用当前位置", ref sandboxUsePlayerStart);

        if (!sandboxUsePlayerStart)
        {
            ImGui.Dummy(new(0f, 2f * scale));
            DrawXYZInputs("##sb_start", "起点坐标", ref sandboxStart);

            if (ImGui.SmallButton("填入当前位置##StartHere"))
                sandboxStart = worldState.ReferencePosition;
        }

        ImGui.Dummy(new(0f, 4f * scale));
        DrawXYZInputs("##sb_target", "终点坐标", ref sandboxTarget);

        ImGui.Dummy(new(0f, 2f * scale));
        using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(2f * scale, 0f)))
        using (var quick = ImRaii.Table("##QuickTargetRow", 5, ImGuiTableFlags.None))
        {
            if (quick)
            {
                ImGui.TableNextRow();
                ImGui.TableSetColumnIndex(0);
                if (ImGui.Button("当前位置##TgtHere", new(-1f, 0f)))
                {
                    sandboxTarget = worldState.ReferencePosition;
                    sandboxNotice = "已将当前位置填入终点。";
                }

                ImGui.TableSetColumnIndex(1);
                if (ImGui.Button("地图标点##TgtFlag", new(-1f, 0f)))
                {
                    var flagStatus = navigationService.TryResolveFlagPoint(out var flagPos, sandboxPreferFlight);

                    if (flagStatus == NavigationService.FlagResolveStatus.Success)
                    {
                        sandboxTarget = flagPos;
                        sandboxNotice = $"已填入地图标点：{flagPos:f2}";
                    }
                    else
                        sandboxNotice = $"解析地图标点失败：{flagStatus}";
                }

                ImGui.TableSetColumnIndex(2);
                if (ImGui.Button("当前目标##TgtTarget", new(-1f, 0f)))
                {
                    if (worldState.Target is { } target)
                    {
                        sandboxTarget = target.Position;
                        sandboxNotice = $"已填入当前目标：{target.Name}";
                    }
                    else
                        sandboxNotice = "当前没有选中目标。";
                }

                ImGui.TableSetColumnIndex(3);
                if (ImGui.Button("焦点目标##TgtFocus", new(-1f, 0f)))
                {
                    if (worldState.FocusTarget is { } focus)
                    {
                        sandboxTarget = focus.Position;
                        sandboxNotice = $"已填入焦点目标：{focus.Name}";
                    }
                    else
                        sandboxNotice = "当前没有设置焦点目标。";
                }

                ImGui.TableSetColumnIndex(4);
                if (ImGui.Button("剪贴板##TgtClipboard", new(-1f, 0f)))
                {
                    if (TryParseClipboardVector3(ImGui.GetClipboardText(), out var parsed))
                    {
                        sandboxTarget = parsed;
                        sandboxNotice = $"已从剪贴板导入终点：{parsed:F2}";
                    }
                    else
                        sandboxNotice = "剪贴板中未找到有效的三维坐标。";
                }

                if (ImGui.IsItemHovered())
                    ImGui.SetTooltip("从剪贴板导入坐标（支持逗号、空格、尖括号、X/Y/Z 或 /nx move 格式）");
            }
        }

        ImGui.Dummy(new(0f, 6f * scale));
        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted("算路模式");

        ReadOnlySpan<string> modeLabels = ["仅地面", "混合 Hybrid", "仅飞行"];
        var modeIdx = (int)sandboxMode;

        if (NavexTheme.DrawSegmentedControl("##sb_mode", modeLabels, ref modeIdx))
            sandboxMode = (SandboxPlanMode)modeIdx;

        ImGui.Dummy(new(0f, 4f * scale));
        NavexTheme.DrawGraduatedSliderFloat
        (
            "##sb_tol",
            "终点容差 (m)",
            ref sandboxTolerance,
            0.01f,
            2.00f,
            "%.2f",
            SandboxTolerancePresets,
            "%.2f"
        );

        if (sandboxMode == SandboxPlanMode.Hybrid)
        {
            ImGui.Dummy(new(0f, 2f * scale));
            NavexTheme.DrawToggle("##sb_prefer_fly", "优先飞行", ref sandboxPreferFlight);
        }

        ImGui.Dummy(new(0f, 8f * scale));

        using (ImRaii.Disabled(isRunning || dataStore.Current == null))
        {
            if (NavexTheme.DrawAccentButton("预览算路##sb_preview"))
                RunSandboxPlan();
        }

        ImGui.SameLine(0f, 6f * scale);

        if (ImGui.Button("移动到目标##sb_move"))
        {
            switch (sandboxMode)
            {
                case SandboxPlanMode.GroundOnly:
                    moveExecutor.MoveTo(sandboxTarget, NavigationPlanMode.Ground, sandboxTolerance);
                    break;
                case SandboxPlanMode.FlightOnly:
                    moveExecutor.MoveTo(sandboxTarget, NavigationPlanMode.Flight, sandboxTolerance);
                    break;
                default:
                    moveExecutor.MoveTo(sandboxTarget, sandboxPreferFlight, sandboxTolerance);
                    break;
            }
        }

        ImGui.SameLine(0f, 6f * scale);

        if (ImGui.Button("清除预览##sb_clear"))
        {
            ClearSandboxPreview();
            sandboxNotice = string.Empty;
        }

        var preview = Volatile.Read(ref sandboxPreview);
        if (preview is { Path.Succeeded: true })
        {
            ImGui.Dummy(new(0f, 4f * scale));

            if (ImGui.Button("直接执行当前预览路径##sb_exec_preview", new(-1f, 0f)))
                moveExecutor.ExecutePath(preview.Path);
        }

        if (isRunning)
        {
            ImGui.Dummy(new(0f, 4f * scale));
            NavexTheme.DrawCalloutBox("正在计算路径...", NavexTheme.AccentHover);
        }
        else if (sandboxNotice.Length > 0)
        {
            ImGui.Dummy(new(0f, 4f * scale));
            NavexTheme.DrawCalloutBox(sandboxNotice, NavexTheme.Warning);
        }
    }

    private void DrawMonitorPane()
    {
        var scale      = ImGuiHelpers.GlobalScale;
        var diag       = moveExecutor.GetDiagnostics();
        var activePath = moveExecutor.GetActivePath();
        var preview    = Volatile.Read(ref sandboxPreview);

        var (stateText, stateColor) = diag.State switch
        {
            NavigationMoveState.Moving   => ("移动中", NavexTheme.Success),
            NavigationMoveState.Paused   => ("已暂停", NavexTheme.Warning),
            NavigationMoveState.Planning => ("算路中", NavexTheme.AccentHover),
            _ when preview != null       => (preview.Path.Succeeded ? $"预览就绪 · {preview.Path.Steps.Count} 步" : $"预览失败 · {preview.Path.Status}", preview.Path.Succeeded ? NavexTheme.AccentHover : NavexTheme.Danger),
            _                            => ("空闲", NavexTheme.TextMuted)
        };

        // Header row with right-aligned status pill
        using (var hdr = ImRaii.Table("##MonitorHeaderRow", 2, ImGuiTableFlags.None))
        {
            if (hdr)
            {
                ImGui.TableSetupColumn("Title", ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableSetupColumn("Pill", ImGuiTableColumnFlags.WidthFixed, ImGui.CalcTextSize(stateText).X + (28f * scale));
                ImGui.TableNextRow();

                ImGui.TableSetColumnIndex(0);
                NavexTheme.DrawSectionHeader("移动执行器实时状态", alignToFrame: true);

                ImGui.TableSetColumnIndex(1);
                NavexTheme.DrawStatusPill(stateText, stateColor);
            }
        }

        ImGui.Dummy(new(0f, 4f * scale));

        // 4-column compact KPI bar
        var displayPath = activePath ?? preview?.Path;
        var totalDist   = ComputeTotalDistance(displayPath?.Steps);
        var elapsedText = preview != null ? $"{preview.ElapsedMs:f1} ms" : "—";

        using (ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(8f * scale, 6f * scale)))
        using (var kpi = ImRaii.Table("##MonitorKPI", 4, ImGuiTableFlags.Borders))
        {
            if (kpi)
            {
                ImGui.TableNextRow();

                ImGui.TableSetColumnIndex(0);
                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                    ImGui.TextUnformatted("执行进度");
                ImGui.TextUnformatted($"{diag.CurrentStepIndex} / {diag.TotalStepCount} 步");

                ImGui.TableSetColumnIndex(1);
                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                    ImGui.TextUnformatted("当前动作 / 跳跃");
                ImGui.TextUnformatted($"{diag.CurrentAction?.ToString() ?? "待命"} · {diag.JumpPhase}");

                ImGui.TableSetColumnIndex(2);
                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                    ImGui.TextUnformatted("算路耗时 / 总距离");
                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.AccentHover))
                    ImGui.TextUnformatted($"{elapsedText} · {totalDist:f1} m");

                ImGui.TableSetColumnIndex(3);
                using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
                    ImGui.TextUnformatted("重试计数");
                ImGui.TextUnformatted($"卡{diag.StuckRetryCount} / 起{diag.TakeoffFailCount} / 跳{diag.JumpFailCount}");
            }
        }

        if (diag is { State: NavigationMoveState.Moving, StuckThresholdSeconds: > 0f })
        {
            ImGui.Dummy(new(0f, 3f * scale));
            var ratio = Math.Clamp((float)(diag.StuckElapsedSeconds / diag.StuckThresholdSeconds), 0f, 1f);
            ImGui.ProgressBar(ratio, new(-1f, 0f), $"卡死判定计时：{diag.StuckElapsedSeconds:f2}s / {diag.StuckThresholdSeconds:f1}s");
        }

        ImGui.Dummy(new(0f, 10f * scale));

        var hasActive  = activePath is { Steps.Count: > 0 };
        var hasPreview = preview is { Path.Steps.Count: > 0 };
        var showActive = hasActive && (!hasPreview || stepsViewSelection == 0);

        var shownSteps = showActive ?
                             activePath?.Steps :
                             preview?.Path.Steps;
        var modeTag = showActive ?
                          $"ACTIVE · {shownSteps?.Count ?? 0} WAYPOINTS" :
                          hasPreview ?
                              $"PREVIEW · {shownSteps?.Count ?? 0} WAYPOINTS" :
                              "EMPTY";

        NavexTheme.DrawSectionHeader("路径步骤明细（预览与执行共用）", modeTag);

        if (hasActive && hasPreview)
        {
            ImGui.Dummy(new(0f, 2f * scale));
            ReadOnlySpan<string> viewTabs = ["执行中路径", "沙盒预览路径"];
            NavexTheme.DrawSegmentedControl("##steps_view_sel", viewTabs, ref stepsViewSelection, 220f * scale);
        }

        ImGui.Dummy(new(0f, 4f * scale));

        if (shownSteps == null || shownSteps.Count == 0)
        {
            NavexTheme.DrawCalloutBox("当前没有正在执行或预览的路径。在左侧点击「预览算路」或「移动到目标」开始。", NavexTheme.TextMuted);
            return;
        }

        var dummySelected = -1;
        var tableHeight   = MathF.Max(120f * scale, ImGui.GetContentRegionAvail().Y);

        if (showActive)
            DrawStepsTable("##ActiveMoveSteps", shownSteps, diag.CurrentStepIndex, false, ref dummySelected, tableHeight);
        else
            DrawStepsTable("##SandboxSteps", shownSteps, -1, true, ref selectedPreviewStep, tableHeight);
    }

    private static void DrawXYZInputs
    (
        string      id,
        string      label,
        ref Vector3 value
    )
    {
        var scale = ImGuiHelpers.GlobalScale;

        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted(label);

        using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(2f * scale, 0f));
        using var table   = ImRaii.Table(id, 3, ImGuiTableFlags.None);

        if (!table)
            return;

        ImGui.TableNextRow();

        ImGui.TableSetColumnIndex(0);
        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted("X");
        ImGui.SetNextItemWidth(-1f);
        ImGui.InputFloat("##x", ref value.X, 0f, 0f, "%.3f");

        ImGui.TableSetColumnIndex(1);
        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted("Y");
        ImGui.SetNextItemWidth(-1f);
        ImGui.InputFloat("##y", ref value.Y, 0f, 0f, "%.3f");

        ImGui.TableSetColumnIndex(2);
        using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextMuted))
            ImGui.TextUnformatted("Z");
        ImGui.SetNextItemWidth(-1f);
        ImGui.InputFloat("##z", ref value.Z, 0f, 0f, "%.3f");
    }

    private static float ComputeTotalDistance
    (
        IReadOnlyList<NavigationStep>? steps
    )
    {
        if (steps == null || steps.Count == 0)
            return 0f;

        var total = 0f;
        for (var i = 0; i < steps.Count; ++i)
            total += Vector3.Distance(steps[i].Start, steps[i].End);

        return total;
    }

    private static bool TryParseClipboardVector3
    (
        string?     text,
        out Vector3 result
    )
    {
        result = default;

        if (string.IsNullOrWhiteSpace(text))
            return false;

        var normalized = AxisPrefixRegex().Replace(text, " ");
        var matches    = FloatNumberRegex().Matches(normalized);

        if (matches.Count < 3)
            return false;

        if (!float.TryParse(matches[0].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out var x) ||
            !float.TryParse(matches[1].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out var y) ||
            !float.TryParse(matches[2].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out var z))
            return false;

        if (!float.IsFinite(x) || !float.IsFinite(y) || !float.IsFinite(z))
            return false;

        result = new(x, y, z);
        return true;
    }

    [GeneratedRegex(@"(?<![A-Za-z])[XYZxyz]\s*[:=]?(?=\s*[-+]?(?:\d|\.\d))")]
    private static partial Regex AxisPrefixRegex();

    [GeneratedRegex(@"(?<![A-Za-z0-9_])[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?")]
    private static partial Regex FloatNumberRegex();

    private void RunSandboxPlan()
    {
        var start = sandboxUsePlayerStart ?
                        worldState.ReferencePosition :
                        sandboxStart;
        var target     = sandboxTarget;
        var mode       = sandboxMode;
        var preferFly  = sandboxPreferFlight;
        var tolerance  = sandboxTolerance;
        var startTicks = Stopwatch.GetTimestamp();

        sandboxEpoch = dataStore.SessionEpoch;
        var runID   = Interlocked.Increment(ref sandboxRunID);
        var nextCts = new CancellationTokenSource();
        var prevCts = Interlocked.Exchange(ref sandboxCancelSource, nextCts);

        if (prevCts != null)
        {
            prevCts.Cancel();
            prevCts.Dispose();
        }

        Volatile.Write(ref sandboxRunning, true);
        sandboxNotice       = string.Empty;
        selectedPreviewStep = -1;

        var token = nextCts.Token;
        var task = mode switch
        {
            SandboxPlanMode.GroundOnly => navigationService.PlanGroundAsync(new(start, target, tolerance), token),
            SandboxPlanMode.FlightOnly => navigationService.PlanAsync(start, target, NavigationPlanMode.Flight, tolerance, token),
            _                          => navigationService.PlanHybridAsync(new(start, target, preferFly, tolerance), token)
        };

        _ = task.ContinueWith
        (
            completed =>
            {
                if (Volatile.Read(ref sandboxRunID) != runID)
                    return;

                Volatile.Write(ref sandboxRunning, false);

                if (completed.IsCompletedSuccessfully)
                {
                    var elapsedMs = Stopwatch.GetElapsedTime(startTicks).TotalMilliseconds;
                    Volatile.Write(ref sandboxPreview, new(completed.Result, elapsedMs));
                }
                else
                    sandboxNotice = completed.Exception?.GetBaseException().Message ?? "算路异常或已取消。";
            },
            TaskScheduler.Default
        );
    }

    private static void DrawStepsTable
    (
        string                        tableID,
        IReadOnlyList<NavigationStep> steps,
        int                           activeIndex,
        bool                          isPreview,
        ref int                       selectedIndex,
        float                         height
    )
    {
        var scale = ImGuiHelpers.GlobalScale;
        using var cellPad = ImRaii.PushStyle(ImGuiStyleVar.CellPadding, new Vector2(8f * scale, 5f * scale));
        using var table   = ImRaii.Table
        (
            tableID,
            5,
            ImGuiTableFlags.Borders | ImGuiTableFlags.RowBg | ImGuiTableFlags.ScrollY | ImGuiTableFlags.Resizable,
            new(0f, height)
        );

        if (!table)
            return;

        ImGui.TableSetupScrollFreeze(0, 1);
        ImGui.TableSetupColumn("#", ImGuiTableColumnFlags.WidthFixed, 38f * scale);
        ImGui.TableSetupColumn("路径动作", ImGuiTableColumnFlags.WidthFixed, 118f * scale);
        ImGui.TableSetupColumn("航点坐标 (X, Y, Z)", ImGuiTableColumnFlags.WidthStretch);
        ImGui.TableSetupColumn("分段距离", ImGuiTableColumnFlags.WidthFixed, 76f * scale);
        ImGui.TableSetupColumn("状态", ImGuiTableColumnFlags.WidthFixed, 68f * scale);
        ImGui.TableHeadersRow();

        for (var i = 0; i < steps.Count; ++i)
        {
            var step = steps[i];
            var dist = Vector3.Distance(step.Start, step.End);

            ImGui.TableNextRow();
            ImGui.TableSetColumnIndex(0);

            var isSelected = i == selectedIndex;
            if (ImGui.Selectable($"{i + 1:D2}##step_{i}", isSelected, ImGuiSelectableFlags.SpanAllColumns))
            {
                selectedIndex = isSelected ?
                                    -1 :
                                    i;
            }

            ImGui.TableSetColumnIndex(1);
            ImGui.TextUnformatted(step.Action.ToString());

            ImGui.TableSetColumnIndex(2);
            using (ImRaii.PushColor(ImGuiCol.Text, NavexTheme.TextSecondary))
                ImGui.TextUnformatted($"{step.End.X:F2}, {step.End.Y:F2}, {step.End.Z:F2}");

            ImGui.TableSetColumnIndex(3);
            ImGui.TextUnformatted($"{dist:F1} m");

            ImGui.TableSetColumnIndex(4);
            string  statusText;
            Vector4 statusColor;

            if (isPreview)
            {
                statusText  = isSelected ? "高亮" : "待执行";
                statusColor = isSelected ? NavexTheme.AccentHover : NavexTheme.TextMuted;
            }
            else if (i < activeIndex)
            {
                statusText  = "已完成";
                statusColor = NavexTheme.Success;
            }
            else if (i == activeIndex)
            {
                statusText  = "执行中";
                statusColor = NavexTheme.AccentHover;
            }
            else
            {
                statusText  = "待执行";
                statusColor = NavexTheme.TextMuted;
            }

            using (ImRaii.PushColor(ImGuiCol.Text, statusColor))
                ImGui.TextUnformatted(statusText);
        }
    }
}
