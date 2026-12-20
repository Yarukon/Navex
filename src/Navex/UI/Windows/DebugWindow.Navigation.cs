using System.Diagnostics;
using System.Numerics;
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
        Hybrid,
        GroundOnly,
        FlightOnly
    }

    private sealed record SandboxPreviewResult
    (
        NavigationPath Path,
        double         ElapsedMs
    );

    private static readonly string[] SandboxModeNames =
    [
        "混合 (Hybrid)",
        "仅地面 (Ground)",
        "仅飞行 (Flight)"
    ];

    private Vector3         sandboxStart;
    private Vector3         sandboxTarget;
    private bool            sandboxUsePlayerStart = true;
    private bool            sandboxPreferFlight;
    private float           sandboxTolerance    = 0.05f;
    private SandboxPlanMode sandboxMode         = SandboxPlanMode.Hybrid;
    private string          sandboxNotice       = string.Empty;
    private int             selectedPreviewStep = -1;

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

    private void DrawPathSandboxSection()
    {
        SyncSandboxSession();

        var scale     = ImGuiHelpers.GlobalScale;
        var isRunning = Volatile.Read(ref sandboxRunning);

        NavexTheme.DrawCard
        (
            "算路参数与快捷坐标",
            () =>
            {
                ImGui.Checkbox("起点始终使用当前位置", ref sandboxUsePlayerStart);

                if (!sandboxUsePlayerStart)
                {
                    ImGui.SetNextItemWidth(260f * scale);
                    ImGui.InputFloat3("起点坐标", ref sandboxStart);
                    ImGui.SameLine();

                    if (ImGui.SmallButton("填入当前位置##StartHere"))
                        sandboxStart = worldState.ReferencePosition;
                }

                ImGui.SetNextItemWidth(260f * scale);
                ImGui.InputFloat3("终点坐标", ref sandboxTarget);

                if (ImGui.SmallButton("当前位置##TgtHere"))
                {
                    sandboxTarget = worldState.ReferencePosition;
                    sandboxNotice = "已将当前位置填入终点。";
                }

                ImGui.SameLine();

                if (ImGui.SmallButton("地图标点##TgtFlag"))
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

                ImGui.SameLine();

                if (ImGui.SmallButton("当前目标##TgtTarget"))
                {
                    if (worldState.Target is { } target)
                    {
                        sandboxTarget = target.Position;
                        sandboxNotice = $"已填入当前目标：{target.Name}";
                    }
                    else
                        sandboxNotice = "当前没有选中目标。";
                }

                ImGui.SameLine();

                if (ImGui.SmallButton("焦点目标##TgtFocus"))
                {
                    if (worldState.FocusTarget is { } focus)
                    {
                        sandboxTarget = focus.Position;
                        sandboxNotice = $"已填入焦点目标：{focus.Name}";
                    }
                    else
                        sandboxNotice = "当前没有设置焦点目标。";
                }

                ImGui.Spacing();

                var modeIdx = (int)sandboxMode;
                ImGui.SetNextItemWidth(180f * scale);

                if (ImGui.Combo("算路模式", ref modeIdx, SandboxModeNames, SandboxModeNames.Length))
                    sandboxMode = (SandboxPlanMode)modeIdx;

                if (sandboxMode == SandboxPlanMode.Hybrid)
                {
                    ImGui.SameLine();
                    ImGui.Checkbox("优先飞行", ref sandboxPreferFlight);
                }

                ImGui.SetNextItemWidth(180f * scale);
                ImGui.SliderFloat("终点容差", ref sandboxTolerance, 0.01f, 2f, "%.2f m");

                ImGui.Spacing();

                using (ImRaii.Disabled(isRunning || dataStore.Current == null))
                {
                    if (NavexTheme.DrawAccentButton("预览算路"))
                        RunSandboxPlan();
                }

                ImGui.SameLine();

                if (ImGui.Button("移动到目标"))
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

                ImGui.SameLine();

                if (ImGui.Button("清除预览"))
                {
                    ClearSandboxPreview();
                    sandboxNotice = string.Empty;
                }

                if (sandboxNotice.Length > 0)
                {
                    ImGui.Spacing();
                    NavexTheme.DrawHelpText(sandboxNotice);
                }
            }
        );

        var result = Volatile.Read(ref sandboxPreview);

        NavexTheme.DrawCard
        (
            "算路结果与步骤明细",
            () =>
            {
                if (isRunning)
                {
                    ImGui.TextUnformatted("正在计算路径...");
                    return;
                }

                if (result == null)
                {
                    NavexTheme.DrawHelpText("尚未执行预览算路。");
                    return;
                }

                var path = result.Path;
                var statusColor = path.Succeeded ?
                                      NavexTheme.Success :
                                      NavexTheme.Danger;
                NavexTheme.DrawStatusPill($"状态：{path.Status}", statusColor);
                ImGui.SameLine();
                ImGui.AlignTextToFramePadding();
                ImGui.TextUnformatted($"步骤数：{path.Steps.Count} | 耗时：{result.ElapsedMs:f2} ms");

                if (path.Succeeded)
                {
                    ImGui.SameLine();

                    if (ImGui.SmallButton("直接执行此预览路径"))
                        moveExecutor.ExecutePath(path);
                }

                ImGui.Spacing();
                DrawStepsTable("##SandboxSteps", path.Steps, -1, ref selectedPreviewStep);
            }
        );
    }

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

    private void DrawMoveMonitorSection()
    {
        var diag = moveExecutor.GetDiagnostics();

        NavexTheme.DrawCard
        (
            "移动执行器实时状态",
            () =>
            {
                var (stateText, stateColor) = diag.State switch
                {
                    NavigationMoveState.Moving   => ("移动中", NavexTheme.Success),
                    NavigationMoveState.Paused   => ("已暂停", NavexTheme.Warning),
                    NavigationMoveState.Planning => ("算路中", NavexTheme.AccentHover),
                    _                            => ("空闲", NavexTheme.TextSecondary)
                };

                NavexTheme.DrawStatusPill(stateText, stateColor);
                ImGui.SameLine();
                ImGui.AlignTextToFramePadding();
                ImGui.TextUnformatted($"步骤：{diag.CurrentStepIndex} / {diag.TotalStepCount} | 剩余航点：{diag.RemainingWaypointCount}");

                ImGui.Spacing();
                ImGui.TextUnformatted($"当前动作：{diag.CurrentAction?.ToString() ?? "<无>"} | 跳跃阶段：{diag.JumpPhase}");
                ImGui.TextUnformatted($"重试计数：卡死 {diag.StuckRetryCount} | 起飞失败 {diag.TakeoffFailCount} | 跳跃失败 {diag.JumpFailCount}");

                if (diag is
                    {
                        State: NavigationMoveState.Moving,
                        StuckThresholdSeconds: > 0f
                    })
                {
                    var ratio = Math.Clamp((float)(diag.StuckElapsedSeconds / diag.StuckThresholdSeconds), 0f, 1f);
                    ImGui.ProgressBar(ratio, new(-1f, 0f), $"卡死判定计时：{diag.StuckElapsedSeconds:f2}s / {diag.StuckThresholdSeconds:f1}s");
                }

                ImGui.Spacing();

                if (ImGui.Button
                    (
                        diag.MovementAllowed ?
                            "暂停移动" :
                            "恢复移动"
                    ))
                    moveExecutor.MovementAllowed = !moveExecutor.MovementAllowed;

                ImGui.SameLine();

                if (NavexTheme.DrawDangerButton("停止并清空路径"))
                    moveExecutor.Stop();
            }
        );

        NavexTheme.DrawCard
        (
            "当前执行路径步骤",
            () =>
            {
                var activePath = moveExecutor.GetActivePath();

                if (activePath             == null ||
                    activePath.Steps.Count == 0)
                {
                    NavexTheme.DrawHelpText("当前没有正在执行的路径。");
                    return;
                }

                var dummySelected = -1;
                DrawStepsTable("##ActiveMoveSteps", activePath.Steps, diag.CurrentStepIndex, ref dummySelected);
            }
        );
    }

    private static void DrawStepsTable
    (
        string                        tableID,
        IReadOnlyList<NavigationStep> steps,
        int                           activeIndex,
        ref int                       selectedIndex
    )
    {
        var scale = ImGuiHelpers.GlobalScale;
        using var table = ImRaii.Table
        (
            tableID,
            5,
            ImGuiTableFlags.Borders | ImGuiTableFlags.RowBg | ImGuiTableFlags.ScrollY | ImGuiTableFlags.Resizable,
            new(0f, 240f * scale)
        );

        if (!table)
            return;

        ImGui.TableSetupScrollFreeze(0, 1);
        ImGui.TableSetupColumn("#",  ImGuiTableColumnFlags.WidthFixed, 38f * scale);
        ImGui.TableSetupColumn("动作", ImGuiTableColumnFlags.WidthFixed, 82f * scale);
        ImGui.TableSetupColumn("起点", ImGuiTableColumnFlags.WidthStretch);
        ImGui.TableSetupColumn("终点", ImGuiTableColumnFlags.WidthStretch);
        ImGui.TableSetupColumn("距离", ImGuiTableColumnFlags.WidthFixed, 68f * scale);
        ImGui.TableHeadersRow();

        for (var i = 0; i < steps.Count; ++i)
        {
            var step = steps[i];
            var dist = Vector3.Distance(step.Start, step.End);

            ImGui.TableNextRow();

            ImGui.TableSetColumnIndex(0);
            var isSelected = i == selectedIndex;
            var label = i == activeIndex ?
                            $"> {i}" :
                            i.ToString();

            if (ImGui.Selectable($"{label}##step_{i}", isSelected, ImGuiSelectableFlags.SpanAllColumns))
            {
                selectedIndex = isSelected ?
                                    -1 :
                                    i;
            }

            ImGui.TableSetColumnIndex(1);
            ImGui.TextUnformatted(step.Action.ToString());

            ImGui.TableSetColumnIndex(2);
            ImGui.TextUnformatted($"{step.Start:f2}");

            ImGui.TableSetColumnIndex(3);
            ImGui.TextUnformatted($"{step.End:f2}");

            ImGui.TableSetColumnIndex(4);
            ImGui.TextUnformatted($"{dist:f2} m");
        }
    }
}
