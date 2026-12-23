using System.Diagnostics;
using System.Numerics;
using Dalamud.Game.ClientState.Conditions;
using Dalamud.Plugin.Services;
using DotRecast.Detour;
using FFXIVClientStructs.FFXIV.Client.Game.Control;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Data.Ground;
using Navex.Core.Extensions;
using Navex.Core.Geometry;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.Query;
using Navex.Core.World;
using Navex.Game;
using Navex.Hosting;
using Navex.Movement;

namespace Navex.Runtime;

public sealed class NavigationMoveExecutor
(
    PluginConfigStore   configStore,
    NavDataStore        dataStore,
    NavigationService   navigationService,
    NavigationPlanStore planStore,
    GameWorldState      worldState,
    GameControlService  gameControl,
    MovementInputHook   movement,
    ICondition          condition,
    IPluginLog          log
) : IDisposable
{
    private const float MIN_FINAL_TOLERANCE = 0.05f;

    private const float INTERMEDIATE_GROUND_TOLERANCE = 0.25f;

    private const float INTERMEDIATE_FLIGHT_TOLERANCE = 0.65f;

    private const float STUCK_MIN_MOVEMENT_SQ = 0.25f * 0.25f;

    private const float STUCK_MIN_PROGRESS = 0.2f;

    private const int MAX_STUCK_RETRIES = 3;

    private const float REPATH_SPOT_RADIUS_SQ = 5f * 5f;

    private const float JUMP_COOLDOWN_SECONDS = 0.55f;

    private const float JUMP_LAND_MAX_DY_BELOW = 0.35f;

    private const float JUMP_RUN_UP_TIMEOUT_SECONDS = 1.2f;

    private const double JUMP_LAUNCH_GRACE_SECONDS = 0.25d;

    private const int MAX_JUMP_RUN_UPS = 2;

    private const float JUMP_ALIGNMENT_MAX_RAD = 38f * (MathF.PI / 180f);

    private const int MAX_JUMP_FAILURES = 1;

    private const float JUMP_LANDING_PROBE_DIST = 8f;

    private const float NARROW_JUMP_ALIGNMENT_MAX_RAD = 10f * (MathF.PI / 180f);

    private const float STANDING_JUMP_START_RADIUS = 0.35f;

    private const float STANDING_JUMP_ARRIVAL_RADIUS = 0.10f;

    private const float STANDING_JUMP_HOLD_RADIUS = 1.0f;

    private const float STANDING_JUMP_MAX_SPEED = 0.2f;

    private const double STANDING_JUMP_APPROACH_TIMEOUT_SECONDS = 2.5d;

    private const double STANDING_JUMP_AIM_TIMEOUT_SECONDS = 1.0d;

    private const float JUMP_TRACE_LIFTOFF_HEIGHT = 0.03f;

    private const double JUMP_TRACE_TIMEOUT_SECONDS = 6.0d;

    private const float TAKEOFF_COOLDOWN_SECONDS = 0.35f;

    private const int MAX_TAKEOFF_FAILURES = 3;

    private const float RECOVERY_CLIMB_HEIGHT = 2.5f;

    private const float LAND_APPROACH_ALTITUDE = 1.5f;

    private const float LAND_DIRECT_DESCEND_HORIZ_SQ = 1.5f * 1.5f;

    private const float LAND_DESCEND_OFFSET = 1.5f;

    private const float LAND_CONTACT_MAX_DY = 0.65f;

    private const double LAND_STALL_NUDGE_DELAY_SECONDS = 0.45d;

    private const double LAND_STALL_NUDGE_STEP_SECONDS = 0.45d;

    private const float LAND_STALL_NUDGE_RADIUS = 0.65f;

    private const float LAND_GROUND_WALK_MAX_DIST_SQ = 6f * 6f;

    private const float LAND_GROUND_WALK_MAX_DY = 2.5f;

    private const float DIVE_TRANSITION_COOLDOWN_SECONDS = 0.5f;

    private const float DIVE_ENTRY_TRIGGER_RADIUS_SQ = 2.0f * 2.0f;

    private const float DIVE_EXIT_TRIGGER_RADIUS_SQ = 2.5f * 2.5f;

    private static readonly DtQueryDefaultFilter GroundAndWaterFilter = new
    (
        (int)(NavmeshPolyFlags.Ground | NavmeshPolyFlags.Water),
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private enum JumpExecutionPhase
    {
        None,
        PrepareRunUp,
        StandingApproach,
        StandingAim,
        RunAndLaunch,
        LaunchPending,
        Airborne
    }

    private NavigationPath? activePath;

    private ulong currentPlanID;

    private long pendingPlanEpoch;

    private bool pendingIsRepath;

    private bool isPaused;

    private int activeStepIndex;

    private Task<NavigationPath>? pendingPlanTask;

    private CancellationTokenSource? pendingRepathCancelSource;

    private Vector3? previousPosition;

    private Vector3 lastProgressPosition;

    private long lastProgressTimestamp;

    private float? bestStepDistanceSq;

    private int stuckRetryCount;

    private readonly List<(Vector3 Position, int Count)> repathSpots = [];

    private int dropPassedStepIndex = -1;

    private long nextJumpAllowedTimestamp;

    private long nextTakeoffAllowedTimestamp;

    private long nextDiveTransitionTimestamp;

    private long landContactTimestamp;

    private int takeoffFailCount;

    private float? takeoffGroundY;

    private float? recoveryClimbTargetY;

    private JumpExecutionPhase jumpPhase;

    private Vector3? jumpRunUpTarget;

    private long jumpPhaseTimestamp;

    private long jumpLaunchTimestamp;

    private int jumpRunUpCount;

    private int jumpFailCount;

    private bool standingJumpTried;

    private long jumpTraceTimestamp;

    private Vector3 jumpTraceStart;

    private Vector3 jumpTraceTarget;

    private double jumpTraceLiftoffSeconds;

    private bool jumpTraceSawJumping;

    private int landingDepthStepIndex = -1;

    private float landingDepth;

    private long observedSessionEpoch;

    public bool MovementAllowed
    {
        get => !isPaused;
        set => SetPaused(!value);
    }

    public ulong CurrentPlanID =>
        dataStore.SessionEpoch == observedSessionEpoch ?
            currentPlanID :
            0UL;

    public bool IsRunning =>
        dataStore.SessionEpoch == observedSessionEpoch &&
        activePath             != null;

    public bool IsBusy =>
        dataStore.SessionEpoch == observedSessionEpoch &&
        (activePath      != null ||
         pendingPlanTask != null);

    public List<Vector3> Waypoints =>
        CollectRemainingWaypoints();

    public Vector3? CameraTarget =>
        ResolveCameraTarget();

    public NavigationPath? GetActivePath() =>
        activePath;

    public int GetActiveStepIndex() =>
        activeStepIndex;

    public NavigationMoveDiagnostics GetDiagnostics()
    {
        var path       = activePath;
        var totalSteps = path?.Steps.Count ?? 0;
        var stepIdx = path != null ?
                          Math.Clamp(activeStepIndex, 0, totalSteps) :
                          0;
        var remaining = Math.Max(0, totalSteps - stepIdx);
        NavigationActionKind? currentAction = path    != null &&
                                              stepIdx < totalSteps ?
                                                  path.Steps[stepIdx].Action :
                                                  null;
        var stuckElapsed = path                  != null &&
                           lastProgressTimestamp > 0 ?
                               Stopwatch.GetElapsedTime(lastProgressTimestamp).TotalSeconds :
                               0d;

        return new
        (
            GetState(),
            MovementAllowed,
            stepIdx,
            totalSteps,
            remaining,
            currentAction,
            jumpPhase.ToString(),
            stuckRetryCount,
            takeoffFailCount,
            jumpFailCount,
            stuckElapsed,
            configStore.Current.UnstuckDetectionSeconds
        );
    }

    private bool IsFlying =>
        condition[ConditionFlag.InFlight] ||
        (gameControl?.IsFlying() ?? false);

    private bool IsDiving =>
        condition[ConditionFlag.Diving] ||
        (gameControl?.IsDiving() ?? false);

    public void Dispose()
    {
        Stop();
        ResetHooks();
    }

    public NavigationMoveState GetState()
    {
        if (!IsBusy)
            return NavigationMoveState.Idle;

        if (isPaused)
            return NavigationMoveState.Paused;

        return pendingPlanTask != null ?
                   NavigationMoveState.Planning :
                   NavigationMoveState.Moving;
    }

    public void SetPaused
    (
        bool paused
    )
    {
        if (!IsBusy)
        {
            isPaused = false;
            return;
        }

        if (isPaused == paused)
            return;

        isPaused = paused;

        if (currentPlanID != 0UL &&
            activePath    != null)
        {
            planStore.UpdateExecution
            (
                currentPlanID,
                activeStepIndex,
                isPaused ?
                    NavigationPlanState.Paused :
                    NavigationPlanState.Moving
            );
        }
    }

    public bool MoveTo
    (
        Vector3 destination,
        bool    preferFlight,
        float   tolerance = 0f
    )
    {
        var start           = worldState.ReferencePosition;
        var current         = dataStore.Current;
        var diveLayer       = current?.Ground?.DiveLayer;
        var startUnderwater = IsDiving;
        var endUnderwater   = diveLayer?.IsUnderwater(destination) == true;
        var involvesDive = startUnderwater ||
                           endUnderwater;
        var allowDive = gameControl.IsDiveUnlocked();

        if (involvesDive &&
            !allowDive)
        {
            log.Warning("[NavigationMoveExecutor] 尚未解锁潜水，拒绝水下或跨水面寻路请求");
            return false;
        }

        var pureUnderwater = startUnderwater &&
                             endUnderwater;

        if (preferFlight    &&
            !pureUnderwater &&
            !gameControl.IsFlightZoneAllowed())
        {
            log.Warning($"[NavigationMoveExecutor] 当前区域不允许飞行，拒绝飞行寻路请求: Status={GameControlService.GetFlightAllowedStatus()}");
            return false;
        }

        var resolvedTolerance = tolerance > 0f ?
                                    tolerance :
                                    configStore.Current.PathTolerance;

        var request = new HybridQueryRequest
        (
            start,
            destination,
            preferFlight,
            resolvedTolerance,
            null,
            0,
            allowDive,
            IsDiving,
            true,
            IsFlying
        );

        return StartManagedMovePlan
               (
                   destination,
                   cancel => navigationService.PlanHybridAsync(request, cancel),
                   $"[NavigationMoveExecutor] 开始算路: Start={start:f2}, Target={destination:f2}, Dist={Vector3.Distance(start, destination):f1}, PreferFlight={preferFlight}, HasFlight={current?.Flight != null}, Diving={IsDiving}, Tol={resolvedTolerance:f2}"
               ) !=
               0UL;
    }

    public ulong MoveTo
    (
        Vector3            destination,
        NavigationPlanMode mode,
        float              tolerance = 0f
    )
    {
        var start           = worldState.ReferencePosition;
        var current         = dataStore.Current;
        var diveLayer       = current?.Ground?.DiveLayer;
        var startUnderwater = IsDiving;
        var endUnderwater   = diveLayer?.IsUnderwater(destination) == true;
        var involvesDive = startUnderwater ||
                           endUnderwater;
        var allowDive = gameControl.IsDiveUnlocked();

        if (mode != NavigationPlanMode.Ground &&
            involvesDive                      &&
            !allowDive)
        {
            log.Warning("[NavigationMoveExecutor] 尚未解锁潜水，拒绝水下或跨水面寻路请求");
            return 0UL;
        }

        var pureUnderwater = startUnderwater &&
                             endUnderwater;

        if (mode == NavigationPlanMode.Flight &&
            !pureUnderwater                   &&
            !gameControl.IsFlightZoneAllowed())
        {
            log.Warning($"[NavigationMoveExecutor] 当前区域不允许飞行，拒绝飞行寻路请求: Status={GameControlService.GetFlightAllowedStatus()}");
            return 0UL;
        }

        if (!navigationService.HasNavData)
            return 0UL;

        var resolvedTolerance = tolerance > 0f ?
                                    tolerance :
                                    configStore.Current.PathTolerance;

        return StartManagedMovePlan
        (
            destination,
            cancel => navigationService.PlanAsync(start, destination, mode, resolvedTolerance, cancel),
            $"[NavigationMoveExecutor] 开始算路: Start={start:f2}, Target={destination:f2}, Dist={Vector3.Distance(start, destination):f1}, Mode={mode}, HasFlight={current?.Flight != null}, Diving={IsDiving}, Tol={resolvedTolerance:f2}"
        );
    }

    public bool ExecutePlan
    (
        ulong planID
    )
    {
        if (!planStore.TryBeginExecution(planID, out var path) ||
            path is not { Succeeded: true })
            return false;

        StopInternal(NavigationPlanState.Canceled);
        observedSessionEpoch = dataStore.SessionEpoch;
        currentPlanID        = planID;
        isPaused             = false;
        BeginPath(path);
        return true;
    }

    public void ExecutePath
    (
        NavigationPath path
    )
    {
        if (!path.Succeeded)
            return;

        StopInternal(NavigationPlanState.Canceled);
        observedSessionEpoch = dataStore.SessionEpoch;
        isPaused             = false;
        BeginPath(path);
    }

    public void Stop() =>
        StopInternal(NavigationPlanState.Canceled);

    public void Update()
    {
        UpdateJumpTrace();

        if (dataStore.SessionEpoch != observedSessionEpoch)
        {
            StopInternal(NavigationPlanState.Invalid);
            return;
        }

        PollPendingPlan();

        if (activePath == null)
        {
            ResetHooks();
            return;
        }

        if (configStore.Current.CancelMoveOnUserInput &&
            movement.UserInput)
        {
            StopInternal(NavigationPlanState.UserCanceled);
            return;
        }

        var currentPos = worldState.ReferencePosition;

        if (isPaused ||
            IsExecutionGated())
        {
            ResetHooks();
            ResetStuckClock(currentPos);
            previousPosition = currentPos;
            return;
        }

        var prevPos = previousPosition ?? currentPos;
        previousPosition = currentPos;

        AdvanceCompletedSteps(currentPos, prevPos);

        if (activePath      == null ||
            activeStepIndex >= activePath.Steps.Count)
        {
            StopInternal(NavigationPlanState.Arrived);
            return;
        }

        var step = activePath.Steps[activeStepIndex];

        if (step.Action == NavigationActionKind.Land &&
            !IsFlying                                &&
            !IsDiving                                &&
            !CanWalkToLandTarget(step, currentPos))
        {
            TriggerRepath(currentPos, "降落阶段提前触地且偏离目标过远", false);
            return;
        }

        var pauseStuckTimer = DriveStep(step, currentPos);

        if (pauseStuckTimer ||
            !movement.NativeInputAllowed)
        {
            ResetStuckClock(currentPos);
            return;
        }

        CheckStuckAndRepath(step, currentPos);
    }

    private ulong StartManagedMovePlan
    (
        Vector3                                       destination,
        Func<CancellationToken, Task<NavigationPath>> startPlan,
        string                                        logMessage
    )
    {
        StopInternal(NavigationPlanState.Canceled);
        observedSessionEpoch = dataStore.SessionEpoch;
        isPaused             = false;
        pendingIsRepath      = false;

        var cancelSource = new CancellationTokenSource();
        var planID       = planStore.CreatePending(cancelSource, destination, out var epoch);
        currentPlanID    = planID;
        pendingPlanEpoch = epoch;
        log.Debug(logMessage);

        try
        {
            pendingPlanTask = startPlan(cancelSource.Token);
        }
        catch (Exception ex)
        {
            log.Warning($"[NavigationMoveExecutor] 启动算路失败: {ex.Message}");
            planStore.FailPlanning(planID, epoch);
            currentPlanID    = 0UL;
            pendingPlanEpoch = 0L;
            return 0UL;
        }

        return planID;
    }

    private void StopInternal
    (
        NavigationPlanState terminalState
    )
    {
        if (activePath != null)
        {
            var actionText = activeStepIndex < activePath.Steps.Count ?
                                 activePath.Steps[activeStepIndex].Action.ToString() :
                                 (activePath.Steps.Count > 0 ?
                                      activePath.Steps[^1].Action.ToString() :
                                      "None");
            log.Debug
            (
                $"[NavigationMoveExecutor] 结束移动: State={terminalState}, Step={activeStepIndex}/{activePath.Steps.Count}, Action={actionText}, Flying={IsFlying}, Pos={worldState.ReferencePosition:f2}, Target={activePath.FinalDestination:f2}"
            );
        }

        var previousPlanID = currentPlanID;
        observedSessionEpoch = dataStore.SessionEpoch;
        CancelPendingRepath();
        pendingPlanTask      = null;
        pendingIsRepath      = false;
        pendingPlanEpoch     = 0L;
        currentPlanID        = 0UL;
        activePath           = null;
        activeStepIndex      = 0;
        isPaused             = false;
        previousPosition     = null;
        takeoffGroundY       = null;
        recoveryClimbTargetY = null;
        landContactTimestamp = 0;
        takeoffFailCount     = 0;
        stuckRetryCount      = 0;
        bestStepDistanceSq   = null;
        repathSpots.Clear();
        ResetJumpState();
        ResetHooks();

        if (previousPlanID != 0UL &&
            terminalState  != NavigationPlanState.Invalid)
            planStore.CompleteExecution(previousPlanID, terminalState);
    }

    private bool IsExecutionGated() =>
        !worldState.IsTerritoryFullyLoaded      ||
        worldState.IsInCutscene                 ||
        condition[ConditionFlag.BetweenAreas]   ||
        condition[ConditionFlag.BetweenAreas51] ||
        condition[ConditionFlag.Unconscious]    ||
        worldState.LocalPlayer is { IsDead: true };

    private void PollPendingPlan()
    {
        if (pendingPlanTask is not { IsCompleted: true } completedTask)
            return;

        var isRepath = pendingIsRepath;
        var cancelSource = isRepath ?
                               pendingRepathCancelSource :
                               null;
        var planID    = currentPlanID;
        var planEpoch = pendingPlanEpoch;

        pendingPlanTask = null;
        pendingIsRepath = false;

        if (isRepath)
            pendingRepathCancelSource = null;

        try
        {
            if (completedTask.IsCompletedSuccessfully)
            {
                var result = completedTask.Result;

                if (result.Succeeded)
                {
                    log.Debug
                    (
                        $"[NavigationMoveExecutor] 算路完成: Mode={result.RequestedMode}, Status={result.Status}, Steps={result.Steps.Count}, Target={result.FinalDestination:f2}"
                    );

                    if (isRepath)
                    {
                        if (planID != 0UL)
                            planStore.ReplaceActivePath(planID, result);

                        BeginPath(result);
                    }
                    else if (planID == 0UL ||
                             planStore.TryBeginDirectExecution(planID, planEpoch, result))
                        BeginPath(result);
                    else
                        currentPlanID = 0UL;
                }
                else
                {
                    log.Warning
                    (
                        $"[NavigationMoveExecutor] 算路未找到路径: Mode={result.RequestedMode}, Status={result.Status}, Target={result.RequestedDestination:f2}"
                    );

                    if (!isRepath &&
                        planID != 0UL)
                    {
                        planStore.CompletePlanning(planID, planEpoch, result);
                        currentPlanID = 0UL;
                    }
                }
            }
            else if (completedTask.IsFaulted)
            {
                log.Warning($"[NavigationMoveExecutor] 算路任务失败: {completedTask.Exception?.GetBaseException().Message}");

                if (!isRepath &&
                    planID != 0UL)
                {
                    planStore.FailPlanning(planID, planEpoch);
                    currentPlanID = 0UL;
                }
            }
            else if (!isRepath &&
                     planID != 0UL)
                currentPlanID = 0UL;
        }
        finally
        {
            cancelSource?.Dispose();
        }
    }

    private void BeginPath
    (
        NavigationPath path
    )
    {
        gameControl.CancelAutoControl();

        var startPos = worldState.ReferencePosition;
        activePath            = path;
        activeStepIndex       = 0;
        landingDepthStepIndex = -1;
        dropPassedStepIndex   = -1;
        previousPosition      = startPos;
        takeoffGroundY        = null;
        recoveryClimbTargetY  = null;
        landContactTimestamp  = 0;
        takeoffFailCount      = 0;
        bestStepDistanceSq    = null;
        ResetJumpState();
        ResetStuckClock(startPos);
    }

    private void AdvanceCompletedSteps
    (
        Vector3 currentPos,
        Vector3 prevPos
    )
    {
        var previousStepIndex = activeStepIndex;

        while (TryAdvanceOneStep(activeStepIndex, currentPos, prevPos, out var nextIndex))
        {
            activeStepIndex = nextIndex;

            takeoffGroundY       = null;
            recoveryClimbTargetY = null;
            landContactTimestamp = 0;
            takeoffFailCount     = 0;
            stuckRetryCount      = 0;
            bestStepDistanceSq   = null;
            ResetJumpState();
            ResetStuckClock(currentPos);
        }

        if (activeStepIndex != previousStepIndex &&
            currentPlanID   != 0UL)
        {
            planStore.UpdateExecution
            (
                currentPlanID,
                activeStepIndex,
                isPaused ?
                    NavigationPlanState.Paused :
                    NavigationPlanState.Moving
            );
        }
    }

    private bool TryAdvanceOneStep
    (
        int     stepIndex,
        Vector3 currentPos,
        Vector3 prevPos,
        out int nextStepIndex
    )
    {
        nextStepIndex = stepIndex;

        if (activePath == null ||
            stepIndex  >= activePath.Steps.Count)
            return false;

        var step        = activePath.Steps[stepIndex];
        var isFinalStep = stepIndex == activePath.Steps.Count - 1;

        if (step.Action == NavigationActionKind.Jump   &&
            stepIndex   == activeStepIndex             &&
            jumpPhase   == JumpExecutionPhase.Airborne &&
            !IsFlying                                  &&
            !IsDiving                                  &&
            !(gameControl?.IsJumping() ?? false)       &&
            TryResolvePostJumpAdvanceIndex(stepIndex, currentPos, prevPos, out var jumpedIndex))
        {
            nextStepIndex = jumpedIndex;
            return true;
        }

        if (step.Action == NavigationActionKind.Walk &&
            !isFinalStep                             &&
            !IsFlying                                &&
            !IsDiving                                &&
            !(gameControl?.IsJumping() ?? false))
        {
            var nextStep = activePath.Steps[stepIndex + 1];

            if (nextStep.Action == NavigationActionKind.Jump)
            {
                var baseSpeed      = gameControl?.GetBaseMoveSpeed() ?? WorldCharacterPhysics.MOVE_SPEED;
                var currentSpeed   = gameControl?.GetCurrentMoveSpeed() ?? 0f;
                var effectiveSpeed = MathF.Max(currentSpeed, baseSpeed * 0.85f);

                if (WaypointProgressionMath.ShouldPreAdvanceIntoJumpStep(currentPos, step, nextStep, effectiveSpeed, ResolveJumpLandingDepth(stepIndex + 1)))
                {
                    nextStepIndex = stepIndex + 1;
                    return true;
                }
            }
        }

        if (IsStepReached(step, stepIndex, currentPos, prevPos, isFinalStep))
        {
            nextStepIndex = stepIndex + 1;
            return true;
        }

        return false;
    }

    private int PreviewActiveStepIndex
    (
        Vector3 currentPos,
        Vector3 prevPos
    )
    {
        var stepIdx = activeStepIndex;

        while (TryAdvanceOneStep(stepIdx, currentPos, prevPos, out var nextIndex))
            stepIdx = nextIndex;

        return stepIdx;
    }

    private Vector3? ResolveCameraTarget()
    {
        if (!IsRunning || activePath == null)
            return null;

        var currentPos = worldState.ReferencePosition;
        var prevPos    = previousPosition ?? currentPos;
        var stepIdx    = PreviewActiveStepIndex(currentPos, prevPos);

        if (stepIdx >= activePath.Steps.Count)
            return null;

        var step = activePath.Steps[stepIdx];

        if (step.Action == NavigationActionKind.Jump &&
            !IsFlying                                &&
            !IsDiving                                &&
            (gameControl?.IsJumping() ?? false))
        {
            return WaypointProgressionMath.TryResolveAirborneJumpTarget(activePath.Steps, stepIdx, currentPos, out var airborneTarget) ?
                       airborneTarget :
                       null;
        }

        if (step.Action == NavigationActionKind.Drop &&
            !IsFlying)
            return WaypointProgressionMath.ResolveDropTarget(activePath.Steps, stepIdx, currentPos);

        return step.End;
    }

    private bool IsStepReached
    (
        NavigationStep step,
        int            stepIndex,
        Vector3        currentPos,
        Vector3        prevPos,
        bool           isFinalStep
    )
    {
        var      tolerance   = ResolveStepTolerance(step, isFinalStep);
        Vector3? nextStepEnd = TryGetStepEnd(stepIndex + 1, out var nextEnd) ?
                                   nextEnd :
                                   null;

        return step.Action switch
        {
            NavigationActionKind.Fly        => IsFlightStepReached(step, currentPos, prevPos, tolerance, isFinalStep),
            NavigationActionKind.Takeoff    => IsTakeoffStepReached(step, currentPos, tolerance),
            NavigationActionKind.Land       => IsLandStepReached(step, currentPos, prevPos, tolerance, isFinalStep),
            NavigationActionKind.DiveMove   => IsDiveMoveStepReached(step, currentPos, prevPos, tolerance, isFinalStep),
            NavigationActionKind.EnterDive  => IsDiving,
            NavigationActionKind.ExitDive   => !IsDiving,
            NavigationActionKind.Jump       => IsJumpStepReached(step, currentPos, prevPos, tolerance, isFinalStep, nextStepEnd),
            NavigationActionKind.Teleport   => IsTransferStepReached(step, currentPos, tolerance),
            NavigationActionKind.ClientPath => IsTransferStepReached(step, currentPos, tolerance),
            _                               => !(isFinalStep && IsFlying && !IsWaterSurfacePoint(step.End)) &&
                                               IsGroundStepReached(step, currentPos, prevPos, tolerance, isFinalStep, nextStepEnd)
        };
    }

    private bool TryResolvePostJumpAdvanceIndex
    (
        int     jumpStepIndex,
        Vector3 currentPos,
        Vector3 prevPos,
        out int nextIndex
    )
    {
        if (activePath == null)
        {
            nextIndex = 0;
            return false;
        }

        return WaypointProgressionMath.TryResolvePostJumpAdvanceIndex
        (
            activePath.Steps,
            jumpStepIndex,
            currentPos,
            prevPos,
            JUMP_LAND_MAX_DY_BELOW,
            out nextIndex
        );
    }

    private static float ResolveStepTolerance
    (
        NavigationStep step,
        bool           isFinalStep
    )
    {
        if (isFinalStep)
            return MathF.Max(MIN_FINAL_TOLERANCE, step.Tolerance);

        var intermediateDefault = step.Action is NavigationActionKind.Fly or NavigationActionKind.DiveMove ?
                                      INTERMEDIATE_FLIGHT_TOLERANCE :
                                      INTERMEDIATE_GROUND_TOLERANCE;
        return MathF.Max(intermediateDefault, step.Tolerance);
    }

    private bool IsFlightStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep
    )
    {
        if (!IsFlying &&
            !isFinalStep)
            return false;

        return Is3DStepReached(step, currentPos, prevPos, tolerance, isFinalStep);
    }

    private bool IsDiveMoveStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep
    )
    {
        if (!IsDiving &&
            !isFinalStep)
            return false;

        return Is3DStepReached(step, currentPos, prevPos, tolerance, isFinalStep);
    }

    private static bool Is3DStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep
    )
    {
        var distSq = Vector3.DistanceSquared(currentPos, step.End);

        if (distSq <= tolerance * tolerance)
            return true;

        if (WaypointProgressionMath.DistanceToLineSegment(step.End, prevPos, currentPos) <= tolerance)
            return true;

        if (isFinalStep)
            return false;

        var segDir = step.End - step.Start;
        return segDir.LengthSquared()                                                          > 0.01f &&
               Vector3.Dot(currentPos - step.End, segDir)                                      >= 0f   &&
               WaypointProgressionMath.DistanceToLineSegment(currentPos, step.Start, step.End) <= 2.5f;
    }

    private bool IsTakeoffStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        float          tolerance
    )
    {
        if (!IsFlying)
            return false;

        var radius = MathF.Max(1.0f, tolerance);

        if (Vector3.DistanceSquared(currentPos, step.End) <= radius * radius)
            return true;

        var dx = step.End.X - currentPos.X;
        var dz = step.End.Z - currentPos.Z;
        return currentPos.Y >= step.End.Y - 0.5f &&
               (dx * dx)                  + (dz * dz) <= 1.5f * 1.5f;
    }

    private bool IsLandStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep
    )
    {
        if (IsFlying ||
            IsDiving)
            return false;

        var landTol = MathF.Max(tolerance, 0.35f);
        return IsHorizontalReached(currentPos, prevPos, step.End, landTol, 1.5f);
    }

    private static bool IsTransferStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        float          tolerance
    )
    {
        var dx = step.End.X - currentPos.X;
        var dz = step.End.Z - currentPos.Z;
        var dy = MathF.Abs(step.End.Y - currentPos.Y);
        var r  = MathF.Max(1.0f, tolerance);
        return (dx * dx) + (dz * dz) <= r * r &&
               dy                    <= 2.0f;
    }

    private bool IsJumpStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep,
        Vector3?       nextStepEnd
    )
    {
        if (IsFlying ||
            IsDiving ||
            gameControl.IsJumping())
            return false;

        if (currentPos.Y < step.End.Y - JUMP_LAND_MAX_DY_BELOW)
            return false;

        var landTolerance = MathF.Max(tolerance, 0.35f);

        if (IsHorizontalReached(currentPos, prevPos, step.End, landTolerance, 1.0f))
            return true;

        if (isFinalStep)
            return false;

        return WaypointProgressionMath.HasPassedJumpLanding(currentPos, step.Start, step.End, nextStepEnd);
    }

    private bool TryGetStepEnd
    (
        int         stepIndex,
        out Vector3 end
    )
    {
        if (activePath != null &&
            stepIndex  >= 0    &&
            stepIndex  < activePath.Steps.Count)
        {
            end = activePath.Steps[stepIndex].End;
            return true;
        }

        end = default;
        return false;
    }

    private bool TryResolveAirborneJumpTarget
    (
        Vector3     currentPos,
        out Vector3 target
    )
    {
        if (activePath == null)
        {
            target = default;
            return false;
        }

        return WaypointProgressionMath.TryResolveAirborneJumpTarget
        (
            activePath.Steps,
            activeStepIndex,
            currentPos,
            out target
        );
    }

    private static bool IsGroundStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep,
        Vector3?       nextStepEnd,
        float?         overrideMaxForwardOvershoot = null,
        float?         overrideMaxLateralError     = null
    )
    {
        if (IsHorizontalReached(currentPos, prevPos, step.End, tolerance, 1.2f))
            return true;

        if (isFinalStep)
            return false;

        var dy = MathF.Abs(step.End.Y - currentPos.Y);

        if (dy > 1.5f)
            return false;

        var maxForwardOvershoot = overrideMaxForwardOvershoot ?? (step.Action == NavigationActionKind.Drop ? 4.0f : 3.0f);
        var maxLateralError     = overrideMaxLateralError     ?? (step.Action == NavigationActionKind.Drop ? 1.5f : 1.2f);
        return WaypointProgressionMath.HasPassedJumpLanding
        (
            currentPos,
            step.Start,
            step.End,
            nextStepEnd,
            maxForwardOvershoot,
            maxLateralError
        );
    }

    private static bool IsHorizontalReached
    (
        Vector3 current,
        Vector3 previous,
        Vector3 target,
        float   tolerance,
        float   maxDy
    )
    {
        var dy = MathF.Abs(target.Y - current.Y);

        if (dy > maxDy)
            return false;

        var dx = target.X - current.X;
        var dz = target.Z - current.Z;

        if ((dx * dx) + (dz * dz) <= tolerance * tolerance)
            return true;

        var flatTarget = target with
        {
            Y = 0f
        };
        var flatPrev = previous with
        {
            Y = 0f
        };
        var flatCurr = current with
        {
            Y = 0f
        };
        return WaypointProgressionMath.DistanceToLineSegment(flatTarget, flatPrev, flatCurr) <= tolerance;
    }

    private static bool CanWalkToLandTarget
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        var dx = step.End.X - currentPos.X;
        var dz = step.End.Z - currentPos.Z;
        var dy = MathF.Abs(step.End.Y - currentPos.Y);
        return (dx * dx) + (dz * dz) <= LAND_GROUND_WALK_MAX_DIST_SQ &&
               dy                    <= LAND_GROUND_WALK_MAX_DY;
    }

    private bool DriveStep
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        gameControl.CancelAutoControl();

        return step.Action switch
        {
            NavigationActionKind.Takeoff or NavigationActionKind.Fly when !IsFlying                                           => DriveTakeoff(step, currentPos),
            NavigationActionKind.DiveMove when !IsDiving                                                                      => DriveUnexpectedDiveState(currentPos),
            NavigationActionKind.Walk or NavigationActionKind.Drop or NavigationActionKind.Jump or NavigationActionKind.Land when IsDiving
                                                                                                                              => DriveUnexpectedSurfaceState(currentPos),
            NavigationActionKind.EnterDive                                                                                    => DriveEnterDive(step, currentPos),
            NavigationActionKind.ExitDive                                           => DriveExitDive(step, currentPos),
            NavigationActionKind.Jump                                               => DriveJumpStep(step, currentPos),
            NavigationActionKind.Teleport or NavigationActionKind.ClientPath        => DriveTransferStep(step, currentPos),
            _                                                                       => DriveMovementStep(step, currentPos)
        };
    }

    private bool DriveUnexpectedDiveState
    (
        Vector3 currentPos
    )
    {
        ResetHooks();
        TriggerRepath(currentPos, "水下移动阶段已脱离潜水状态", false);
        return true;
    }

    private bool DriveUnexpectedSurfaceState
    (
        Vector3 currentPos
    )
    {
        ResetHooks();
        TriggerRepath(currentPos, "地面或降落阶段处于潜水状态", false);
        return true;
    }

    private bool DriveMovementStep
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        var verticalControl = step.Action is NavigationActionKind.Fly or NavigationActionKind.Takeoff or NavigationActionKind.DiveMove ||
                              IsFlying;

        var target = ResolveDriveTarget(step, currentPos);

        movement.Enabled              = true;
        movement.DesiredPosition      = target;
        movement.AllowVerticalControl = verticalControl;
        movement.Precision            = MIN_FINAL_TOLERANCE;

        gameControl.ResetAFKTime();
        return false;
    }

    private bool DriveEnterDive
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        if (IsDiving)
        {
            ResetHooks();
            return false;
        }

        var entryPoint = step.Start;
        var dx         = entryPoint.X - currentPos.X;
        var dz         = entryPoint.Z - currentPos.Z;
        var horizSq    = (dx * dx)    + (dz * dz);
        var isFlying   = IsFlying;

        if (horizSq > DIVE_ENTRY_TRIGGER_RADIUS_SQ ||
            (isFlying && currentPos.Y > entryPoint.Y + 1.5f))
        {
            var approach = isFlying ?
                               entryPoint with
                               {
                                   Y = entryPoint.Y + 0.5f
                               } :
                               entryPoint;
            movement.Enabled              = true;
            movement.DesiredPosition      = approach;
            movement.AllowVerticalControl = isFlying;
            movement.Precision            = MIN_FINAL_TOLERANCE;
            gameControl.ResetAFKTime();
            return false;
        }

        var now = Stopwatch.GetTimestamp();

        if (now >= nextDiveTransitionTimestamp)
        {
            nextDiveTransitionTimestamp = now + (long)(DIVE_TRANSITION_COOLDOWN_SECONDS * Stopwatch.Frequency);
            gameControl.TryStartDive();
        }

        if (isFlying)
        {
            movement.Enabled = true;
            movement.DesiredPosition = entryPoint with
            {
                Y = entryPoint.Y - 1.5f
            };
            movement.AllowVerticalControl = true;
            movement.Precision            = MIN_FINAL_TOLERANCE;
        }
        else
            ResetHooks();

        gameControl.ResetAFKTime();
        return false;
    }

    private bool DriveExitDive
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        if (!IsDiving)
        {
            ResetHooks();
            return false;
        }

        var exitAnchor = step.Start;
        var dx         = exitAnchor.X - currentPos.X;
        var dz         = exitAnchor.Z - currentPos.Z;
        var horizSq    = (dx * dx)    + (dz * dz);

        if (horizSq <= DIVE_EXIT_TRIGGER_RADIUS_SQ)
        {
            var now = Stopwatch.GetTimestamp();

            if (now >= nextDiveTransitionTimestamp)
            {
                nextDiveTransitionTimestamp = now + (long)(DIVE_TRANSITION_COOLDOWN_SECONDS * Stopwatch.Frequency);
                gameControl.TrySurface();
            }
        }

        var climbTarget = horizSq > DIVE_EXIT_TRIGGER_RADIUS_SQ ?
                              exitAnchor :
                              step.End with
                              {
                                  Y = step.End.Y + 2.0f
                              };

        movement.Enabled              = true;
        movement.DesiredPosition      = climbTarget;
        movement.AllowVerticalControl = true;
        movement.Precision            = MIN_FINAL_TOLERANCE;
        gameControl.ResetAFKTime();
        return false;
    }

    private bool DriveJumpStep
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        if (!IsFlying &&
            !IsDiving &&
            gameControl.IsJumping())
        {
            jumpPhase       = JumpExecutionPhase.Airborne;
            jumpRunUpTarget = null;
            jumpRunUpCount  = 0;

            if (TryResolveAirborneJumpTarget(currentPos, out var airborneTarget))
            {
                DriveGroundTo(airborneTarget);
            }
            else
            {
                movement.Enabled = false;
                gameControl.ResetAFKTime();
            }

            return true;
        }

        if (jumpPhase == JumpExecutionPhase.LaunchPending)
        {
            if (Stopwatch.GetElapsedTime(jumpLaunchTimestamp).TotalSeconds < JUMP_LAUNCH_GRACE_SECONDS)
            {
                DriveGroundTo(step.End);
                return true;
            }

            jumpPhase = JumpExecutionPhase.None;
        }

        if (jumpPhase == JumpExecutionPhase.Airborne)
        {
            jumpPhase = JumpExecutionPhase.None;

            if (currentPos.Y < step.End.Y - JUMP_LAND_MAX_DY_BELOW)
            {
                var airborneLinkVecXZ = (step.End - step.Start) with { Y = 0f };

                if (airborneLinkVecXZ.LengthSquared() > 0.01f &&
                    Vector3.Dot((currentPos - step.End) with { Y = 0f }, Vector3.Normalize(airborneLinkVecXZ)) > 0.5f)
                {
                    ResetJumpState();
                    TriggerRepath(currentPos, "跳跃越过地形后落点偏离路径", false);
                    return false;
                }

                jumpFailCount++;

                if (jumpFailCount > MAX_JUMP_FAILURES)
                {
                    ResetJumpState();
                    TriggerRepath(currentPos, "跳跃未能到达目标高度", true);
                    return false;
                }

                jumpRunUpCount = 0;
            }
        }

        var deltaY  = step.End.Y - currentPos.Y;
        var toEndXZ = new Vector3(step.End.X - currentPos.X, 0f, step.End.Z - currentPos.Z);
        var distXZ  = toEndXZ.Length();

        if (deltaY <= WorldCharacterPhysics.MAX_CLIMB_HEIGHT)
        {
            DriveGroundTo(step.End);

            if (step.End.Y - step.Start.Y <= WorldCharacterPhysics.MAX_CLIMB_HEIGHT)
                TryExecuteFlatJump(step, currentPos);

            return false;
        }

        var linkVecXZ = new Vector3(step.End.X - step.Start.X, 0f, step.End.Z - step.Start.Z);
        var linkLenXZ = linkVecXZ.Length();

        var baseSpeed    = gameControl.GetBaseMoveSpeed();
        var currentSpeed = gameControl.GetCurrentMoveSpeed();
        var runUpSpeed   = MathF.Max(currentSpeed, baseSpeed * 0.90f);
        var launchSpeed  = currentSpeed >= baseSpeed * 0.65f ?
                               currentSpeed :
                               runUpSpeed;

        if (!WaypointProgressionMath.TryComputeJumpLaunchWindow(deltaY, launchSpeed, runUpSpeed, linkLenXZ, out var launchWindow, ResolveJumpLandingDepth(activeStepIndex)))
        {
            var distToStartXZ = new Vector3(step.Start.X - currentPos.X, 0f, step.Start.Z - currentPos.Z).Length();

            if (step.End.Y - step.Start.Y <= WorldCharacterPhysics.JUMP_HEIGHT &&
                distToStartXZ > 0.50f                                          &&
                currentPos.Y < step.Start.Y - 0.05f)
            {
                DriveGroundTo(step.Start);
                return false;
            }

            ResetJumpState();
            TriggerRepath(currentPos, "跳跃目标高度超出物理极限", true);
            return false;
        }

        var linkDirXZ = linkVecXZ;

        if (linkDirXZ.LengthSquared() < 0.01f)
            linkDirXZ = toEndXZ;

        if (linkDirXZ.LengthSquared() < 1e-4f)
        {
            DriveGroundTo(step.End);
            return false;
        }

        linkDirXZ = Vector3.Normalize(linkDirXZ);

        if (ShouldUseStandingJump(step, distXZ, linkLenXZ, launchWindow) &&
            DriveStandingJump(step, currentPos, toEndXZ))
            return true;

        if (jumpPhase == JumpExecutionPhase.PrepareRunUp &&
            jumpRunUpTarget is { } runUpTarget)
        {
            var runUpElapsed = Stopwatch.GetElapsedTime(jumpPhaseTimestamp).TotalSeconds;
            var toRunUpXZ    = new Vector3(runUpTarget.X - currentPos.X, 0f, runUpTarget.Z - currentPos.Z);

            if (toRunUpXZ.LengthSquared() <= 0.35f * 0.35f                  ||
                distXZ                    >= launchWindow.RunUpBackDist - 0.35f ||
                runUpElapsed              >= JUMP_RUN_UP_TIMEOUT_SECONDS)
            {
                if (runUpElapsed >= JUMP_RUN_UP_TIMEOUT_SECONDS &&
                    distXZ       < launchWindow.RunUpMinDist)
                    jumpRunUpCount = MAX_JUMP_RUN_UPS;

                jumpPhase       = JumpExecutionPhase.RunAndLaunch;
                jumpRunUpTarget = null;
            }
            else
            {
                DriveGroundTo(runUpTarget);
                return true;
            }
        }
        else if (distXZ         < launchWindow.RunUpMinDist &&
                 jumpRunUpCount < MAX_JUMP_RUN_UPS)
        {
            var desiredRunUp = new Vector3
            (
                step.End.X - (linkDirXZ.X * launchWindow.RunUpBackDist),
                currentPos.Y,
                step.End.Z - (linkDirXZ.Z * launchWindow.RunUpBackDist)
            );
            var clampedRunUp = ClampRunUpTargetToNavmesh(currentPos, desiredRunUp);
            var backDx       = clampedRunUp.X - currentPos.X;
            var backDz       = clampedRunUp.Z - currentPos.Z;

            if ((backDx * backDx) + (backDz * backDz) < 0.45f * 0.45f)
            {
                jumpRunUpCount = MAX_JUMP_RUN_UPS;
            }
            else
            {
                jumpRunUpTarget    = clampedRunUp;
                jumpPhase          = JumpExecutionPhase.PrepareRunUp;
                jumpPhaseTimestamp = Stopwatch.GetTimestamp();
                jumpRunUpCount++;
                DriveGroundTo(clampedRunUp);
                return true;
            }
        }

        jumpPhase = JumpExecutionPhase.RunAndLaunch;
        DriveGroundTo(step.End);

        var now             = Stopwatch.GetTimestamp();
        var frameLead       = Math.Clamp(currentSpeed * 0.030f, 0.08f, 0.35f);
        var predictedDistXZ = distXZ - frameLead;

        // With no room left for a full run-up, launch as early as the jump can still clear the edge.
        var minLaunchDist = jumpRunUpCount >= MAX_JUMP_RUN_UPS ?
                                launchWindow.MinDist :
                                launchWindow.RunUpMinDist;
        var canNormalLaunch = distXZ          >= minLaunchDist                   &&
                              predictedDistXZ <= launchWindow.PreferredLaunchMax &&
                              currentSpeed    >= baseSpeed * 0.70f;
        var canCloseRangeFallback = distXZ         < launchWindow.MinDist &&
                                    jumpRunUpCount >= MAX_JUMP_RUN_UPS;

        // Takeoff direction cannot be corrected in the air, so a narrow landing needs a tighter heading.
        var maxAlignmentRad = launchWindow.IsNarrowLanding && jumpRunUpCount < MAX_JUMP_RUN_UPS ?
                                  NARROW_JUMP_ALIGNMENT_MAX_RAD :
                                  JUMP_ALIGNMENT_MAX_RAD;

        if ((canNormalLaunch || canCloseRangeFallback)       &&
            IsAlignedWithDirection(toEndXZ, maxAlignmentRad) &&
            now >= nextJumpAllowedTimestamp                  &&
            gameControl.CanJump())
            LaunchJump(step, currentPos, "Running", WaypointProgressionMath.EstimateRunningJumpTravel(deltaY, currentSpeed));

        return false;
    }

    private bool ShouldUseStandingJump
    (
        NavigationStep   step,
        float            distXZ,
        float            linkLenXZ,
        JumpLaunchWindow launchWindow
    )
    {
        if (standingJumpTried)
            return false;

        if (jumpPhase is JumpExecutionPhase.StandingApproach or JumpExecutionPhase.StandingAim)
            return true;

        return launchWindow.IsNarrowLanding          &&
               distXZ < launchWindow.RunUpMinDist    &&
               !condition[ConditionFlag.Mounted]     &&
               !gameControl.IsSwimming()             &&
               WaypointProgressionMath.CanReachWithStandingJump(step.End.Y - step.Start.Y, linkLenXZ, ResolveJumpLandingDepth(activeStepIndex));
    }

    private bool DriveStandingJump
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        toEndXZ
    )
    {
        var now = Stopwatch.GetTimestamp();

        if (jumpPhase is not (JumpExecutionPhase.StandingApproach or JumpExecutionPhase.StandingAim))
        {
            jumpPhase          = JumpExecutionPhase.StandingApproach;
            jumpPhaseTimestamp = now;
            jumpRunUpTarget    = null;
        }

        var elapsed  = Stopwatch.GetElapsedTime(jumpPhaseTimestamp).TotalSeconds;
        var deltaY   = step.End.Y - currentPos.Y;
        var distXZ   = toEndXZ.Length();
        var canReach = WaypointProgressionMath.CanReachWithStandingJump(deltaY, distXZ, ResolveJumpLandingDepth(activeStepIndex));

        if (jumpPhase == JumpExecutionPhase.StandingApproach)
        {
            // Never stop short of the start: every extra centimetre comes out of the landing margin.
            var startDist = ((step.Start - currentPos) with { Y = 0f }).Length();
            var linkLenXZ = ((step.End - step.Start) with { Y = 0f }).Length();
            var arrived   = startDist <= STANDING_JUMP_ARRIVAL_RADIUS ||
                            (startDist <= STANDING_JUMP_START_RADIUS && distXZ <= linkLenXZ);

            if (!arrived)
            {
                if (elapsed >= STANDING_JUMP_APPROACH_TIMEOUT_SECONDS)
                    return AbandonStandingJump("未能走到起跳点", currentPos, distXZ);

                DriveGroundTo(step.Start);
                return true;
            }

            jumpPhase          = JumpExecutionPhase.StandingAim;
            jumpPhaseTimestamp = now;
            elapsed            = 0d;
        }

        if (gameControl.GetCurrentMoveSpeed() > STANDING_JUMP_MAX_SPEED              ||
            !IsAlignedWithDirection(toEndXZ, NARROW_JUMP_ALIGNMENT_MAX_RAD) ||
            now < nextJumpAllowedTimestamp                                  ||
            !gameControl.CanJump())
        {
            if (elapsed >= STANDING_JUMP_AIM_TIMEOUT_SECONDS)
                return AbandonStandingJump("未能站定并转正", currentPos, distXZ);

            HoldAndFace(currentPos, toEndXZ);
            return true;
        }

        if (!canReach ||
            !WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(deltaY, out _, out var fallTime))
            return AbandonStandingJump("站定位置够不到落点", currentPos, distXZ);

        standingJumpTried = true;
        DriveGroundTo(step.End);
        LaunchJump(step, currentPos, "Standing", WaypointProgressionMath.STANDING_JUMP_SPEED * fallTime);
        return true;
    }

    private bool AbandonStandingJump
    (
        string  reason,
        Vector3 currentPos,
        float   distXZ
    )
    {
        log.Debug($"[NavigationMoveExecutor] 放弃原地起跳，改用助跑: {reason}, Pos={currentPos:f2}, Dist={distXZ:f2}, Speed={gameControl.GetCurrentMoveSpeed():f2}");
        standingJumpTried          = true;
        jumpPhase                  = JumpExecutionPhase.None;
        movement.EnableFacingAlign = false;
        return false;
    }

    private void HoldAndFace
    (
        Vector3 currentPos,
        Vector3 directionXZ
    )
    {
        movement.Enabled              = true;
        movement.DesiredPosition      = currentPos;
        movement.AllowVerticalControl = false;
        movement.Precision            = STANDING_JUMP_HOLD_RADIUS;
        movement.DesiredFacing        = Angle.FromDirectionXZ(directionXZ);
        movement.EnableFacingAlign    = true;
        gameControl.ResetAFKTime();
    }

    private void LaunchJump
    (
        NavigationStep step,
        Vector3        currentPos,
        string         mode,
        float          expectedTravel
    )
    {
        gameControl.ExecuteJump();

        var now = Stopwatch.GetTimestamp();
        nextJumpAllowedTimestamp = now + (long)(JUMP_COOLDOWN_SECONDS * Stopwatch.Frequency);
        jumpPhase                = JumpExecutionPhase.LaunchPending;
        jumpLaunchTimestamp      = now;
        jumpRunUpTarget          = null;

        jumpTraceTimestamp      = now;
        jumpTraceStart          = currentPos;
        jumpTraceTarget         = step.End;
        jumpTraceLiftoffSeconds = -1d;
        jumpTraceSawJumping     = false;

        var toEndXZ = (step.End - currentPos) with { Y = 0f };
        var dist    = toEndXZ.Length();
        var landing = dist > 1e-3f ?
                          currentPos + (toEndXZ / dist * expectedTravel) :
                          currentPos;
        log.Debug
        (
            $"[NavigationMoveExecutor] 跳跃起跳: Mode={mode}, Pos={currentPos:f2}, Target={step.End:f2}, Dist={dist:f2}, Speed={gameControl.GetCurrentMoveSpeed():f2}, LandingDepth={ResolveJumpLandingDepth(activeStepIndex):f2}, ExpectedLanding=<{landing.X:f2}, {landing.Z:f2}>"
        );
    }

    /// <summary>
    ///     记录离地与落地数据；外部停止导航后仍会跟踪到落地。
    /// </summary>
    private void UpdateJumpTrace()
    {
        if (jumpTraceTimestamp == 0)
            return;

        var elapsed = Stopwatch.GetElapsedTime(jumpTraceTimestamp).TotalSeconds;

        if (elapsed >= JUMP_TRACE_TIMEOUT_SECONDS ||
            worldState.LocalPlayer == null)
        {
            jumpTraceTimestamp = 0;
            return;
        }

        var pos       = worldState.ReferencePosition;
        var isJumping = gameControl.IsJumping();
        var movedXZ   = ((pos - jumpTraceStart) with { Y = 0f }).Length();
        jumpTraceSawJumping |= isJumping;

        if (jumpTraceLiftoffSeconds < 0d &&
            pos.Y > jumpTraceStart.Y + JUMP_TRACE_LIFTOFF_HEIGHT)
        {
            jumpTraceLiftoffSeconds = elapsed;
            log.Debug($"[NavigationMoveExecutor] 跳跃离地: T={elapsed:f3}s, Pos={pos:f2}, Moved={movedXZ:f2}, Speed={gameControl.GetCurrentMoveSpeed():f2}");
        }

        if (!jumpTraceSawJumping ||
            isJumping)
            return;

        var toTargetXZ = (jumpTraceTarget - jumpTraceStart) with { Y = 0f };
        var pastTarget = toTargetXZ.LengthSquared() > 1e-4f ?
                             Vector3.Dot((pos - jumpTraceTarget) with { Y = 0f }, Vector3.Normalize(toTargetXZ)) :
                             0f;
        log.Debug
        (
            $"[NavigationMoveExecutor] 跳跃落地: T={elapsed:f3}s, Liftoff={jumpTraceLiftoffSeconds:f3}s, Pos={pos:f2}, Moved={movedXZ:f2}, PastTarget={pastTarget:f2}, DeltaY={pos.Y - jumpTraceTarget.Y:f2}"
        );
        jumpTraceTimestamp = 0;
    }

    private float ResolveJumpLandingDepth
    (
        int jumpStepIndex
    )
    {
        if (landingDepthStepIndex != jumpStepIndex)
        {
            landingDepthStepIndex = jumpStepIndex;
            landingDepth          = MeasureJumpLandingDepth(jumpStepIndex);
        }

        return landingDepth;
    }

    private float MeasureJumpLandingDepth
    (
        int jumpStepIndex
    )
    {
        if (activePath                   == null ||
            dataStore.Current?.Ground is not { } ground ||
            WaypointProgressionMath.DropsForwardAfterJump(activePath.Steps, jumpStepIndex))
            return float.PositiveInfinity;

        var step   = activePath.Steps[jumpStepIndex];
        var linkXZ = (step.End - step.Start) with { Y = 0f };

        if (linkXZ.LengthSquared() < 0.01f)
            return float.PositiveInfinity;

        var query = new DtNavMeshQuery(ground.Mesh);
        var status = query.FindNearestPoly
        (
            step.End.ToRecast(),
            new(0.5f, 1.0f, 0.5f),
            GroundAndWaterFilter,
            out var landRef,
            out var landPt,
            out _
        );

        if (status.Failed() || landRef == 0)
            return float.PositiveInfinity;

        var        probeEnd  = landPt.ToSystem() + (Vector3.Normalize(linkXZ) * JUMP_LANDING_PROBE_DIST);
        Span<long> path      = stackalloc long[64];
        var        rayStatus = query.Raycast(landRef, landPt, probeEnd.ToRecast(), GroundAndWaterFilter, out var t, out _, path, out _, path.Length);

        return rayStatus.Failed() || t >= 1f ?
                   float.PositiveInfinity :
                   MathF.Max(0f, t) * JUMP_LANDING_PROBE_DIST;
    }

    private Vector3 ClampRunUpTargetToNavmesh
    (
        Vector3 origin,
        Vector3 desiredTarget
    )
    {
        if (dataStore.Current?.Ground is not { } ground)
            return desiredTarget;

        var query = new DtNavMeshQuery(ground.Mesh);
        var status = query.FindNearestPoly
        (
            origin.ToRecast(),
            new(1.5f, 2.0f, 1.5f),
            GroundAndWaterFilter,
            out var startRef,
            out var startPt,
            out _
        );

        if (status.Failed() || startRef == 0)
            return desiredTarget;

        Span<long> path      = stackalloc long[16];
        var        rayStatus = query.Raycast(startRef, startPt, desiredTarget.ToRecast(), GroundAndWaterFilter, out var t, out _, path, out _, path.Length);

        if (rayStatus.Failed() || t >= 1f)
            return desiredTarget;

        var dir = desiredTarget - origin;
        var len = MathF.Sqrt((dir.X * dir.X) + (dir.Z * dir.Z));

        if (len < 1e-4f)
            return origin;

        var hitDist    = len * Math.Clamp(t, 0f, 1f);
        var safeDist   = MathF.Max(0f, hitDist - 0.35f);
        var safeFactor = safeDist / len;
        return new
        (
            origin.X + (dir.X * safeFactor),
            origin.Y,
            origin.Z + (dir.Z * safeFactor)
        );
    }

    private void DriveGroundTo
    (
        Vector3 target
    )
    {
        movement.Enabled              = true;
        movement.EnableFacingAlign    = false;
        movement.DesiredPosition      = target;
        movement.AllowVerticalControl = false;
        movement.Precision            = MIN_FINAL_TOLERANCE;
        gameControl.ResetAFKTime();
    }

    private bool IsAlignedWithDirection
    (
        Vector3 directionXZ,
        float   maxRad = JUMP_ALIGNMENT_MAX_RAD
    )
    {
        var player = worldState.LocalPlayer;

        if (player                      == null ||
            directionXZ.LengthSquared() < 1e-4f)
            return true;

        var desired = Angle.FromDirectionXZ(directionXZ);
        var delta   = (desired - player.Rotation.Radians()).Normalized().Rad;
        return MathF.Abs(delta) <= maxRad;
    }

    private void TryExecuteFlatJump
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        if (IsFlying ||
            IsDiving ||
            gameControl.IsJumping())
            return;

        if (!WaypointProgressionMath.IsWithinFlatJumpTakeoffZone(currentPos, step.Start, step.End))
            return;

        if (!IsAlignedWithDirection(new(step.End.X - currentPos.X, 0f, step.End.Z - currentPos.Z)))
            return;

        var now = Stopwatch.GetTimestamp();

        if (now < nextJumpAllowedTimestamp ||
            !gameControl.CanJump())
            return;

        LaunchJump(step, currentPos, "Flat", WaypointProgressionMath.EstimateRunningJumpTravel(step.End.Y - currentPos.Y, gameControl.GetCurrentMoveSpeed()));
    }

    private void ResetJumpState()
    {
        jumpPhase           = JumpExecutionPhase.None;
        jumpRunUpTarget     = null;
        jumpPhaseTimestamp  = 0;
        jumpLaunchTimestamp = 0;
        jumpRunUpCount      = 0;
        jumpFailCount       = 0;
        standingJumpTried   = false;

        movement.EnableFacingAlign = false;
    }

    private bool DriveTakeoff
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        ResetHooks();

        if (IsDiving)
        {
            TriggerRepath(currentPos, "飞行或起飞阶段处于潜水状态", false);
            return true;
        }

        var status = GameControlService.GetFlightAllowedStatus();

        if (status == Control.FlightAllowedStatus.NotMounted)
        {
            takeoffGroundY = null;
            gameControl.ResetAFKTime();
            return true;
        }

        if (status != Control.FlightAllowedStatus.CanFly)
        {
            log.Warning($"[NavigationMoveExecutor] 当前状态无法起飞，中止飞行路径: Status={status}");
            Stop();
            return true;
        }

        var now          = Stopwatch.GetTimestamp();
        var isSwimming   = gameControl.IsSwimming();
        var isMidAirJump = gameControl.IsMidAirJump();

        if (!isSwimming &&
            !isMidAirJump)
        {
            takeoffGroundY = currentPos.Y;

            if (!gameControl.IsJumping()        &&
                now >= nextJumpAllowedTimestamp &&
                gameControl.CanJump())
            {
                gameControl.ExecuteJump();
                nextJumpAllowedTimestamp = now + (long)(JUMP_COOLDOWN_SECONDS * Stopwatch.Frequency);
            }

            gameControl.ResetAFKTime();
            return false;
        }

        var groundY = takeoffGroundY ?? currentPos.Y;
        var hasClearedAir = isSwimming ||
                            currentPos.Y >= groundY + WorldCharacterPhysics.FLIGHT_NORMAL_AIR_CLEARANCE;

        if (hasClearedAir &&
            now >= nextTakeoffAllowedTimestamp)
        {
            nextTakeoffAllowedTimestamp = now + (long)(TAKEOFF_COOLDOWN_SECONDS * Stopwatch.Frequency);

            if (gameControl.TryStartFlight())
            {
                takeoffFailCount = 0;
                takeoffGroundY   = null;

                if (step.Action == NavigationActionKind.Fly)
                    recoveryClimbTargetY = currentPos.Y + RECOVERY_CLIMB_HEIGHT;
            }
            else
            {
                takeoffFailCount++;

                if (takeoffFailCount >= MAX_TAKEOFF_FAILURES)
                {
                    takeoffFailCount = 0;
                    takeoffGroundY   = null;
                    TriggerRepath(currentPos, "连续底层起飞失败", true);
                }
            }
        }

        gameControl.ResetAFKTime();
        return false;
    }

    private bool DriveTransferStep
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        if (!movement.NativeInputAllowed)
        {
            ResetHooks();
            gameControl.ResetAFKTime();
            return true;
        }

        var dxStart = step.Start.X - currentPos.X;
        var dzStart = step.Start.Z - currentPos.Z;
        var target = (dxStart * dxStart) + (dzStart * dzStart) > 0.75f * 0.75f ?
                         step.Start :
                         step.End;

        movement.Enabled              = true;
        movement.DesiredPosition      = target;
        movement.AllowVerticalControl = false;
        movement.Precision            = MIN_FINAL_TOLERANCE;

        gameControl.ResetAFKTime();
        return false;
    }

    private Vector3 ResolveDriveTarget
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        if (step.Action == NavigationActionKind.Fly &&
            recoveryClimbTargetY is { } climbY)
        {
            if (currentPos.Y >= climbY - 0.35f)
                recoveryClimbTargetY = null;
            else
                return currentPos with
                {
                    Y = climbY
                };
        }

        if (step.Action == NavigationActionKind.Drop &&
            !IsFlying                                &&
            activePath != null)
            return ResolveDropDriveTarget(step, currentPos, activePath.Steps);

        var target = step.End;

        if (IsFlying &&
            step.Action is NavigationActionKind.Land or NavigationActionKind.Walk)
        {
            var dx      = target.X - currentPos.X;
            var dz      = target.Z - currentPos.Z;
            var horizSq = (dx * dx) + (dz * dz);

            if (step.Action == NavigationActionKind.Land)
            {
                if (horizSq > LAND_DIRECT_DESCEND_HORIZ_SQ)
                {
                    landContactTimestamp = 0;
                    target.Y             = MathF.Max(currentPos.Y, target.Y + LAND_APPROACH_ALTITUDE);
                }
                else
                {
                    if (horizSq <= 1f &&
                        currentPos.Y <= step.End.Y + LAND_CONTACT_MAX_DY)
                    {
                        if (landContactTimestamp == 0)
                            landContactTimestamp = Stopwatch.GetTimestamp();

                        var dwell = Stopwatch.GetElapsedTime(landContactTimestamp).TotalSeconds;

                        if (dwell >= LAND_STALL_NUDGE_DELAY_SECONDS)
                        {
                            var phase = (int)((dwell - LAND_STALL_NUDGE_DELAY_SECONDS) / LAND_STALL_NUDGE_STEP_SECONDS);
                            var angle = (phase % 8) * (MathF.PI * 0.25f);
                            return new
                            (
                                step.End.X + (MathF.Cos(angle) * LAND_STALL_NUDGE_RADIUS),
                                step.End.Y - LAND_DESCEND_OFFSET,
                                step.End.Z + (MathF.Sin(angle) * LAND_STALL_NUDGE_RADIUS)
                            );
                        }
                    }
                    else
                        landContactTimestamp = 0;

                    if (horizSq <= 0.25f * 0.25f)
                        target = new(currentPos.X, target.Y - LAND_DESCEND_OFFSET, currentPos.Z);
                    else
                        target.Y -= LAND_DESCEND_OFFSET;
                }
            }
            else
            {
                landContactTimestamp = 0;

                if (TryGetWalkDiveSurfaceFloorY(currentPos, target, out var diveSurfaceY))
                    target.Y = MathF.Max(target.Y, diveSurfaceY);
                else if (IsWaterSurfacePoint(target))
                {
                    // SwimSurface is Unlandable for flying mounts; do not push downward into the water barrier.
                }
                else if (horizSq <= 0.25f * 0.25f)
                    target = new(currentPos.X, target.Y - LAND_DESCEND_OFFSET, currentPos.Z);
                else if (horizSq <= 1f)
                    target.Y -= LAND_DESCEND_OFFSET;
            }
        }
        else
            landContactTimestamp = 0;

        return target;
    }

    private Vector3 ResolveDropDriveTarget
    (
        NavigationStep                step,
        Vector3                       currentPos,
        IReadOnlyList<NavigationStep> steps
    )
    {
        var target = WaypointProgressionMath.ResolveDropTarget(steps, activeStepIndex, currentPos);

        if (target              != step.End &&
            dropPassedStepIndex != activeStepIndex)
        {
            dropPassedStepIndex = activeStepIndex;
            log.Debug
            (
                $"[NavigationMoveExecutor] 下落越过落点，继续前进: Pos={currentPos:f2}, Landing={step.End:f2}, Height={currentPos.Y - step.End.Y:f2}, Next={target:f2}, Speed={gameControl.GetCurrentMoveSpeed():f2}"
            );
        }

        return target;
    }

    private bool TryGetWalkDiveSurfaceFloorY
    (
        Vector3   currentPos,
        Vector3   targetPos,
        out float surfaceY
    )
    {
        surfaceY = float.NaN;

        if (dataStore.Current?.Ground?.DiveLayer is not { HasDiveZones: true } diveLayer ||
            diveLayer.IsUnderwater(targetPos))
            return false;

        var clamped = false;

        if (diveLayer.TryGetDiveSurfaceY(currentPos.X, currentPos.Z, out var curSurfaceY) &&
            targetPos.Y <= curSurfaceY)
        {
            surfaceY = curSurfaceY;
            clamped  = true;
        }

        if (diveLayer.TryGetDiveSurfaceY(targetPos.X, targetPos.Z, out var endSurfaceY) &&
            targetPos.Y <= endSurfaceY)
        {
            surfaceY = clamped ? MathF.Max(surfaceY, endSurfaceY) : endSurfaceY;
            clamped  = true;
        }

        return clamped;
    }

    private bool IsWaterSurfacePoint
    (
        Vector3 point
    )
    {
        if (dataStore.Current?.Ground is not { } ground)
            return false;

        if (ground.DiveLayer.HasDiveZones &&
            !ground.DiveLayer.IsUnderwater(point) &&
            ground.DiveLayer.TryGetDiveSurfaceY(point.X, point.Z, out var surfY) &&
            MathF.Abs(point.Y - surfY) <= 1.75f)
            return true;

        var query = new DtNavMeshQuery(ground.Mesh);
        var status = query.FindNearestPoly
        (
            point.ToRecast(),
            new(0.5f, 1.5f, 0.5f),
            GroundAndWaterFilter,
            out var polyRef,
            out var nearestPt,
            out _
        );

        if (status.Failed() ||
            polyRef == 0)
            return false;

        ground.Mesh.GetTileAndPolyByRefUnsafe(polyRef, out _, out var poly);

        if ((poly.flags & (int)NavmeshPolyFlags.Water) == 0)
            return false;

        var nearest = nearestPt.ToSystem();
        var dx      = nearest.X - point.X;
        var dz      = nearest.Z - point.Z;
        return (dx * dx) + (dz * dz) <= 0.5f * 0.5f &&
               MathF.Abs(nearest.Y - point.Y) <= 1.5f;
    }

    private void CheckStuckAndRepath
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        if (!configStore.Current.HandlePlayerStuck ||
            activePath      == null                ||
            pendingPlanTask != null)
            return;

        var stepDistSq = Vector3.DistanceSquared(currentPos, step.End);
        var improvedGoal = bestStepDistanceSq is not { } bestDistSq ||
                           MathF.Sqrt(bestDistSq) - MathF.Sqrt(stepDistSq) >= STUCK_MIN_PROGRESS;

        if (improvedGoal)
        {
            bestStepDistanceSq = stepDistSq;
            ResetStuckClock(currentPos);
            return;
        }

        if (Vector3.DistanceSquared(currentPos, lastProgressPosition) >= STUCK_MIN_MOVEMENT_SQ &&
            stepDistSq                                                < bestStepDistanceSq)
        {
            bestStepDistanceSq = stepDistSq;
            ResetStuckClock(currentPos);
            return;
        }

        var stuckSeconds = MathF.Max(0.5f, configStore.Current.UnstuckDetectionSeconds);
        var elapsedSec   = Stopwatch.GetElapsedTime(lastProgressTimestamp).TotalSeconds;

        if (elapsedSec < stuckSeconds)
            return;

        TriggerRepath(currentPos, $"检测到位移停滞 ({stuckRetryCount + 1}/{MAX_STUCK_RETRIES})", true);
    }

    private void TriggerRepath
    (
        Vector3 currentPos,
        string  reason,
        bool    withAvoidance
    )
    {
        if (activePath      == null ||
            pendingPlanTask != null)
            return;

        stuckRetryCount++;

        if (stuckRetryCount > MAX_STUCK_RETRIES)
        {
            log.Warning($"[NavigationMoveExecutor] 连续重算已达上限 ({MAX_STUCK_RETRIES} 次)，停止导航: {reason}");
            StopInternal(NavigationPlanState.StuckAborted);
            return;
        }

        // Unlike stuckRetryCount this survives completed steps, so fall-and-walk-back loops end too.
        if (CountRepathAtSpot(currentPos) > MAX_STUCK_RETRIES)
        {
            log.Warning($"[NavigationMoveExecutor] 在 {currentPos:f2} 附近反复重算超过 {MAX_STUCK_RETRIES} 次，停止导航: {reason}");
            StopInternal(NavigationPlanState.StuckAborted);
            return;
        }

        var target          = activePath.RequestedDestination;
        var tol             = activePath.DestinationTolerance;
        var fly             = activePath.RequestedMode == NavigationMode.Flight;
        var diveLayer       = dataStore.Current?.Ground?.DiveLayer;
        var startUnderwater = IsDiving;
        var endUnderwater   = diveLayer?.IsUnderwater(target) == true;
        var pureUnderwater = startUnderwater &&
                             endUnderwater;
        var allowDive = gameControl.IsDiveUnlocked();

        if ((startUnderwater || endUnderwater) &&
            !allowDive)
        {
            log.Warning($"[NavigationMoveExecutor] {reason}，且尚未解锁潜水，停止导航");
            Stop();
            return;
        }

        if (fly             &&
            !pureUnderwater &&
            !gameControl.IsFlightZoneAllowed())
        {
            log.Warning($"[NavigationMoveExecutor] {reason}，且当前区域不允许飞行，停止导航");
            Stop();
            return;
        }

        log.Warning($"[NavigationMoveExecutor] {reason}，触发重算，目标 = {target:f2}");
        ResetStuckClock(currentPos);

        var avoidanceRadius = 1.5f + ((stuckRetryCount - 1) * 0.75f);
        AvoidanceConstraint? avoidance = withAvoidance ?
                                             new(currentPos, MathF.Max(1.5f, avoidanceRadius)) :
                                             null;

        var request = new HybridQueryRequest
        (
            currentPos,
            target,
            fly,
            tol,
            avoidance,
            0,
            allowDive,
            IsDiving,
            true,
            IsFlying
        );

        pendingRepathCancelSource = new();
        pendingIsRepath           = true;
        pendingPlanTask           = navigationService.PlanHybridAsync(request, pendingRepathCancelSource.Token);
    }

    private int CountRepathAtSpot
    (
        Vector3 position
    )
    {
        for (var i = 0; i < repathSpots.Count; ++i)
        {
            var spot = repathSpots[i];

            if (Vector3.DistanceSquared(spot.Position, position) > REPATH_SPOT_RADIUS_SQ)
                continue;

            repathSpots[i] = spot with { Count = spot.Count + 1 };
            return spot.Count + 1;
        }

        repathSpots.Add((position, 1));
        return 1;
    }

    private void ResetStuckClock
    (
        Vector3 position
    )
    {
        lastProgressPosition  = position;
        lastProgressTimestamp = Stopwatch.GetTimestamp();
    }

    private List<Vector3> CollectRemainingWaypoints()
    {
        if (activePath      == null ||
            activeStepIndex >= activePath.Steps.Count)
            return [];

        var result = new List<Vector3>(activePath.Steps.Count - activeStepIndex);

        for (var i = activeStepIndex; i < activePath.Steps.Count; ++i)
            result.Add(activePath.Steps[i].End);

        return result;
    }

    private void CancelPendingRepath()
    {
        var cts = pendingRepathCancelSource;
        pendingRepathCancelSource = null;

        if (cts == null)
            return;

        try
        {
            cts.Cancel();
        }
        catch (ObjectDisposedException)
        {
            // ignored
        }

        cts.Dispose();
    }

    private void ResetHooks()
    {
        movement.Enabled           = false;
        movement.EnableFacingAlign = false;
    }
}
