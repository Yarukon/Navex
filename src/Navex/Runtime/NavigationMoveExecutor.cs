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
using Navex.Core.Jump;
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
    IGroundSpatialQuery groundQuery,
    IGroundSupportProbe supportProbe,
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

    private const float STANDING_JUMP_START_RADIUS = 0.15f;

    private const int MAX_STANDING_JUMP_RETRIES = 2;

    private const float STANDING_JUMP_ARRIVAL_RADIUS = 0.10f;

    private const float STANDING_JUMP_HOLD_RADIUS = 1.0f;

    private const float STANDING_JUMP_MAX_SPEED = 0.2f;

    private const double STANDING_JUMP_APPROACH_TIMEOUT_SECONDS = 2.5d;

    private const double STANDING_JUMP_AIM_TIMEOUT_SECONDS = 1.0d;

    private const double STANDING_JUMP_ACCEL_TIMEOUT_SECONDS = 0.35d;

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

    private const float DROP_OVERSHOOT_BELOW_DY = 1.25f;

    private const float DROP_GROUNDED_MAX_FRAME_DY = 0.05f;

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
        StandingAccelerate,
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

    private int transferStepIndex = -1;

    private bool transferEngaged;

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

    private long lastUpdateTimestamp;

    private float smoothedFrameDeltaSeconds = WorldCharacterPhysics.DEFAULT_FRAME_DELTA_SECONDS;

    private float standingJumpTriggerSpeed;

    private float standingJumpExpectedTravel;

    private long jumpTraceTimestamp;

    private Vector3 jumpTraceStart;

    private Vector3 jumpTraceTarget;

    private double jumpTraceLiftoffSeconds;

    private bool jumpTraceSawJumping;

    private const double POST_JUMP_SETTLE_TIMEOUT_SECONDS = 0.45;
    private const int    POST_JUMP_SETTLE_REQUIRED_FRAMES = 2;
    private const float  POST_JUMP_SETTLE_MAX_DISP_SQ     = 0.015f * 0.015f;
    private const float  POST_JUMP_SETTLE_MAX_DY          = 0.015f;

    private bool                          needsPostJumpSettle;
    private long                          postJumpSettleTimestamp;
    private int                           postJumpSettleStableFrames;
    private (Vector3 Start, Vector3 End)? lastImpossibleJump;

    private const int JUMP_TRACE_DETAIL_FRAMES = 6;

    private const int RUN_AND_LAUNCH_TRACE_MAX_FRAMES = 12;

    private bool runAndLaunchAlignLogged;

    private int runAndLaunchTraceFrames;

    private float lastRawFrameDeltaSeconds = WorldCharacterPhysics.DEFAULT_FRAME_DELTA_SECONDS;

    private int jumpTraceFrameCount;

    private Vector3 jumpTraceLastPos;

    private int landingDepthStepIndex = -1;

    private float landingDepth;

    private float backLandingDepth;

    private int standingJumpRetryCount;

    private bool standingWalkPrepUsed;

    private bool awaitingWalkPrepFrame;

    private bool lastJumpUsedWalkPrep;

    private bool preferDirectStandingRetry;

    private Vector3? standingTakeoffOverride;

    private const double NARROW_JUMP_BLOCKED_TIMEOUT_SECONDS = 1.0d;

    private bool narrowJumpBlocked;

    private long narrowJumpBlockedTimestamp;

    private Vector3 narrowJumpBlockedPos;

    private float narrowJumpBlockedDt;

    private string narrowJumpBlockedReason = string.Empty;

    private bool                    holdWalkDuringWindup;
    private int                     infeasibleJumpStableFrames;
    private long                    infeasibleJumpFirstTimestamp;
    private Vector3                 lastInfeasibleEvalPos;
    private JumpMotionMode          latchedRepositionMode;
    private Vector3?                latchedJumpAimTarget;
    private JumpTakeoffPlan?        lastEvaluatedJumpPlan;
    private JumpPredictionSnapshot? activeJumpPrediction;
    private PreviewPlanCacheEntry?  cachedPreviewJumpPlan;
    private LivePlanCacheEntry?     cachedLiveJumpPlan;
    private double                  pendingJumpEvalOverheadSeconds;
    private long                    mustStopBlockedTimestamp;

    private readonly record struct PreviewPlanCacheEntry
    (
        long            SessionEpoch,
        Vector3         PlayerPos,
        Vector3         StepStart,
        Vector3         StepEnd,
        float           CurrentSpeed,
        float           MaxMoveSpeed,
        bool            DropsForward,
        bool            AllowWalk,
        long            Timestamp,
        JumpTakeoffPlan Plan
    );

    private readonly record struct LivePlanCacheEntry
    (
        long            SessionEpoch,
        Vector3         PlayerPos,
        Vector3         StepStart,
        Vector3         StepEnd,
        float           CurrentSpeed,
        float           MaxMoveSpeed,
        bool            DropsForward,
        bool            AllowWalk,
        bool            AllowReposition,
        long            Timestamp,
        JumpTakeoffPlan Plan
    );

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

    public JumpPredictionSnapshot? GetActiveJumpPrediction() =>
        activeJumpPrediction;

    public JumpPredictionSnapshot BuildPreviewJumpPrediction
    (
        NavigationStep                step,
        int                           stepIndex,
        IReadOnlyList<NavigationStep> steps,
        JumpControllerVisualState     visualState  = JumpControllerVisualState.Preview,
        string                        statusDetail = "实时预览（随当前位置、速度与帧长更新）"
    )
    {
        var now          = Stopwatch.GetTimestamp();
        var epoch        = dataStore.SessionEpoch;
        var currentPos   = worldState.ReferencePosition;
        var currentSpeed = gameControl.GetCurrentMoveSpeed();
        var maxSpeed     = gameControl.GetEffectiveMaxMoveSpeed();
        var dropsForward = stepIndex >= 0 && stepIndex < steps.Count && WaypointProgressionMath.DropsForwardAfterJump(steps, stepIndex);
        var allowWalk    = !condition[ConditionFlag.Mounted] && !gameControl.IsSwimming();

        JumpTakeoffPlan plan;

        if (cachedPreviewJumpPlan is { } cached                                    &&
            cached.SessionEpoch == epoch                                           &&
            Vector3.DistanceSquared(cached.StepStart, step.Start) <= 1e-4f         &&
            Vector3.DistanceSquared(cached.StepEnd,   step.End)   <= 1e-4f         &&
            cached.DropsForward == dropsForward                                    &&
            cached.AllowWalk    == allowWalk                                       &&
            MathF.Abs(cached.MaxMoveSpeed - maxSpeed) <= 0.02f                     &&
            ((Vector3.DistanceSquared(cached.PlayerPos, currentPos) <= 0.015f * 0.015f &&
              MathF.Abs(cached.CurrentSpeed - currentSpeed) <= 0.05f                   &&
              Stopwatch.GetElapsedTime(cached.Timestamp, now).TotalSeconds < 0.25d) ||
             Stopwatch.GetElapsedTime(cached.Timestamp, now).TotalSeconds < 0.05d))
        {
            plan = cached.Plan;
        }
        else
        {
            plan = EvaluateLiveJumpPlan(step, currentPos, currentSpeed, dropsForward, allowWalk);
            cachedPreviewJumpPlan = new
            (
                epoch,
                currentPos,
                step.Start,
                step.End,
                currentSpeed,
                maxSpeed,
                dropsForward,
                allowWalk,
                now,
                plan
            );
        }

        var steerTarget = plan.Runway.AimTarget;
        var toAimXZ     = (steerTarget - currentPos) with { Y = 0f };
        var toEndXZ     = toAimXZ.LengthSquared() >= 1e-4f ? toAimXZ : (step.End - currentPos) with { Y = 0f };
        var yawErrDeg   = GetFacingErrorRad(toEndXZ) * (180f / MathF.PI);

        return new
        (
            plan,
            plan.HasFeasibleCandidate ? visualState : JumpControllerVisualState.Blocked,
            currentPos,
            step.Start,
            step.End,
            stepIndex,
            currentSpeed,
            smoothedFrameDeltaSeconds,
            yawErrDeg,
            statusDetail
        );
    }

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
        var nowTicks         = Stopwatch.GetTimestamp();
        var jumpEvalOverhead = (float)pendingJumpEvalOverheadSeconds;
        pendingJumpEvalOverheadSeconds = 0d;

        if (lastUpdateTimestamp != 0)
        {
            var rawDt = Math.Clamp((float)Stopwatch.GetElapsedTime(lastUpdateTimestamp, nowTicks).TotalSeconds, 1f / 240f, 0.10f);
            lastRawFrameDeltaSeconds = rawDt;

            // Exclude frames stalled by our own synchronous jump-planner searches from dt smoothing so
            // multi-corridor CPU spikes cannot inflate smoothedFrameDeltaSeconds above true airborne frame time.
            if (jumpEvalOverhead <= 0.003f)
                smoothedFrameDeltaSeconds = (smoothedFrameDeltaSeconds * 0.75f) + (rawDt * 0.25f);
        }

        lastUpdateTimestamp = nowTicks;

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
            if (!isPaused                                &&
                activePath      != null                  &&
                activeStepIndex < activePath.Steps.Count &&
                activePath.Steps[activeStepIndex].Action is NavigationActionKind.Teleport or NavigationActionKind.ClientPath)
            {
                transferStepIndex = activeStepIndex;
                transferEngaged   = true;
            }

            ResetHooks();
            ResetStuckClock(currentPos);
            previousPosition = currentPos;
            return;
        }

        var prevPos = previousPosition ?? currentPos;
        previousPosition = currentPos;

        if (activePath      != null                  &&
            activeStepIndex < activePath.Steps.Count &&
            activePath.Steps[activeStepIndex].Action is NavigationActionKind.Teleport or NavigationActionKind.ClientPath)
        {
            if (transferStepIndex != activeStepIndex)
            {
                transferStepIndex = activeStepIndex;
                transferEngaged   = false;
            }

            if (IsTransferInputLocked())
                transferEngaged = true;
        }

        AdvanceCompletedSteps(currentPos, prevPos);

        if (activePath      == null ||
            activeStepIndex >= activePath.Steps.Count)
        {
            StopInternal(NavigationPlanState.Arrived);
            return;
        }

        var step = activePath.Steps[activeStepIndex];

        if (step.Action != NavigationActionKind.Jump)
            activeJumpPrediction = null;

        if (step.Action == NavigationActionKind.Land &&
            !IsFlying                                &&
            !IsDiving                                &&
            !CanWalkToLandTarget(step, currentPos))
        {
            TriggerRepath(currentPos, "降落阶段提前触地且偏离目标过远", false);
            return;
        }

        if (step.Action == NavigationActionKind.Drop &&
            !IsFlying                                &&
            !IsDiving                                &&
            !gameControl.IsJumping()                 &&
            currentPos.Y < step.End.Y - DROP_OVERSHOOT_BELOW_DY &&
            MathF.Abs(currentPos.Y - prevPos.Y) <= DROP_GROUNDED_MAX_FRAME_DY)
        {
            ResetHooks();
            TriggerRepath(currentPos, $"下落已跌穿预期落点高度 (PosY={currentPos.Y:f2}, TargetY={step.End.Y:f2})，立即重算", false);
            return;
        }

        var pauseStuckTimer = DriveStep(step, currentPos, prevPos);

        if (pauseStuckTimer ||
            IsTransferInputLocked())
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
        transferStepIndex    = -1;
        transferEngaged      = false;
        isPaused             = false;
        previousPosition     = null;
        takeoffGroundY       = null;
        recoveryClimbTargetY = null;
        landContactTimestamp = 0;
        takeoffFailCount     = 0;
        stuckRetryCount      = 0;
        bestStepDistanceSq   = null;
        repathSpots.Clear();
        lastImpossibleJump         = null;
        needsPostJumpSettle        = false;
        postJumpSettleStableFrames = 0;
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
                    else if (isRepath                                        &&
                             activePath != null                              &&
                             activeStepIndex < activePath.Steps.Count        &&
                             activePath.Steps[activeStepIndex].Action == NavigationActionKind.Jump)
                    {
                        var failedStep = activePath.Steps[activeStepIndex];
                        var currY      = worldState.ReferencePosition.Y;

                        if (failedStep.End.Y - currY > WorldCharacterPhysics.JUMP_HEIGHT ||
                            failedStep.Start.Y - currY > WorldCharacterPhysics.JUMP_HEIGHT)
                        {
                            log.Warning($"[NavigationMoveExecutor] 重算失败且角色已跌离跳跃起跳层 (Y={currY:f2}, Step={failedStep.Start.Y:f2}->{failedStep.End.Y:f2})，停止导航");
                            StopInternal(NavigationPlanState.StuckAborted);
                        }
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
        transferStepIndex     = -1;
        transferEngaged       = false;
        previousPosition      = startPos;
        takeoffGroundY        = null;
        recoveryClimbTargetY  = null;
        landContactTimestamp  = 0;
        takeoffFailCount           = 0;
        bestStepDistanceSq         = null;
        needsPostJumpSettle        = false;
        postJumpSettleStableFrames = 0;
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
        var completedAnyJump  = false;

        while (TryAdvanceOneStep(activeStepIndex, currentPos, prevPos, out var nextIndex, out var enteredTransferLock))
        {
            var completedJump = activePath != null &&
                                activeStepIndex < activePath.Steps.Count &&
                                activePath.Steps[activeStepIndex].Action == NavigationActionKind.Jump;

            if (completedJump)
                completedAnyJump = true;

            activeStepIndex   = nextIndex;
            transferStepIndex = enteredTransferLock ?
                                    nextIndex :
                                    -1;
            transferEngaged = enteredTransferLock;

            if (completedJump)
            {
                lastImpossibleJump = null;
            }
            else if (activePath != null                                                            &&
                     activeStepIndex < activePath.Steps.Count                                      &&
                     activePath.Steps[activeStepIndex] is { Action: NavigationActionKind.Jump } nextJump &&
                     lastImpossibleJump is { } prevImpossible                                      &&
                     (Vector3.DistanceSquared(prevImpossible.Start, nextJump.Start) >= 0.04f ||
                      Vector3.DistanceSquared(prevImpossible.End,   nextJump.End)   >= 0.04f))
            {
                lastImpossibleJump = null;
            }

            takeoffGroundY       = null;
            recoveryClimbTargetY = null;
            landContactTimestamp = 0;
            takeoffFailCount     = 0;
            stuckRetryCount      = 0;
            bestStepDistanceSq   = null;
            ResetJumpState();
            ResetStuckClock(currentPos);
        }

        if (completedAnyJump   &&
            activePath != null &&
            activeStepIndex < activePath.Steps.Count &&
            activePath.Steps[activeStepIndex].Action == NavigationActionKind.Jump)
        {
            needsPostJumpSettle        = true;
            postJumpSettleTimestamp    = Stopwatch.GetTimestamp();
            postJumpSettleStableFrames = 0;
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
        int      stepIndex,
        Vector3  currentPos,
        Vector3  prevPos,
        out int  nextStepIndex,
        out bool enteredTransferLock
    )
    {
        nextStepIndex       = stepIndex;
        enteredTransferLock = false;

        if (activePath == null ||
            stepIndex  >= activePath.Steps.Count)
            return false;

        if (WaypointProgressionMath.TryResolveUpcomingTransferAdvanceIndex
            (
                activePath.Steps,
                stepIndex,
                currentPos,
                prevPos,
                IsTransferInputLocked(),
                out var transferNextIndex,
                out enteredTransferLock
            ))
        {
            nextStepIndex = transferNextIndex;
            return true;
        }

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
                var baseSpeed      = gameControl?.GetEffectiveMaxMoveSpeed() ?? WorldCharacterPhysics.MOVE_SPEED;
                var accel          = gameControl?.GetGroundAcceleration() ?? WorldCharacterPhysics.GROUND_ACCELERATION;
                var currentSpeed   = gameControl?.GetCurrentMoveSpeed() ?? 0f;
                var effectiveSpeed = MathF.Max(currentSpeed, baseSpeed * 0.85f);

                if (WaypointProgressionMath.ShouldPreAdvanceIntoJumpStep(currentPos, step, nextStep, effectiveSpeed, ResolveJumpLandingDepth(stepIndex + 1), smoothedFrameDeltaSeconds, accel, baseSpeed))
                {
                    nextStepIndex = stepIndex + 1;
                    return true;
                }
            }
        }

        if (step.Action == NavigationActionKind.Drop      &&
            !IsFlying                                     &&
            !IsDiving                                     &&
            !(gameControl?.IsJumping() ?? false)          &&
            MathF.Abs(currentPos.Y - prevPos.Y) <= DROP_GROUNDED_MAX_FRAME_DY &&
            WaypointProgressionMath.TryResolveDropOvershootAdvanceIndex
            (
                groundQuery,
                dataStore.Current?.Ground,
                activePath.Steps,
                stepIndex,
                currentPos,
                out var dropAdvancedIndex,
                DROP_OVERSHOOT_BELOW_DY
            ))
        {
            nextStepIndex = dropAdvancedIndex;
            return true;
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

        while (TryAdvanceOneStep(stepIdx, currentPos, prevPos, out var nextIndex, out _))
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
            NavigationActionKind.Teleport   => IsTransferStepReached(step, stepIndex, currentPos, prevPos, tolerance, isFinalStep, nextStepEnd),
            NavigationActionKind.ClientPath => IsTransferStepReached(step, stepIndex, currentPos, prevPos, tolerance, isFinalStep, nextStepEnd),
            _                               => !(isFinalStep && IsFlying && !IsWaterSurfacePoint(step.End)) &&
                                               IsGroundStepReached(step, stepIndex, currentPos, prevPos, tolerance, isFinalStep)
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

    private bool IsTransferInputLocked() =>
        !gameControl.CanPlayerMove() ||
        (movement.Enabled && !movement.NativeInputAllowed);

    private bool IsTransferStepReached
    (
        NavigationStep step,
        int            stepIndex,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep,
        Vector3?       nextStepEnd
    ) =>
        WaypointProgressionMath.IsTransferStepReached
        (
            step,
            currentPos,
            prevPos,
            tolerance,
            isFinalStep,
            IsTransferInputLocked(),
            stepIndex == transferStepIndex && transferEngaged,
            nextStepEnd
        );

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

        if (!isFinalStep &&
            jumpPhase == JumpExecutionPhase.Airborne &&
            MathF.Abs(currentPos.Y - step.End.Y) <= 0.25f)
            landTolerance = MathF.Max(landTolerance, WorldCharacterPhysics.COLLISION_SPHERE_RADIUS + 0.05f);

        if (IsHorizontalReached(currentPos, prevPos, step.End, landTolerance, 1.0f))
            return true;

        // Ground-supported landing confirmation: allow foot center to overhang the target plank edge
        // when the character's 0.50m foot disc is genuinely supported on the same target surface.
        if ((!isFinalStep || tolerance >= 0.30f)            &&
            MathF.Abs(currentPos.Y - step.End.Y) <= 0.35f  &&
            IsSupportedOnSameTargetSurface(currentPos, step.End))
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

    private bool IsGroundStepReached
    (
        NavigationStep step,
        int            stepIndex,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep
    )
    {
        if (IsHorizontalReached(currentPos, prevPos, step.End, tolerance, 1.2f))
            return true;

        return !isFinalStep &&
               WaypointProgressionMath.CanSkipGroundStep(groundQuery, dataStore.Current?.Ground, currentPos, step, activePath!.Steps[stepIndex + 1]);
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
        Vector3        currentPos,
        Vector3        prevPos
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
            NavigationActionKind.Jump                                               => DriveJumpStep(step, currentPos, prevPos),
            NavigationActionKind.Teleport or NavigationActionKind.ClientPath        => DriveTransferStep(step, currentPos, prevPos),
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
        Vector3        currentPos,
        Vector3        prevPos
    )
    {
        var toEndXZ   = new Vector3(step.End.X - currentPos.X, 0f, step.End.Z - currentPos.Z);
        var yawErrDeg = GetFacingErrorRad(toEndXZ) * (180f / MathF.PI);

        if (!IsFlying &&
            !IsDiving &&
            gameControl.IsJumping())
        {
            var jumpState = gameControl.GetJumpState();
            var isMidAir  = jumpState is >= 2 and <= 4;

            if (isMidAir || jumpState == 5)
                holdWalkDuringWindup = false;

            if (jumpPhase is JumpExecutionPhase.LaunchPending or JumpExecutionPhase.Airborne)
            {
                jumpPhase       = JumpExecutionPhase.Airborne;
                jumpRunUpTarget = null;
                jumpRunUpCount  = 0;

                var latchedAim   = latchedJumpAimTarget ?? step.End;
                var latchedDirXZ = (latchedAim - currentPos) with { Y = 0f };

                if (latchedDirXZ.LengthSquared() < 1e-4f)
                    latchedDirXZ = toEndXZ;

                var dropsAfter = activePath != null && WaypointProgressionMath.DropsForwardAfterJump(activePath.Steps, activeStepIndex);

                if (jumpState == 1 && holdWalkDuringWindup)
                {
                    DriveGroundAndFace(latchedAim, latchedDirXZ);
                    movement.ForceWalk = true;
                }
                else if (jumpState == 5 && !dropsAfter)
                {
                    // State 5 is the 0.0664s ground landing recovery: pull forward only if we touched down on the
                    // near overhang >0.18m short of the aimed target; never drive past it or turn backward on a peg.
                    var jumpAxisXZ = (latchedAim - step.Start) with { Y = 0f };
                    var remaining  = jumpAxisXZ.LengthSquared() > 1e-4f ?
                                         Vector3.Dot((latchedAim - currentPos) with { Y = 0f }, Vector3.Normalize(jumpAxisXZ)) :
                                         0f;

                    if (remaining > 0.18f)
                    {
                        DriveGroundTo(latchedAim);
                    }
                    else
                    {
                        movement.Enabled = false;
                        gameControl.ResetAFKTime();
                    }
                }
                else if (latchedJumpAimTarget is { } explicitAim)
                {
                    DriveGroundTo(explicitAim);
                }
                else if (TryResolveAirborneJumpTarget(currentPos, out var airborneTarget))
                {
                    DriveGroundTo(airborneTarget);
                }
                else
                {
                    movement.Enabled = false;
                    gameControl.ResetAFKTime();
                }

                var jumpLabel = jumpState switch
                {
                    1 => "起跳前摇离地中",
                    5 => "触地缓冲稳定中",
                    _ => "滞空飞行中"
                };
                var visState = jumpState switch
                {
                    1 => JumpControllerVisualState.Launching,
                    5 => JumpControllerVisualState.LandingConfirm,
                    _ => JumpControllerVisualState.Airborne
                };
                UpdateActiveJumpSnapshot(step, currentPos, yawErrDeg, visState, jumpLabel);
            }
            else
            {
                // Airborne without a Navex-requested launch (e.g. walked off a ledge or external jump):
                // hold input until grounded instead of marking as an airborne Navex jump.
                movement.Enabled = false;
                gameControl.ResetAFKTime();
                UpdateActiveJumpSnapshot(step, currentPos, yawErrDeg, JumpControllerVisualState.Airborne, "非执行器触发腾空，等待落地");
            }

            return true;
        }

        if (jumpPhase == JumpExecutionPhase.LaunchPending)
        {
            if (Stopwatch.GetElapsedTime(jumpLaunchTimestamp).TotalSeconds < JUMP_LAUNCH_GRACE_SECONDS)
            {
                var latchedAim   = latchedJumpAimTarget ?? step.End;
                var latchedDirXZ = (latchedAim - currentPos) with { Y = 0f };

                if (latchedDirXZ.LengthSquared() < 1e-4f)
                    latchedDirXZ = toEndXZ;

                DriveGroundAndFace(latchedAim, latchedDirXZ);
                movement.ForceWalk = holdWalkDuringWindup;
                UpdateActiveJumpSnapshot(step, currentPos, yawErrDeg, JumpControllerVisualState.Launching, "跳跃指令已发出，等待前摇响应");
                return true;
            }

            holdWalkDuringWindup = false;
            jumpPhase            = JumpExecutionPhase.None;
        }

        if (jumpPhase == JumpExecutionPhase.Airborne)
        {
            jumpPhase            = JumpExecutionPhase.None;
            holdWalkDuringWindup = false;
            UpdateActiveJumpSnapshot(step, currentPos, yawErrDeg, JumpControllerVisualState.LandingConfirm, "跳跃落地确认");

            var failureOutcome = WaypointProgressionMath.EvaluateJumpLandingFailure
            (
                currentPos,
                step.Start,
                step.End,
                jumpFailCount + 1,
                MAX_JUMP_FAILURES,
                JUMP_LAND_MAX_DY_BELOW,
                JUMP_LAND_MAX_DY_BELOW
            );

            switch (failureOutcome)
            {
                case JumpLandingFailureOutcome.OvershotRepath:
                    ResetJumpState();
                    TriggerRepath(currentPos, "跳跃越过地形后落点偏离路径", false);
                    return false;

                case JumpLandingFailureOutcome.FailedRepath:
                {
                    jumpFailCount++;
                    var reason = MathF.Abs(currentPos.Y - step.Start.Y) > JUMP_LAND_MAX_DY_BELOW ?
                                     "跳跃跌离起跳平台" :
                                     "跳跃未能到达目标高度";
                    ResetJumpState();
                    TriggerRepath(currentPos, reason, true);
                    return false;
                }

                case JumpLandingFailureOutcome.RetrySamePlatform:
                    jumpFailCount++;
                    PrepareSamePlatformJumpRetry(step, currentPos);
                    break;
            }
        }

        if (needsPostJumpSettle)
        {
            movement.Enabled           = false;
            movement.EnableFacingAlign = false;
            gameControl.ResetAFKTime();
            UpdateActiveJumpSnapshot(step, currentPos, yawErrDeg, JumpControllerVisualState.Waiting, "连跳落地站稳等待");

            var dx = currentPos.X - prevPos.X;
            var dz = currentPos.Z - prevPos.Z;
            var dy = MathF.Abs(currentPos.Y - prevPos.Y);

            if (!gameControl.IsJumping()                                    &&
                gameControl.GetCurrentMoveSpeed() <= STANDING_JUMP_MAX_SPEED &&
                (dx * dx) + (dz * dz) <= POST_JUMP_SETTLE_MAX_DISP_SQ        &&
                dy <= POST_JUMP_SETTLE_MAX_DY)
                postJumpSettleStableFrames++;
            else
                postJumpSettleStableFrames = 0;

            if (postJumpSettleStableFrames >= POST_JUMP_SETTLE_REQUIRED_FRAMES ||
                Stopwatch.GetElapsedTime(postJumpSettleTimestamp).TotalSeconds >= POST_JUMP_SETTLE_TIMEOUT_SECONDS)
            {
                needsPostJumpSettle        = false;
                postJumpSettleStableFrames = 0;
            }
            else
            {
                return true;
            }
        }

        if (supportProbe.IsAvailable || dataStore.Current?.Ground != null)
            return DriveSupportedJumpStep(step, currentPos, toEndXZ, yawErrDeg);

        var deltaY       = step.End.Y - currentPos.Y;
        var distXZ       = toEndXZ.Length();
        var landingDepth = ResolveJumpLandingDepth(activeStepIndex);

        if (deltaY <= WorldCharacterPhysics.MAX_CLIMB_HEIGHT)
        {
            var isNarrowFlatJump = float.IsFinite(landingDepth)      &&
                                   distXZ > 0.65f                    &&
                                   !condition[ConditionFlag.Mounted] &&
                                   !gameControl.IsSwimming();

            if (isNarrowFlatJump)
            {
                if (narrowJumpBlocked &&
                    TryHandleNarrowJumpBlocked(step, currentPos, toEndXZ, deltaY, distXZ, out var blockedResult))
                    return blockedResult;

                if (!standingJumpTried &&
                    (jumpPhase is JumpExecutionPhase.StandingApproach or JumpExecutionPhase.StandingAim or JumpExecutionPhase.StandingAccelerate ||
                     WaypointProgressionMath.TryComputeControlledStandingJump
                     (
                         deltaY,
                         distXZ,
                         landingDepth,
                         gameControl.GetEffectiveMaxMoveSpeed(),
                         gameControl.GetGroundAcceleration(),
                         smoothedFrameDeltaSeconds,
                         out _,
                         out _,
                         out _
                     )))
                {
                    if (DriveStandingJump(step, currentPos, prevPos, toEndXZ, false))
                        return true;

                    EnterNarrowJumpBlocked(currentPos, toEndXZ);
                    return true;
                }

                if (standingJumpTried)
                {
                    EnterNarrowJumpBlocked
                    (
                        currentPos,
                        toEndXZ,
                        string.IsNullOrEmpty(narrowJumpBlockedReason) ?
                            $"窄台原地起跳已尝试且不可用 (Dist={distXZ:f2}m, Fails={jumpFailCount})" :
                            null
                    );
                    return true;
                }
            }

            if (step.End.Y - step.Start.Y <= WorldCharacterPhysics.MAX_CLIMB_HEIGHT)
            {
                if (!IsFlying                &&
                    !IsDiving                &&
                    !gameControl.IsJumping() &&
                    distXZ > 1e-3f           &&
                    WaypointProgressionMath.IsWithinFlatJumpTakeoffZone(currentPos, step.Start, step.End) &&
                    !IsAlignedWithDirection(toEndXZ))
                {
                    var flatJumpDir         = toEndXZ / distXZ;
                    var distToFlatStartEdge = Vector3.Dot((step.Start - currentPos) with { Y = 0f }, flatJumpDir);

                    if (gameControl.GetCurrentMoveSpeed() <= STANDING_JUMP_MAX_SPEED ||
                        distToFlatStartEdge               <= 0.35f)
                    {
                        HoldAndFace(currentPos, toEndXZ);
                        return true;
                    }
                }

                DriveGroundAndFace(step.End, toEndXZ);
                TryExecuteFlatJump(step, currentPos);
                return false;
            }

            DriveGroundTo(step.End);

            return false;
        }

        var linkVecXZ = new Vector3(step.End.X - step.Start.X, 0f, step.End.Z - step.Start.Z);
        var linkLenXZ = linkVecXZ.Length();

        var maxSpeed     = gameControl.GetEffectiveMaxMoveSpeed();
        var accel        = gameControl.GetGroundAcceleration();
        var currentSpeed = gameControl.GetCurrentMoveSpeed();
        var runUpSpeed   = MathF.Max(currentSpeed, maxSpeed);
        var launchSpeed  = currentSpeed >= maxSpeed * 0.65f ?
                               currentSpeed :
                               runUpSpeed;

        if (!WaypointProgressionMath.TryComputeJumpLaunchWindow(deltaY, launchSpeed, runUpSpeed, linkLenXZ, out var launchWindow, landingDepth, smoothedFrameDeltaSeconds, accel, maxSpeed))
        {
            if (WaypointProgressionMath.ShouldApproachJumpStartWhenHeightLimited(currentPos, step.Start, step.End, JUMP_LAND_MAX_DY_BELOW))
            {
                DriveGroundTo(step.Start);
                return false;
            }

            log.Warning($"[NavigationMoveExecutor] 跳跃目标高度超出物理极限: DeltaY={deltaY:F2}, LinkDeltaY={step.End.Y - step.Start.Y:F2}, Pos={currentPos:F2}, StepStart={step.Start:F2}, StepEnd={step.End:F2}, Speed={launchSpeed:F2}");
            ResetJumpState();

            if (lastImpossibleJump is { } prevImpossible                          &&
                Vector3.DistanceSquared(prevImpossible.Start, step.Start) < 0.04f &&
                Vector3.DistanceSquared(prevImpossible.End,   step.End)   < 0.04f)
            {
                log.Warning($"[NavigationMoveExecutor] 相同起终点的跳跃步骤仍超出物理极限，停止重复重算: Start={step.Start:F2}, End={step.End:F2}");
                StopInternal(NavigationPlanState.StuckAborted);
                return false;
            }

            lastImpossibleJump = (step.Start, step.End);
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

        var minNormalLaunchSpeed = maxSpeed * 0.70f;
        var accelToLaunchDist = currentSpeed < minNormalLaunchSpeed && accel > 0.1f ?
                                    ((minNormalLaunchSpeed * minNormalLaunchSpeed) - (currentSpeed * currentSpeed)) / (2f * accel) :
                                    0f;
        var effectiveRunUpDist = launchWindow.IsNarrowLanding ?
                                     distXZ - accelToLaunchDist :
                                     distXZ;

        if (narrowJumpBlocked &&
            float.IsFinite(landingDepth) &&
            TryHandleNarrowJumpBlocked(step, currentPos, toEndXZ, deltaY, distXZ, out var highBlockedResult))
            return highBlockedResult;

        if (ShouldUseStandingJump(step, deltaY, effectiveRunUpDist, linkLenXZ, launchWindow) &&
            DriveStandingJump(step, currentPos, prevPos, toEndXZ, true))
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
        else if (effectiveRunUpDist < launchWindow.RunUpMinDist &&
                 jumpRunUpCount     < MAX_JUMP_RUN_UPS)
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

        if (standingJumpTried            &&
            float.IsFinite(landingDepth) &&
            jumpRunUpCount >= MAX_JUMP_RUN_UPS &&
            effectiveRunUpDist < launchWindow.RunUpMinDist)
        {
            var runUpReason = $"助跑距离不足 (Avail={effectiveRunUpDist:f2}m < Min={launchWindow.RunUpMinDist:f2}m, Fails={jumpFailCount})";
            var combinedReason = string.IsNullOrEmpty(narrowJumpBlockedReason) ?
                                     runUpReason :
                                     $"{narrowJumpBlockedReason}; {runUpReason}";
            EnterNarrowJumpBlocked(currentPos, toEndXZ, combinedReason);
            return true;
        }

        if (jumpPhase != JumpExecutionPhase.RunAndLaunch)
        {
            jumpPhase               = JumpExecutionPhase.RunAndLaunch;
            jumpPhaseTimestamp      = Stopwatch.GetTimestamp();
            runAndLaunchAlignLogged = false;
            runAndLaunchTraceFrames = 0;
        }

        // Takeoff direction cannot be corrected in the air, so a narrow landing needs a tighter heading.
        var maxAlignmentRad = launchWindow.IsNarrowLanding && jumpRunUpCount < MAX_JUMP_RUN_UPS ?
                                  NARROW_JUMP_ALIGNMENT_MAX_RAD :
                                  JUMP_ALIGNMENT_MAX_RAD;
        var yawErrorRad     = GetFacingErrorRad(toEndXZ);
        var isAligned       = yawErrorRad <= maxAlignmentRad;
        var alignElapsed    = Stopwatch.GetElapsedTime(jumpPhaseTimestamp).TotalSeconds;
        var frameLead       = Math.Clamp(currentSpeed * smoothedFrameDeltaSeconds, 0.05f, 0.35f);
        var predictedDistXZ = distXZ - frameLead;

        // With no room left for a full run-up, launch as early as the jump can still clear the edge.
        var minLaunchDist = jumpRunUpCount >= MAX_JUMP_RUN_UPS ?
                                launchWindow.MinDist :
                                launchWindow.RunUpMinDist;

        if (WaypointProgressionMath.ShouldHoldRunAndLaunchForSnapAlignment
            (
                jumpRunUpCount,
                MAX_JUMP_RUN_UPS,
                distXZ,
                predictedDistXZ,
                minLaunchDist,
                landingDepth,
                currentSpeed,
                STANDING_JUMP_MAX_SPEED,
                yawErrorRad,
                maxAlignmentRad,
                NARROW_JUMP_ALIGNMENT_MAX_RAD,
                alignElapsed,
                STANDING_JUMP_AIM_TIMEOUT_SECONDS
            ))
        {
            if (!runAndLaunchAlignLogged)
            {
                runAndLaunchAlignLogged = true;
                log.Debug
                (
                    $"[NavigationMoveExecutor] RunAndLaunch 停步转向: Pos={currentPos:f2}, Dist={distXZ:f2}, Speed={currentSpeed:f2}, YawErr={yawErrorRad * (180f / MathF.PI):f1}°, LandDepth={landingDepth:f2}, RunUp={jumpRunUpCount}"
                );
            }

            HoldAndFace(currentPos, toEndXZ);
            return true;
        }

        DriveGroundAndFace(step.End, toEndXZ);

        var now             = Stopwatch.GetTimestamp();
        var predictedTravel = WaypointProgressionMath.EstimateRunningJumpTravel(deltaY, currentSpeed, smoothedFrameDeltaSeconds, maxSpeed, accel);

        var canNormalLaunch = distXZ          >= minLaunchDist                   &&
                              predictedDistXZ <= launchWindow.PreferredLaunchMax &&
                              currentSpeed    >= maxSpeed * 0.70f;
        var exceedsNarrowFarEdge = float.IsFinite(landingDepth) &&
                                   predictedTravel > distXZ + landingDepth + 0.25f;
        var canCloseRangeFallback = distXZ         < launchWindow.MinDist &&
                                    jumpRunUpCount >= MAX_JUMP_RUN_UPS    &&
                                    !exceedsNarrowFarEdge                 &&
                                    (currentSpeed >= maxSpeed * 0.55f || distXZ <= 1.0f);
        var canJump       = gameControl.CanJump();
        var cooldownReady = now >= nextJumpAllowedTimestamp;
        var shouldLaunch  = (canNormalLaunch || canCloseRangeFallback) &&
                            isAligned                                  &&
                            cooldownReady                              &&
                            canJump;

        if (((float.IsFinite(landingDepth) || jumpRunUpCount >= MAX_JUMP_RUN_UPS) &&
             runAndLaunchTraceFrames < RUN_AND_LAUNCH_TRACE_MAX_FRAMES) ||
            shouldLaunch)
        {
            runAndLaunchTraceFrames++;
            log.Debug
            (
                $"[NavigationMoveExecutor] RunAndLaunch[{runAndLaunchTraceFrames}]: Pos={currentPos:f2}, Dist={distXZ:f2}, PredDist={predictedDistXZ:f2}, MinDist={minLaunchDist:f2}, PrefMax={launchWindow.PreferredLaunchMax:f2}, Speed={currentSpeed:f2}, PredTravel={predictedTravel:f2}, LandDepth={landingDepth:f2}, YawErr={yawErrorRad * (180f / MathF.PI):f1}°, Aligned={isAligned}, RunUp={jumpRunUpCount}, Normal={canNormalLaunch}, Close={canCloseRangeFallback}, ExceedsFar={exceedsNarrowFarEdge}, CanJump={canJump}, CdOk={cooldownReady}, Launch={shouldLaunch}"
            );
        }

        if (shouldLaunch)
            LaunchJump(step, currentPos, "Running", predictedTravel);

        return false;
    }

    private bool ShouldUseStandingJump
    (
        NavigationStep   step,
        float            deltaY,
        float            distXZ,
        float            linkLenXZ,
        JumpLaunchWindow launchWindow
    )
    {
        if (standingJumpTried)
            return false;

        if (jumpPhase is JumpExecutionPhase.StandingApproach or JumpExecutionPhase.StandingAim or JumpExecutionPhase.StandingAccelerate)
            return true;

        var landingDepth = ResolveJumpLandingDepth(activeStepIndex);

        return (launchWindow.IsNarrowLanding || float.IsFinite(landingDepth)) &&
               distXZ < launchWindow.RunUpMinDist                             &&
               !condition[ConditionFlag.Mounted]                              &&
               !gameControl.IsSwimming()                                      &&
               WaypointProgressionMath.TryComputeControlledStandingJump
               (
                   deltaY,
                   linkLenXZ,
                   landingDepth,
                   gameControl.GetEffectiveMaxMoveSpeed(),
                   gameControl.GetGroundAcceleration(),
                   smoothedFrameDeltaSeconds,
                   out _,
                   out _,
                   out _
               );
    }

    private bool DriveStandingJump
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        prevPos,
        Vector3        toEndXZ,
        bool           allowRunUpFallback
    )
    {
        var now = Stopwatch.GetTimestamp();

        if (jumpPhase is not (JumpExecutionPhase.StandingApproach or JumpExecutionPhase.StandingAim or JumpExecutionPhase.StandingAccelerate))
        {
            jumpPhase          = JumpExecutionPhase.StandingApproach;
            jumpPhaseTimestamp = now;
            jumpRunUpTarget    = null;
        }

        var elapsed        = Stopwatch.GetElapsedTime(jumpPhaseTimestamp).TotalSeconds;
        var deltaY         = step.End.Y - currentPos.Y;
        var distXZ         = toEndXZ.Length();
        var approachTarget = standingTakeoffOverride ?? step.Start;
        ResolveJumpLandingSpan(activeStepIndex, out var backDepth, out var forwardDepth);
        var maxSpeed     = gameControl.GetEffectiveMaxMoveSpeed();
        var accel        = gameControl.GetGroundAcceleration();

        if (jumpPhase == JumpExecutionPhase.StandingAccelerate)
        {
            var currentSpeed = gameControl.GetCurrentMoveSpeed();

            if (awaitingWalkPrepFrame)
            {
                if (currentSpeed <= STANDING_JUMP_MAX_SPEED &&
                    elapsed      < Math.Max(0.25d, smoothedFrameDeltaSeconds * 2.5d))
                {
                    DriveGroundAndFace(step.End, toEndXZ);
                    movement.ForceWalk = true;
                    return true;
                }

                awaitingWalkPrepFrame = false;
            }

            DriveGroundAndFace(step.End, toEndXZ);

            if (WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
                (
                    deltaY,
                    distXZ,
                    backDepth,
                    forwardDepth,
                    currentSpeed,
                    maxSpeed,
                    accel,
                    smoothedFrameDeltaSeconds,
                    out var decision,
                    out var liveExpectedTravel,
                    out var diag
                ))
            {
                if (decision == StandingAccelerateDecision.LaunchNow &&
                    now >= nextJumpAllowedTimestamp                  &&
                    gameControl.CanJump())
                {
                    standingJumpTried = true;
                    LaunchJump(step, currentPos, "Standing", liveExpectedTravel);
                    return true;
                }

                if (decision == StandingAccelerateDecision.NoFeasibleFrame)
                    return AbandonStandingJump
                    (
                        $"当前帧偏短且下一帧超限 (Now={diag.TravelNow:f2}m, Next={diag.TravelNext:f2}m, Allow=[{diag.MinLandNow:f2}..{diag.MaxLandNow:f2}]m, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms)",
                        currentPos,
                        distXZ,
                        allowRunUpFallback
                    );

                if (decision == StandingAccelerateDecision.Overshot)
                {
                    if (standingJumpRetryCount < MAX_STANDING_JUMP_RETRIES)
                    {
                        standingJumpRetryCount++;
                        jumpPhase          = JumpExecutionPhase.StandingApproach;
                        jumpPhaseTimestamp = now;
                        DriveGroundTo(approachTarget);
                        return true;
                    }

                    return AbandonStandingJump
                    (
                        $"加速后超过窄台上限 (Now={diag.TravelNow:f2}m > Max={diag.MaxLandNow:f2}m, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms)",
                        currentPos,
                        distXZ,
                        allowRunUpFallback
                    );
                }
            }
            else if (currentSpeed >= standingJumpTriggerSpeed &&
                     now          >= nextJumpAllowedTimestamp &&
                     gameControl.CanJump())
            {
                standingJumpTried = true;
                LaunchJump(step, currentPos, "Standing", standingJumpExpectedTravel);
                return true;
            }

            if (elapsed >= STANDING_JUMP_ACCEL_TIMEOUT_SECONDS)
                return AbandonStandingJump("原地起跳加速超时", currentPos, distXZ, allowRunUpFallback);

            return true;
        }

        if (jumpPhase == JumpExecutionPhase.StandingApproach)
        {
            // Never stop short of the start: every extra centimetre comes out of the landing margin.
            var startDist         = ((approachTarget - currentPos) with { Y = 0f }).Length();
            var targetDistFromEnd = ((step.End - approachTarget) with { Y = 0f }).Length();
            var arrived           = startDist <= STANDING_JUMP_ARRIVAL_RADIUS ||
                                    (startDist <= STANDING_JUMP_START_RADIUS && distXZ <= targetDistFromEnd);

            if (!arrived)
            {
                if (elapsed >= STANDING_JUMP_APPROACH_TIMEOUT_SECONDS)
                    return AbandonStandingJump("未能走到起跳点", currentPos, distXZ, allowRunUpFallback);

                var crossedStart  = WaypointProgressionMath.DistanceToLineSegment(approachTarget with { Y = 0f }, prevPos with { Y = 0f }, currentPos with { Y = 0f }) <= STANDING_JUMP_START_RADIUS;
                var moveDt        = MathF.Min(Math.Clamp(smoothedFrameDeltaSeconds, 1f / 240f, 0.25f), WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
                var currentSpeed  = gameControl.GetCurrentMoveSpeed();
                var nextFrameStep = MathF.Min(maxSpeed, currentSpeed + (accel * smoothedFrameDeltaSeconds)) * moveDt;

                if (currentSpeed > STANDING_JUMP_MAX_SPEED)
                {
                    if (crossedStart || (nextFrameStep >= startDist && startDist <= MathF.Max(STANDING_JUMP_START_RADIUS * 2f, nextFrameStep)))
                    {
                        HoldAndFace(currentPos, toEndXZ);
                        return true;
                    }

                    DriveGroundTo(approachTarget);
                    return true;
                }

                if (crossedStart || startDist <= nextFrameStep * 0.55f)
                {
                    jumpPhase          = JumpExecutionPhase.StandingAim;
                    jumpPhaseTimestamp = now;
                    elapsed            = 0d;
                }
                else
                {
                    DriveGroundTo(approachTarget);
                    return true;
                }
            }
            else
            {
                jumpPhase          = JumpExecutionPhase.StandingAim;
                jumpPhaseTimestamp = now;
                elapsed            = 0d;
            }
        }

        if (gameControl.GetCurrentMoveSpeed() > STANDING_JUMP_MAX_SPEED              ||
            !IsAlignedWithDirection(toEndXZ, NARROW_JUMP_ALIGNMENT_MAX_RAD) ||
            now < nextJumpAllowedTimestamp                                  ||
            !gameControl.CanJump())
        {
            if (elapsed >= STANDING_JUMP_AIM_TIMEOUT_SECONDS)
                return AbandonStandingJump("未能站定并转正", currentPos, distXZ, allowRunUpFallback);

            HoldAndFace(currentPos, toEndXZ);
            return true;
        }

        if (!WaypointProgressionMath.TryComputeControlledStandingJump
            (
                deltaY,
                distXZ,
                forwardDepth,
                maxSpeed,
                accel,
                smoothedFrameDeltaSeconds,
                out _,
                out var triggerSpeed,
                out var expectedTravel
            ))
            return AbandonStandingJump("站定位置够不到落点", currentPos, distXZ, allowRunUpFallback);

        if (WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                deltaY,
                distXZ,
                backDepth,
                forwardDepth,
                gameControl.GetCurrentMoveSpeed(),
                maxSpeed,
                accel,
                smoothedFrameDeltaSeconds,
                out var initialDecision,
                out var initialTravel,
                out var initialDiag
            ))
        {
            if (initialDecision == StandingAccelerateDecision.Overshot)
                return AbandonStandingJump
                (
                    $"静止起跳即超过窄台上限 (Now={initialDiag.TravelNow:f2}m > Max={initialDiag.MaxLandNow:f2}m, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms)",
                    currentPos,
                    distXZ,
                    allowRunUpFallback
                );

            if (initialDecision == StandingAccelerateDecision.NoFeasibleFrame)
            {
                if (!preferDirectStandingRetry          &&
                    !standingWalkPrepUsed               &&
                    !gameControl.IsWalking()            &&
                    !condition[ConditionFlag.Mounted]   &&
                    !gameControl.IsSwimming()           &&
                    WaypointProgressionMath.TryEvaluateWalkPrepStep
                    (
                        deltaY,
                        distXZ,
                        backDepth,
                        forwardDepth,
                        gameControl.GetCurrentMoveSpeed(),
                        maxSpeed,
                        accel,
                        WorldCharacterPhysics.WALK_ACCELERATION,
                        WorldCharacterPhysics.WALK_MOVE_SPEED,
                        smoothedFrameDeltaSeconds,
                        out var prepMove,
                        out var postPrepTravel
                    ))
                {
                    standingWalkPrepUsed  = true;
                    awaitingWalkPrepFrame = true;
                    jumpPhase             = JumpExecutionPhase.StandingAccelerate;
                    jumpPhaseTimestamp    = now;
                    DriveGroundAndFace(step.End, toEndXZ);
                    movement.ForceWalk = true;
                    log.Debug
                    (
                        $"[NavigationMoveExecutor] 窄台低帧启用 1 帧步行准备: Pos={currentPos:f2}, Dist={distXZ:f2}, PrepStep={prepMove:f3}m, ExpectedPostPrep={postPrepTravel:f2}m, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms"
                    );
                    return true;
                }

                return AbandonStandingJump
                (
                    $"当前帧偏短且下一帧超限 (Now={initialDiag.TravelNow:f2}m, Next={initialDiag.TravelNext:f2}m, Allow=[{initialDiag.MinLandNow:f2}..{initialDiag.MaxLandNow:f2}]m, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms)",
                    currentPos,
                    distXZ,
                    allowRunUpFallback
                );
            }

            if (initialDecision == StandingAccelerateDecision.LaunchNow ||
                triggerSpeed    <= STANDING_JUMP_MAX_SPEED)
            {
                standingJumpTried = true;
                DriveGroundAndFace(step.End, toEndXZ);
                LaunchJump(step, currentPos, "Standing", initialTravel > 0f ? initialTravel : expectedTravel);
                return true;
            }
        }
        else if (triggerSpeed <= STANDING_JUMP_MAX_SPEED)
        {
            standingJumpTried = true;
            DriveGroundAndFace(step.End, toEndXZ);
            LaunchJump(step, currentPos, "Standing", expectedTravel);
            return true;
        }

        standingJumpTriggerSpeed   = triggerSpeed;
        standingJumpExpectedTravel = expectedTravel;
        jumpPhase                  = JumpExecutionPhase.StandingAccelerate;
        jumpPhaseTimestamp         = now;
        DriveGroundAndFace(step.End, toEndXZ);
        return true;
    }

    private bool TryHandleNarrowJumpBlocked
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        toEndXZ,
        float          deltaY,
        float          distXZ,
        out bool       driveResult
    )
    {
        if (Vector3.DistanceSquared(currentPos, narrowJumpBlockedPos) > 0.04f ||
            MathF.Abs(smoothedFrameDeltaSeconds - narrowJumpBlockedDt) > 0.008f)
        {
            ResolveJumpLandingSpan(activeStepIndex, out var probeBack, out var probeFwd);

            if (WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
                (
                    deltaY,
                    distXZ,
                    probeBack,
                    probeFwd,
                    gameControl.GetCurrentMoveSpeed(),
                    gameControl.GetEffectiveMaxMoveSpeed(),
                    gameControl.GetGroundAcceleration(),
                    smoothedFrameDeltaSeconds,
                    out var probeDecision,
                    out _
                ) &&
                probeDecision is StandingAccelerateDecision.LaunchNow or StandingAccelerateDecision.KeepAccelerating)
            {
                narrowJumpBlocked       = false;
                standingJumpTried       = false;
                standingJumpRetryCount  = 0;
                narrowJumpBlockedReason = string.Empty;
                driveResult             = false;
                return false;
            }
        }

        if (Stopwatch.GetElapsedTime(narrowJumpBlockedTimestamp).TotalSeconds >= NARROW_JUMP_BLOCKED_TIMEOUT_SECONDS)
        {
            log.Warning
            (
                $"[NavigationMoveExecutor] 窄台原地起跳无可行时机 ({narrowJumpBlockedReason})，停止导航: Pos={currentPos:f2}, Target={step.End:f2}, Dist={distXZ:f2}, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms"
            );
            StopInternal(NavigationPlanState.StuckAborted);
            driveResult = false;
            return true;
        }

        HoldAndFace(currentPos, toEndXZ);
        driveResult = true;
        return true;
    }

    private void EnterNarrowJumpBlocked
    (
        Vector3 currentPos,
        Vector3 toEndXZ,
        string? reason = null
    )
    {
        if (!string.IsNullOrEmpty(reason))
            narrowJumpBlockedReason = reason;
        else if (string.IsNullOrEmpty(narrowJumpBlockedReason))
            narrowJumpBlockedReason = $"无可行起跳时机 (Fails={jumpFailCount})";

        narrowJumpBlocked          = true;
        narrowJumpBlockedTimestamp = Stopwatch.GetTimestamp();
        narrowJumpBlockedPos       = currentPos;
        narrowJumpBlockedDt        = smoothedFrameDeltaSeconds;
        HoldAndFace(currentPos, toEndXZ);
    }

    private void PrepareSamePlatformJumpRetry
    (
        NavigationStep step,
        Vector3        currentPos
    )
    {
        var retryAfterWalkPrep = lastJumpUsedWalkPrep;

        standingJumpTried          = false;
        standingWalkPrepUsed       = false;
        awaitingWalkPrepFrame      = false;
        standingJumpRetryCount     = 0;
        standingJumpTriggerSpeed   = 0f;
        standingJumpExpectedTravel = 0f;
        jumpRunUpCount             = 0;
        jumpRunUpTarget            = null;
        narrowJumpBlocked          = false;
        narrowJumpBlockedTimestamp = 0;
        narrowJumpBlockedPos       = default;
        narrowJumpBlockedDt        = 0f;
        narrowJumpBlockedReason    = string.Empty;
        lastJumpUsedWalkPrep       = false;
        preferDirectStandingRetry  = retryAfterWalkPrep;
        standingTakeoffOverride    = null;
        runAndLaunchAlignLogged    = false;
        runAndLaunchTraceFrames    = 0;
        holdWalkDuringWindup         = false;
        infeasibleJumpStableFrames   = 0;
        infeasibleJumpFirstTimestamp = 0;
        movement.EnableFacingAlign = false;
        movement.ForceWalk         = false;

        needsPostJumpSettle        = true;
        postJumpSettleStableFrames = 0;
        postJumpSettleTimestamp    = Stopwatch.GetTimestamp();

        if (retryAfterWalkPrep &&
            TryResolveDirectStandingRetryStance(step, currentPos, out var overridePos, out var targetDistXZ, out var expectedTravel))
        {
            standingTakeoffOverride = overridePos;
            log.Debug
            (
                $"[NavigationMoveExecutor] 同板跳跃失败，准备原地重试 (Fail={jumpFailCount}/{MAX_JUMP_FAILURES}, AfterWalkPrep=True, Override={overridePos:f2}, Dist={targetDistXZ:f2}m, ExpectedTravel={expectedTravel:f2}m, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms)"
            );
            return;
        }

        log.Debug
        (
            $"[NavigationMoveExecutor] 同板跳跃失败，准备原地重试 (Fail={jumpFailCount}/{MAX_JUMP_FAILURES}, AfterWalkPrep={retryAfterWalkPrep}, Override=None, Pos={currentPos:f2}, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms)"
        );
    }

    private bool TryResolveDirectStandingRetryStance
    (
        NavigationStep step,
        Vector3        currentPos,
        out Vector3    takeoffPos,
        out float      targetDistXZ,
        out float      expectedTravel
    )
    {
        takeoffPos     = default;
        targetDistXZ   = 0f;
        expectedTravel = 0f;

        var linkVecXZ = (step.End - step.Start) with { Y = 0f };
        var linkLenXZ = linkVecXZ.Length();

        if (linkLenXZ < 0.1f)
            return false;

        var distToEndXZ = ((step.End - currentPos) with { Y = 0f }).Length();
        var deltaY      = step.End.Y - currentPos.Y;
        ResolveJumpLandingSpan(activeStepIndex, out var backDepth, out var forwardDepth);

        var minAllowedDist = distToEndXZ < linkLenXZ ?
                                 MathF.Max(0.75f, distToEndXZ) :
                                 MathF.Max(0.75f, linkLenXZ - 0.15f);
        var maxAllowedDist = MathF.Max(linkLenXZ, distToEndXZ);
        var maxSpeed       = gameControl.GetEffectiveMaxMoveSpeed();
        var accel          = gameControl.GetGroundAcceleration();

        if (!WaypointProgressionMath.TrySolveDirectStandingLaunchDistance
            (
                deltaY,
                backDepth,
                forwardDepth,
                maxSpeed,
                accel,
                smoothedFrameDeltaSeconds,
                minAllowedDist,
                maxAllowedDist,
                out targetDistXZ,
                out expectedTravel
            ))
            return false;

        var dir = linkVecXZ / linkLenXZ;
        var candidate = new Vector3
        (
            step.End.X - (dir.X * targetDistXZ),
            step.Start.Y,
            step.End.Z - (dir.Z * targetDistXZ)
        );

        if (targetDistXZ > linkLenXZ)
        {
            candidate = ClampRunUpTargetToNavmesh(step.Start, candidate);
            var clampedDist = ((step.End - candidate) with { Y = 0f }).Length();

            if (!WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
                (
                    deltaY,
                    clampedDist,
                    backDepth,
                    forwardDepth,
                    0f,
                    maxSpeed,
                    accel,
                    smoothedFrameDeltaSeconds,
                    out var clampedDecision,
                    out var clampedTravel
                ) ||
                clampedDecision != StandingAccelerateDecision.LaunchNow)
                return false;

            targetDistXZ   = clampedDist;
            expectedTravel = clampedTravel;
        }

        takeoffPos = candidate;
        return true;
    }

    private bool AbandonStandingJump
    (
        string  reason,
        Vector3 currentPos,
        float   distXZ,
        bool    allowRunUpFallback
    )
    {
        narrowJumpBlockedReason = reason;
        var prefix = allowRunUpFallback ?
                         "放弃原地起跳，改用助跑" :
                         "放弃原地起跳（窄台不可行）";
        log.Debug($"[NavigationMoveExecutor] {prefix}: {reason}, Pos={currentPos:f2}, Dist={distXZ:f2}, Speed={gameControl.GetCurrentMoveSpeed():f2}");
        standingJumpTried          = true;
        awaitingWalkPrepFrame      = false;
        jumpPhase                  = JumpExecutionPhase.None;
        movement.EnableFacingAlign = false;
        movement.ForceWalk         = false;
        return false;
    }

    private void HoldAndFace
    (
        Vector3 currentPos,
        Vector3 directionXZ
    )
    {
        var desiredFacing = Angle.FromDirectionXZ(directionXZ);

        if (directionXZ.LengthSquared() >= 1e-4f)
            gameControl.TryRequestWalkSnapAngle(desiredFacing, movement.FacingPrecisionRad);

        movement.Enabled              = true;
        movement.DesiredPosition      = currentPos;
        movement.AllowVerticalControl = false;
        movement.Precision            = STANDING_JUMP_HOLD_RADIUS;
        movement.DesiredFacing        = desiredFacing;
        movement.EnableFacingAlign    = true;
        movement.ForceWalk            = false;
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
        lastJumpUsedWalkPrep     = standingWalkPrepUsed && mode == "Standing";

        var effectiveTarget = latchedJumpAimTarget ?? step.End;
        jumpTraceTimestamp      = now;
        jumpTraceStart          = currentPos;
        jumpTraceTarget         = effectiveTarget;
        jumpTraceLiftoffSeconds = -1d;
        jumpTraceSawJumping     = false;
        jumpTraceFrameCount     = 0;
        jumpTraceLastPos        = currentPos;

        var toEndXZ = (effectiveTarget - currentPos) with { Y = 0f };
        var dist    = toEndXZ.Length();
        var landing = dist > 1e-3f ?
                          currentPos + (toEndXZ / dist * expectedTravel) :
                          currentPos;
        log.Debug
        (
            $"[NavigationMoveExecutor] 跳跃起跳: Mode={mode}, Pos={currentPos:f2}, Target={effectiveTarget:f2}, Dist={dist:f2}, Speed={gameControl.GetCurrentMoveSpeed():f2}, LandingDepth={ResolveJumpLandingDepth(activeStepIndex):f2}, ExpectedLanding=<{landing.X:f2}, {landing.Z:f2}>, RawDt={lastRawFrameDeltaSeconds * 1000f:f1}ms, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms"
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

        if (jumpTraceFrameCount < JUMP_TRACE_DETAIL_FRAMES)
        {
            jumpTraceFrameCount++;
            var stepXZ = ((pos - jumpTraceLastPos) with { Y = 0f }).Length();
            log.Debug
            (
                $"[NavigationMoveExecutor] 跳跃帧[{jumpTraceFrameCount}]: T={elapsed:f3}s, RawDt={lastRawFrameDeltaSeconds * 1000f:f1}ms, SmoothDt={smoothedFrameDeltaSeconds * 1000f:f1}ms, Speed={gameControl.GetCurrentMoveSpeed():f2}, Pos={pos:f2}, StepXZ={stepXZ:f3}, Jumping={isJumping}"
            );
        }

        jumpTraceLastPos = pos;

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
        ResolveJumpLandingSpan(jumpStepIndex, out _, out var forward);
        return forward;
    }

    private void ResolveJumpLandingSpan
    (
        int       jumpStepIndex,
        out float backDepth,
        out float forwardDepth
    )
    {
        if (landingDepthStepIndex != jumpStepIndex)
        {
            landingDepthStepIndex = jumpStepIndex;
            MeasureJumpLandingSpan(jumpStepIndex, out backLandingDepth, out landingDepth);
        }

        backDepth    = backLandingDepth;
        forwardDepth = landingDepth;
    }

    private void MeasureJumpLandingSpan
    (
        int       jumpStepIndex,
        out float backDepth,
        out float forwardDepth
    )
    {
        backDepth    = float.PositiveInfinity;
        forwardDepth = float.PositiveInfinity;

        if (activePath                   == null ||
            dataStore.Current?.Ground is not { } ground ||
            WaypointProgressionMath.DropsForwardAfterJump(activePath.Steps, jumpStepIndex))
            return;

        var step   = activePath.Steps[jumpStepIndex];
        var linkXZ = (step.End - step.Start) with { Y = 0f };

        if (linkXZ.LengthSquared() < 0.01f)
            return;

        var query = new DtNavMeshQuery(ground.Mesh);
        var status = query.FindNearestPoly
        (
            step.End.ToRecast(),
            new(0.5f, 1.0f, 0.5f),
            GroundAndWaterFilter,
            out var landRef,
            out var landPt,
            out var isOverLandPoly
        );

        var nextIsJump = jumpStepIndex + 1 < activePath.Steps.Count &&
                         activePath.Steps[jumpStepIndex + 1].Action == NavigationActionKind.Jump;

        if (nextIsJump && (status.Failed() || landRef == 0 || !isOverLandPoly || MathF.Abs(landPt.Y - step.End.Y) > 0.35f))
        {
            backDepth    = 0.20f;
            forwardDepth = 0.20f;
            return;
        }

        if (status.Failed() || landRef == 0)
            return;

        var        dir     = Vector3.Normalize(linkXZ);
        var        landSys = landPt.ToSystem();
        Span<long> path    = stackalloc long[64];

        var probeFwd  = landSys + (dir * JUMP_LANDING_PROBE_DIST);
        var fwdStatus = query.Raycast(landRef, landPt, probeFwd.ToRecast(), GroundAndWaterFilter, out var fwdT, out _, path, out var fwdCount, path.Length);
        forwardDepth = fwdStatus.Failed() || fwdT >= 1f ?
                           float.PositiveInfinity :
                           MathF.Max(0f, fwdT) * JUMP_LANDING_PROBE_DIST;

        var clampBackForSlope = false;

        if (step.End.Y - step.Start.Y > WorldCharacterPhysics.MAX_CLIMB_HEIGHT)
        {
            var maxLandingY    = step.Start.Y + WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT;
            var offsetAlongDir = Vector3.Dot((landSys - step.End) with { Y = 0f }, dir);

            if (landSys.Y > maxLandingY && step.End.Y <= maxLandingY)
            {
                var slopeCutoff = offsetAlongDir > 0.01f ?
                                      offsetAlongDir * (maxLandingY - step.End.Y) / MathF.Max(landSys.Y - step.End.Y, 1e-4f) :
                                      0f;
                forwardDepth      = MathF.Min(forwardDepth, MathF.Max(slopeCutoff, 0.45f));
                clampBackForSlope = offsetAlongDir > 0.01f;
            }
            else if (landSys.Y <= maxLandingY && fwdStatus.Succeeded() && fwdCount > 0)
            {
                var maxSampleDist = MathF.Min(forwardDepth, JUMP_LANDING_PROBE_DIST);
                var prevDist      = 0f;
                var prevY         = landSys.Y;

                for (var sampleDist = 0.25f; sampleDist <= maxSampleDist + 1e-3f; sampleDist += 0.25f)
                {
                    var clampedDist = MathF.Min(sampleDist, maxSampleDist);
                    var sampleRc    = (landSys + (dir * clampedDist)).ToRecast();
                    var gotHeight   = false;
                    var sampleY     = prevY;

                    for (var p = 0; p < fwdCount; ++p)
                    {
                        if (query.GetPolyHeight(path[p], sampleRc, out sampleY).Succeeded())
                        {
                            gotHeight = true;
                            break;
                        }
                    }

                    if (!gotHeight)
                        continue;

                    if (sampleY > maxLandingY)
                    {
                        var t             = Math.Clamp((maxLandingY - prevY) / MathF.Max(sampleY - prevY, 1e-4f), 0f, 1f);
                        var cutoff        = prevDist + ((clampedDist - prevDist) * t);
                        var cutoffFromEnd = MathF.Max(0f, cutoff + offsetAlongDir);
                        forwardDepth = MathF.Min(forwardDepth, MathF.Max(cutoffFromEnd, 0.45f));
                        break;
                    }

                    prevDist = clampedDist;
                    prevY    = sampleY;
                }
            }
        }

        if (clampBackForSlope)
        {
            backDepth = 0f;
        }
        else
        {
            var probeBack  = landSys - (dir * JUMP_LANDING_PROBE_DIST);
            var backStatus = query.Raycast(landRef, landPt, probeBack.ToRecast(), GroundAndWaterFilter, out var backT, out _, path, out _, path.Length);
            backDepth = backStatus.Failed() || backT >= 1f ?
                            float.PositiveInfinity :
                            MathF.Max(0f, backT) * JUMP_LANDING_PROBE_DIST;
        }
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
            new(0.6f, 0.5f, 0.6f),
            GroundAndWaterFilter,
            out var startRef,
            out var startPt,
            out var isOverPoly
        );

        if (status.Failed() || startRef == 0 || !isOverPoly || MathF.Abs(startPt.Y - origin.Y) > 0.45f)
            return origin;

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

    private void DriveGroundAndFace
    (
        Vector3 target,
        Vector3 facingDirectionXZ,
        float   minSnapDeltaRad = 0.0087f
    )
    {
        if (facingDirectionXZ.LengthSquared() >= 1e-4f)
            gameControl.TryRequestWalkSnapAngle(Angle.FromDirectionXZ(facingDirectionXZ), minSnapDeltaRad);

        DriveGroundTo(target);
    }

    private void DriveGroundTo
    (
        Vector3 target
    )
    {
        movement.Enabled              = true;
        movement.EnableFacingAlign    = false;
        movement.ForceWalk            = false;
        movement.DesiredPosition      = target;
        movement.AllowVerticalControl = false;
        movement.Precision            = MIN_FINAL_TOLERANCE;
        gameControl.ResetAFKTime();
    }

    private float GetFacingErrorRad
    (
        Vector3 directionXZ
    )
    {
        var player = worldState.LocalPlayer;

        if (player                      == null ||
            directionXZ.LengthSquared() < 1e-4f)
            return 0f;

        var desired = Angle.FromDirectionXZ(directionXZ);
        var delta   = (desired - player.Rotation.Radians()).Normalized().Rad;
        return MathF.Abs(delta);
    }

    private bool IsAlignedWithDirection
    (
        Vector3 directionXZ,
        float   maxRad = JUMP_ALIGNMENT_MAX_RAD
    ) =>
        GetFacingErrorRad(directionXZ) <= maxRad;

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

        LaunchJump
        (
            step,
            currentPos,
            "Flat",
            WaypointProgressionMath.EstimateRunningJumpTravel
            (
                step.End.Y - currentPos.Y,
                gameControl.GetCurrentMoveSpeed(),
                smoothedFrameDeltaSeconds,
                gameControl.GetEffectiveMaxMoveSpeed(),
                gameControl.GetGroundAcceleration()
            )
        );
    }

    private JumpTakeoffPlan EvaluateLiveJumpPlan
    (
        NavigationStep step,
        Vector3        currentPos,
        float          currentSpeed,
        bool           dropsForward,
        bool           allowWalk,
        bool           allowReposition    = true,
        Vector3?       preferredAimTarget = null
    )
    {
        var startTicks = Stopwatch.GetTimestamp();
        var plan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                currentPos,
                step.Start,
                step.End,
                currentSpeed,
                gameControl.GetEffectiveMaxMoveSpeed(),
                gameControl.GetGroundAcceleration(),
                smoothedFrameDeltaSeconds,
                supportProbe,
                dataStore.Current?.Ground?.Mesh,
                allowWalk,
                dropsForward,
                AllowReposition: allowReposition,
                PreferredAimTarget: preferredAimTarget
            )
        );
        pendingJumpEvalOverheadSeconds += Stopwatch.GetElapsedTime(startTicks).TotalSeconds;
        return plan;
    }

    private void UpdateActiveJumpSnapshot
    (
        NavigationStep            step,
        Vector3                   currentPos,
        float                     yawErrDeg,
        JumpControllerVisualState visualState,
        string                    detail,
        JumpTakeoffPlan?          planOverride = null
    )
    {
        var currentSpeed = gameControl.GetCurrentMoveSpeed();
        var plan = planOverride ??
                   lastEvaluatedJumpPlan ??
                   EvaluateLiveJumpPlan
                   (
                       step,
                       currentPos,
                       currentSpeed,
                       activePath != null && WaypointProgressionMath.DropsForwardAfterJump(activePath.Steps, activeStepIndex),
                       !condition[ConditionFlag.Mounted] && !gameControl.IsSwimming()
                   );
        lastEvaluatedJumpPlan = plan;
        activeJumpPrediction  = new
        (
            plan,
            visualState,
            currentPos,
            step.Start,
            step.End,
            activeStepIndex,
            currentSpeed,
            smoothedFrameDeltaSeconds,
            yawErrDeg,
            detail
        );
    }

    private bool IsSupportedOnSameTargetSurface
    (
        Vector3 currentPos,
        Vector3 targetEnd
    )
    {
        var dx = targetEnd.X - currentPos.X;
        var dz = targetEnd.Z - currentPos.Z;
        var d2 = (dx * dx) + (dz * dz);

        if (d2 > 1.70f * 1.70f)
            return false;

        var probe = supportProbe.IsAvailable ?
                        supportProbe :
                        new NavmeshGroundSupportProbe(dataStore.Current?.Ground?.Mesh);

        if (!probe.IsAvailable)
            return false;

        var curSupport = probe.ProbeFootSupport(currentPos, 0.40f, 0.40f);
        var endSupport = probe.ProbeFootSupport(targetEnd,  0.45f, 0.45f);

        if (!curSupport.IsSupported || !endSupport.IsSupported)
            return false;

        if (MathF.Abs(curSupport.GroundY - endSupport.GroundY) > 0.35f)
            return false;

        var horizLen = MathF.Sqrt(d2);

        if (horizLen > 0.95f)
        {
            var p1 = Vector3.Lerp(currentPos, targetEnd, 0.33f) with { Y = endSupport.GroundY };
            var p2 = Vector3.Lerp(currentPos, targetEnd, 0.67f) with { Y = endSupport.GroundY };
            var s1 = probe.ProbeFootSupport(p1, 0.45f, 0.45f);
            var s2 = probe.ProbeFootSupport(p2, 0.45f, 0.45f);

            return s1.IsSupported && MathF.Abs(s1.GroundY - endSupport.GroundY) <= 0.35f &&
                   s2.IsSupported && MathF.Abs(s2.GroundY - endSupport.GroundY) <= 0.35f;
        }

        var mid        = Vector3.Lerp(currentPos, targetEnd, 0.5f) with { Y = endSupport.GroundY };
        var midSupport = probe.ProbeFootSupport(mid, 0.45f, 0.45f);

        if (midSupport.IsSupported && MathF.Abs(midSupport.GroundY - endSupport.GroundY) <= 0.35f)
            return true;

        // If a decorative pillar sits directly on the midpoint chord (e.g. L27), also check ±0.45m lateral bows around it.
        if (horizLen > 0.05f)
        {
            var perp = new Vector3(-dz / horizLen, 0f, dx / horizLen);

            foreach (var side in new[] { -0.45f, +0.45f })
            {
                var bowSupport = probe.ProbeFootSupport(mid + (perp * side), 0.45f, 0.45f);

                if (bowSupport.IsSupported && MathF.Abs(bowSupport.GroundY - endSupport.GroundY) <= 0.35f)
                    return true;
            }
        }

        return false;
    }

    private bool CanWalkContinuouslySupported
    (
        Vector3 fromPos,
        Vector3 toPos
    )
    {
        var probe = supportProbe.IsAvailable ?
                        supportProbe :
                        new NavmeshGroundSupportProbe(dataStore.Current?.Ground?.Mesh);

        if (!probe.IsAvailable)
            return false;

        var horizDist = ((toPos - fromPos) with { Y = 0f }).Length();

        if (horizDist <= 0.05f)
            return true;

        var steps      = Math.Clamp((int)MathF.Ceiling(horizDist / 0.10f), 1, 64);
        var prevSample = probe.ProbeFootSupport(fromPos, 0.45f, 0.45f);

        if (!prevSample.IsSupported)
            return false;

        var prevPt     = new Vector3(fromPos.X, prevSample.GroundY, fromPos.Z);
        var maxLanding = prevSample.GroundY + WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT;

        for (var i = 1; i <= steps; ++i)
        {
            var t   = i / (float)steps;
            var pos = Vector3.Lerp(fromPos, toPos, t) with { Y = prevPt.Y };
            var smp = probe.ProbeFootSupport(pos, 0.38f, 0.38f);

            if (!smp.IsSupported || MathF.Abs(smp.GroundY - prevPt.Y) > 0.32f)
                return false;

            var nextPt = new Vector3(pos.X, smp.GroundY, pos.Z);

            if (!probe.HasBodySphereClearance(prevPt, nextPt, maxLanding))
                return false;

            prevPt = nextPt;
        }

        return true;
    }

    private bool DriveSupportedJumpStep
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        toEndXZ,
        float          yawErrDeg
    )
    {
        var now          = Stopwatch.GetTimestamp();
        var distXZ       = toEndXZ.Length();
        var currentSpeed = gameControl.GetCurrentMoveSpeed();
        var maxSpeed     = gameControl.GetEffectiveMaxMoveSpeed();
        var accel        = gameControl.GetGroundAcceleration();
        var dropsForward = activePath != null && WaypointProgressionMath.DropsForwardAfterJump(activePath.Steps, activeStepIndex);
        var allowWalk    = !condition[ConditionFlag.Mounted] && !gameControl.IsSwimming();

        // Wrong-layer fall check: do not try to approach an upper start point after falling to a lower floor.
        if (currentPos.Y < step.Start.Y - 1.10f &&
            step.End.Y - currentPos.Y > WorldCharacterPhysics.JUMP_HEIGHT + 0.05f)
        {
            log.Warning($"[NavigationMoveExecutor] 角色位于起跳层下方 (Pos={currentPos:f2}, StepStart={step.Start:f2}, StepEnd={step.End:f2})，立即重算");
            ResetJumpState();
            TriggerRepath(currentPos, "角色已跌离跳跃起跳高度层", false);
            return false;
        }

        // 1. Handle active latched repositioning BEFORE EvaluateLiveJumpPlan so walking to repositionTarget
        //    does not re-run 2D multi-corridor searches every frame (keeps FPS and dt stable at native rate).
        if (jumpPhase is JumpExecutionPhase.PrepareRunUp or JumpExecutionPhase.StandingApproach &&
            jumpRunUpTarget is { } repositionTarget)
        {
            var repoElapsed  = Stopwatch.GetElapsedTime(jumpPhaseTimestamp).TotalSeconds;
            var toRepoXZ     = (repositionTarget - currentPos) with { Y = 0f };
            var toRepoDist   = toRepoXZ.Length();
            var isPrecision  = jumpPhase == JumpExecutionPhase.StandingApproach;
            var arriveRad    = isPrecision ? STANDING_JUMP_ARRIVAL_RADIUS : 0.18f;
            var latchedAim   = latchedJumpAimTarget ?? step.End;
            var toLatchedXZ  = (latchedAim - currentPos) with { Y = 0f };
            var latchedDirXZ = toLatchedXZ.LengthSquared() >= 1e-4f ? toLatchedXZ : toEndXZ;
            var latchedYaw   = GetFacingErrorRad(latchedDirXZ) * (180f / MathF.PI);

            var moveDt        = MathF.Min(Math.Clamp(smoothedFrameDeltaSeconds, 1f / 240f, 0.25f), WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
            var nextFrameStep = MathF.Min(maxSpeed, currentSpeed + (accel * smoothedFrameDeltaSeconds)) * moveDt;

            if (toRepoDist <= arriveRad || repoElapsed >= (isPrecision ? STANDING_JUMP_APPROACH_TIMEOUT_SECONDS : JUMP_RUN_UP_TIMEOUT_SECONDS))
            {
                jumpRunUpTarget    = null;
                cachedLiveJumpPlan = null;

                if (isPrecision && currentSpeed > STANDING_JUMP_MAX_SPEED)
                {
                    jumpPhase          = JumpExecutionPhase.StandingAim;
                    jumpPhaseTimestamp = now;
                    HoldAndFace(currentPos, latchedDirXZ);
                    UpdateActiveJumpSnapshot(step, currentPos, latchedYaw, JumpControllerVisualState.Turning, "已到达起跳起点，减速并转正");
                    return true;
                }

                jumpPhase          = JumpExecutionPhase.RunAndLaunch;
                jumpPhaseTimestamp = now;
            }
            else
            {
                var probeStep = MathF.Min(toRepoDist, MathF.Max(0.08f, nextFrameStep));
                var nextPos   = currentPos + ((toRepoXZ / toRepoDist) * probeStep);

                if (!CanWalkContinuouslySupported(currentPos, nextPos))
                {
                    jumpRunUpTarget    = null;
                    cachedLiveJumpPlan = null;
                    jumpPhase          = JumpExecutionPhase.StandingAim;
                    jumpPhaseTimestamp = now;
                    HoldAndFace(currentPos, latchedDirXZ);
                    UpdateActiveJumpSnapshot(step, currentPos, latchedYaw, JumpControllerVisualState.Blocked, "助跑退位触及支撑边界，停止移动");
                    return true;
                }

                if (isPrecision && currentSpeed > STANDING_JUMP_MAX_SPEED && toRepoDist <= MathF.Max(STANDING_JUMP_START_RADIUS * 1.5f, nextFrameStep))
                {
                    HoldAndFace(currentPos, latchedDirXZ);
                    UpdateActiveJumpSnapshot(step, currentPos, latchedYaw, JumpControllerVisualState.Repositioning, $"到达起跳点前刹车 ({toRepoDist:f2}m)");
                    return true;
                }

                DriveGroundTo(repositionTarget);
                UpdateActiveJumpSnapshot(step, currentPos, latchedYaw, JumpControllerVisualState.Repositioning, $"前往候选起跳点 (剩余 {toRepoDist:f2}m)");
                return true;
            }
        }

        var epoch           = dataStore.SessionEpoch;
        var allowReposition = jumpRunUpCount < MAX_JUMP_RUN_UPS + 1;
        var preferredAim    = jumpPhase is JumpExecutionPhase.RunAndLaunch or JumpExecutionPhase.StandingAim ?
                                  latchedJumpAimTarget :
                                  null;
        var reuseStationaryInfeasible = infeasibleJumpStableFrames > 0                                         &&
                                        lastEvaluatedJumpPlan is { HasFeasibleCandidate: false }               &&
                                        currentSpeed <= STANDING_JUMP_MAX_SPEED + 0.15f                        &&
                                        Vector3.DistanceSquared(lastInfeasibleEvalPos, currentPos) <= 0.015f * 0.015f;

        JumpTakeoffPlan plan;

        if (reuseStationaryInfeasible)
        {
            plan = lastEvaluatedJumpPlan!;
        }
        else if (cachedLiveJumpPlan is { } liveCached                                               &&
                 liveCached.SessionEpoch    == epoch                                                &&
                 liveCached.DropsForward    == dropsForward                                         &&
                 liveCached.AllowWalk       == allowWalk                                            &&
                 liveCached.AllowReposition == allowReposition                                      &&
                 Vector3.DistanceSquared(liveCached.StepStart, step.Start) <= 1e-4f                 &&
                 Vector3.DistanceSquared(liveCached.StepEnd,   step.End)   <= 1e-4f                 &&
                 MathF.Abs(liveCached.MaxMoveSpeed - maxSpeed) <= 0.02f                             &&
                 MathF.Abs(liveCached.Plan.FrameDeltaSeconds - smoothedFrameDeltaSeconds) <= 0.003f &&
                 currentSpeed <= STANDING_JUMP_MAX_SPEED + 0.15f                                    &&
                 MathF.Abs(liveCached.CurrentSpeed - currentSpeed) <= 0.05f                         &&
                 Vector3.DistanceSquared(liveCached.PlayerPos, currentPos) <= 0.015f * 0.015f       &&
                 Stopwatch.GetElapsedTime(liveCached.Timestamp, now).TotalSeconds < 0.20d)
        {
            plan = liveCached.Plan;
        }
        else
        {
            plan = EvaluateLiveJumpPlan(step, currentPos, currentSpeed, dropsForward, allowWalk, allowReposition, preferredAim);
            cachedLiveJumpPlan = new
            (
                epoch,
                currentPos,
                step.Start,
                step.End,
                currentSpeed,
                maxSpeed,
                dropsForward,
                allowWalk,
                allowReposition,
                now,
                plan
            );
        }

        var aimTarget    = plan.Runway.AimTarget;
        var toAimXZ      = (aimTarget - currentPos) with { Y = 0f };
        var steerDirXZ   = toAimXZ.LengthSquared() >= 1e-4f ? toAimXZ : toEndXZ;
        var aimYawErrDeg = GetFacingErrorRad(steerDirXZ) * (180f / MathF.PI);
        lastEvaluatedJumpPlan = plan;

        // Already continuously supported all the way onto step.End at walkable height: simply finish walking in.
        if (plan.Runway.IsCurrentSupported                                                      &&
            plan.Runway.ForwardSupportOffset >= distXZ - 0.08f                                  &&
            MathF.Abs(step.End.Y - plan.Runway.ForwardSupportEnd.Y) <= WorldCharacterPhysics.MAX_CLIMB_HEIGHT &&
            step.End.Y - step.Start.Y > WorldCharacterPhysics.MAX_CLIMB_HEIGHT)
        {
            mustStopBlockedTimestamp = 0;
            UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, JumpControllerVisualState.ApproachingWindow, "已踏上目标高度层，步行收尾", plan);
            DriveGroundTo(step.End);
            return false;
        }

        // 2. If no feasible candidate exists across 2D lateral corridors (which already cover step.Start within 2.60m),
        //    only probe walking to a far step.Start (> 2.60m) if continuously supported.
        if (!plan.HasFeasibleCandidate)
        {
            if (!reuseStationaryInfeasible)
            {
                lastInfeasibleEvalPos = currentPos;
                var distToStepStartXZ = ((step.Start - currentPos) with { Y = 0f }).Length();

                if (allowReposition                                      &&
                    distToStepStartXZ > 2.60f                            &&
                    MathF.Abs(currentPos.Y - step.Start.Y) <= 1.65f      &&
                    CanWalkContinuouslySupported(currentPos, step.Start))
                {
                    var startPlan = EvaluateLiveJumpPlan(step, step.Start, 0f, dropsForward, allowWalk);

                    if (startPlan.BestCandidate is { } viaStartBest)
                    {
                        var targetStart = CanWalkContinuouslySupported(currentPos, viaStartBest.StartPos) ?
                                              viaStartBest.StartPos :
                                              step.Start;

                        if (((targetStart - currentPos) with { Y = 0f }).LengthSquared() > 0.10f * 0.10f)
                        {
                            jumpRunUpTarget          = targetStart;
                            latchedJumpAimTarget     = startPlan.Runway.AimTarget;
                            latchedRepositionMode    = viaStartBest.MotionMode;
                            jumpPhase                = JumpExecutionPhase.StandingApproach;
                            jumpPhaseTimestamp       = now;
                            cachedLiveJumpPlan       = null;
                            mustStopBlockedTimestamp = 0;
                            DriveGroundTo(targetStart);
                            UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, JumpControllerVisualState.Repositioning, $"移向可行起跳线 ({distToStepStartXZ:f2}m)", startPlan);
                            return true;
                        }
                    }
                }
            }

            // No feasible candidate anywhere on the reachable takeoff support: NEVER drive across the cliff edge!
            HoldAndFace(currentPos, steerDirXZ);
            UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, JumpControllerVisualState.Blocked, plan.FailureReason, plan);

            if (infeasibleJumpFirstTimestamp == 0)
                infeasibleJumpFirstTimestamp = now;

            if (currentSpeed <= STANDING_JUMP_MAX_SPEED + 0.15f)
                infeasibleJumpStableFrames++;

            if (infeasibleJumpStableFrames >= 3 ||
                Stopwatch.GetElapsedTime(infeasibleJumpFirstTimestamp, now).TotalSeconds >= 0.25d)
            {
                log.Warning
                (
                    $"[NavigationMoveExecutor] 跳跃步骤无可行起跳窗口，停止前推: Reason={plan.FailureReason}, Pos={currentPos:f2}, StepStart={step.Start:f2}, StepEnd={step.End:f2}, FwdSupport={plan.Runway.ForwardSupportOffset:f2}m, BackSupport={plan.Runway.BackSupportOffset:f2}m"
                );
                ResetJumpState();

                if (lastImpossibleJump is { } prevImpossible                          &&
                    Vector3.DistanceSquared(prevImpossible.Start, step.Start) < 0.09f &&
                    Vector3.DistanceSquared(prevImpossible.End,   step.End)   < 0.09f)
                {
                    log.Warning($"[NavigationMoveExecutor] 相同跳跃连接复算后仍无可行起跳窗口，中止导航: Start={step.Start:f2}, End={step.End:f2}");
                    StopInternal(NavigationPlanState.StuckAborted);
                    return false;
                }

                lastImpossibleJump = (step.Start, step.End);
                TriggerRepath(currentPos, plan.FailureReason, true);
                return false;
            }

            return true;
        }

        infeasibleJumpStableFrames   = 0;
        infeasibleJumpFirstTimestamp = 0;

        var best            = plan.BestCandidate!;
        var startDistFromMe = ((best.StartPos - currentPos) with { Y = 0f }).Length();

        // 3. If the chosen candidate starts at a different 2D position (backing up, stepping laterally away from a pillar, or backing off an eave), reposition first.
        if (!plan.ShouldLaunchCurrentFrame &&
            allowReposition &&
            best.MotionMode != JumpMotionMode.RunFromCurrent &&
            (startDistFromMe >= 0.10f || (best.MotionMode == JumpMotionMode.RepositionRun && startDistFromMe >= 0.04f)))
        {
            var isPrecisionStart = best.MotionMode is JumpMotionMode.WalkWindup or JumpMotionMode.WalkPrepThenRun ||
                                   startDistFromMe < 0.90f;
            jumpRunUpTarget          = best.StartPos;
            latchedJumpAimTarget     = aimTarget;
            latchedRepositionMode    = best.MotionMode;
            jumpPhase                = isPrecisionStart ? JumpExecutionPhase.StandingApproach : JumpExecutionPhase.PrepareRunUp;
            jumpPhaseTimestamp       = now;
            jumpRunUpCount++;
            cachedLiveJumpPlan       = null;
            mustStopBlockedTimestamp = 0;
            DriveGroundTo(best.StartPos);
            UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, JumpControllerVisualState.Repositioning, $"移向候选起点 ({startDistFromMe:f2}m)", plan);
            return true;
        }

        // 4. Settling / SnapAngle alignment check toward the chosen corridor AimTarget.
        var targetSpan  = plan.Runway.TargetSupportMaxOffset - plan.Runway.TargetSupportMinOffset;
        var maxAlignRad = targetSpan <= 1.65f ? NARROW_JUMP_ALIGNMENT_MAX_RAD : JUMP_ALIGNMENT_MAX_RAD;
        var yawErrorRad = GetFacingErrorRad(steerDirXZ);
        var isAligned   = yawErrorRad <= maxAlignRad;

        if (jumpPhase == JumpExecutionPhase.StandingAim)
        {
            if (currentSpeed > STANDING_JUMP_MAX_SPEED || !isAligned)
            {
                if (Stopwatch.GetElapsedTime(jumpPhaseTimestamp, now).TotalSeconds < STANDING_JUMP_AIM_TIMEOUT_SECONDS)
                {
                    HoldAndFace(currentPos, steerDirXZ);
                    UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, JumpControllerVisualState.Turning, $"站定并对准朝向 ({aimYawErrDeg:f1}°)", plan);
                    return true;
                }
            }

            jumpPhase          = JumpExecutionPhase.RunAndLaunch;
            jumpPhaseTimestamp = now;
        }

        var canJump       = gameControl.CanJump();
        var cooldownReady = now >= nextJumpAllowedTimestamp;

        // 5. Launch on this exact frame when the discrete solver marks CurrentPos + CurrentSpeed optimal.
        if (plan.ShouldLaunchCurrentFrame)
        {
            mustStopBlockedTimestamp = 0;

            if (!isAligned || !cooldownReady || !canJump)
            {
                HoldAndFace(currentPos, steerDirXZ);
                var waitText = !isAligned ?
                                   $"单帧转向对齐中 ({aimYawErrDeg:f1}°)" :
                                   "等待跳跃冷却或客户端就绪";
                UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, !isAligned ? JumpControllerVisualState.Turning : JumpControllerVisualState.Waiting, waitText, plan);
                return true;
            }

            latchedJumpAimTarget = aimTarget;
            holdWalkDuringWindup = best.MotionMode == JumpMotionMode.WalkWindup;
            DriveGroundAndFace(aimTarget, steerDirXZ);
            movement.ForceWalk = holdWalkDuringWindup;
            UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, JumpControllerVisualState.Launching, $"起跳 ({best.MotionMode}, 落地余量 {best.LandingMargin:f2}m)", plan);
            LaunchJump(step, currentPos, best.MotionMode.ToString(), best.PredictedTravel);
            return true;
        }

        // 6. Pre-align from rest or brake before losing support at the platform edge.
        if (!isAligned && (currentSpeed <= STANDING_JUMP_MAX_SPEED || plan.MustStopBeforeEdge))
        {
            mustStopBlockedTimestamp = 0;
            HoldAndFace(currentPos, steerDirXZ);
            UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, JumpControllerVisualState.Turning, $"加速前朝向对齐 ({aimYawErrDeg:f1}°)", plan);
            return true;
        }

        if (plan.MustStopBeforeEdge)
        {
            HoldAndFace(currentPos, steerDirXZ);
            UpdateActiveJumpSnapshot(step, currentPos, aimYawErrDeg, JumpControllerVisualState.Blocked, "逼近前方支撑截止线，拦截前推", plan);

            if (mustStopBlockedTimestamp == 0)
                mustStopBlockedTimestamp = now;

            // Never pause stuck detection indefinitely if stationary and unable to advance or reposition.
            if (currentSpeed <= STANDING_JUMP_MAX_SPEED + 0.15f &&
                Stopwatch.GetElapsedTime(mustStopBlockedTimestamp, now).TotalSeconds >= 0.75d)
                return false;

            return true;
        }

        mustStopBlockedTimestamp = 0;

        // 7. Accelerate along the supported runway toward the press window.
        jumpPhase            = JumpExecutionPhase.RunAndLaunch;
        latchedJumpAimTarget = aimTarget;
        var forceWalkAccel = best.MotionMode == JumpMotionMode.WalkWindup ||
                             (best.MotionMode == JumpMotionMode.WalkPrepThenRun && currentSpeed <= STANDING_JUMP_MAX_SPEED);
        DriveGroundAndFace(aimTarget, steerDirXZ);
        movement.ForceWalk = forceWalkAccel;
        UpdateActiveJumpSnapshot
        (
            step,
            currentPos,
            aimYawErrDeg,
            JumpControllerVisualState.ApproachingWindow,
            $"沿支撑面推进 (距按跳 {MathF.Max(0f, best.PressOffset):f2}m, 需速 {best.RequiredPressSpeed:f2}m/s)",
            plan
        );
        return false;
    }

    private void ResetJumpState()
    {
        jumpPhase           = JumpExecutionPhase.None;
        jumpRunUpTarget     = null;
        jumpPhaseTimestamp  = 0;
        jumpLaunchTimestamp = 0;
        jumpRunUpCount      = 0;
        jumpFailCount       = 0;
        standingJumpTried          = false;
        standingJumpTriggerSpeed   = 0f;
        standingJumpExpectedTravel = 0f;
        standingJumpRetryCount     = 0;
        standingWalkPrepUsed       = false;
        awaitingWalkPrepFrame      = false;
        lastJumpUsedWalkPrep       = false;
        preferDirectStandingRetry  = false;
        standingTakeoffOverride    = null;
        runAndLaunchAlignLogged    = false;
        runAndLaunchTraceFrames    = 0;
        narrowJumpBlocked          = false;
        narrowJumpBlockedTimestamp = 0;
        narrowJumpBlockedPos       = default;
        narrowJumpBlockedDt        = 0f;
        narrowJumpBlockedReason    = string.Empty;

        holdWalkDuringWindup         = false;
        infeasibleJumpStableFrames   = 0;
        infeasibleJumpFirstTimestamp = 0;
        latchedRepositionMode        = JumpMotionMode.RunFromCurrent;
        latchedJumpAimTarget         = null;
        lastEvaluatedJumpPlan        = null;
        activeJumpPrediction         = null;
        cachedLiveJumpPlan           = null;
        mustStopBlockedTimestamp     = 0;

        movement.EnableFacingAlign = false;
        movement.ForceWalk         = false;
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
        Vector3        currentPos,
        Vector3        prevPos
    )
    {
        if (!gameControl.CanPlayerMove())
        {
            transferStepIndex = activeStepIndex;
            transferEngaged   = true;
            ResetHooks();
            gameControl.ResetAFKTime();
            return true;
        }

        // 若 CanPlayerMove 为 true 但步行输入钩子仍报告锁定，则保持钩子开启以持续观测解锁帧，仅停止输出位移避免来回开关钩子
        if (movement.Enabled &&
            !movement.NativeInputAllowed)
        {
            transferStepIndex          = activeStepIndex;
            transferEngaged            = true;
            gameControl.ClearWalkSnapAngle();
            movement.EnableFacingAlign = false;
            movement.ForceWalk         = false;
            movement.DesiredPosition   = currentPos;
            gameControl.ResetAFKTime();
            return true;
        }

        var isFinalStep = activePath != null && activeStepIndex >= activePath.Steps.Count - 1;
        var action      = WaypointProgressionMath.ResolveTransferDriveAction(step, currentPos, isFinalStep);

        if (action == TransferDriveAction.RepathFromExit)
        {
            // 若角色仍在高速滑行（例如飞线末尾未完全停稳），先等待一帧再重算，避免空中重算
            if (Vector3.DistanceSquared(currentPos, prevPos) > 0.45f * 0.45f)
            {
                ResetHooks();
                gameControl.ResetAFKTime();
                return true;
            }

            ResetHooks();
            TriggerRepath(currentPos, "位移结束后落点偏离预期出口，立即重算", false);
            return true;
        }

        var target = action == TransferDriveAction.MoveToEntry ?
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

        var progressTarget = step.Action is NavigationActionKind.Teleport or NavigationActionKind.ClientPath &&
                             Vector3.DistanceSquared(currentPos, step.End) >= Vector3.DistanceSquared(currentPos, step.Start) ?
                                 step.Start :
                                 step.End;
        var stepDistSq = Vector3.DistanceSquared(currentPos, progressTarget);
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
        gameControl.ClearWalkSnapAngle();
        movement.Enabled           = false;
        movement.EnableFacingAlign = false;
        movement.ForceWalk         = false;
    }
}
