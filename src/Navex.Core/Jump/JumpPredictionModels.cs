using System.Numerics;
using DotRecast.Detour;
using Navex.Core.World;

namespace Navex.Core.Jump;

public enum JumpCandidateFeasibility : byte
{
    Infeasible = 0,
    Marginal   = 1,
    Feasible   = 2
}

public enum JumpMotionMode : byte
{
    RunFromCurrent  = 0,
    RepositionRun   = 1,
    WalkWindup      = 2,
    WalkPrepThenRun = 3
}

public enum JumpControllerVisualState : byte
{
    Preview           = 0,
    Waiting           = 1,
    Turning           = 2,
    Repositioning     = 3,
    ApproachingWindow = 4,
    Launching         = 5,
    Airborne          = 6,
    LandingConfirm    = 7,
    Blocked           = 8
}

public readonly record struct JumpTakeoffPlanRequest
(
    Vector3              CurrentPos,
    Vector3              StepStart,
    Vector3              StepEnd,
    float                CurrentSpeed,
    float                MaxRunSpeed,
    float                RunAcceleration,
    float                FrameDeltaSeconds,
    IGroundSupportProbe? SupportProbe       = null,
    DtNavMesh?           GroundMesh         = null,
    bool                 AllowWalkMode      = true,
    bool                 DropsForwardAfter  = false,
    float                WalkMaxSpeed       = WorldCharacterPhysics.WALK_MOVE_SPEED,
    float                WalkAcceleration   = WorldCharacterPhysics.WALK_ACCELERATION,
    bool                 AllowReposition    = true,
    Vector3?             PreferredAimTarget = null
);

public sealed record JumpRunwayProfile
(
    Vector3                Origin,
    Vector3                AimTarget,
    Vector3                DirectionXZ,
    float                  BaseY,
    float                  CurrentDiscOverlap,
    bool                   IsCurrentSupported,
    float                  DistToTargetXZ,
    float                  BackSupportOffset,
    float                  ForwardSupportOffset,
    Vector3                BackSupportEnd,
    Vector3                ForwardSupportEnd,
    bool                   HasTargetSupport,
    float                  TargetSurfaceY,
    float                  TargetSupportMinOffset,
    float                  TargetSupportMaxOffset,
    float                  TargetCenterMinOffset,
    float                  TargetCenterMaxOffset,
    IReadOnlyList<Vector3> RunwayPoints,
    IReadOnlyList<Vector3> TargetSupportPoints
)
{
    public float TotalSupportedSpan =>
        ForwardSupportOffset - BackSupportOffset;

    public float ForwardCutoffDistanceToTarget =>
        MathF.Max(0f, DistToTargetXZ - ForwardSupportOffset);
}

public sealed record JumpTakeoffCandidate
(
    JumpCandidateFeasibility Feasibility,
    JumpMotionMode           MotionMode,
    float                    StartOffset,
    float                    PressOffset,
    float                    LiftoffOffset,
    Vector3                  StartPos,
    Vector3                  PressPos,
    Vector3                  LiftoffPos,
    float                    RequiredPressSpeed,
    float                    PredictedLiftoffSpeed,
    int                      AccelFrames,
    int                      WindupFrames,
    float                    WindupDisplacement,
    float                    PredictedTravel,
    float                    TravelNear,
    float                    TravelFar,
    Vector3                  PredictedLandingPos,
    Vector3                  LandingNearPos,
    Vector3                  LandingFarPos,
    float                    LiftoffSupportMargin,
    float                    LandingMargin,
    float                    Score,
    bool                     HasBodyClearance,
    string?                  RejectionReason,
    IReadOnlyList<Vector3>   TrajectorySphereCenters,
    bool                     HasComfortClearance = true,
    bool                     UsesBackstop        = false
);

public sealed record JumpTakeoffPlan
(
    JumpRunwayProfile     Runway,
    JumpTakeoffCandidate? BestCandidate,
    JumpTakeoffCandidate? DiagnosticCandidate,
    bool                  HasPressWindow,
    float                 PressWindowMinOffset,
    float                 PressWindowMaxOffset,
    Vector3               PressWindowMinPos,
    Vector3               PressWindowMaxPos,
    float?                UnconstrainedPressDistToTarget,
    Vector3?              UnconstrainedPressPos,
    bool                  ShouldLaunchCurrentFrame,
    bool                  MustStopBeforeEdge,
    float                 CurrentSpeed,
    float                 FrameDeltaSeconds,
    string                FailureReason
)
{
    public bool HasFeasibleCandidate =>
        BestCandidate != null;

    public JumpCandidateFeasibility OverallFeasibility =>
        BestCandidate?.Feasibility ?? JumpCandidateFeasibility.Infeasible;
}

public sealed record JumpPredictionSnapshot
(
    JumpTakeoffPlan           Plan,
    JumpControllerVisualState VisualState,
    Vector3                   PlayerFootPos,
    Vector3                   StepStart,
    Vector3                   StepEnd,
    int                       StepIndex,
    float                     CurrentSpeed,
    float                     FrameDeltaSeconds,
    float                     YawErrorDegrees,
    string                    StatusDetail
);
