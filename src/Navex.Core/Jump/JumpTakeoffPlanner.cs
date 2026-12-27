using System.Numerics;
using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Extensions;
using Navex.Core.World;

namespace Navex.Core.Jump;

/// <summary>
///     Discrete ground-supported jump takeoff window planner and 2D corridor trajectory simulator.
/// </summary>
public static class JumpTakeoffPlanner
{
    private const int   AIR_SEGMENTS                = 8;
    private const int   BOUNDARY_REFINE_STEPS       = 5;
    private const int   BACK_BOUNDARY_REFINE_STEPS  = 3;
    private const float RUNWAY_COARSE_STEP          = 0.14f;
    private const float TARGET_COARSE_STEP          = 0.14f;
    private const float EAVE_ESCAPE_STEP            = 0.06f;
    private const float MAX_FORWARD_SCAN_DIST       = 6.0f;
    private const float MAX_BACKWARD_SCAN_DIST      = 5.5f;
    private const float TARGET_BACK_SCAN_DIST       = 1.25f;
    private const float TARGET_FORWARD_SCAN_DIST    = 2.50f;
    private const float START_CANDIDATE_STEP        = 0.08f;
    private const float ALT_START_CANDIDATE_STEP    = 0.16f;
    private const float MAX_ACCEL_SIM_SECONDS       = 1.35f;
    private const float FEASIBLE_LIFTOFF_MIN_MARGIN = 0.04f;
    private const float MARGINAL_LIFTOFF_MIN_MARGIN = 0.004f;
    private const float FEASIBLE_LANDING_MIN_MARGIN = 0.04f;
    private const float MARGINAL_LANDING_MIN_MARGIN = 0.003f;
    private const float EDGE_STOP_SAFETY_BUFFER     = 0.06f;
    private const float REPOSITION_MIN_OFFSET       = 0.10f;
    private const float REPOSITION_SCORE_HYSTERESIS = 1.10f;
    private const float COMFORT_CLEARANCE_EXTRA_RAD = 0.045f;

    private static readonly float MinWalkableNormalY =
        MathF.Cos(WorldCharacterPhysics.MAX_WALKABLE_SLOPE_DEG * (MathF.PI / 180f));

    private static readonly float[] LateralAimStepDeltas =
    [
        0.22f,
        0.22f,
        0.24f,
        0.24f
    ];

    private static readonly float[] AnchorSearchOffsets =
    [
        0f,
        -0.14f, +0.14f,
        -0.28f, +0.28f,
        -0.42f, +0.42f,
        -0.56f, +0.56f,
        -0.70f, +0.70f
    ];

    private static readonly DtQueryDefaultFilter NavFilter = new
    (
        (int)(NavmeshPolyFlags.Ground | NavmeshPolyFlags.Water),
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    public static JumpTakeoffPlan Evaluate
    (
        in JumpTakeoffPlanRequest request
    )
    {
        var rawProbe = request.SupportProbe is { IsAvailable: true } activeProbe ?
                           activeProbe :
                           new NavmeshGroundSupportProbe(request.GroundMesh);
        var probe   = new ScopedSupportProbeCache(rawProbe);
        var dt      = Math.Clamp(request.FrameDeltaSeconds, 1f / 240f, 0.25f);
        var moveDt  = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var maxRunV = MathF.Max(0.5f, request.MaxRunSpeed);
        var runAcc  = MathF.Max(0.5f, request.RunAcceleration);
        var curV    = Math.Clamp(request.CurrentSpeed, 0f, maxRunV);

        // 0. Fast single-corridor path when the executor has already latched a corridor AimTarget
        //    (e.g. during active RunAndLaunch or StandingAim after arriving at StartPos).
        //    Avoids re-scanning up to 15 2D corridors every frame while accelerating toward the press window.
        JumpTakeoffPlan? latchedPlan     = null;
        var              latchedIsDirect = false;

        if (request.PreferredAimTarget is { } preferredAim)
        {
            latchedIsDirect = ((preferredAim - request.StepEnd) with { Y = 0f }).LengthSquared() <= 0.02f * 0.02f;
            var prefTarget = latchedIsDirect ? request.StepEnd : preferredAim;
            var prefPlan = EvaluateCorridor
            (
                request,
                probe,
                originPos: request.CurrentPos,
                aimTarget: prefTarget,
                curV,
                maxRunV,
                runAcc,
                dt,
                moveDt,
                requiresPreWalk: false,
                corridorPenalty: 0f,
                startCandidateStep: START_CANDIDATE_STEP
            );

            if (!prefPlan.Runway.IsCurrentSupported)
                return prefPlan;

            if (prefPlan.BestCandidate is { } prefBest &&
                (prefBest.MotionMode != JumpMotionMode.RepositionRun || !request.AllowReposition))
                return prefPlan;

            latchedPlan = prefPlan;
        }

        // 1. Primary corridor: CurrentPos -> StepEnd.
        var primaryPlan = latchedIsDirect && latchedPlan != null ?
                              latchedPlan :
                              EvaluateCorridor
                              (
                                  request,
                                  probe,
                                  originPos: request.CurrentPos,
                                  aimTarget: request.StepEnd,
                                  curV,
                                  maxRunV,
                                  runAcc,
                                  dt,
                                  moveDt,
                                  requiresPreWalk: false,
                                  corridorPenalty: 0f,
                                  startCandidateStep: START_CANDIDATE_STEP
                              );

        if (!primaryPlan.Runway.IsCurrentSupported)
            return primaryPlan;

        // Fast path: direct line already has a comfortable, pillar-clear Feasible trajectory.
        if (IsComfortableFeasible(primaryPlan))
            return primaryPlan;

        // 2. Staged 2D Corridor Search:
        //    Stage A: test lateral aim shifts on the target platform directly from CurrentPos.
        var baseDir = ResolveDirectionXZ(request.CurrentPos, request.StepEnd, request.StepStart);
        var perpXZ  = new Vector3(-baseDir.Z, 0f, baseDir.X);

        var refTargetY = primaryPlan.Runway.HasTargetSupport ?
                             primaryPlan.Runway.TargetSurfaceY :
                             request.StepEnd.Y;

        var bestPlan = latchedPlan != null && !latchedIsDirect && IsBetterPlan(latchedPlan, primaryPlan) ?
                           latchedPlan :
                           primaryPlan;
        var                  primaryDiagErr = primaryPlan.DiagnosticCandidate != null ?
                                                  ComputeDiagnosticError(primaryPlan.DiagnosticCandidate) :
                                                  float.PositiveInfinity;
        Vector3?             bestNegAim     = null;
        var                  bestNegPen     = 0f;
        var                  bestNegDiagErr = float.PositiveInfinity;
        var                  prevNegDiagErr = primaryDiagErr;
        var                  negHasFeasible = false;
        Vector3?             bestPosAim     = null;
        var                  bestPosPen     = 0f;
        var                  bestPosDiagErr = float.PositiveInfinity;
        var                  prevPosDiagErr = primaryDiagErr;
        var                  posHasFeasible = false;
        Vector3?             bestShiftedAim = null;
        var                  bestShiftedPen = 0f;
        var                  negSideOpen    = true;
        var                  posSideOpen    = true;
        var                  negCursor      = request.StepEnd with { Y = refTargetY };
        var                  posCursor      = request.StepEnd with { Y = refTargetY };
        var                  negLatProj     = 0f;
        var                  posLatProj     = 0f;
        ReadOnlySpan<float>  lateralSigns   = [-1f, +1f];

        for (var stepIdx = 0; stepIdx < LateralAimStepDeltas.Length; ++stepIdx)
        {
            var stepDelta = LateralAimStepDeltas[stepIdx];

            foreach (var sign in lateralSigns)
            {
                if (sign < 0f ? !negSideOpen : !posSideOpen)
                    continue;

                var prevCursor  = sign < 0f ? negCursor  : posCursor;
                var prevLatProj = sign < 0f ? negLatProj : posLatProj;
                var candAim     = prevCursor + (perpXZ * (stepDelta * sign));
                var sample      = probe.ProbeFootSupport(candAim, 0.55f, 0.45f);

                if (!sample.IsSupported || MathF.Abs(sample.GroundY - refTargetY) > 0.35f)
                {
                    if (sign < 0f)
                        negSideOpen = false;
                    else
                        posSideOpen = false;

                    continue;
                }

                Vector3 aimPos;
                float   currLatProj;

                if (sample.IsCenterOnSurface)
                {
                    aimPos      = new(candAim.X, sample.GroundY, candAim.Z);
                    currLatProj = Vector3.Dot((aimPos - request.StepEnd) with { Y = 0f }, perpXZ) * sign;
                }
                else
                {
                    // Surface-guided ridge tracking: if perpXZ drifted off the front/back edge of an angled beam
                    // while the beam itself continues laterally, pull the aim cursor back onto ContactPoint so
                    // subsequent steps follow the actual physical beam axis instead of drifting into empty air.
                    var contact        = sample.ContactPoint;
                    var contactLatProj = Vector3.Dot((contact - request.StepEnd) with { Y = 0f }, perpXZ) * sign;

                    if (contactLatProj > prevLatProj + 0.06f)
                    {
                        var inwardXZ = (prevCursor - contact) with { Y = 0f };
                        var nudgeXZ  = inwardXZ.LengthSquared() > 1e-4f ?
                                           Vector3.Normalize(inwardXZ) * 0.05f :
                                           Vector3.Zero;
                        var guided   = new Vector3(contact.X + nudgeXZ.X, sample.GroundY, contact.Z + nudgeXZ.Z);
                        var gSample  = probe.ProbeFootSupport(guided, 0.45f, 0.45f);
                        aimPos       = gSample.IsSupported && MathF.Abs(gSample.GroundY - refTargetY) <= 0.35f ?
                                           new(guided.X, gSample.GroundY, guided.Z) :
                                           new(contact.X, sample.GroundY, contact.Z);
                        currLatProj  = Vector3.Dot((aimPos - request.StepEnd) with { Y = 0f }, perpXZ) * sign;
                    }
                    else
                    {
                        // Reached the true lateral end-cap of the target surface: allow one foot-disc overhang check, then stop marching.
                        if (sign < 0f)
                            negSideOpen = false;
                        else
                            posSideOpen = false;

                        if (sample.DiscOverlap < 0.12f || prevLatProj >= 0.40f)
                            continue;

                        aimPos      = new(candAim.X, sample.GroundY, candAim.Z);
                        currLatProj = Vector3.Dot((aimPos - request.StepEnd) with { Y = 0f }, perpXZ) * sign;
                    }
                }

                // Verify continuous target surface connectivity from the previous cursor so wide lateral steps
                // never bridge an empty gap onto a separate disconnected platform.
                if (stepIdx >= 1)
                {
                    var midPt = new Vector3
                    (
                        (prevCursor.X + aimPos.X) * 0.5f,
                        refTargetY,
                        (prevCursor.Z + aimPos.Z) * 0.5f
                    );
                    var midSample = probe.ProbeFootSupport(midPt, 0.45f, 0.45f, footRadius: 0.32f);

                    if (!midSample.IsSupported || MathF.Abs(midSample.GroundY - refTargetY) > 0.35f)
                    {
                        if (sign < 0f)
                            negSideOpen = false;
                        else
                            posSideOpen = false;

                        continue;
                    }
                }

                var aimPen = MathF.Max(0.04f, currLatProj) * 0.18f;

                if (sign < 0f)
                {
                    negCursor  = aimPos;
                    negLatProj = currLatProj;
                }
                else
                {
                    posCursor  = aimPos;
                    posLatProj = currLatProj;
                }

                var altAimPlan = EvaluateCorridor
                (
                    request,
                    probe,
                    request.CurrentPos,
                    aimPos,
                    curV,
                    maxRunV,
                    runAcc,
                    dt,
                    moveDt,
                    requiresPreWalk: false,
                    corridorPenalty: aimPen,
                    startCandidateStep: ALT_START_CANDIDATE_STEP
                );

                var diagErr     = altAimPlan.DiagnosticCandidate != null ?
                                      ComputeDiagnosticError(altAimPlan.DiagnosticCandidate) :
                                      float.PositiveInfinity;
                var prevSideErr = sign < 0f ? prevNegDiagErr : prevPosDiagErr;

                if (sign < 0f)
                    prevNegDiagErr = diagErr;
                else
                    prevPosDiagErr = diagErr;

                if (stepIdx >= 1                                                  &&
                    altAimPlan.BestCandidate == null                              &&
                    primaryPlan.DiagnosticCandidate is { HasBodyClearance: true } &&
                    altAimPlan.DiagnosticCandidate  is { HasBodyClearance: true } &&
                    diagErr > 0.30f                                               &&
                    diagErr >= prevSideErr + 0.005f)
                {
                    if (sign < 0f)
                        negSideOpen = false;
                    else
                        posSideOpen = false;
                }

                if (sign < 0f)
                {
                    if (altAimPlan.BestCandidate != null)
                    {
                        if (!negHasFeasible || diagErr < bestNegDiagErr)
                        {
                            bestNegAim     = aimPos;
                            bestNegPen     = aimPen;
                            negHasFeasible = true;
                        }
                    }
                    else if (!negHasFeasible && (bestNegAim == null || diagErr < bestNegDiagErr))
                    {
                        bestNegAim     = aimPos;
                        bestNegPen     = aimPen;
                        bestNegDiagErr = diagErr;
                    }
                }
                else
                {
                    if (altAimPlan.BestCandidate != null)
                    {
                        if (!posHasFeasible || diagErr < bestPosDiagErr)
                        {
                            bestPosAim     = aimPos;
                            bestPosPen     = aimPen;
                            posHasFeasible = true;
                        }
                    }
                    else if (!posHasFeasible && (bestPosAim == null || diagErr < bestPosDiagErr))
                    {
                        bestPosAim     = aimPos;
                        bestPosPen     = aimPen;
                        bestPosDiagErr = diagErr;
                    }
                }

                if (IsBetterPlan(altAimPlan, bestPlan))
                {
                    bestPlan       = altAimPlan;
                    bestShiftedAim = aimPos;
                    bestShiftedPen = aimPen;

                    if (sign < 0f)
                    {
                        bestNegAim     = aimPos;
                        bestNegPen     = aimPen;
                        negHasFeasible = true;
                    }
                    else
                    {
                        bestPosAim     = aimPos;
                        bestPosPen     = aimPen;
                        posHasFeasible = true;
                    }

                    if (IsComfortableFeasible(bestPlan))
                        return bestPlan;
                }
            }
        }

        if (!request.AllowReposition)
            return bestPlan;

        // Stage B: test StepStart + up to 1 left and 1 right lateral origin on the takeoff platform,
        // paired only with StepEnd and the same-side lateral aim (never cross-diagonal through a center obstacle).
        var toStepStartXZ = ((request.StepStart - request.CurrentPos) with { Y = 0f }).Length();

        if (toStepStartXZ >= 0.12f &&
            toStepStartXZ <= 2.60f &&
            TryWalkContinuouslyOnPlatform(probe, request.CurrentPos, request.StepStart, out var stepStartGround))
        {
            var startPen = MathF.Min(0.45f, toStepStartXZ * 0.22f);

            if (TryEvaluateStageBCorridor(request, probe, stepStartGround, request.StepEnd, startPen, maxRunV, runAcc, dt, moveDt, ref bestPlan))
                return bestPlan;

            Vector3? secondaryAim;
            float    secondaryPen;

            if (bestShiftedAim != null)
            {
                secondaryAim = bestShiftedAim;
                secondaryPen = bestShiftedPen;
            }
            else if (bestPosAim != null && (bestNegAim == null || bestPosDiagErr <= bestNegDiagErr))
            {
                secondaryAim = bestPosAim;
                secondaryPen = bestPosPen;
            }
            else
            {
                secondaryAim = bestNegAim;
                secondaryPen = bestNegPen;
            }

            if (secondaryAim is { } shifted &&
                TryEvaluateStageBCorridor(request, probe, stepStartGround, shifted, startPen + secondaryPen, maxRunV, runAcc, dt, moveDt, ref bestPlan))
                return bestPlan;
        }

        foreach (var sign in lateralSigns)
        {
            Vector3 origGround;
            float   latDist;

            if (TryWalkContinuouslyOnPlatform(probe, request.CurrentPos, request.CurrentPos + (perpXZ * (0.44f * sign)), out origGround))
            {
                latDist = 0.44f;
            }
            else if (TryWalkContinuouslyOnPlatform(probe, request.CurrentPos, request.CurrentPos + (perpXZ * (0.30f * sign)), out origGround))
            {
                latDist = 0.30f;
            }
            else if (TryWalkContinuouslyOnPlatform(probe, request.CurrentPos, request.CurrentPos + (perpXZ * (0.18f * sign)), out origGround))
            {
                latDist = 0.18f;
            }
            else
            {
                continue;
            }

            var origPen = latDist * 0.30f;

            if (TryEvaluateStageBCorridor(request, probe, origGround, request.StepEnd, origPen, maxRunV, runAcc, dt, moveDt, ref bestPlan))
                return bestPlan;

            var sameSideAim = sign < 0f ? bestNegAim : bestPosAim;
            var sameSidePen = sign < 0f ? bestNegPen : bestPosPen;

            if (sameSideAim is { } sideAim &&
                TryEvaluateStageBCorridor(request, probe, origGround, sideAim, origPen + sameSidePen, maxRunV, runAcc, dt, moveDt, ref bestPlan))
                return bestPlan;
        }

        return bestPlan;
    }

    private static bool TryEvaluateStageBCorridor
    (
        in JumpTakeoffPlanRequest request,
        IGroundSupportProbe       probe,
        Vector3                   origPos,
        Vector3                   aimPos,
        float                     corridorPenalty,
        float                     maxRunV,
        float                     runAcc,
        float                     dt,
        float                     moveDt,
        ref JumpTakeoffPlan       bestPlan
    )
    {
        var altPlan = EvaluateCorridor
        (
            request,
            probe,
            origPos,
            aimPos,
            curV: 0f,
            maxRunV,
            runAcc,
            dt,
            moveDt,
            requiresPreWalk: true,
            corridorPenalty,
            startCandidateStep: ALT_START_CANDIDATE_STEP
        );

        if (IsBetterPlan(altPlan, bestPlan))
        {
            bestPlan = altPlan;

            if (IsComfortableFeasible(bestPlan))
                return true;
        }

        return false;
    }

    private static bool IsComfortableFeasible
    (
        JumpTakeoffPlan plan
    ) =>
        plan.BestCandidate is
        {
            Feasibility: JumpCandidateFeasibility.Feasible,
            HasComfortClearance: true,
            LiftoffSupportMargin: >= 0.05f,
            LandingMargin: >= 0.05f
        };

    private static bool IsBetterPlan
    (
        JumpTakeoffPlan candidate,
        JumpTakeoffPlan current
    )
    {
        if (candidate.BestCandidate == null)
            return false;

        if (current.BestCandidate == null)
            return true;

        var cand = candidate.BestCandidate;
        var curr = current.BestCandidate;

        if (cand.Feasibility != curr.Feasibility)
            return cand.Feasibility > curr.Feasibility;

        if (cand.HasComfortClearance != curr.HasComfortClearance)
            return cand.HasComfortClearance;

        return cand.Score > curr.Score + 0.15f;
    }

    private readonly record struct ArcCacheKey
    (
        short PressBin,
        short LiftoffBin,
        short SpeedBin
    )
    {
        public static ArcCacheKey From(float pressOffset, float liftoffOffset, float effectiveAirSpeed) =>
            new
            (
                (short)Math.Clamp((int)MathF.Round(pressOffset       * 64f), short.MinValue, short.MaxValue),
                (short)Math.Clamp((int)MathF.Round(liftoffOffset     * 64f), short.MinValue, short.MaxValue),
                (short)Math.Clamp((int)MathF.Round(effectiveAirSpeed * 20f), short.MinValue, short.MaxValue)
            );
    }

    private readonly record struct CachedArcClearance
    (
        bool IsClear,
        bool HasComfort
    );

    /// <summary>
    ///     Exact 3D triangle-inequality obstacle certificate: when a probe sphere of radius <c>0.50m - Slack</c> hits a
    ///     non-backstop obstacle at <see cref="BlockedFootPoint" />, any trajectory polyline in the same corridor passing within
    ///     3D distance <c>Slack</c> of <see cref="BlockedFootPoint" /> is mathematically guaranteed to intersect that obstacle.
    /// </summary>
    private readonly record struct BlockedPointCertificate
    (
        int     HintSegmentIndex,
        Vector3 BlockedFootPoint,
        float   MaxDistanceSq,
        float   MaxAllowedLandingY
    );

    private readonly record struct ArithmeticPressSpec
    (
        JumpMotionMode           Mode,
        float                    StartOffset,
        float                    PressOffset,
        float                    LiftoffOffset,
        Vector3                  StartPos,
        Vector3                  PressPos,
        Vector3                  LiftoffPos,
        float                    PressSpeed,
        float                    LiftoffSpeed,
        float                    EffectiveAirSpeed,
        int                      AccelFrames,
        int                      WindupFrames,
        float                    TotalWindupRoll,
        float                    FallTime,
        float                    MaxAllowedLandingY,
        float                    TravelNom,
        float                    TravelNear,
        float                    TravelFar,
        float                    LandOffsetNom,
        float                    LiftoffMargin,
        float                    LandMarginNom,
        float                    LandMarginJitter,
        Vector3                  LandPos,
        Vector3                  LandNearPos,
        Vector3                  LandFarPos,
        JumpCandidateFeasibility OptimisticFeasibility,
        bool                     OptimisticComfort,
        float                    OptimisticScore
    );

    private static JumpTakeoffPlan EvaluateCorridor
    (
        in JumpTakeoffPlanRequest request,
        IGroundSupportProbe       probe,
        Vector3                   originPos,
        Vector3                   aimTarget,
        float                     curV,
        float                     maxRunV,
        float                     runAcc,
        float                     dt,
        float                     moveDt,
        bool                      requiresPreWalk,
        float                     corridorPenalty,
        float                     startCandidateStep
    )
    {
        var toAimXZ     = (aimTarget - originPos) with { Y = 0f };
        var distToAimXZ = toAimXZ.Length();
        var dirXZ       = ResolveDirectionXZ(originPos, aimTarget, request.StepStart);

        var runway = BuildRunwayProfile(request, probe, originPos, aimTarget, dirXZ, distToAimXZ);

        var unconstrainedPressDist = ComputeUnconstrainedPressDist(runway, maxRunV, runAcc, dt);
        Vector3? unconstrainedPressPos = unconstrainedPressDist is { } reqDist ?
                                             new Vector3
                                             (
                                                 aimTarget.X - (dirXZ.X * reqDist),
                                                 runway.BaseY,
                                                 aimTarget.Z - (dirXZ.Z * reqDist)
                                             ) :
                                             null;

        if (!runway.IsCurrentSupported)
        {
            return new
            (
                runway,
                null,
                null,
                false,
                0f,
                0f,
                runway.Origin,
                runway.Origin,
                unconstrainedPressDist,
                unconstrainedPressPos,
                false,
                true,
                curV,
                dt,
                "当前位置脚底未检测到有效地面支撑"
            );
        }

        if (!runway.HasTargetSupport)
        {
            var diagNoTarget = BuildBestEffortDiagnosticCandidate(runway, curV, maxRunV, runAcc, dt, "落点附近未检测到目标支撑面");
            return new
            (
                runway,
                null,
                diagNoTarget,
                false,
                0f,
                0f,
                runway.Origin,
                runway.Origin,
                unconstrainedPressDist,
                unconstrainedPressPos,
                false,
                true,
                curV,
                dt,
                "落点附近未检测到目标支撑面"
            );
        }

        JumpTakeoffCandidate? bestFromCurrent     = null;
        JumpTakeoffCandidate? bestReposition      = null;
        JumpTakeoffCandidate? bestImmediate       = null;
        JumpTakeoffCandidate? bestForwardNext     = null;
        JumpTakeoffCandidate? bestDiagnostic      = null;
        var                   bestDiagnosticError = float.PositiveInfinity;

        var arcCache                 = new Dictionary<ArcCacheKey, CachedArcClearance>(32);
        var testedParabolaBuckets    = new HashSet<int>(32);
        var hotBlockedSegment        = 0;
        var validForwardPressOffsets = requiresPreWalk ? null : new List<float>(12);
        var pendingRepositionSpecs   = new List<ArithmeticPressSpec>(48);
        var isAltCorridor            = corridorPenalty > 1e-4f;

        // Phase 1: When evaluating live from CurrentPos (!requiresPreWalk), evaluate StartOffset = 0 directly
        // so validForwardPressOffsets, bestImmediate, and bestForwardNext remain exact across all frames.
        if (!requiresPreWalk)
        {
            EvaluateDirectCurrentSeries
            (
                runway,
                probe,
                request,
                arcCache,
                isAltCorridor ? testedParabolaBuckets : null,
                ref hotBlockedSegment,
                initialSpeed: curV,
                corridorPenalty,
                dt,
                moveDt,
                maxRunV,
                runAcc,
                ref bestFromCurrent,
                ref bestImmediate,
                ref bestForwardNext,
                ref bestDiagnostic,
                ref bestDiagnosticError,
                validForwardPressOffsets!
            );
        }
        else
        {
            // For Stage B pre-walk corridors, StartOffset = 0 also has curV = 0 and only seeks the single best candidate.
            CollectArithmeticSeries
            (
                runway,
                request,
                startOffset: 0f,
                initialSpeed: 0f,
                requiresPreWalk: true,
                corridorPenalty,
                dt,
                moveDt,
                maxRunV,
                runAcc,
                bestFromCurrent: null,
                pendingRepositionSpecs,
                ref bestDiagnostic,
                ref bestDiagnosticError
            );
        }

        // Phase 2: Pure-arithmetic collection + branch-and-bound sorted evaluation for repositioned starts.
        if (request.AllowReposition || requiresPreWalk)
        {
            var minStart = runway.BackSupportOffset;
            var maxStart = runway.ForwardSupportOffset;

            if (maxStart - minStart > 0.08f)
            {
                minStart += 0.03f;
                maxStart -= 0.03f;
            }

            for (var sStart = minStart; sStart <= maxStart + 1e-4f; sStart += startCandidateStep)
            {
                var clampedStart = Math.Clamp(sStart, minStart, maxStart);

                if (!requiresPreWalk && MathF.Abs(clampedStart) < REPOSITION_MIN_OFFSET && curV <= 0.15f)
                    continue;

                if (requiresPreWalk)
                {
                    if (MathF.Abs(clampedStart) < 0.04f)
                        continue;

                    var startPosCand = SampleRunwayPoint(runway, clampedStart);

                    if (((startPosCand - request.CurrentPos) with { Y = 0f }).LengthSquared() < 0.08f * 0.08f)
                        continue;
                }

                CollectArithmeticSeries
                (
                    runway,
                    request,
                    startOffset: clampedStart,
                    initialSpeed: 0f,
                    requiresPreWalk,
                    corridorPenalty,
                    dt,
                    moveDt,
                    maxRunV,
                    runAcc,
                    bestFromCurrent,
                    pendingRepositionSpecs,
                    ref bestDiagnostic,
                    ref bestDiagnosticError
                );
            }
        }

        if (pendingRepositionSpecs.Count > 0)
        {
            pendingRepositionSpecs.Sort(static (a, b) => CompareOptimisticSpecs(in b, in a));
            var liftoffScale         = isAltCorridor ? 9.0f : 16.67f;
            var speedScale           = isAltCorridor ? 2.5f : 4.0f;
            var nonComfortFeasibleCt = bestFromCurrent is { Feasibility: JumpCandidateFeasibility.Feasible, HasComfortClearance: false } ? 1 : 0;

            for (var i = 0; i < pendingRepositionSpecs.Count; ++i)
            {
                var rawSpec = pendingRepositionSpecs[i];
                var spec    = nonComfortFeasibleCt >= 2 && rawSpec.OptimisticComfort ?
                                  rawSpec with { OptimisticComfort = false, OptimisticScore = rawSpec.OptimisticScore - 1.35f } :
                                  rawSpec;

                // Branch-and-bound stop against bestReposition: sorted in decreasing optimistic order.
                if (bestReposition != null &&
                    !CanOptimisticBeatReposition(in spec, bestReposition))
                    break;

                if (!CanOptimisticBeatCurrent(in spec, bestFromCurrent, requiresPreWalk))
                    continue;

                var liftoffCell = (int)MathF.Round(spec.LiftoffOffset     * liftoffScale);
                var speedCell   = (int)MathF.Round(spec.EffectiveAirSpeed * speedScale);
                var modeBand    = spec.LandMarginNom < MARGINAL_LANDING_MIN_MARGIN ? 1 : 0;
                var bucketHash  = HashCode.Combine(liftoffCell, speedCell, modeBand);

                if (!testedParabolaBuckets.Add(bucketHash))
                    continue;

                var evaluated = MaterializeCandidateWith3DClearance(runway, probe, arcCache, ref hotBlockedSegment, in spec, corridorPenalty);

                if (evaluated.Feasibility != JumpCandidateFeasibility.Infeasible)
                {
                    if (evaluated is { Feasibility: JumpCandidateFeasibility.Feasible, HasComfortClearance: false })
                        nonComfortFeasibleCt++;

                    if (bestReposition == null || IsBetterCandidateWithinCorridor(evaluated, bestReposition))
                        bestReposition = evaluated;
                }
                else
                {
                    var diagError = ComputeDiagnosticError(evaluated);

                    if (diagError < bestDiagnosticError)
                    {
                        bestDiagnosticError = diagError;
                        bestDiagnostic      = evaluated;
                    }
                }
            }
        }

        var best = bestFromCurrent;

        if (bestReposition != null)
        {
            if (best == null                                                      ||
                bestReposition.Feasibility > best.Feasibility                     ||
                (bestReposition.HasComfortClearance && !best.HasComfortClearance) ||
                ((requiresPreWalk || MathF.Abs(bestReposition.StartOffset) >= REPOSITION_MIN_OFFSET) &&
                 bestReposition.Score > best.Score + REPOSITION_SCORE_HYSTERESIS))
            {
                best = bestReposition;
            }
        }

        if (requiresPreWalk && best is { MotionMode: JumpMotionMode.RunFromCurrent })
            best = best with { MotionMode = JumpMotionMode.RepositionRun };

        // Determine immediate-launch decision on the current frame.
        var shouldLaunchNow = false;

        if (!requiresPreWalk && bestImmediate != null)
        {
            var bestStrictlyBetterTier = best != null &&
                                         (best.Feasibility > bestImmediate.Feasibility ||
                                          (best.HasComfortClearance && !bestImmediate.HasComfortClearance));
            var preferRepositionOverImmediate = best != null &&
                                                MathF.Abs(best.StartOffset) >= REPOSITION_MIN_OFFSET &&
                                                best.Score > bestImmediate.Score + 1.25f;
            var preferOtherModeFromCurrent = best != null &&
                                             MathF.Abs(best.StartOffset) < REPOSITION_MIN_OFFSET &&
                                             best.MotionMode != bestImmediate.MotionMode &&
                                             best.Score > bestImmediate.Score + 0.50f;

            if (bestStrictlyBetterTier || preferRepositionOverImmediate || preferOtherModeFromCurrent)
            {
                shouldLaunchNow = false;
            }
            else if (bestForwardNext == null)
            {
                shouldLaunchNow = true;
            }
            else
            {
                shouldLaunchNow = bestImmediate.Feasibility > bestForwardNext.Feasibility ||
                                  (bestImmediate.HasComfortClearance && !bestForwardNext.HasComfortClearance) ||
                                  bestImmediate.Score >= bestForwardNext.Score - 0.02f;
            }
        }

        // Critical invariant: whenever ShouldLaunchCurrentFrame is true, BestCandidate MUST equal
        // the exact frame-0 candidate being executed so MotionMode (Run vs WalkWindup) and PredictedTravel match.
        if (shouldLaunchNow)
            best = bestImmediate;

        var hasPressWindow = false;
        var pressMin       = 0f;
        var pressMax       = 0f;

        if (best != null)
        {
            hasPressWindow = true;

            if (!requiresPreWalk && best.MotionMode == JumpMotionMode.RunFromCurrent && validForwardPressOffsets is { Count: > 0 })
            {
                pressMin = validForwardPressOffsets[0];
                pressMax = validForwardPressOffsets[^1];

                for (var i = 1; i < validForwardPressOffsets.Count; ++i)
                {
                    pressMin = MathF.Min(pressMin, validForwardPressOffsets[i]);
                    pressMax = MathF.Max(pressMax, validForwardPressOffsets[i]);
                }
            }
            else
            {
                pressMin = MathF.Max(runway.BackSupportOffset, best.PressOffset - 0.06f);
                pressMax = MathF.Min(runway.ForwardSupportOffset, best.PressOffset + 0.06f);
            }
        }

        var useWalkNextStep = best is { MotionMode: JumpMotionMode.WalkWindup } ||
                              (best is { MotionMode: JumpMotionMode.WalkPrepThenRun } && curV <= 0.20f);
        var nextAccel       = useWalkNextStep ? MathF.Max(0.5f, request.WalkAcceleration) : runAcc;
        var nextCap         = useWalkNextStep ? MathF.Max(0.5f, request.WalkMaxSpeed) : maxRunV;
        var nextStepSpeed   = MathF.Min(nextCap, curV + (nextAccel * dt));
        var nextStepMove    = nextStepSpeed * moveDt;
        var edgeStopBuffer  = best != null && !requiresPreWalk && best.StartOffset > -REPOSITION_MIN_OFFSET && best.PressOffset >= 0f ?
                                  MARGINAL_LIFTOFF_MIN_MARGIN :
                                  EDGE_STOP_SAFETY_BUFFER;
        var mustStop = !shouldLaunchNow &&
                       (requiresPreWalk ||
                        best == null ||
                        best.StartOffset <= -REPOSITION_MIN_OFFSET ||
                        nextStepMove >= runway.ForwardSupportOffset - edgeStopBuffer ||
                        (best.MotionMode == JumpMotionMode.RunFromCurrent && best.PressOffset < -0.04f));

        var failureReason = string.Empty;

        if (best == null)
        {
            failureReason = BuildInfeasibleSummary(runway, bestDiagnostic, unconstrainedPressDist);
            bestDiagnostic ??= BuildBestEffortDiagnosticCandidate(runway, curV, maxRunV, runAcc, dt, failureReason);
        }

        return new
        (
            runway,
            best,
            best == null ? bestDiagnostic : null,
            hasPressWindow,
            pressMin,
            pressMax,
            SampleRunwayPoint(runway, pressMin),
            SampleRunwayPoint(runway, pressMax),
            unconstrainedPressDist,
            unconstrainedPressPos,
            shouldLaunchNow,
            mustStop,
            request.CurrentSpeed,
            dt,
            failureReason
        );
    }

    private static int CompareOptimisticSpecs
    (
        in ArithmeticPressSpec a,
        in ArithmeticPressSpec b
    )
    {
        var feasCmp = a.OptimisticFeasibility.CompareTo(b.OptimisticFeasibility);

        if (feasCmp != 0)
            return feasCmp;

        var comfCmp = a.OptimisticComfort.CompareTo(b.OptimisticComfort);

        if (comfCmp != 0)
            return comfCmp;

        return a.OptimisticScore.CompareTo(b.OptimisticScore);
    }

    private static bool CanOptimisticBeatReposition
    (
        in ArithmeticPressSpec spec,
        JumpTakeoffCandidate   bestReposition
    )
    {
        if (spec.OptimisticFeasibility != bestReposition.Feasibility)
            return spec.OptimisticFeasibility > bestReposition.Feasibility;

        if (spec.OptimisticComfort != bestReposition.HasComfortClearance)
            return spec.OptimisticComfort;

        return spec.OptimisticScore > bestReposition.Score + 1e-4f;
    }

    private static bool CanOptimisticBeatCurrent
    (
        in ArithmeticPressSpec spec,
        JumpTakeoffCandidate?  bestFromCurrent,
        bool                   requiresPreWalk
    )
    {
        if (bestFromCurrent == null)
            return true;

        if (spec.OptimisticFeasibility > bestFromCurrent.Feasibility)
            return true;

        if (spec.OptimisticFeasibility < bestFromCurrent.Feasibility)
            return false;

        if (spec.OptimisticComfort && !bestFromCurrent.HasComfortClearance)
            return true;

        if (!spec.OptimisticComfort && bestFromCurrent.HasComfortClearance)
            return false;

        return (requiresPreWalk || MathF.Abs(spec.StartOffset) >= REPOSITION_MIN_OFFSET) &&
               spec.OptimisticScore > bestFromCurrent.Score + REPOSITION_SCORE_HYSTERESIS;
    }

    private static bool IsBetterCandidateWithinCorridor
    (
        JumpTakeoffCandidate candidate,
        JumpTakeoffCandidate current
    )
    {
        if (candidate.Feasibility != current.Feasibility)
            return candidate.Feasibility > current.Feasibility;

        if (candidate.HasComfortClearance != current.HasComfortClearance)
            return candidate.HasComfortClearance;

        return candidate.Score > current.Score;
    }

    private static bool IsBetterOptimisticThanCandidate
    (
        in ArithmeticPressSpec spec,
        JumpTakeoffCandidate?  existing
    )
    {
        if (existing == null)
            return true;

        if (spec.OptimisticFeasibility != existing.Feasibility)
            return spec.OptimisticFeasibility > existing.Feasibility;

        if (spec.OptimisticComfort != existing.HasComfortClearance)
            return spec.OptimisticComfort;

        return spec.OptimisticScore > existing.Score + 1e-4f;
    }

    private static void EvaluateDirectCurrentSeries
    (
        JumpRunwayProfile                           runway,
        IGroundSupportProbe                         probe,
        in JumpTakeoffPlanRequest                   request,
        Dictionary<ArcCacheKey, CachedArcClearance> arcCache,
        HashSet<int>?                               altParabolaBuckets,
        ref int                                     hotBlockedSegment,
        float                                       initialSpeed,
        float                                       corridorPenalty,
        float                                       dt,
        float                                       moveDt,
        float                                       maxRunV,
        float                                       runAcc,
        ref JumpTakeoffCandidate?                   best,
        ref JumpTakeoffCandidate?                   bestImmediate,
        ref JumpTakeoffCandidate?                   bestForwardNext,
        ref JumpTakeoffCandidate?                   bestDiagnostic,
        ref float                                   bestDiagnosticError,
        List<float>                                 validForwardPressOffsets
    )
    {
        var windupFrames = Math.Max(1, (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dt));

        SimulateDirectCurrentMode
        (
            runway,
            probe,
            arcCache,
            altParabolaBuckets,
            ref hotBlockedSegment,
            request.DropsForwardAfter,
            JumpMotionMode.RunFromCurrent,
            initialSpeed,
            corridorPenalty,
            dt,
            moveDt,
            windupFrames,
            accelRate: runAcc,
            accelCap: maxRunV,
            windupAcc: runAcc,
            windupCap: maxRunV,
            useOneFrameWalkPrep: false,
            ref best,
            ref bestImmediate,
            ref bestForwardNext,
            ref bestDiagnostic,
            ref bestDiagnosticError,
            validForwardPressOffsets
        );

        if (request.AllowWalkMode && request.WalkMaxSpeed > 0.5f && request.WalkAcceleration > 0.5f && initialSpeed <= request.WalkMaxSpeed + 0.15f)
        {
            SimulateDirectCurrentMode
            (
                runway,
                probe,
                arcCache,
                altParabolaBuckets,
                ref hotBlockedSegment,
                request.DropsForwardAfter,
                JumpMotionMode.WalkWindup,
                initialSpeed,
                corridorPenalty,
                dt,
                moveDt,
                windupFrames,
                accelRate: request.WalkAcceleration,
                accelCap: request.WalkMaxSpeed,
                windupAcc: request.WalkAcceleration,
                windupCap: request.WalkMaxSpeed,
                useOneFrameWalkPrep: false,
                ref best,
                ref bestImmediate,
                ref bestForwardNext,
                ref bestDiagnostic,
                ref bestDiagnosticError,
                null
            );
        }

        if (request.AllowWalkMode && initialSpeed <= 0.20f && request.WalkAcceleration > 0.5f && request.WalkMaxSpeed > 0.5f)
        {
            SimulateDirectCurrentMode
            (
                runway,
                probe,
                arcCache,
                altParabolaBuckets,
                ref hotBlockedSegment,
                request.DropsForwardAfter,
                JumpMotionMode.WalkPrepThenRun,
                initialSpeed,
                corridorPenalty,
                dt,
                moveDt,
                windupFrames,
                accelRate: request.WalkAcceleration,
                accelCap: request.WalkMaxSpeed,
                windupAcc: runAcc,
                windupCap: maxRunV,
                useOneFrameWalkPrep: true,
                ref best,
                ref bestImmediate,
                ref bestForwardNext,
                ref bestDiagnostic,
                ref bestDiagnosticError,
                null
            );
        }
    }

    private static void SimulateDirectCurrentMode
    (
        JumpRunwayProfile                           runway,
        IGroundSupportProbe                         probe,
        Dictionary<ArcCacheKey, CachedArcClearance> arcCache,
        HashSet<int>?                               altParabolaBuckets,
        ref int                                     hotBlockedSegment,
        bool                                        dropsForwardAfter,
        JumpMotionMode                              mode,
        float                                       initialSpeed,
        float                                       corridorPenalty,
        float                                       dt,
        float                                       moveDt,
        int                                         windupFrames,
        float                                       accelRate,
        float                                       accelCap,
        float                                       windupAcc,
        float                                       windupCap,
        bool                                        useOneFrameWalkPrep,
        ref JumpTakeoffCandidate?                   best,
        ref JumpTakeoffCandidate?                   bestImmediate,
        ref JumpTakeoffCandidate?                   bestForwardNext,
        ref JumpTakeoffCandidate?                   bestDiagnostic,
        ref float                                   bestDiagnosticError,
        List<float>?                                validForwardPressOffsets
    )
    {
        var s              = 0f;
        var v              = Math.Clamp(initialSpeed, 0f, accelCap);
        var maxAccelFrames = Math.Clamp((int)MathF.Ceiling(MAX_ACCEL_SIM_SECONDS / dt), 24, 340);
        var maxFrame       = useOneFrameWalkPrep ? 1 : maxAccelFrames;
        var minFrame       = useOneFrameWalkPrep ? 1 : 0;

        for (var frame = 0; frame <= maxFrame; ++frame)
        {
            if (s > runway.ForwardSupportOffset + 1e-3f)
                break;

            if (frame >= minFrame)
            {
                JumpTakeoffCandidate candidate;

                if (TryBuildArithmeticPressSpec
                    (
                        runway,
                        dropsForwardAfter,
                        mode,
                        startOffset: 0f,
                        pressOffset: s,
                        pressSpeed: v,
                        accelFrames: frame,
                        windupFrames,
                        windupAcc,
                        windupCap,
                        corridorPenalty,
                        dt,
                        moveDt,
                        out var spec,
                        out var earlyRejected
                    ))
                {
                    // WalkWindup / WalkPrepThenRun do not contribute to RunFromCurrent press windows or bestForwardNext;
                    // skip their 3D sweeps whenever their optimistic upper bound cannot improve best (or bestImmediate at frame 0).
                    if (mode != JumpMotionMode.RunFromCurrent &&
                        !IsBetterOptimisticThanCandidate(in spec, best) &&
                        (frame != 0 || !IsBetterOptimisticThanCandidate(in spec, bestImmediate)))
                    {
                        var vSkip = MathF.Min(accelCap, v + (accelRate * dt));
                        var dSkip = vSkip * moveDt;

                        if (dSkip <= 1e-4f && frame > 0)
                            break;

                        s += dSkip;
                        v  = vSkip;

                        if (v >= accelCap - 1e-3f && s > runway.ForwardSupportOffset)
                            break;

                        continue;
                    }

                    if (altParabolaBuckets != null && frame > 1)
                    {
                        var liftoffCell = (int)MathF.Round(spec.LiftoffOffset     * 9.0f);
                        var speedCell   = (int)MathF.Round(spec.EffectiveAirSpeed * 2.5f);
                        var modeBand    = spec.LandMarginNom < MARGINAL_LANDING_MIN_MARGIN ? 1 : 0;

                        if (!altParabolaBuckets.Add(HashCode.Combine(liftoffCell, speedCell, modeBand)))
                        {
                            var vDup = MathF.Min(accelCap, v + (accelRate * dt));
                            var dDup = vDup * moveDt;

                            if (dDup <= 1e-4f)
                                break;

                            s += dDup;
                            v  = vDup;

                            if (v >= accelCap - 1e-3f && s > runway.ForwardSupportOffset)
                                break;

                            continue;
                        }
                    }

                    candidate = MaterializeCandidateWith3DClearance(runway, probe, arcCache, ref hotBlockedSegment, in spec, corridorPenalty);
                }
                else
                {
                    candidate = earlyRejected!;
                }

                if (candidate.Feasibility != JumpCandidateFeasibility.Infeasible)
                {
                    if (mode == JumpMotionMode.RunFromCurrent)
                        validForwardPressOffsets?.Add(s);

                    if (frame == 0 && (bestImmediate == null || IsBetterCandidateWithinCorridor(candidate, bestImmediate)))
                        bestImmediate = candidate;
                    else if (frame >= 1 && mode == JumpMotionMode.RunFromCurrent && (bestForwardNext == null || IsBetterCandidateWithinCorridor(candidate, bestForwardNext)))
                        bestForwardNext = candidate;

                    if (best == null || IsBetterCandidateWithinCorridor(candidate, best))
                        best = candidate;
                }
                else
                {
                    var diagError = ComputeDiagnosticError(candidate);

                    if (diagError < bestDiagnosticError)
                    {
                        bestDiagnosticError = diagError;
                        bestDiagnostic      = candidate;
                    }
                }
            }

            var vNext = MathF.Min(accelCap, v + (accelRate * dt));
            var step  = vNext * moveDt;

            if (step <= 1e-4f && frame > 0)
                break;

            s += step;
            v  = vNext;

            if (v >= accelCap - 1e-3f && s > runway.ForwardSupportOffset)
                break;
        }
    }

    private static void CollectArithmeticSeries
    (
        JumpRunwayProfile         runway,
        in JumpTakeoffPlanRequest request,
        float                     startOffset,
        float                     initialSpeed,
        bool                      requiresPreWalk,
        float                     corridorPenalty,
        float                     dt,
        float                     moveDt,
        float                     maxRunV,
        float                     runAcc,
        JumpTakeoffCandidate?     bestFromCurrent,
        List<ArithmeticPressSpec> outputSpecs,
        ref JumpTakeoffCandidate? bestDiagnostic,
        ref float                 bestDiagnosticError
    )
    {
        var windupFrames = Math.Max(1, (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dt));

        CollectArithmeticMode
        (
            runway,
            request.DropsForwardAfter,
            JumpMotionMode.RepositionRun,
            startOffset,
            initialSpeed,
            requiresPreWalk,
            corridorPenalty,
            dt,
            moveDt,
            windupFrames,
            accelRate: runAcc,
            accelCap: maxRunV,
            windupAcc: runAcc,
            windupCap: maxRunV,
            useOneFrameWalkPrep: false,
            bestFromCurrent,
            outputSpecs,
            ref bestDiagnostic,
            ref bestDiagnosticError
        );

        if (request.AllowWalkMode && request.WalkMaxSpeed > 0.5f && request.WalkAcceleration > 0.5f && initialSpeed <= request.WalkMaxSpeed + 0.15f)
        {
            CollectArithmeticMode
            (
                runway,
                request.DropsForwardAfter,
                JumpMotionMode.WalkWindup,
                startOffset,
                initialSpeed,
                requiresPreWalk,
                corridorPenalty,
                dt,
                moveDt,
                windupFrames,
                accelRate: request.WalkAcceleration,
                accelCap: request.WalkMaxSpeed,
                windupAcc: request.WalkAcceleration,
                windupCap: request.WalkMaxSpeed,
                useOneFrameWalkPrep: false,
                bestFromCurrent,
                outputSpecs,
                ref bestDiagnostic,
                ref bestDiagnosticError
            );
        }

        if (request.AllowWalkMode && initialSpeed <= 0.20f && request.WalkAcceleration > 0.5f && request.WalkMaxSpeed > 0.5f)
        {
            CollectArithmeticMode
            (
                runway,
                request.DropsForwardAfter,
                JumpMotionMode.WalkPrepThenRun,
                startOffset,
                initialSpeed,
                requiresPreWalk,
                corridorPenalty,
                dt,
                moveDt,
                windupFrames,
                accelRate: request.WalkAcceleration,
                accelCap: request.WalkMaxSpeed,
                windupAcc: runAcc,
                windupCap: maxRunV,
                useOneFrameWalkPrep: true,
                bestFromCurrent,
                outputSpecs,
                ref bestDiagnostic,
                ref bestDiagnosticError
            );
        }
    }

    private static void CollectArithmeticMode
    (
        JumpRunwayProfile         runway,
        bool                      dropsForwardAfter,
        JumpMotionMode            mode,
        float                     startOffset,
        float                     initialSpeed,
        bool                      requiresPreWalk,
        float                     corridorPenalty,
        float                     dt,
        float                     moveDt,
        int                       windupFrames,
        float                     accelRate,
        float                     accelCap,
        float                     windupAcc,
        float                     windupCap,
        bool                      useOneFrameWalkPrep,
        JumpTakeoffCandidate?     bestFromCurrent,
        List<ArithmeticPressSpec> outputSpecs,
        ref JumpTakeoffCandidate? bestDiagnostic,
        ref float                 bestDiagnosticError
    )
    {
        var s              = startOffset;
        var v              = Math.Clamp(initialSpeed, 0f, accelCap);
        var maxAccelFrames = Math.Clamp((int)MathF.Ceiling(MAX_ACCEL_SIM_SECONDS / dt), 24, 340);
        var maxFrame       = useOneFrameWalkPrep ? 1 : maxAccelFrames;
        var minFrame       = useOneFrameWalkPrep ? 1 : 0;

        for (var frame = 0; frame <= maxFrame; ++frame)
        {
            if (s > runway.ForwardSupportOffset + 1e-3f)
                break;

            if (frame >= minFrame)
            {
                if (TryBuildArithmeticPressSpec
                    (
                        runway,
                        dropsForwardAfter,
                        mode,
                        startOffset,
                        pressOffset: s,
                        pressSpeed: v,
                        accelFrames: frame,
                        windupFrames,
                        windupAcc,
                        windupCap,
                        corridorPenalty,
                        dt,
                        moveDt,
                        out var spec,
                        out var earlyRejected
                    ))
                {
                    if (CanOptimisticBeatCurrent(in spec, bestFromCurrent, requiresPreWalk))
                        outputSpecs.Add(spec);
                }
                else if (earlyRejected != null)
                {
                    var diagError = ComputeDiagnosticError(earlyRejected);

                    if (diagError < bestDiagnosticError)
                    {
                        bestDiagnosticError = diagError;
                        bestDiagnostic      = earlyRejected;
                    }
                }
            }

            var vNext = MathF.Min(accelCap, v + (accelRate * dt));
            var step  = vNext * moveDt;

            if (step <= 1e-4f && frame > 0)
                break;

            s += step;
            v  = vNext;

            if (v >= accelCap - 1e-3f && s > runway.ForwardSupportOffset)
                break;
        }
    }

    private static bool TryBuildArithmeticPressSpec
    (
        JumpRunwayProfile         runway,
        bool                      dropsForwardAfter,
        JumpMotionMode            mode,
        float                     startOffset,
        float                     pressOffset,
        float                     pressSpeed,
        int                       accelFrames,
        int                       windupFrames,
        float                     windupAcc,
        float                     windupCap,
        float                     corridorPenalty,
        float                     dt,
        float                     moveDt,
        out ArithmeticPressSpec   spec,
        out JumpTakeoffCandidate? rejectedCandidate
    )
    {
        spec              = default;
        rejectedCandidate = null;

        var (vNom, rollNom)    = SimulateWindup(pressSpeed, windupCap, windupAcc, dt, moveDt, windupFrames);
        var airScale           = moveDt / dt;
        var vAir               = vNom * airScale;
        var subFramePreLiftoff = MathF.Max(0f, dt + WorldCharacterPhysics.JUMP_WINDUP_SECONDS - (windupFrames * dt));
        var preLiftoffRoll     = vAir * subFramePreLiftoff;
        var totalWindupRoll    = rollNom + preLiftoffRoll;
        var liftoffOffset      = pressOffset + totalWindupRoll;
        var liftoffMargin      = runway.ForwardSupportOffset - liftoffOffset;

        var startPos   = SampleRunwayPoint(runway, startOffset);
        var pressPos   = SampleRunwayPoint(runway, pressOffset);
        var liftoffPos = SampleRunwayPoint(runway, liftoffOffset);

        var takeoffY = liftoffPos.Y;
        var deltaY   = runway.TargetSurfaceY - takeoffY;

        if (!WorldCharacterPhysics.TryComputeDiscreteJumpLandingTimeWindow(deltaY, dt, out _, out var fallTime))
        {
            var apexTime = WorldCharacterPhysics.JUMP_SPEED / WorldCharacterPhysics.GRAVITY;
            var apexTraj = BuildTrajectorySphereCenters(runway, pressOffset, pressPos, liftoffOffset, liftoffPos, vAir, apexTime);

            rejectedCandidate = new
            (
                JumpCandidateFeasibility.Infeasible,
                mode,
                startOffset,
                pressOffset,
                liftoffOffset,
                startPos,
                pressPos,
                liftoffPos,
                pressSpeed,
                vNom,
                accelFrames,
                windupFrames,
                totalWindupRoll,
                0f,
                0f,
                0f,
                liftoffPos,
                liftoffPos,
                liftoffPos,
                liftoffMargin,
                -10f,
                float.NegativeInfinity,
                false,
                $"目标高差 {deltaY:f2}m 超出跳跃物理上限 ({WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT:f2}m)",
                apexTraj,
                HasComfortClearance: false
            );
            return false;
        }

        var dtLow      = MathF.Max(1f / 240f, dt * 0.96f);
        var dtHigh     = MathF.Min(0.25f, dt * 1.04f);
        var moveDtLow  = MathF.Min(dtLow,  WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var moveDtHigh = MathF.Min(dtHigh, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var framesLow  = Math.Max(1, (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dtLow));
        var framesHigh = Math.Max(1, (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dtHigh));

        var (vAtDtLow,  rollAtDtLow)  = SimulateWindup(pressSpeed, windupCap, windupAcc, dtLow,  moveDtLow,  framesLow);
        var (vAtDtHigh, rollAtDtHigh) = SimulateWindup(pressSpeed, windupCap, windupAcc, dtHigh, moveDtHigh, framesHigh);

        var fallTimeLow  = WorldCharacterPhysics.TryComputeDiscreteJumpLandingTimeWindow(deltaY, dtLow,  out _, out var ftLow)  ? ftLow  : fallTime;
        var fallTimeHigh = WorldCharacterPhysics.TryComputeDiscreteJumpLandingTimeWindow(deltaY, dtHigh, out _, out var ftHigh) ? ftHigh : fallTime;

        var remAtDtLow     = MathF.Max(0f, dtLow  + WorldCharacterPhysics.JUMP_WINDUP_SECONDS - (framesLow  * dtLow))  + fallTimeLow;
        var remAtDtHigh    = MathF.Max(0f, dtHigh + WorldCharacterPhysics.JUMP_WINDUP_SECONDS - (framesHigh * dtHigh)) + fallTimeHigh;
        var travelAtDtLow  = rollAtDtLow  + (vAtDtLow  * (moveDtLow  / dtLow)  * remAtDtLow);
        var travelAtDtHigh = rollAtDtHigh + (vAtDtHigh * (moveDtHigh / dtHigh) * remAtDtHigh);

        var travelNom  = totalWindupRoll + (vAir * fallTime);
        var travelNear = MathF.Min(travelNom, MathF.Min(travelAtDtLow, travelAtDtHigh));
        var travelFar  = MathF.Max(travelNom, MathF.Max(travelAtDtLow, travelAtDtHigh));

        var landOffsetNom  = (pressOffset + travelNom)  - runway.DistToTargetXZ;
        var landOffsetNear = (pressOffset + travelNear) - runway.DistToTargetXZ;
        var landOffsetFar  = (pressOffset + travelFar)  - runway.DistToTargetXZ;

        var targetMin = runway.TargetSupportMinOffset;
        var targetMax = dropsForwardAfter ?
                            MathF.Max(runway.TargetSupportMaxOffset, 1.50f) :
                            runway.TargetSupportMaxOffset;

        var landMarginNom    = MathF.Min(landOffsetNom  - targetMin, targetMax - landOffsetNom);
        var landMarginJitter = MathF.Min(landOffsetNear - targetMin, targetMax - landOffsetFar);

        var landPos     = SampleTargetPoint(runway, landOffsetNom);
        var landNearPos = SampleTargetPoint(runway, landOffsetNear);
        var landFarPos  = SampleTargetPoint(runway, landOffsetFar);

        if (liftoffMargin < MARGINAL_LIFTOFF_MIN_MARGIN)
        {
            var traj = BuildTrajectorySphereCenters(runway, pressOffset, pressPos, liftoffOffset, liftoffPos, vAir, fallTime);
            rejectedCandidate = new
            (
                JumpCandidateFeasibility.Infeasible,
                mode,
                startOffset,
                pressOffset,
                liftoffOffset,
                startPos,
                pressPos,
                liftoffPos,
                pressSpeed,
                vNom,
                accelFrames,
                windupFrames,
                totalWindupRoll,
                travelNom,
                travelNear,
                travelFar,
                landPos,
                landNearPos,
                landFarPos,
                liftoffMargin,
                landMarginNom,
                float.NegativeInfinity,
                true,
                $"起跳前摇期间失去地面支撑 (离地越界 {MathF.Max(0f, -liftoffMargin):f2}m)",
                traj,
                HasComfortClearance: false
            );
            return false;
        }

        if (landOffsetNom < targetMin - MARGINAL_LANDING_MIN_MARGIN ||
            (!dropsForwardAfter && landOffsetNom > targetMax + 0.95f))
        {
            var reason = landOffsetNom < targetMin ?
                             $"落点距目标支撑前缘还差 {MathF.Max(0f, targetMin - landOffsetNom):f2}m" :
                             $"落点超出目标支撑远端 {MathF.Max(0f, landOffsetNom - targetMax):f2}m";
            var traj = BuildTrajectorySphereCenters(runway, pressOffset, pressPos, liftoffOffset, liftoffPos, vAir, fallTime);
            rejectedCandidate = new
            (
                JumpCandidateFeasibility.Infeasible,
                mode,
                startOffset,
                pressOffset,
                liftoffOffset,
                startPos,
                pressPos,
                liftoffPos,
                pressSpeed,
                vNom,
                accelFrames,
                windupFrames,
                totalWindupRoll,
                travelNom,
                travelNear,
                travelFar,
                landPos,
                landNearPos,
                landFarPos,
                liftoffMargin,
                landMarginNom,
                float.NegativeInfinity,
                true,
                reason,
                traj,
                HasComfortClearance: false
            );
            return false;
        }

        JumpCandidateFeasibility optFeasibility;
        bool                     optComfort;
        float                    optScore;

        if (landMarginNom >= MARGINAL_LANDING_MIN_MARGIN)
        {
            var isFeasible = liftoffMargin    >= FEASIBLE_LIFTOFF_MIN_MARGIN &&
                             landMarginJitter >= 0.015f                      &&
                             landMarginNom    >= FEASIBLE_LANDING_MIN_MARGIN;
            optFeasibility = isFeasible ?
                                 JumpCandidateFeasibility.Feasible :
                                 JumpCandidateFeasibility.Marginal;
            optComfort = true;
            optScore   = ComputeCandidateScore
            (
                runway,
                mode,
                optFeasibility,
                hasComfort: true,
                usesBackstop: false,
                liftoffMargin,
                landMarginNom,
                landMarginJitter,
                landOffsetNom,
                startOffset,
                corridorPenalty
            );
        }
        else
        {
            // Overshot targetMax: can ONLY succeed if arrested by a head-on vertical wall backstop.
            optFeasibility = JumpCandidateFeasibility.Marginal;
            optComfort     = false;
            var maxBackstopMargin = MathF.Min(MathF.Min(liftoffMargin, 0.45f), WorldCharacterPhysics.COLLISION_SPHERE_RADIUS);
            optScore = 3.0f + (maxBackstopMargin * 4.0f) - (MathF.Abs(startOffset) * 0.18f) - corridorPenalty;
        }

        spec = new
        (
            mode,
            startOffset,
            pressOffset,
            liftoffOffset,
            startPos,
            pressPos,
            liftoffPos,
            pressSpeed,
            vNom,
            vAir,
            accelFrames,
            windupFrames,
            totalWindupRoll,
            fallTime,
            takeoffY + WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT,
            travelNom,
            travelNear,
            travelFar,
            landOffsetNom,
            liftoffMargin,
            landMarginNom,
            landMarginJitter,
            landPos,
            landNearPos,
            landFarPos,
            optFeasibility,
            optComfort,
            optScore
        );
        return true;
    }

    private static JumpTakeoffCandidate MaterializeCandidateWith3DClearance
    (
        JumpRunwayProfile                           runway,
        IGroundSupportProbe                         probe,
        Dictionary<ArcCacheKey, CachedArcClearance> arcCache,
        ref int                                     hotBlockedSegment,
        in ArithmeticPressSpec                      spec,
        float                                       corridorPenalty
    )
    {
        var trajectory = BuildTrajectorySphereCenters
        (
            runway,
            spec.PressOffset,
            spec.PressPos,
            spec.LiftoffOffset,
            spec.LiftoffPos,
            spec.EffectiveAirSpeed,
            spec.FallTime
        );

        var arcKey = ArcCacheKey.From(spec.PressOffset, spec.LiftoffOffset, spec.EffectiveAirSpeed);
        TrajectoryClearanceEvaluation clearance;

        if (arcCache.TryGetValue(arcKey, out var cached))
        {
            clearance = new(cached.IsClear, cached.HasComfort, false, 0f, default, trajectory);
        }
        else
        {
            clearance = EvaluateTrajectoryClearanceSinglePass
            (
                runway,
                probe,
                trajectory,
                spec.LiftoffPos,
                spec.FallTime,
                spec.MaxAllowedLandingY,
                ref hotBlockedSegment
            );

            if (!clearance.UsesBackstop)
                arcCache[arcKey] = new(clearance.IsClear, clearance.HasComfort);
        }

        if (!clearance.IsClear)
        {
            return new
            (
                JumpCandidateFeasibility.Infeasible,
                spec.Mode,
                spec.StartOffset,
                spec.PressOffset,
                spec.LiftoffOffset,
                spec.StartPos,
                spec.PressPos,
                spec.LiftoffPos,
                spec.PressSpeed,
                spec.LiftoffSpeed,
                spec.AccelFrames,
                spec.WindupFrames,
                spec.TotalWindupRoll,
                spec.TravelNom,
                spec.TravelNear,
                spec.TravelFar,
                spec.LandPos,
                spec.LandNearPos,
                spec.LandFarPos,
                spec.LiftoffMargin,
                spec.LandMarginNom,
                float.NegativeInfinity,
                false,
                "预测轨迹碰撞球与墙体或柱面发生干涉",
                clearance.Trajectory,
                HasComfortClearance: false
            );
        }

        var usesBackstop     = clearance.UsesBackstop;
        var finalTrajectory  = trajectory;
        var landPos          = spec.LandPos;
        var landNearPos      = spec.LandNearPos;
        var landFarPos       = spec.LandFarPos;
        var landMarginNom    = spec.LandMarginNom;
        var landMarginJitter = spec.LandMarginJitter;
        var travelNom        = spec.TravelNom;
        var travelNear       = spec.TravelNear;
        var travelFar        = spec.TravelFar;
        var landOffsetNom    = spec.LandOffsetNom;

        if (usesBackstop)
        {
            finalTrajectory  = clearance.Trajectory;
            landPos          = clearance.BackstopLandingPos;
            landNearPos      = landPos;
            landFarPos       = landPos;
            landMarginNom    = clearance.BackstopOverlap;
            landMarginJitter = clearance.BackstopOverlap;
            travelNom        = Vector3.Dot((landPos - spec.PressPos) with { Y = 0f }, runway.DirectionXZ);
            travelNear       = travelNom;
            travelFar        = travelNom;
            landOffsetNom    = (spec.PressOffset + travelNom) - runway.DistToTargetXZ;
        }
        else if (landMarginNom < MARGINAL_LANDING_MIN_MARGIN)
        {
            var targetMin = runway.TargetSupportMinOffset;
            var targetMax = runway.TargetSupportMaxOffset;
            var reason    = landOffsetNom < targetMin ?
                                $"落点距目标支撑前缘还差 {MathF.Max(0f, targetMin - landOffsetNom):f2}m" :
                                $"落点超出目标支撑远端 {MathF.Max(0f, landOffsetNom - targetMax):f2}m";
            return new
            (
                JumpCandidateFeasibility.Infeasible,
                spec.Mode,
                spec.StartOffset,
                spec.PressOffset,
                spec.LiftoffOffset,
                spec.StartPos,
                spec.PressPos,
                spec.LiftoffPos,
                spec.PressSpeed,
                spec.LiftoffSpeed,
                spec.AccelFrames,
                spec.WindupFrames,
                spec.TotalWindupRoll,
                travelNom,
                travelNear,
                travelFar,
                landPos,
                landNearPos,
                landFarPos,
                spec.LiftoffMargin,
                landMarginNom,
                float.NegativeInfinity,
                true,
                reason,
                finalTrajectory,
                HasComfortClearance: false
            );
        }

        var hasComfort = !usesBackstop && clearance.HasComfort;
        var isFeasible = !usesBackstop                                     &&
                         spec.LiftoffMargin >= FEASIBLE_LIFTOFF_MIN_MARGIN &&
                         landMarginJitter   >= 0.015f                      &&
                         landMarginNom      >= FEASIBLE_LANDING_MIN_MARGIN;
        var feasibility = isFeasible ?
                              JumpCandidateFeasibility.Feasible :
                              JumpCandidateFeasibility.Marginal;

        var score = ComputeCandidateScore
        (
            runway,
            spec.Mode,
            feasibility,
            hasComfort,
            usesBackstop,
            spec.LiftoffMargin,
            landMarginNom,
            landMarginJitter,
            landOffsetNom,
            spec.StartOffset,
            corridorPenalty
        );

        return new
        (
            feasibility,
            spec.Mode,
            spec.StartOffset,
            spec.PressOffset,
            spec.LiftoffOffset,
            spec.StartPos,
            spec.PressPos,
            spec.LiftoffPos,
            spec.PressSpeed,
            spec.LiftoffSpeed,
            spec.AccelFrames,
            spec.WindupFrames,
            spec.TotalWindupRoll,
            travelNom,
            travelNear,
            travelFar,
            landPos,
            landNearPos,
            landFarPos,
            spec.LiftoffMargin,
            landMarginNom,
            score,
            true,
            null,
            finalTrajectory,
            hasComfort,
            usesBackstop
        );
    }

    private static float ComputeCandidateScore
    (
        JumpRunwayProfile        runway,
        JumpMotionMode           mode,
        JumpCandidateFeasibility feasibility,
        bool                     hasComfort,
        bool                     usesBackstop,
        float                    liftoffMargin,
        float                    landMarginNom,
        float                    landMarginJitter,
        float                    landOffsetNom,
        float                    startOffset,
        float                    corridorPenalty
    )
    {
        var centerSupported = !usesBackstop                                  &&
                              landOffsetNom >= runway.TargetCenterMinOffset &&
                              landOffsetNom <= runway.TargetCenterMaxOffset;
        var safeMargin = MathF.Min(MathF.Min(liftoffMargin, 0.45f), MathF.Min(MathF.Max(landMarginJitter, landMarginNom * 0.5f), 0.65f));
        var score      = (feasibility == JumpCandidateFeasibility.Feasible ? 10.0f : 3.0f) +
                         (hasComfort ? 1.35f : 0f) +
                         (centerSupported ? 1.5f : 0f) +
                         (safeMargin * 4.0f) -
                         (MathF.Abs(landOffsetNom) * 0.35f) -
                         (MathF.Abs(startOffset) * 0.18f) -
                         corridorPenalty;

        if (mode == JumpMotionMode.RunFromCurrent && hasComfort && liftoffMargin >= 0.10f && landMarginJitter >= 0.10f)
            score += 0.90f;

        return score;
    }

    private readonly record struct TrajectoryClearanceEvaluation
    (
        bool          IsClear,
        bool          HasComfort,
        bool          UsesBackstop,
        float         BackstopOverlap,
        Vector3       BackstopLandingPos,
        List<Vector3> Trajectory
    );

    /// <summary>
    ///     Single-pass comfort-first 3D body-sphere sweep: tests <c>comfortRadius</c> (+4.5cm) first on each chord;
    ///     only falls back to the exact <c>0.50m</c> body sphere on chords where the comfort shell actually touches geometry.
    ///     Remembers <paramref name="hotBlockedSegment" /> within the corridor so subsequent blocked arcs fail in 1 sweep.
    /// </summary>
    private static TrajectoryClearanceEvaluation EvaluateTrajectoryClearanceSinglePass
    (
        JumpRunwayProfile   runway,
        IGroundSupportProbe probe,
        List<Vector3>       sphereCenters,
        Vector3             liftoffFootPos,
        float               fallTime,
        float               maxAllowedLandingY,
        ref int             hotBlockedSegment
    )
    {
        if (sphereCenters.Count < 2)
            return new(true, true, false, 0f, default, sphereCenters);

        var centerOffset  = new Vector3(0f, WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y, 0f);
        var comfortRadius = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS + COMFORT_CLEARANCE_EXTRA_RAD;
        var hasWindupSeg  = sphereCenters.Count > AIR_SEGMENTS + 1;
        var hasComfort    = true;

        // Fail-fast pre-check: if this corridor already hit a non-backstop obstacle on segment K,
        // probe segment K (and K+1) with the 0.50m body sphere first before sweeping segments 1..K-1.
        if (hotBlockedSegment > 0)
        {
            var hotSeg = hotBlockedSegment;

            for (var sIdx = hotSeg; sIdx <= hotSeg + 1 && sIdx < sphereCenters.Count; ++sIdx)
            {
                var hotFrom = sphereCenters[sIdx - 1] - centerOffset;
                var hotTo   = sphereCenters[sIdx]     - centerOffset;
                var hotHit  = probe.SweepBodySphere(hotFrom, hotTo, maxAllowedLandingY);

                if (!hotHit.IsBlocked)
                    continue;

                var dir2D            = new Vector2(runway.DirectionXZ.X, runway.DirectionXZ.Z);
                var norm2D           = new Vector2(hotHit.ObstacleNormal.X, hotHit.ObstacleNormal.Z);
                var hotArrestedAlong = Vector3.Dot((hotHit.ArrestedFootPosition - runway.Origin) with { Y = 0f }, runway.DirectionXZ);
                var isNonBackstopWall = (hasWindupSeg && sIdx == 1) ||
                                        hotHit.ObstacleNormal.Y <= -0.20f ||
                                        hotHit.ObstacleNormal.Y >= MinWalkableNormalY ||
                                        hotArrestedAlong < runway.DistToTargetXZ - 0.72f ||
                                        dir2D.LengthSquared() <= 1e-6f ||
                                        norm2D.LengthSquared() <= 1e-4f ||
                                        Vector2.Dot(Vector2.Normalize(dir2D), Vector2.Normalize(norm2D)) > -0.60f;

                if (isNonBackstopWall)
                {
                    hotBlockedSegment = sIdx;
                    return new(false, false, false, 0f, default, sphereCenters);
                }

                var hotAirIdx = hasWindupSeg ? sIdx - 1 : sIdx;
                var hotTHit   = ((hotAirIdx - 1) + hotHit.HitFraction) / AIR_SEGMENTS * MathF.Max(0.02f, fallTime);
                var hotFootY  = liftoffFootPos.Y + WorldCharacterPhysics.EvaluateJumpHeight(hotTHit);

                if (hotFootY < runway.TargetSurfaceY - 0.03f)
                {
                    hotBlockedSegment = sIdx;
                    return new(false, false, false, 0f, default, sphereCenters);
                }
            }
        }

        for (var i = 1; i < sphereCenters.Count; ++i)
        {
            var fromFoot = sphereCenters[i - 1] - centerOffset;
            var toFoot   = sphereCenters[i]     - centerOffset;

            if (hasComfort)
            {
                if (!probe.SweepBodySphere(fromFoot, toFoot, maxAllowedLandingY, comfortRadius).IsBlocked)
                    continue;

                hasComfort = false;
            }

            var hit = probe.SweepBodySphere(fromFoot, toFoot, maxAllowedLandingY);

            if (!hit.IsBlocked)
                continue;

            // Ground windup collisions or ceiling/underside impacts cannot act as a landing backstop.
            if ((hasWindupSeg && i == 1) ||
                hit.ObstacleNormal.Y <= -0.20f ||
                hit.ObstacleNormal.Y >= MinWalkableNormalY)
            {
                hotBlockedSegment = i;
                return new(false, false, false, 0f, default, sphereCenters);
            }

            // Require head-on vertical wall opposition (not an oblique side-pillar clip over empty air!).
            var dir2D  = new Vector2(runway.DirectionXZ.X, runway.DirectionXZ.Z);
            var norm2D = new Vector2(hit.ObstacleNormal.X, hit.ObstacleNormal.Z);

            if (dir2D.LengthSquared() <= 1e-6f ||
                norm2D.LengthSquared() <= 1e-4f ||
                Vector2.Dot(Vector2.Normalize(dir2D), Vector2.Normalize(norm2D)) > -0.60f)
            {
                hotBlockedSegment = i;
                return new(false, false, false, 0f, default, sphereCenters);
            }

            var airIdx     = hasWindupSeg ? i - 1 : i;
            var tHit       = ((airIdx - 1) + hit.HitFraction) / AIR_SEGMENTS * MathF.Max(0.02f, fallTime);
            var footYAtHit = liftoffFootPos.Y + WorldCharacterPhysics.EvaluateJumpHeight(tHit);

            if (footYAtHit < runway.TargetSurfaceY - 0.03f)
            {
                hotBlockedSegment = i;
                return new(false, false, false, 0f, default, sphereCenters);
            }

            var arrestedXZ    = hit.ArrestedFootPosition;
            var arrestedAlong = Vector3.Dot((arrestedXZ - runway.Origin) with { Y = 0f }, runway.DirectionXZ);

            // A true backstop wall sits at or behind the target ledge (arrested foot within ~0.72m before AimTarget),
            // never an obstacle standing halfway across the gap >0.72m ahead of AimTarget.
            if (arrestedAlong < runway.DistToTargetXZ - 0.72f)
            {
                hotBlockedSegment = i;
                return new(false, false, false, 0f, default, sphereCenters);
            }

            var landingProbe = new Vector3(arrestedXZ.X, runway.TargetSurfaceY, arrestedXZ.Z);
            var toAimDistSq  = ((landingProbe - runway.AimTarget) with { Y = 0f }).LengthSquared();

            if (toAimDistSq > 1.30f * 1.30f)
            {
                hotBlockedSegment = i;
                return new(false, false, false, 0f, default, sphereCenters);
            }

            var support = probe.ProbeFootSupport(landingProbe, 0.28f, 0.28f);

            if (!support.IsSupported ||
                MathF.Abs(support.GroundY - runway.TargetSurfaceY) > 0.25f ||
                support.DiscOverlap < 0.035f)
            {
                hotBlockedSegment = i;
                return new(false, false, false, 0f, default, sphereCenters);
            }

            var finalLandFoot = new Vector3(arrestedXZ.X, support.GroundY, arrestedXZ.Z);
            var dropHit       = probe.SweepBodySphere(new(arrestedXZ.X, footYAtHit, arrestedXZ.Z), finalLandFoot + new Vector3(0f, 0.02f, 0f), maxAllowedLandingY);

            if (dropHit.IsBlocked)
                return new(false, false, false, 0f, default, sphereCenters);

            var clampedTraj = new List<Vector3>(i + 2);

            for (var k = 0; k < i; ++k)
                clampedTraj.Add(sphereCenters[k]);

            clampedTraj.Add(new(arrestedXZ.X, footYAtHit + WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y, arrestedXZ.Z));
            clampedTraj.Add(finalLandFoot + centerOffset);

            return new(true, false, true, support.DiscOverlap, finalLandFoot, clampedTraj);
        }

        return new(true, hasComfort, false, 0f, default, sphereCenters);
    }

    private static Vector3 ResolveDirectionXZ
    (
        Vector3 from,
        Vector3 to,
        Vector3 fallbackStart
    )
    {
        var vec = (to - from) with { Y = 0f };

        if (vec.LengthSquared() >= 0.0025f)
            return Vector3.Normalize(vec);

        var fb = (to - fallbackStart) with { Y = 0f };
        return fb.LengthSquared() >= 1e-4f ?
                   Vector3.Normalize(fb) :
                   Vector3.UnitZ;
    }

    private static bool TryWalkContinuouslyOnPlatform
    (
        IGroundSupportProbe probe,
        Vector3             fromPos,
        Vector3             toPos,
        out Vector3         resolvedToPos
    )
    {
        resolvedToPos = toPos;
        var originSample = probe.ProbeFootSupport(fromPos, 0.55f, 0.55f);

        if (!originSample.IsSupported)
            return false;

        var horizDist = ((toPos - fromPos) with { Y = 0f }).Length();

        if (horizDist <= 0.04f)
        {
            resolvedToPos = new(toPos.X, originSample.GroundY, toPos.Z);
            return true;
        }

        var steps      = Math.Clamp((int)MathF.Ceiling(horizDist / 0.12f), 1, 28);
        var prevPt     = new Vector3(fromPos.X, originSample.GroundY, fromPos.Z);
        var maxLanding = originSample.GroundY + WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT;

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

        resolvedToPos = prevPt;
        return true;
    }

    private static (float LiftoffSpeed, float WindupRoll) SimulateWindup
    (
        float initialSpeed,
        float maxSpeed,
        float acceleration,
        float dt,
        float moveDt,
        int   frames
    )
    {
        var v    = Math.Clamp(initialSpeed, 0f, maxSpeed);
        var roll = 0f;

        for (var i = 0; i < frames; ++i)
        {
            v    = MathF.Min(maxSpeed, v + (acceleration * dt));
            roll += v * moveDt;
        }

        return (v, roll);
    }

    private static JumpRunwayProfile BuildRunwayProfile
    (
        in JumpTakeoffPlanRequest request,
        IGroundSupportProbe       probe,
        Vector3                   originPos,
        Vector3                   aimTarget,
        Vector3                   dirXZ,
        float                     distToEndXZ
    )
    {
        var originSample = probe.ProbeFootSupport(originPos, maxStepUp: 0.65f, maxStepDown: 0.65f);

        if (!originSample.IsSupported)
        {
            return new
            (
                originPos,
                aimTarget,
                dirXZ,
                originPos.Y,
                0f,
                false,
                distToEndXZ,
                0f,
                0f,
                originPos,
                originPos,
                false,
                aimTarget.Y,
                0f,
                0f,
                0f,
                0f,
                [originPos],
                []
            );
        }

        var baseY = originSample.GroundY;
        ResolveNavmeshTopologicalLimits(request.GroundMesh, originPos, baseY, dirXZ, out var navBackLimit, out var navFwdLimit);

        var maxAllowedFwd  = MathF.Min(MAX_FORWARD_SCAN_DIST,  navFwdLimit  + WorldCharacterPhysics.COLLISION_SPHERE_RADIUS + 0.35f);
        var maxAllowedBack = MathF.Min(MAX_BACKWARD_SCAN_DIST, navBackLimit + WorldCharacterPhysics.COLLISION_SPHERE_RADIUS + 0.35f);
        var fwdScanCap     = MathF.Min(maxAllowedFwd, distToEndXZ + 0.35f);

        var backPoints = new List<Vector3>(24);
        var fwdPoints  = new List<Vector3>(24);

        var originPt       = new Vector3(originPos.X, baseY, originPos.Z);
        var maxLanding     = baseY + WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT;
        var originHasClear = probe.HasBodySphereClearance(originPt, originPt, maxLanding);
        var escapedContact = originHasClear;
        var pendingBack    = originHasClear ? null : new List<Vector3>(6);
        var backOffset     = 0f;
        var prevBack       = originPt;
        var dBack          = escapedContact ? RUNWAY_COARSE_STEP : EAVE_ESCAPE_STEP;

        while (dBack <= maxAllowedBack + 1e-4f)
        {
            var probePos = new Vector3
            (
                originPos.X - (dirXZ.X * dBack),
                prevBack.Y,
                originPos.Z - (dirXZ.Z * dBack)
            );
            var sample = probe.ProbeFootSupport(probePos, 0.38f, 0.38f);

            if (!sample.IsSupported || MathF.Abs(sample.GroundY - prevBack.Y) > 0.32f)
                break;

            var nextPt = new Vector3(probePos.X, sample.GroundY, probePos.Z);

            if (!escapedContact)
            {
                if (dBack > 0.28f)
                    break;

                if (probe.HasBodySphereClearance(nextPt, nextPt, maxLanding))
                {
                    escapedContact = true;

                    if (pendingBack != null)
                        backPoints.AddRange(pendingBack);

                    backOffset = -dBack;
                    prevBack   = nextPt;
                    backPoints.Add(nextPt);
                    dBack += RUNWAY_COARSE_STEP;
                }
                else
                {
                    pendingBack?.Add(nextPt);
                    prevBack = nextPt;
                    dBack   += EAVE_ESCAPE_STEP;
                }

                continue;
            }

            if (!probe.HasBodySphereClearance(prevBack, nextPt, maxLanding))
                break;

            backOffset = -dBack;
            prevBack   = nextPt;
            backPoints.Add(nextPt);
            dBack += RUNWAY_COARSE_STEP;
        }

        // Binary-search refine BackSupportOffset (~1.7cm accuracy).
        if (escapedContact && -backOffset < maxAllowedBack - 1e-4f)
        {
            var lo   = -backOffset;
            var hi   = MathF.Min(maxAllowedBack, lo + RUNWAY_COARSE_STEP);
            var best = prevBack;

            for (var iter = 0; iter < BACK_BOUNDARY_REFINE_STEPS; ++iter)
            {
                var mid      = (lo + hi) * 0.5f;
                var probePos = new Vector3(originPos.X - (dirXZ.X * mid), best.Y, originPos.Z - (dirXZ.Z * mid));
                var sample   = probe.ProbeFootSupport(probePos, 0.38f, 0.38f);

                if (sample.IsSupported && MathF.Abs(sample.GroundY - best.Y) <= 0.32f)
                {
                    var nextPt = new Vector3(probePos.X, sample.GroundY, probePos.Z);

                    if (probe.HasBodySphereClearance(best, nextPt, maxLanding))
                    {
                        lo   = mid;
                        best = nextPt;
                        continue;
                    }
                }

                hi = mid;
            }

            if (lo > -backOffset + 1e-4f)
            {
                backOffset = -lo;
                prevBack   = best;
                backPoints.Add(best);
            }
        }

        var fwdOffset = 0f;
        var prevFwd   = originPt;

        for (var d = RUNWAY_COARSE_STEP; d <= fwdScanCap + 1e-4f; d += RUNWAY_COARSE_STEP)
        {
            var probePos = new Vector3
            (
                originPos.X + (dirXZ.X * d),
                prevFwd.Y,
                originPos.Z + (dirXZ.Z * d)
            );
            var sample = probe.ProbeFootSupport(probePos, 0.38f, 0.38f);

            if (!sample.IsSupported || MathF.Abs(sample.GroundY - prevFwd.Y) > 0.32f)
                break;

            var nextPt = new Vector3(probePos.X, sample.GroundY, probePos.Z);

            if (!probe.HasBodySphereClearance(prevFwd, nextPt, maxLanding))
                break;

            fwdOffset = d;
            prevFwd   = nextPt;
            fwdPoints.Add(nextPt);
        }

        // Binary-search refine ForwardSupportOffset down to ~4mm accuracy.
        if (fwdOffset < fwdScanCap - 1e-4f)
        {
            var lo   = fwdOffset;
            var hi   = MathF.Min(fwdScanCap, fwdOffset + RUNWAY_COARSE_STEP);
            var best = prevFwd;

            for (var iter = 0; iter < BOUNDARY_REFINE_STEPS; ++iter)
            {
                var mid      = (lo + hi) * 0.5f;
                var probePos = new Vector3(originPos.X + (dirXZ.X * mid), best.Y, originPos.Z + (dirXZ.Z * mid));
                var sample   = probe.ProbeFootSupport(probePos, 0.38f, 0.38f);

                if (sample.IsSupported && MathF.Abs(sample.GroundY - best.Y) <= 0.32f)
                {
                    var nextPt = new Vector3(probePos.X, sample.GroundY, probePos.Z);

                    if (probe.HasBodySphereClearance(best, nextPt, maxLanding))
                    {
                        lo   = mid;
                        best = nextPt;
                        continue;
                    }
                }

                hi = mid;
            }

            if (lo > fwdOffset + 1e-4f)
            {
                fwdOffset = lo;
                prevFwd   = best;
                fwdPoints.Add(best);
            }
        }

        var runwayPoints = new List<Vector3>(backPoints.Count + 1 + fwdPoints.Count);

        for (var i = backPoints.Count - 1; i >= 0; --i)
            runwayPoints.Add(backPoints[i]);

        runwayPoints.Add(originPt);
        runwayPoints.AddRange(fwdPoints);

        // Outward-march target support scan around aimTarget (u = 0 at aimTarget):
        // probes only the connected target surface cluster instead of sweeping dozens of empty-air points.
        var isClimbJump          = aimTarget.Y - baseY > WorldCharacterPhysics.MAX_CLIMB_HEIGHT;
        var isSameOrLowerGapJump = !isClimbJump && fwdOffset < distToEndXZ - 0.15f;
        var minTargetU           = isSameOrLowerGapJump ?
                                       MathF.Max(-TARGET_BACK_SCAN_DIST, (fwdOffset + 0.10f) - distToEndXZ) :
                                       -TARGET_BACK_SCAN_DIST;

        bool TrySampleTarget(float u, float refY, out GroundSupportSample sample, out Vector3 worldPt)
        {
            var pos = new Vector3(aimTarget.X + (dirXZ.X * u), refY, aimTarget.Z + (dirXZ.Z * u));
            sample  = probe.ProbeFootSupport(pos, 0.55f, 0.45f);
            worldPt = default;

            if (!sample.IsSupported)
                return false;

            if (isClimbJump && sample.GroundY > baseY + WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT + 0.02f)
                return false;

            worldPt = new(pos.X, sample.GroundY, pos.Z);
            return true;
        }

        var                 foundAnchor   = false;
        var                 anchorU       = 0f;
        GroundSupportSample anchorSample  = default;
        Vector3             anchorWorldPt = default;

        foreach (var off in AnchorSearchOffsets)
        {
            if (off < minTargetU - 1e-4f || off > TARGET_FORWARD_SCAN_DIST + 1e-4f)
                continue;

            if (TrySampleTarget(off, aimTarget.Y, out anchorSample, out anchorWorldPt))
            {
                foundAnchor = true;
                anchorU     = off;
                break;
            }
        }

        if (!foundAnchor)
        {
            return new
            (
                originPt,
                aimTarget,
                dirXZ,
                baseY,
                originSample.DiscOverlap,
                true,
                distToEndXZ,
                backOffset,
                fwdOffset,
                prevBack,
                prevFwd,
                false,
                aimTarget.Y,
                0f,
                0f,
                0f,
                0f,
                runwayPoints,
                []
            );
        }

        var targetBackPts = new List<Vector3>(12);
        var targetFwdPts  = new List<Vector3>(16);
        var targetMinU    = anchorU;
        var targetMaxU    = anchorU;
        var minEdgeRefY   = anchorSample.GroundY;
        var maxEdgeRefY   = anchorSample.GroundY;
        var centerMinU    = anchorSample.IsCenterOnSurface ? anchorU : float.PositiveInfinity;
        var centerMaxU    = anchorSample.IsCenterOnSurface ? anchorU : float.NegativeInfinity;

        for (var u = anchorU - TARGET_COARSE_STEP; u >= minTargetU - 1e-4f; u -= TARGET_COARSE_STEP)
        {
            var clampedU = MathF.Max(minTargetU, u);

            if (!TrySampleTarget(clampedU, minEdgeRefY, out var smp, out var pt) ||
                MathF.Abs(smp.GroundY - minEdgeRefY) > 0.35f)
                break;

            targetMinU  = clampedU;
            minEdgeRefY = smp.GroundY;
            targetBackPts.Add(pt);

            if (smp.IsCenterOnSurface)
            {
                centerMinU = MathF.Min(centerMinU, clampedU);
                centerMaxU = MathF.Max(centerMaxU, clampedU);
            }

            if (clampedU <= minTargetU + 1e-4f)
                break;
        }

        for (var u = anchorU + TARGET_COARSE_STEP; u <= TARGET_FORWARD_SCAN_DIST + 1e-4f; u += TARGET_COARSE_STEP)
        {
            var clampedU = MathF.Min(TARGET_FORWARD_SCAN_DIST, u);

            if (!TrySampleTarget(clampedU, maxEdgeRefY, out var smp, out var pt) ||
                MathF.Abs(smp.GroundY - maxEdgeRefY) > 0.35f)
                break;

            targetMaxU  = clampedU;
            maxEdgeRefY = smp.GroundY;
            targetFwdPts.Add(pt);

            if (smp.IsCenterOnSurface)
            {
                centerMinU = MathF.Min(centerMinU, clampedU);
                centerMaxU = MathF.Max(centerMaxU, clampedU);
            }

            if (clampedU >= TARGET_FORWARD_SCAN_DIST - 1e-4f)
                break;
        }

        // Binary-search refine TargetSupportMinOffset down to ~4mm accuracy.
        if (targetMinU > minTargetU + 1e-4f)
        {
            var     lo     = MathF.Max(minTargetU, targetMinU - TARGET_COARSE_STEP);
            var     hi     = targetMinU;
            Vector3 bestPt = targetBackPts.Count > 0 ? targetBackPts[^1] : anchorWorldPt;

            for (var iter = 0; iter < BOUNDARY_REFINE_STEPS; ++iter)
            {
                var mid = (lo + hi) * 0.5f;

                if (TrySampleTarget(mid, minEdgeRefY, out var smp, out var pt) &&
                    MathF.Abs(smp.GroundY - minEdgeRefY) <= 0.35f)
                {
                    hi     = mid;
                    bestPt = pt;

                    if (smp.IsCenterOnSurface)
                    {
                        centerMinU = MathF.Min(centerMinU, mid);
                        centerMaxU = MathF.Max(centerMaxU, mid);
                    }
                }
                else
                {
                    lo = mid;
                }
            }

            if (hi < targetMinU - 1e-4f)
            {
                targetMinU = hi;
                targetBackPts.Add(bestPt);
            }
        }

        // Binary-search refine TargetSupportMaxOffset down to ~4mm accuracy.
        if (targetMaxU < TARGET_FORWARD_SCAN_DIST - 1e-4f)
        {
            var     lo     = targetMaxU;
            var     hi     = MathF.Min(TARGET_FORWARD_SCAN_DIST, targetMaxU + TARGET_COARSE_STEP);
            Vector3 bestPt = targetFwdPts.Count > 0 ? targetFwdPts[^1] : anchorWorldPt;

            for (var iter = 0; iter < BOUNDARY_REFINE_STEPS; ++iter)
            {
                var mid = (lo + hi) * 0.5f;

                if (TrySampleTarget(mid, maxEdgeRefY, out var smp, out var pt) &&
                    MathF.Abs(smp.GroundY - maxEdgeRefY) <= 0.35f)
                {
                    lo     = mid;
                    bestPt = pt;

                    if (smp.IsCenterOnSurface)
                    {
                        centerMinU = MathF.Min(centerMinU, mid);
                        centerMaxU = MathF.Max(centerMaxU, mid);
                    }
                }
                else
                {
                    hi = mid;
                }
            }

            if (lo > targetMaxU + 1e-4f)
            {
                targetMaxU = lo;
                targetFwdPts.Add(bestPt);
            }
        }

        if (!float.IsFinite(centerMinU))
        {
            var midU = (targetMinU + targetMaxU) * 0.5f;
            centerMinU = midU;
            centerMaxU = midU;
        }

        var targetPoints = new List<Vector3>(targetBackPts.Count + 1 + targetFwdPts.Count);

        for (var i = targetBackPts.Count - 1; i >= 0; --i)
            targetPoints.Add(targetBackPts[i]);

        targetPoints.Add(anchorWorldPt);
        targetPoints.AddRange(targetFwdPts);

        return new
        (
            originPt,
            aimTarget,
            dirXZ,
            baseY,
            originSample.DiscOverlap,
            true,
            distToEndXZ,
            backOffset,
            fwdOffset,
            prevBack,
            prevFwd,
            true,
            anchorSample.GroundY,
            targetMinU,
            targetMaxU,
            centerMinU,
            centerMaxU,
            runwayPoints,
            targetPoints
        );
    }

    private static void ResolveNavmeshTopologicalLimits
    (
        DtNavMesh? mesh,
        Vector3    origin,
        float      baseY,
        Vector3    dirXZ,
        out float  backLimit,
        out float  fwdLimit
    )
    {
        backLimit = MAX_BACKWARD_SCAN_DIST;
        fwdLimit  = MAX_FORWARD_SCAN_DIST;

        if (mesh == null)
            return;

        var query  = new DtNavMeshQuery(mesh);
        var status = query.FindNearestPoly
        (
            new Vector3(origin.X, baseY, origin.Z).ToRecast(),
            new(0.75f, 0.75f, 0.75f),
            NavFilter,
            out var startRef,
            out var startPt,
            out _
        );

        if (status.Failed() || startRef == 0 || MathF.Abs(startPt.Y - baseY) > 0.65f)
            return;

        Span<long> path  = stackalloc long[32];
        var        start = startPt.ToSystem();

        var fwdTarget = start + (dirXZ * MAX_FORWARD_SCAN_DIST);
        var fwdStatus = query.Raycast(startRef, startPt, fwdTarget.ToRecast(), NavFilter, out var fwdT, out _, path, out _, path.Length);

        if (fwdStatus.Succeeded() && fwdT < 1f)
            fwdLimit = MathF.Max(0f, fwdT) * MAX_FORWARD_SCAN_DIST;

        var backTarget = start - (dirXZ * MAX_BACKWARD_SCAN_DIST);
        var backStatus = query.Raycast(startRef, startPt, backTarget.ToRecast(), NavFilter, out var backT, out _, path, out _, path.Length);

        if (backStatus.Succeeded() && backT < 1f)
            backLimit = MathF.Max(0f, backT) * MAX_BACKWARD_SCAN_DIST;
    }

    private static float? ComputeUnconstrainedPressDist
    (
        JumpRunwayProfile runway,
        float             maxRunSpeed,
        float             runAccel,
        float             dt
    )
    {
        var deltaY = runway.TargetSurfaceY - runway.BaseY;

        if (!WorldCharacterPhysics.TryComputeDiscreteJumpLandingTimeWindow(deltaY, dt, out _, out var fallTime))
            return null;

        var moveDt       = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var windupFrames = Math.Max(1, (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dt));
        var (v, roll)    = SimulateWindup(maxRunSpeed, maxRunSpeed, runAccel, dt, moveDt, windupFrames);
        var rem          = MathF.Max(0f, dt + WorldCharacterPhysics.JUMP_WINDUP_SECONDS - (windupFrames * dt)) + fallTime;
        return roll + (v * (moveDt / dt) * rem);
    }

    private static List<Vector3> BuildTrajectorySphereCenters
    (
        JumpRunwayProfile runway,
        float             pressOffset,
        Vector3           pressFootPos,
        float             liftoffOffset,
        Vector3           liftoffFootPos,
        float             effectiveAirSpeed,
        float             verticalArcSeconds
    )
    {
        const float CENTER_Y = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y;

        var pts = new List<Vector3>(AIR_SEGMENTS + 3)
        {
            pressFootPos with { Y = pressFootPos.Y + CENTER_Y }
        };

        if (MathF.Abs(liftoffOffset - pressOffset) > 1e-3f)
            pts.Add(liftoffFootPos with { Y = liftoffFootPos.Y + CENTER_Y });

        var safeArcSeconds = MathF.Max(0.02f, verticalArcSeconds);

        for (var i = 1; i <= AIR_SEGMENTS; ++i)
        {
            var t     = safeArcSeconds * (i / (float)AIR_SEGMENTS);
            var dist  = effectiveAirSpeed * t;
            var yOff  = WorldCharacterPhysics.EvaluateJumpHeight(t);
            var world = new Vector3
            (
                liftoffFootPos.X + (runway.DirectionXZ.X * dist),
                liftoffFootPos.Y + yOff + CENTER_Y,
                liftoffFootPos.Z + (runway.DirectionXZ.Z * dist)
            );
            pts.Add(world);
        }

        return pts;
    }

    private static Vector3 SampleRunwayPoint
    (
        JumpRunwayProfile runway,
        float             offset
    )
    {
        var pts = runway.RunwayPoints;

        if (pts.Count == 0)
            return runway.Origin + (runway.DirectionXZ * offset);

        if (pts.Count == 1)
        {
            return new
            (
                runway.Origin.X + (runway.DirectionXZ.X * offset),
                pts[0].Y,
                runway.Origin.Z + (runway.DirectionXZ.Z * offset)
            );
        }

        var clamped = Math.Clamp(offset, runway.BackSupportOffset, runway.ForwardSupportOffset);
        var lo      = 0;
        var hi      = pts.Count - 1;

        while (hi - lo > 1)
        {
            var mid  = (lo + hi) >> 1;
            var sMid = Vector3.Dot((pts[mid] - runway.Origin) with { Y = 0f }, runway.DirectionXZ);

            if (sMid <= clamped)
                lo = mid;
            else
                hi = mid;
        }

        var s0   = Vector3.Dot((pts[lo] - runway.Origin) with { Y = 0f }, runway.DirectionXZ);
        var s1   = Vector3.Dot((pts[hi] - runway.Origin) with { Y = 0f }, runway.DirectionXZ);
        var span = s1 - s0;
        var t    = span > 1e-5f ? Math.Clamp((clamped - s0) / span, 0f, 1f) : 0f;
        var y    = pts[lo].Y + ((pts[hi].Y - pts[lo].Y) * t);

        return new
        (
            runway.Origin.X + (runway.DirectionXZ.X * offset),
            y,
            runway.Origin.Z + (runway.DirectionXZ.Z * offset)
        );
    }

    private static Vector3 SampleTargetPoint
    (
        JumpRunwayProfile runway,
        float             targetOffset
    )
    {
        var targetOrigin = runway.Origin + (runway.DirectionXZ * runway.DistToTargetXZ);
        return new
        (
            targetOrigin.X + (runway.DirectionXZ.X * targetOffset),
            runway.TargetSurfaceY,
            targetOrigin.Z + (runway.DirectionXZ.Z * targetOffset)
        );
    }

    private static float ComputeDiagnosticError
    (
        JumpTakeoffCandidate candidate
    )
    {
        var liftoffPenalty = candidate.LiftoffSupportMargin < 0f ?
                                 (-candidate.LiftoffSupportMargin * 4.0f) + 0.5f :
                                 0f;
        var landPenalty = candidate.LandingMargin < 0f ?
                              -candidate.LandingMargin :
                              0f;
        var collPenalty = candidate.HasBodyClearance ? 0f : 1.5f;
        return liftoffPenalty + landPenalty + collPenalty + (MathF.Abs(candidate.StartOffset) * 0.05f);
    }

    private static JumpTakeoffCandidate BuildBestEffortDiagnosticCandidate
    (
        JumpRunwayProfile runway,
        float             currentSpeed,
        float             maxRunSpeed,
        float             runAccel,
        float             dt,
        string            reason
    )
    {
        var moveDt       = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var windupFrames = Math.Max(1, (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dt));
        var speed        = MathF.Max(currentSpeed, maxRunSpeed);
        var (v, roll)    = SimulateWindup(speed, maxRunSpeed, runAccel, dt, moveDt, windupFrames);
        var airScale     = moveDt / dt;
        var preLiftoff   = MathF.Max(0f, dt + WorldCharacterPhysics.JUMP_WINDUP_SECONDS - (windupFrames * dt));
        var totalRoll    = roll + (v * airScale * preLiftoff);
        var pressOff     = Math.Clamp(runway.ForwardSupportOffset - totalRoll, runway.BackSupportOffset, runway.ForwardSupportOffset);
        var liftoffOff   = pressOff + totalRoll;
        var startPos     = SampleRunwayPoint(runway, runway.BackSupportOffset);
        var pressPos     = SampleRunwayPoint(runway, pressOff);
        var liftoffPos   = SampleRunwayPoint(runway, liftoffOff);
        var deltaY       = runway.TargetSurfaceY - liftoffPos.Y;

        var hasLandingWindow = WorldCharacterPhysics.TryComputeDiscreteJumpLandingTimeWindow(deltaY, dt, out _, out var fallTime);
        var verticalTime     = hasLandingWindow ?
                                   fallTime :
                                   WorldCharacterPhysics.JUMP_SPEED / WorldCharacterPhysics.GRAVITY;

        var travel  = totalRoll + (v * airScale * verticalTime);
        var landOff = (pressOff + travel) - runway.DistToTargetXZ;
        var landPos = SampleTargetPoint(runway, landOff);
        var traj    = BuildTrajectorySphereCenters(runway, pressOff, pressPos, liftoffOff, liftoffPos, v * airScale, verticalTime);

        return new
        (
            JumpCandidateFeasibility.Infeasible,
            JumpMotionMode.RepositionRun,
            runway.BackSupportOffset,
            pressOff,
            liftoffOff,
            startPos,
            pressPos,
            liftoffPos,
            speed,
            v,
            0,
            windupFrames,
            totalRoll,
            travel,
            travel,
            travel,
            landPos,
            landPos,
            landPos,
            runway.ForwardSupportOffset - liftoffOff,
            MathF.Min(landOff - runway.TargetSupportMinOffset, runway.TargetSupportMaxOffset - landOff),
            float.NegativeInfinity,
            true,
            reason,
            traj,
            HasComfortClearance: false
        );
    }

    private static string BuildInfeasibleSummary
    (
        JumpRunwayProfile     runway,
        JumpTakeoffCandidate? diagnostic,
        float?                unconstrainedPressDist
    )
    {
        var edgeDistToEnd = runway.ForwardCutoffDistanceToTarget;

        if (unconstrainedPressDist is { } reqDist && edgeDistToEnd > reqDist + 0.05f)
        {
            return $"前方支撑在距落点 {edgeDistToEnd:f2}m 处截止 (仅可前进 {runway.ForwardSupportOffset:f2}m)，无法到达约 {reqDist:f2}m 的起跳窗口";
        }

        if (diagnostic is { RejectionReason.Length: > 0 })
            return diagnostic.RejectionReason;

        return $"受支撑跑道 [{runway.BackSupportOffset:f2}..+{runway.ForwardSupportOffset:f2}]m 内无可行起跳候选";
    }

    /// <summary>
    ///     Scoped 1mm-precision foot-support memoizer shared across all 2D corridors within a single <see cref="Evaluate" /> call.
    /// </summary>
    private sealed class ScopedSupportProbeCache
    (
        IGroundSupportProbe inner
    ) : IGroundSupportProbe
    {
        private readonly record struct FootProbeKey
        (
            int   X,
            int   Y,
            int   Z,
            short StepUp,
            short StepDown,
            short Radius
        );

        private readonly Dictionary<FootProbeKey, GroundSupportSample> footCache = new(128);

        public bool IsAvailable => inner.IsAvailable;

        public GroundSupportSample ProbeFootSupport
        (
            Vector3 footPosition,
            float   maxStepUp   = WorldCharacterPhysics.MAX_CLIMB_HEIGHT,
            float   maxStepDown = 0.45f,
            float   footRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS
        )
        {
            var key = new FootProbeKey
            (
                (int)MathF.Round(footPosition.X * 1000f),
                (int)MathF.Round(footPosition.Y * 50f),
                (int)MathF.Round(footPosition.Z * 1000f),
                (short)Math.Clamp((int)MathF.Round(maxStepUp   * 200f), short.MinValue, short.MaxValue),
                (short)Math.Clamp((int)MathF.Round(maxStepDown * 200f), short.MinValue, short.MaxValue),
                (short)Math.Clamp((int)MathF.Round(footRadius  * 200f), short.MinValue, short.MaxValue)
            );

            if (footCache.TryGetValue(key, out var cached))
                return cached;

            var sample = inner.ProbeFootSupport(footPosition, maxStepUp, maxStepDown, footRadius);
            footCache[key] = sample;
            return sample;
        }

        public BodySphereSweepHit SweepBodySphere
        (
            Vector3 fromFootPosition,
            Vector3 toFootPosition,
            float   maxWalkableLandingY,
            float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
            float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
        ) =>
            inner.SweepBodySphere(fromFootPosition, toFootPosition, maxWalkableLandingY, sphereRadius, sphereCenterY);

        public bool HasBodySphereClearance
        (
            Vector3 fromFootPosition,
            Vector3 toFootPosition,
            float   maxWalkableLandingY,
            float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
            float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
        ) =>
            inner.HasBodySphereClearance(fromFootPosition, toFootPosition, maxWalkableLandingY, sphereRadius, sphereCenterY);
    }
}
