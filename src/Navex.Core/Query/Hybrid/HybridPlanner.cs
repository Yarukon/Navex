using System.Numerics;
using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Data;
using Navex.Core.Data.Flight;
using Navex.Core.Data.Ground;
using Navex.Core.Extensions;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.Query.Flight;
using Navex.Core.World;

namespace Navex.Core.Query.Hybrid;

public sealed class HybridPlanner
(
    IGroundPlanner      groundPlanner,
    IFlightPlanner      flightPlanner,
    IGroundSpatialQuery groundQuery,
    IFlightSpatialQuery flightQuery
) : IHybridPlanner
{
    private const float SHORT_GROUND_DISTANCE_SQ = 12f * 12f;

    private const float SHORT_GROUND_MAX_DY = 2f;

    private const float TAKEOFF_CLEARANCE_Y = 2.5f;

    private const float LAND_APPROACH_Y = 2.0f;

    private const float LAND_GROUND_SEARCH_Y = 2.5f;

    private const float LAND_ABOVE_GROUND_MARGIN = 2.0f;

    private const float LAND_BELOW_GROUND_MARGIN = 1.5f;

    private const float LAND_OFFMESH_SNAP_MIN_XZ = 2.0f;

    private const float LAND_OFFMESH_SNAP_MAX_XZ = 4.0f;

    private const float LAND_DIRECT_MAX_HORIZ_SQ = 1.5f * 1.5f;

    private const float LAND_DIRECT_START_MAX_HORIZ_SQ = 2.0f * 2.0f;

    private const float DIVE_ENTRY_CLEARANCE_Y = 1.0f;

    private const float DIVE_EXIT_APPROACH_OFFSET_Y = 1.5f;

    private const float DIVE_TRANSITION_SEARCH_RADIUS = 160f;

    private const float SURFACE_CROSSING_SAMPLE_STEP = 2.0f;

    private const float SURFACE_CROSSING_MARGIN_Y = 0.5f;

    private static readonly Vector3 OpenProbeHalfExtents = new(2.5f, 1.5f, 2.5f);

    private static readonly DtQueryDefaultFilter DryGroundFilter = new
    (
        (int)NavmeshPolyFlags.Ground,
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private static readonly DtQueryDefaultFilter LandableGroundFilter = new
    (
        (int)NavmeshPolyFlags.Ground,
        (int)(NavmeshPolyFlags.Unreachable | NavmeshPolyFlags.Unlandable),
        []
    );

    private static readonly DtQueryDefaultFilter WaterSurfaceFilter = new
    (
        (int)NavmeshPolyFlags.Water,
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    private const float WATER_SURFACE_MIN_DEPTH = LAND_APPROACH_Y + WorldCharacterPhysics.FLIGHT_SWIM_DEPTH;

    private const float WATER_SURFACE_MAX_DEPTH = 30f;

    private const float WATER_COLUMN_BED_MARGIN = 1.5f;

    private const float WATER_COLUMN_SURFACE_MARGIN = 3.5f;

    private const float TOUCHDOWN_MAX_WALK = 80f;

    private const int TOUCHDOWN_MAX_POLYS = 4096;

    private const float TOUCHDOWN_INSET = 1.5f;

    private const float TOUCHDOWN_MIN_CLEARANCE = 0.6f;

    private static readonly float[] LandingSearchRadii = [1.5f, 3.0f, 4.5f, 6.0f, 7.5f];

    private const int LANDING_SEARCH_ANGLE_STEPS = 12;

    private const int LANDING_SEARCH_MAX_POLYS = 128;

    private const float LANDING_SEARCH_MAX_RADIUS = 8.0f;

    private const float LANDING_SEARCH_MAX_DY = 3.5f;

    private readonly record struct SurfaceCrossing
    (
        int     StepIndex,
        Vector3 UnderwaterPoint,
        Vector3 EntryPoint,
        Vector3 ExitPoint
    );

    public NavigationPath Plan
    (
        NavData            data,
        HybridQueryRequest request,
        CancellationToken  cancel = default
    )
    {
        ArgumentNullException.ThrowIfNull(data);

        if (!request.Start.IsFinite() ||
            !request.Destination.IsFinite())
        {
            return NavigationPath.Failed
            (
                request.PreferFlight ?
                    NavigationMode.Flight :
                    NavigationMode.Ground,
                request.Destination,
                request.DestinationTolerance
            );
        }

        cancel.ThrowIfCancellationRequested();

        var ground    = data.Ground;
        var flight    = data.Flight;
        var diveLayer = ground?.DiveLayer ?? DiveLayerData.Empty;

        var startUnderwater = request.StartInDive ?? diveLayer.IsUnderwater(request.Start);
        var endUnderwater   = diveLayer.IsUnderwater(request.Destination);

        return (startUnderwater, endUnderwater) switch
        {
            (true, true)   => PlanUnderwaterToUnderwater(flight, request, cancel),
            (false, true)  => PlanSurfaceToUnderwater(ground, flight, data.Links, diveLayer, request, cancel),
            (true, false)  => PlanUnderwaterToSurface(ground, flight, data.Links, diveLayer, request, cancel),
            (false, false) => PlanSurfaceToSurface(ground, flight, data.Links, request, cancel)
        };
    }

    private NavigationPath PlanSurfaceToSurface
    (
        GroundNavData?     ground,
        FlightNavData?     flight,
        LogicalLinkSet     links,
        HybridQueryRequest request,
        CancellationToken  cancel
    )
    {
        NavigationPath surfaceResult;

        if (!request.PreferFlight ||
            flight == null)
        {
            surfaceResult = ground != null ?
                                groundPlanner.Plan(ground, links, ToGroundRequest(request), cancel) :
                                NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);
        }
        else if (ground == null)
            surfaceResult = flightPlanner.Plan(flight, ToFlightRequest(request), cancel);
        else
        {
            var delta  = request.Destination - request.Start;
            var distSq = delta.LengthSquared();

            if (request.AllowGroundFallback      &&
                request.StartInFlight != true    &&
                distSq <= SHORT_GROUND_DISTANCE_SQ &&
                MathF.Abs(delta.Y) <= SHORT_GROUND_MAX_DY)
            {
                var shortGround = groundPlanner.Plan(ground, links, ToGroundRequest(request), cancel);

                if (shortGround.Status is PathfindStatus.Complete or PathfindStatus.ReachedWithinRange)
                    return shortGround;
            }

            bool? takeoffOverride = request.StartInFlight == true ?
                                        false :
                                        null;
            var surfaceFloor = ground.DiveLayer.HasDiveZones ?
                                   ground.DiveLayer :
                                   null;
            // The bed of deep swim-only water cannot be flown to; stop at the surface above it.
            var overDeepWater = TryFindWaterSurfaceAbove(ground, flight, request.Destination, out var waterSurface);
            var flightRequest = overDeepWater ?
                                    request with { Destination = waterSurface } :
                                    request;
            var flightPath = TryPlanFlightWithTransitions(ground, flight, links, flightRequest, takeoffOverride, !overDeepWater, surfaceFloor, cancel) with
            {
                RequestedDestination = request.Destination
            };

            if (flightPath.Succeeded ||
                !request.AllowGroundFallback)
                surfaceResult = flightPath;
            else
            {
                cancel.ThrowIfCancellationRequested();
                surfaceResult = groundPlanner.Plan(ground, links, ToGroundRequest(request), cancel);
            }
        }

        if (!surfaceResult.Succeeded                                                       &&
            ground?.DiveLayer is { HasDiveZones: true } diveLayer                          &&
            request.AllowDive                                                              &&
            flight != null                                                                 &&
            TryResolveDiveTransition(diveLayer, request.Destination, request.Start, out _, out var refExit) &&
            request.Destination.Y <= refExit.Y + SURFACE_CROSSING_MARGIN_Y)
        {
            cancel.ThrowIfCancellationRequested();
            var cavePath = PlanSurfaceToUnderwater(ground, flight, links, diveLayer, request, cancel, requireDiveCrossing: true);

            if (cavePath.Succeeded)
                return cavePath;
        }

        return surfaceResult;
    }

    private NavigationPath PlanUnderwaterToUnderwater
    (
        FlightNavData?     flight,
        HybridQueryRequest request,
        CancellationToken  cancel
    )
    {
        if (!request.AllowDive ||
            flight == null)
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        var rawPath = flightPlanner.Plan(flight, ToFlightRequest(request), cancel);
        return rawPath.Succeeded ?
                   ConvertFlightStepsToDive(rawPath) :
                   rawPath;
    }

    private NavigationPath PlanSurfaceToUnderwater
    (
        GroundNavData?     ground,
        FlightNavData?     flight,
        LogicalLinkSet     links,
        DiveLayerData      diveLayer,
        HybridQueryRequest request,
        CancellationToken  cancel,
        bool               requireDiveCrossing = false
    )
    {
        if (flight == null ||
            !diveLayer.HasDiveZones)
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        if (request.PreferFlight &&
            TryPlanDirectSurfaceToUnderwater(ground, flight, links, diveLayer, request, cancel, out var directResult, requireDiveCrossing))
            return directResult;

        if (!request.AllowDive)
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        if (!TryResolveDiveTransition(diveLayer, request.Destination, request.Start, out var entryPoint, out var exitPoint))
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        var underwaterStart = ResolveUnderwaterTransitionPoint(flight, diveLayer, ref entryPoint, ref exitPoint);
        var underwaterPath = flightPlanner.Plan
        (
            flight,
            new(underwaterStart, request.Destination, request.DestinationTolerance, request.Avoidance),
            cancel
        );

        if (!underwaterPath.Succeeded ||
            (requireDiveCrossing && TryFindSurfaceCrossing(underwaterPath.Steps, diveLayer, true, out _)))
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        cancel.ThrowIfCancellationRequested();

        NavigationPath surfacePath;

        if (request.PreferFlight)
        {
            var approachTarget = entryPoint + new Vector3(0f, DIVE_ENTRY_CLEARANCE_Y, 0f);
            var surfaceRequest = request with
            {
                Destination = approachTarget,
                DestinationTolerance = 1.0f
            };
            surfacePath = ground != null ?
                              TryPlanFlightWithTransitions(ground, flight, links, surfaceRequest, request.StartInFlight == true ? false : null, false, diveLayer.HasDiveZones ? diveLayer : null, cancel) :
                              flightPlanner.Plan(flight, ToFlightRequest(surfaceRequest, diveLayer.HasDiveZones ? diveLayer : null), cancel);
        }
        else if (ground != null)
        {
            surfacePath = groundPlanner.Plan
            (
                ground,
                links,
                new(request.Start, entryPoint, 1.5f, request.Avoidance, request.ActiveConditionMask),
                cancel
            );
        }
        else
            return NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);

        if (!surfacePath.Succeeded)
            return NavigationPath.Failed(surfacePath.RequestedMode, request.Destination, request.DestinationTolerance);

        return CombineSurfaceToUnderwater(surfacePath, underwaterPath, entryPoint, underwaterStart, request);
    }

    private NavigationPath PlanUnderwaterToSurface
    (
        GroundNavData?     ground,
        FlightNavData?     flight,
        LogicalLinkSet     links,
        DiveLayerData      diveLayer,
        HybridQueryRequest request,
        CancellationToken  cancel
    )
    {
        if (flight == null ||
            !diveLayer.HasDiveZones)
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        if (request.AllowDive &&
            TryResolveDiveTransition(diveLayer, request.Destination, request.Start, out _, out var refExit) &&
            request.Destination.Y <= refExit.Y + SURFACE_CROSSING_MARGIN_Y)
        {
            var directDive = flightPlanner.Plan(flight, ToFlightRequest(request), cancel);

            if (directDive.Succeeded &&
                !TryFindSurfaceCrossing(directDive.Steps, diveLayer, true, out _))
                return ConvertFlightStepsToDive(directDive);
        }

        if (request.PreferFlight &&
            TryPlanDirectUnderwaterToSurface(ground, flight, links, diveLayer, request, cancel, out var directResult))
            return directResult;

        if (!request.AllowDive)
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        var primaryRef = request.PreferFlight ?
                             request.Start :
                             request.Destination;
        var secondaryRef = request.PreferFlight ?
                               request.Destination :
                               request.Start;

        if (!TryResolveDiveTransition(diveLayer, primaryRef, secondaryRef, out var entryPoint, out var exitPoint))
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        var underwaterExit = ResolveUnderwaterTransitionPoint(flight, diveLayer, ref entryPoint, ref exitPoint);
        var underwaterPath = flightPlanner.Plan
        (
            flight,
            new(request.Start, underwaterExit, 0.75f, request.Avoidance),
            cancel
        );

        if (!underwaterPath.Succeeded)
            return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

        cancel.ThrowIfCancellationRequested();

        var            surfaceStart = entryPoint + new Vector3(0f, 0.5f, 0f);
        NavigationPath surfacePath;

        if (request.PreferFlight)
        {
            var surfaceRequest = request with
            {
                Start = surfaceStart
            };
            surfacePath = ground != null ?
                              TryPlanFlightWithTransitions(ground, flight, links, surfaceRequest, false, true, diveLayer.HasDiveZones ? diveLayer : null, cancel) :
                              flightPlanner.Plan(flight, ToFlightRequest(surfaceRequest, diveLayer.HasDiveZones ? diveLayer : null), cancel);
        }
        else if (ground != null)
        {
            surfacePath = groundPlanner.Plan
            (
                ground,
                links,
                new(surfaceStart, request.Destination, request.DestinationTolerance, request.Avoidance, request.ActiveConditionMask),
                cancel
            );
        }
        else
            return NavigationPath.Failed(NavigationMode.Ground, request.Destination, request.DestinationTolerance);

        if (!surfacePath.Succeeded)
            return NavigationPath.Failed(surfacePath.RequestedMode, request.Destination, request.DestinationTolerance);

        return CombineUnderwaterToSurface(underwaterPath.Steps, surfacePath, underwaterExit, surfaceStart, request);
    }

    private bool TryPlanDirectSurfaceToUnderwater
    (
        GroundNavData?     ground,
        FlightNavData      flight,
        LogicalLinkSet     links,
        DiveLayerData      diveLayer,
        HybridQueryRequest request,
        CancellationToken  cancel,
        out NavigationPath result,
        bool               requireDiveCrossing = false
    )
    {
        result = null!;

        var directPath = ground != null ?
                             TryPlanFlightWithTransitions(ground, flight, links, request, request.StartInFlight == true ? false : null, true, null, cancel) :
                             flightPlanner.Plan(flight, ToFlightRequest(request), cancel);

        if (!directPath.Succeeded)
            return false;

        if (!TryFindSurfaceCrossing(directPath.Steps, diveLayer, false, out var crossing))
        {
            if (requireDiveCrossing)
                return false;

            result = directPath;
            return true;
        }

        if (!request.AllowDive)
        {
            result = NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);
            return true;
        }

        cancel.ThrowIfCancellationRequested();

        var entryPoint      = crossing.EntryPoint;
        var exitPoint       = crossing.ExitPoint;
        var underwaterStart = ResolveUnderwaterTransitionPoint(flight, diveLayer, ref entryPoint, ref exitPoint);
        var approachTarget  = entryPoint + new Vector3(0f, DIVE_ENTRY_CLEARANCE_Y, 0f);
        var surfaceFloor = diveLayer.HasDiveZones ?
                               diveLayer :
                               null;
        var surfaceRequest = request with
        {
            Destination = approachTarget,
            DestinationTolerance = 1.0f
        };
        var surfacePath = ground != null ?
                              TryPlanFlightWithTransitions(ground, flight, links, surfaceRequest, request.StartInFlight == true ? false : null, false, surfaceFloor, cancel) :
                              flightPlanner.Plan(flight, ToFlightRequest(surfaceRequest, surfaceFloor), cancel);

        if (!surfacePath.Succeeded)
            return false;

        cancel.ThrowIfCancellationRequested();

        var underwaterPath = flightPlanner.Plan
        (
            flight,
            new(underwaterStart, request.Destination, request.DestinationTolerance, request.Avoidance),
            cancel
        );

        if (!underwaterPath.Succeeded)
            return false;

        result = CombineSurfaceToUnderwater(surfacePath, underwaterPath, entryPoint, underwaterStart, request);
        return true;
    }

    private bool TryPlanDirectUnderwaterToSurface
    (
        GroundNavData?     ground,
        FlightNavData      flight,
        LogicalLinkSet     links,
        DiveLayerData      diveLayer,
        HybridQueryRequest request,
        CancellationToken  cancel,
        out NavigationPath result
    )
    {
        result = null!;

        bool? takeoffOverride = request.StartInDive == true ?
                                    false :
                                    null;
        var directPath = ground != null ?
                             TryPlanFlightWithTransitions(ground, flight, links, request, takeoffOverride, true, null, cancel) :
                             flightPlanner.Plan(flight, ToFlightRequest(request), cancel);

        if (!directPath.Succeeded)
            return false;

        if (!TryFindSurfaceCrossing(directPath.Steps, diveLayer, true, out var crossing))
        {
            if (request.StartInDive == true)
                return false;

            result = directPath;
            return true;
        }

        if (!request.AllowDive)
        {
            result = NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);
            return true;
        }

        cancel.ThrowIfCancellationRequested();

        var entryPoint = crossing.EntryPoint;
        var exitPoint  = crossing.ExitPoint;
        var underwaterExit = !flight.Volume.IsSolidWorld(crossing.UnderwaterPoint) ?
                                 crossing.UnderwaterPoint :
                                 ResolveUnderwaterTransitionPoint(flight, diveLayer, ref entryPoint, ref exitPoint);
        var underwaterSteps = BuildUnderwaterPrefixSteps(directPath.Steps, crossing.StepIndex, underwaterExit);

        if (underwaterSteps.Count == 0)
            return false;

        var surfaceStart = entryPoint + new Vector3(0f, 0.5f, 0f);
        var surfaceFloor = diveLayer.HasDiveZones ?
                               diveLayer :
                               null;
        var surfaceRequest = request with
        {
            Start = surfaceStart
        };
        var surfacePath = ground != null ?
                              TryPlanFlightWithTransitions(ground, flight, links, surfaceRequest, false, true, surfaceFloor, cancel) :
                              flightPlanner.Plan(flight, ToFlightRequest(surfaceRequest, surfaceFloor), cancel);

        if (!surfacePath.Succeeded)
            return false;

        result = CombineUnderwaterToSurface(underwaterSteps, surfacePath, underwaterExit, surfaceStart, request);
        return true;
    }

    private static bool TryFindSurfaceCrossing
    (
        IReadOnlyList<NavigationStep> steps,
        DiveLayerData                 diveLayer,
        bool                          exitingWater,
        out SurfaceCrossing           crossing
    )
    {
        crossing = default;

        for (var i = 0; i < steps.Count; ++i)
        {
            var step = steps[i];
            var len  = Vector3.Distance(step.Start, step.End);

            if (len <= 1e-3f)
                continue;

            var sampleCount = Math.Max(1, (int)MathF.Ceiling(len / SURFACE_CROSSING_SAMPLE_STEP));
            var prev        = step.Start;

            for (var s = 1; s <= sampleCount; ++s)
            {
                var cur = s == sampleCount ?
                              step.End :
                              Vector3.Lerp(step.Start, step.End, (float)s / sampleCount);
                var hasTrans = diveLayer.TryGetTransitionAt(cur.X, cur.Z, out var entryY, out var exitY) ||
                               diveLayer.TryGetTransitionAt(prev.X, prev.Z, out entryY, out exitY);

                if (hasTrans)
                {
                    var threshold = exitY + SURFACE_CROSSING_MARGIN_Y;
                    var crossed = exitingWater ?
                                      prev.Y <= threshold && cur.Y > threshold :
                                      prev.Y > threshold  && cur.Y <= threshold;

                    if (crossed)
                    {
                        var dy    = cur.Y - prev.Y;
                        var t     = MathF.Abs(dy) > 1e-4f ?
                                        Math.Clamp((exitY - prev.Y) / dy, 0f, 1f) :
                                        0.5f;
                        var cross = Vector3.Lerp(prev, cur, t);

                        if (diveLayer.TryGetTransitionAt(cross.X, cross.Z, out var cEntryY, out var cExitY))
                        {
                            entryY = cEntryY;
                            exitY  = cExitY;
                        }

                        var targetUnderY = exitY - DIVE_EXIT_APPROACH_OFFSET_Y;
                        var segDy        = step.End.Y - step.Start.Y;
                        var underPt      = new Vector3(cross.X, targetUnderY, cross.Z);

                        if (exitingWater &&
                            step.Start.Y < targetUnderY &&
                            segDy        > 1e-4f)
                        {
                            var segT      = Math.Clamp((targetUnderY - step.Start.Y) / segDy, 0f, 1f);
                            var candidate = Vector3.Lerp(step.Start, step.End, segT);

                            if (diveLayer.TryGetTransitionAt(candidate.X, candidate.Z, out var aEntryY, out var aExitY))
                            {
                                underPt = candidate;
                                entryY  = aEntryY;
                                exitY   = aExitY;
                                cross   = candidate;
                            }
                        }

                        crossing = new
                        (
                            i,
                            underPt,
                            new(cross.X, entryY, cross.Z),
                            new(cross.X, exitY,  cross.Z)
                        );
                        return true;
                    }
                }

                prev = cur;
            }
        }

        return false;
    }

    private static List<NavigationStep> BuildUnderwaterPrefixSteps
    (
        IReadOnlyList<NavigationStep> directSteps,
        int                           crossingStepIndex,
        Vector3                       underwaterExit
    )
    {
        var steps = new List<NavigationStep>(crossingStepIndex + 1);

        for (var i = 0; i < crossingStepIndex; ++i)
        {
            var step = directSteps[i];

            if (step.Action == NavigationActionKind.Takeoff)
                continue;

            steps.Add
            (
                step with
                {
                    Action = NavigationActionKind.DiveMove
                }
            );
        }

        var crossStart = steps.Count > 0 ?
                             steps[^1].End :
                             directSteps[crossingStepIndex].Start;

        if (Vector3.DistanceSquared(crossStart, underwaterExit) > 0.04f)
            steps.Add(new(NavigationActionKind.DiveMove, crossStart, underwaterExit, 0.75f));
        else if (steps.Count > 0)
        {
            steps[^1] = steps[^1] with
            {
                End = underwaterExit,
                Tolerance = 0.75f
            };
        }

        return steps;
    }

    private static NavigationPath CombineSurfaceToUnderwater
    (
        NavigationPath     surfacePath,
        NavigationPath     underwaterPath,
        Vector3            entryPoint,
        Vector3            underwaterStart,
        HybridQueryRequest request
    )
    {
        var combinedSteps = new List<NavigationStep>(surfacePath.Steps.Count + underwaterPath.Steps.Count + 1);
        combinedSteps.AddRange(surfacePath.Steps);
        combinedSteps.Add(new(NavigationActionKind.EnterDive, entryPoint, underwaterStart, 0f));

        foreach (var step in underwaterPath.Steps)
            combinedSteps.Add
            (
                step with
                {
                    Action = NavigationActionKind.DiveMove
                }
            );

        return new
        (
            underwaterPath.Status,
            request.PreferFlight ?
                NavigationMode.Flight :
                NavigationMode.Ground,
            request.Destination,
            underwaterPath.FinalDestination,
            request.DestinationTolerance,
            combinedSteps
        );
    }

    private static NavigationPath CombineUnderwaterToSurface
    (
        IReadOnlyList<NavigationStep> underwaterSteps,
        NavigationPath                surfacePath,
        Vector3                       underwaterExit,
        Vector3                       surfaceStart,
        HybridQueryRequest            request
    )
    {
        var combinedSteps = new List<NavigationStep>(underwaterSteps.Count + surfacePath.Steps.Count + 1);

        foreach (var step in underwaterSteps)
            combinedSteps.Add
            (
                step with
                {
                    Action = NavigationActionKind.DiveMove
                }
            );

        combinedSteps.Add(new(NavigationActionKind.ExitDive, underwaterExit, surfaceStart, 0f));
        combinedSteps.AddRange(surfacePath.Steps);

        return new
        (
            surfacePath.Status,
            request.PreferFlight ?
                NavigationMode.Flight :
                NavigationMode.Ground,
            request.Destination,
            surfacePath.FinalDestination,
            request.DestinationTolerance,
            combinedSteps
        );
    }

    private static bool TryResolveDiveTransition
    (
        DiveLayerData diveLayer,
        Vector3       primaryRef,
        Vector3       secondaryRef,
        out Vector3   entryPoint,
        out Vector3   exitPoint
    )
    {
        if (diveLayer.TryFindNearestTransition(primaryRef, DIVE_TRANSITION_SEARCH_RADIUS, out entryPoint, out exitPoint))
            return true;

        var midpoint = (primaryRef + secondaryRef) * 0.5f;
        return diveLayer.TryFindNearestTransition(midpoint,     DIVE_TRANSITION_SEARCH_RADIUS, out entryPoint, out exitPoint) ||
               diveLayer.TryFindNearestTransition(secondaryRef, DIVE_TRANSITION_SEARCH_RADIUS, out entryPoint, out exitPoint);
    }

    private Vector3 ResolveUnderwaterTransitionPoint
    (
        FlightNavData flight,
        DiveLayerData diveLayer,
        ref Vector3   entryPoint,
        ref Vector3   exitPoint
    )
    {
        var candidate = exitPoint - new Vector3(0f, DIVE_EXIT_APPROACH_OFFSET_Y, 0f);

        if (!flight.Volume.IsSolidWorld(candidate))
            return candidate;

        var deeper = exitPoint - new Vector3(0f, 2.0f, 0f);

        if (!flight.Volume.IsSolidWorld(deeper))
            return deeper;

        var openPoint = flightQuery.FindNearestOpenPoint(flight, candidate, OpenProbeHalfExtents);

        if (openPoint is { } open &&
            diveLayer.TryGetTransitionAt(open.X, open.Z, out var oEntryY, out var oExitY))
        {
            entryPoint = new(open.X, oEntryY, open.Z);
            exitPoint  = new(open.X, oExitY, open.Z);
        }

        return openPoint ?? candidate;
    }

    private static NavigationPath ConvertFlightStepsToDive
    (
        NavigationPath rawPath
    )
    {
        var steps = new List<NavigationStep>(rawPath.Steps.Count);

        foreach (var step in rawPath.Steps)
            steps.Add
            (
                step with
                {
                    Action = NavigationActionKind.DiveMove
                }
            );

        return new
        (
            rawPath.Status,
            rawPath.RequestedMode,
            rawPath.RequestedDestination,
            rawPath.FinalDestination,
            rawPath.DestinationTolerance,
            steps
        );
    }

    private NavigationPath TryPlanFlightWithTransitions
    (
        GroundNavData      ground,
        FlightNavData      flight,
        LogicalLinkSet     links,
        HybridQueryRequest request,
        bool?              needTakeoffOverride,
        bool               allowLand,
        DiveLayerData?     surfaceFloor,
        CancellationToken  cancel
    )
    {
        var needTakeoff = needTakeoffOverride ??
                          (request.StartInFlight != true &&
                           groundQuery.IsPointOnMesh(ground, request.Start, 2f));
        var landTarget  = request.Destination;
        var landPolyRef = 0L;
        var needLand = allowLand &&
                       TryResolveLandingPoint(ground, flight, request.Destination, request.DestinationTolerance, out landTarget, out landPolyRef);

        var airStart = request.Start;
        var airEnd   = request.Destination;

        // Mounts cannot land on the target itself: touch down on the nearest landable ground and walk, or stay in the air.
        Vector3? touchdown    = null;
        var      touchdownAir = Vector3.Zero;

        if (needLand && IsUnlandable(ground, landPolyRef))
        {
            if (TryFindTouchdownNear(ground, flight, landTarget, landPolyRef, surfaceFloor, cancel, out var nearbyTouchdown, out touchdownAir))
                touchdown = nearbyTouchdown;
            else
            {
                needLand = false;
                airEnd   = FindCeilingAwareAirPoint(flight, landTarget, LAND_APPROACH_Y, surfaceFloor) ?? airEnd;
            }
        }

        if (request.StartInFlight == true &&
            !needTakeoff                  &&
            touchdown == null             &&
            needLand)
        {
            var sdx              = request.Start.X - landTarget.X;
            var sdz              = request.Start.Z - landTarget.Z;
            var startLandHorizSq = (sdx * sdx) + (sdz * sdz);
            var startLandDy      = request.Start.Y - landTarget.Y;

            if (startLandHorizSq <= LAND_DIRECT_START_MAX_HORIZ_SQ &&
                startLandDy      >= -LAND_BELOW_GROUND_MARGIN      &&
                startLandDy      <= LAND_APPROACH_Y + 1.0f         &&
                (request.Avoidance is not { IsActive: true } avoid ||
                 !FlightSpatialQuery.SegmentIntersectsSphere(request.Start, landTarget, avoid.Center, avoid.Radius)) &&
                FindCeilingAwareAirPoint(flight, landTarget, LAND_APPROACH_Y, surfaceFloor) is { } directApproach)
            {
                var adx = directApproach.X - landTarget.X;
                var adz = directApproach.Z - landTarget.Z;

                if ((adx * adx) + (adz * adz) <= LAND_DIRECT_MAX_HORIZ_SQ)
                {
                    var directStartAir = !flight.Volume.IsSolidWorld(request.Start) ?
                                             request.Start :
                                             FindCeilingAwareAirPoint(flight, request.Start, LAND_APPROACH_Y, surfaceFloor);

                    if (directStartAir is { } validStartAir &&
                        FlightSpatialQuery.HasLineOfSight(flight.Volume, validStartAir, directApproach, request.Avoidance, cancel, surfaceFloor))
                    {
                        return new
                        (
                            PathfindStatus.Complete,
                            NavigationMode.Flight,
                            request.Destination,
                            landTarget,
                            request.DestinationTolerance,
                            [new(NavigationActionKind.Land, request.Start, landTarget, request.DestinationTolerance)]
                        );
                    }
                }
            }
        }

        if (needTakeoff)
        {
            if (FindCeilingAwareAirPoint(flight, request.Start, TAKEOFF_CLEARANCE_Y, surfaceFloor) is { } openTakeoff)
                airStart = openTakeoff;
            else
                needTakeoff = false;
        }

        if (touchdown != null)
            airEnd = touchdownAir;
        else if (needLand)
        {
            if (FindCeilingAwareAirPoint(flight, landTarget, LAND_APPROACH_Y, surfaceFloor) is { } openApproach)
                airEnd = openApproach;
            else if (TryFindDryGroundLandingApproach(ground, flight, landTarget, request.Start, surfaceFloor, out var fallbackApproach))
                airEnd = fallbackApproach;
            else
                return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);
        }

        cancel.ThrowIfCancellationRequested();

        var airTolerance = needLand ?
                               0f :
                               request.DestinationTolerance;
        var airResult = flightPlanner.Plan
        (
            flight,
            new(airStart, airEnd, airTolerance, request.Avoidance, surfaceFloor),
            cancel
        );

        if (!airResult.Succeeded)
            return airResult;

        var combinedSteps = new List<NavigationStep>(airResult.Steps.Count + 4);

        if (needTakeoff &&
            Vector3.DistanceSquared(request.Start, airStart) > 0.04f)
            combinedSteps.Add(new(NavigationActionKind.Takeoff, request.Start, airStart, 0f));

        combinedSteps.AddRange(airResult.Steps);

        var finalDestination = airResult.FinalDestination;

        if (needLand &&
            airResult.Status is PathfindStatus.Complete or PathfindStatus.ReachedWithinRange)
        {
            var landDx      = finalDestination.X - landTarget.X;
            var landDz      = finalDestination.Z - landTarget.Z;
            var landHorizSq = (landDx * landDx) + (landDz * landDz);

            if (touchdown is { } touchdownPoint)
            {
                var walkIn = groundPlanner.Plan
                (
                    ground,
                    links,
                    new(touchdownPoint, landTarget, request.DestinationTolerance, request.Avoidance, request.ActiveConditionMask),
                    cancel
                );

                if (!walkIn.Succeeded)
                    return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

                combinedSteps.Add(new(NavigationActionKind.Land, finalDestination, touchdownPoint, 0f));
                combinedSteps.AddRange(walkIn.Steps);
                finalDestination = walkIn.FinalDestination;
            }
            else if (landHorizSq <= LAND_DIRECT_MAX_HORIZ_SQ)
            {
                combinedSteps.Add(new(NavigationActionKind.Land, finalDestination, landTarget, request.DestinationTolerance));
                finalDestination = landTarget;
            }
            else if (TryFindNearestDryGroundPoint(new(ground.Mesh), finalDestination, new(2.0f, 8.0f, 2.0f), out var touchPt, out _, LandableGroundFilter))
            {
                var walkTail = groundPlanner.Plan
                (
                    ground,
                    links,
                    new(touchPt, landTarget, request.DestinationTolerance, request.Avoidance, request.ActiveConditionMask),
                    cancel
                );

                if (walkTail.Succeeded)
                {
                    combinedSteps.Add(new(NavigationActionKind.Land, finalDestination, touchPt, 0f));
                    combinedSteps.AddRange(walkTail.Steps);
                    finalDestination = walkTail.FinalDestination;
                }
                else
                {
                    if (surfaceFloor != null &&
                        surfaceFloor.IsAtOrBelowDiveSurface(finalDestination with { Y = landTarget.Y }))
                        return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

                    combinedSteps.Add(new(NavigationActionKind.Land, finalDestination, landTarget, request.DestinationTolerance));
                    finalDestination = landTarget;
                }
            }
            else
            {
                if (surfaceFloor != null &&
                    surfaceFloor.IsAtOrBelowDiveSurface(finalDestination with { Y = landTarget.Y }))
                    return NavigationPath.Failed(NavigationMode.Flight, request.Destination, request.DestinationTolerance);

                combinedSteps.Add(new(NavigationActionKind.Land, finalDestination, landTarget, request.DestinationTolerance));
                finalDestination = landTarget;
            }
        }

        return new
        (
            airResult.Status,
            NavigationMode.Flight,
            request.Destination,
            finalDestination,
            request.DestinationTolerance,
            combinedSteps
        );
    }

    private static bool TryFindNearestDryGroundPoint
    (
        GroundNavData ground,
        Vector3       point,
        Vector3       halfExtents,
        out Vector3   nearest,
        out long      polyRef
    )
    {
        var query = new DtNavMeshQuery(ground.Mesh);
        return TryFindNearestDryGroundPoint(query, point, halfExtents, out nearest, out polyRef);
    }

    private static bool TryFindNearestDryGroundPoint
    (
        DtNavMeshQuery        query,
        Vector3               point,
        Vector3               halfExtents,
        out Vector3           nearest,
        out long              polyRef,
        DtQueryDefaultFilter? filter = null
    )
    {
        var status = query.FindNearestPoly
        (
            point.ToRecast(),
            halfExtents.ToRecast(),
            filter ?? DryGroundFilter,
            out polyRef,
            out var nearestPt,
            out _
        );

        if (status.Failed() ||
            polyRef == 0)
        {
            nearest = default;
            polyRef = 0;
            return false;
        }

        if (query.GetPolyHeight(polyRef, nearestPt, out var exactY).Succeeded())
            nearestPt.Y = exactY;

        nearest = nearestPt.ToSystem();
        return true;
    }

    private bool TryFindDryGroundLandingApproach
    (
        GroundNavData  ground,
        FlightNavData  flight,
        Vector3        landTarget,
        Vector3        start,
        DiveLayerData? surfaceFloor,
        out Vector3    approachAir
    )
    {
        approachAir = default;

        var query      = new DtNavMeshQuery(ground.Mesh);
        var targetComp = 0;
        var hasTargetComp = TryFindNearestDryGroundPoint(query, landTarget, new(2f, 3f, 2f), out _, out var targetPolyRef) &&
                            ground.Connectivity.TryGetComponent(targetPolyRef, out targetComp, out _, out _);

        var bestScore    = float.PositiveInfinity;
        var bestApproach = Vector3.Zero;
        var found        = false;

        void ConsiderCandidate
        (
            Vector3 candidate,
            long    polyRef
        )
        {
            if (MathF.Abs(candidate.Y - landTarget.Y) > LANDING_SEARCH_MAX_DY)
                return;

            var dx      = candidate.X - landTarget.X;
            var dz      = candidate.Z - landTarget.Z;
            var distSq  = (dx * dx)   + (dz * dz);

            if (distSq > (LANDING_SEARCH_MAX_RADIUS + 0.5f) * (LANDING_SEARCH_MAX_RADIUS + 0.5f))
                return;

            if (ground.DiveLayer.IsUnderwater(candidate) ||
                (surfaceFloor != null && surfaceFloor.IsAtOrBelowDiveSurface(candidate)))
                return;

            if (hasTargetComp &&
                (!ground.Connectivity.TryGetComponent(polyRef, out var candComp, out _, out _) ||
                 candComp != targetComp))
                return;

            if (FindCeilingAwareAirPoint(flight, candidate, LAND_APPROACH_Y, surfaceFloor) is not { } airPt ||
                airPt.Y > candidate.Y + LAND_APPROACH_Y + 0.5f)
                return;

            var sdx       = candidate.X - start.X;
            var sdz       = candidate.Z - start.Z;
            var score     = MathF.Sqrt(distSq) + (0.05f * MathF.Sqrt((sdx * sdx) + (sdz * sdz)));

            if (score >= bestScore)
                return;

            bestScore    = score;
            bestApproach = airPt;
            found        = true;
        }

        var sampleExtents = new Vector3(0.8f, LANDING_SEARCH_MAX_DY, 0.8f);

        foreach (var radius in LandingSearchRadii)
        {
            for (var i = 0; i < LANDING_SEARCH_ANGLE_STEPS; ++i)
            {
                var angle = i * (MathF.Tau / LANDING_SEARCH_ANGLE_STEPS);
                var probe = new Vector3
                (
                    landTarget.X + (MathF.Cos(angle) * radius),
                    landTarget.Y,
                    landTarget.Z + (MathF.Sin(angle) * radius)
                );

                if (TryFindNearestDryGroundPoint(query, probe, sampleExtents, out var candidate, out var polyRef, LandableGroundFilter))
                    ConsiderCandidate(candidate, polyRef);
            }
        }

        var polyBuffer = new long[LANDING_SEARCH_MAX_POLYS];
        var centerRc   = landTarget.ToRecast();
        var status = query.QueryPolygons
        (
            centerRc,
            new(LANDING_SEARCH_MAX_RADIUS, LANDING_SEARCH_MAX_DY, LANDING_SEARCH_MAX_RADIUS),
            LandableGroundFilter,
            polyBuffer,
            out var polyCount,
            polyBuffer.Length
        );

        if (status.Succeeded())
        {
            for (var i = 0; i < polyCount; ++i)
            {
                var polyRef = polyBuffer[i];

                if (query.ClosestPointOnPoly(polyRef, centerRc, out var closest, out _).Failed())
                    continue;

                if (query.GetPolyHeight(polyRef, closest, out var exactY).Succeeded())
                    closest.Y = exactY;

                ConsiderCandidate(closest.ToSystem(), polyRef);
            }
        }

        approachAir = bestApproach;
        return found;
    }

    private static bool TryFindWaterSurfaceAbove
    (
        GroundNavData ground,
        FlightNavData flight,
        Vector3       point,
        out Vector3   surface
    )
    {
        surface = default;
        var query = new DtNavMeshQuery(ground.Mesh);

        if (!TryFindNearestDryGroundPoint(query, point, new(0.5f, WATER_SURFACE_MAX_DEPTH, 0.5f), out var nearest, out _, WaterSurfaceFilter) ||
            nearest.Y - point.Y < WATER_SURFACE_MIN_DEPTH ||
            ground.DiveLayer.IsAtOrBelowDiveSurface(point))
            return false;

        // Ground between the target and the water means the target is not in this water.
        for (var y = point.Y + WATER_COLUMN_BED_MARGIN; y < nearest.Y - WATER_COLUMN_SURFACE_MARGIN; y += flight.Volume.LeafCellHeight)
        {
            if (flight.Volume.IsSolidWorld(point with { Y = y }))
                return false;
        }

        surface = point with { Y = nearest.Y };
        return true;
    }

    private static bool IsUnlandable
    (
        GroundNavData ground,
        long          polyRef
    )
    {
        if (polyRef == 0)
            return false;

        ground.Mesh.GetTileAndPolyByRefUnsafe(polyRef, out _, out var poly);
        return (poly.flags & (int)NavmeshPolyFlags.Unlandable) != 0;
    }

    /// <summary>
    ///     Finds the landable spot with the shortest walk to an unlandable target.
    /// </summary>
    private bool TryFindTouchdownNear
    (
        GroundNavData     ground,
        FlightNavData     flight,
        Vector3           landTarget,
        long              landPolyRef,
        DiveLayerData?    surfaceFloor,
        CancellationToken cancel,
        out Vector3       touchdown,
        out Vector3       approachAir
    )
    {
        touchdown   = default;
        approachAir = default;

        var mesh    = ground.Mesh;
        var query   = new DtNavMeshQuery(mesh);
        var open    = new PriorityQueue<(long PolyRef, Vector3 Entry, float Cost), float>();
        var visited = new HashSet<long>();
        open.Enqueue((landPolyRef, landTarget, 0f), 0f);

        while (open.TryDequeue(out var node, out _) && visited.Count < TOUCHDOWN_MAX_POLYS)
        {
            if (!visited.Add(node.PolyRef))
                continue;

            if ((visited.Count & 255) == 0)
                cancel.ThrowIfCancellationRequested();

            mesh.GetTileAndPolyByRefUnsafe(node.PolyRef, out var tile, out var poly);

            if ((poly.flags & (int)NavmeshPolyFlags.Unlandable) == 0 &&
                TryResolveTouchdown(ground, flight, query, node.PolyRef, node.Entry, surfaceFloor, out touchdown, out approachAir))
                return true;

            for (var link = poly.firstLink; link != DtDetour.DT_NULL_LINK; link = tile.links[link].next)
            {
                var neighborRef = tile.links[link].refs;

                if (neighborRef == 0 || visited.Contains(neighborRef))
                    continue;

                mesh.GetTileAndPolyByRefUnsafe(neighborRef, out var neighborTile, out var neighborPoly);

                if (neighborPoly.GetPolyType() == DtPolyTypes.DT_POLYTYPE_OFFMESH_CONNECTION ||
                    !DryGroundFilter.PassFilter(neighborRef, neighborTile, neighborPoly)     ||
                    query.GetPortalPoints(node.PolyRef, neighborRef, out var left, out var right, out _, out _).Failed())
                    continue;

                var entry = ((left + right) * 0.5f).ToSystem();
                var cost  = node.Cost + Vector3.Distance(node.Entry, entry);

                if (cost <= TOUCHDOWN_MAX_WALK)
                    open.Enqueue((neighborRef, entry, cost), cost);
            }
        }

        return false;
    }

    private bool TryResolveTouchdown
    (
        GroundNavData  ground,
        FlightNavData  flight,
        DtNavMeshQuery query,
        long           polyRef,
        Vector3        entry,
        DiveLayerData? surfaceFloor,
        out Vector3    touchdown,
        out Vector3    approachAir
    )
    {
        touchdown   = default;
        approachAir = default;
        ground.Mesh.GetTileAndPolyByRefUnsafe(polyRef, out var tile, out var poly);

        var center = Vector3.Zero;

        for (var i = 0; i < poly.vertCount; ++i)
        {
            var vertex = poly.verts[i] * 3;
            center += new Vector3(tile.data.verts[vertex], tile.data.verts[vertex + 1], tile.data.verts[vertex + 2]);
        }

        center /= poly.vertCount;

        // Step inside the polygon so the mount does not touch the unlandable edge.
        var inset = Vector3.Distance(entry, center);
        var point = inset <= TOUCHDOWN_INSET ?
                        center :
                        Vector3.Lerp(entry, center, TOUCHDOWN_INSET / inset);
        var pointRc = point.ToRecast();

        if (query.GetPolyHeight(polyRef, pointRc, out var height).Failed())
            return false;

        point.Y   = height;
        pointRc.Y = height;

        if (ground.DiveLayer.IsUnderwater(point)                                                                                             ||
            (surfaceFloor != null && surfaceFloor.IsAtOrBelowDiveSurface(point))                                                             ||
            query.FindDistanceToWall(polyRef, pointRc, TOUCHDOWN_MIN_CLEARANCE, DryGroundFilter, out var clearance, out _, out _).Failed() ||
            clearance < TOUCHDOWN_MIN_CLEARANCE - 0.01f                                                                                      ||
            FindCeilingAwareAirPoint(flight, point, LAND_APPROACH_Y, surfaceFloor) is not { } air                                            ||
            air.Y > point.Y + LAND_APPROACH_Y + 0.5f)
            return false;

        touchdown   = point;
        approachAir = air;
        return true;
    }

    private bool TryResolveLandingPoint
    (
        GroundNavData ground,
        FlightNavData flight,
        Vector3       destination,
        float         tolerance,
        out Vector3   landTarget,
        out long      landPolyRef
    )
    {
        landTarget  = destination;
        landPolyRef = 0;

        if (TryFindNearestDryGroundPoint(ground, destination, new(0.35f, LAND_GROUND_SEARCH_Y, 0.35f), out var directGround, out var directRef))
        {
            var dx = destination.X - directGround.X;
            var dz = destination.Z - directGround.Z;
            var dy = destination.Y - directGround.Y;

            if ((dx * dx) + (dz * dz) <= 0.35f * 0.35f     &&
                dy                    >= -LAND_BELOW_GROUND_MARGIN &&
                dy                    <= LAND_ABOVE_GROUND_MARGIN)
            {
                var candidate = destination with
                {
                    Y = directGround.Y
                };

                if (!ground.DiveLayer.IsUnderwater(candidate))
                {
                    landTarget  = candidate;
                    landPolyRef = directRef;
                    return true;
                }
            }
        }

        if (HasNearbySolidSupport(flight.Volume, destination))
        {
            var snapRadius = Math.Clamp(MathF.Max(LAND_OFFMESH_SNAP_MIN_XZ, tolerance), LAND_OFFMESH_SNAP_MIN_XZ, LAND_OFFMESH_SNAP_MAX_XZ);

            if (TryFindNearestDryGroundPoint(ground, destination, new(snapRadius, LAND_GROUND_SEARCH_Y, snapRadius), out var nearbyGround, out var nearbyRef))
            {
                var dx = destination.X - nearbyGround.X;
                var dz = destination.Z - nearbyGround.Z;
                var dy = destination.Y - nearbyGround.Y;

                if ((dx * dx) + (dz * dz) <= snapRadius * snapRadius &&
                    dy                    >= -LAND_BELOW_GROUND_MARGIN &&
                    dy                    <= LAND_ABOVE_GROUND_MARGIN  &&
                    !ground.DiveLayer.IsUnderwater(nearbyGround))
                {
                    landTarget  = nearbyGround;
                    landPolyRef = nearbyRef;
                    return true;
                }
            }
        }

        return false;
    }

    private static bool HasNearbySolidSupport
    (
        FlightVolume volume,
        Vector3      point
    )
    {
        if (volume.IsSolidWorld(point))
            return true;

        var stepY = MathF.Max(0.2f, MathF.Min(0.5f, volume.LeafCellHeight * 0.5f));

        for (var dy = stepY; dy <= 1.5f + 1e-3f; dy += stepY)
        {
            if (volume.IsSolidWorld(point - new Vector3(0f, MathF.Min(dy, 1.5f), 0f)))
                return true;
        }

        return false;
    }

    private Vector3? FindCeilingAwareAirPoint
    (
        FlightNavData  flight,
        Vector3        groundPoint,
        float          desiredClearanceY,
        DiveLayerData? surfaceFloor
    )
    {
        var volume    = flight.Volume;
        var stepY     = volume.LeafCellHeight;
        var foundOpen = false;
        var bestPoint = Vector3.Zero;

        for (var dy = stepY; dy <= desiredClearanceY + 1e-3f; dy += stepY)
        {
            var candidate = groundPoint + new Vector3(0f, MathF.Min(dy, desiredClearanceY), 0f);

            if (!volume.IsSolidWorld(candidate))
            {
                if (surfaceFloor == null ||
                    !surfaceFloor.IsAtOrBelowDiveSurface(candidate))
                {
                    bestPoint = candidate;
                    foundOpen = true;
                }
            }
            else if (foundOpen)
                break;
        }

        if (foundOpen)
            return bestPoint;

        var fallbackProbe = groundPoint + new Vector3(0f, MathF.Min(1.5f, desiredClearanceY), 0f);
        var fallbackPoint = FlightSpatialQuery.FindNearestOpenPoint(volume, fallbackProbe, OpenProbeHalfExtents, default, surfaceFloor);

        if (fallbackPoint is not { } validFallback ||
            validFallback.Y < groundPoint.Y        ||
            !FlightSpatialQuery.CanExitSolidToPoint(volume, groundPoint, validFallback))
            return null;

        return validFallback;
    }

    private static GroundQueryRequest ToGroundRequest
    (
        HybridQueryRequest request
    ) =>
        new
        (
            request.Start,
            request.Destination,
            request.DestinationTolerance,
            request.Avoidance,
            request.ActiveConditionMask
        );

    private static FlightQueryRequest ToFlightRequest
    (
        HybridQueryRequest request,
        DiveLayerData?     surfaceFloor = null
    ) =>
        new
        (
            request.Start,
            request.Destination,
            request.DestinationTolerance,
            request.Avoidance,
            surfaceFloor
        );
}
