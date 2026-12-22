using System.Numerics;
using Navex.Core.Data.Ground;

namespace Navex.Core.Query;

public readonly record struct FlightQueryRequest
(
    Vector3              Start,
    Vector3              Destination,
    float                DestinationTolerance = 0f,
    AvoidanceConstraint? Avoidance            = null,
    DiveLayerData?       SurfaceFloor         = null
);
