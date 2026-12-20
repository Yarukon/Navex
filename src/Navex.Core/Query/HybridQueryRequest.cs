using System.Numerics;

namespace Navex.Core.Query;

public readonly record struct HybridQueryRequest
(
    Vector3              Start,
    Vector3              Destination,
    bool                 PreferFlight,
    float                DestinationTolerance = 0f,
    AvoidanceConstraint? Avoidance            = null,
    uint                 ActiveConditionMask  = 0,
    bool                 AllowDive            = true,
    bool?                StartInDive          = null,
    bool                 AllowGroundFallback  = true,
    bool?                StartInFlight        = null
);
