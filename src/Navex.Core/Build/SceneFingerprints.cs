namespace Navex.Core.Build;

public readonly record struct GroundTileReuseMeta
(
    int TileX,
    int TileZ,
    int DropDownLinks,
    int UpwardJumpLinks
);

public sealed record GroundSceneFingerprint
(
    GeometryHash128   SceneHash,
    GeometryHash128   DiveHash,
    int               TilesPerAxis,
    GeometryHash128[] TileHashes
);

public readonly record struct FlightRegionHash
(
    int             L0Index,
    GeometryHash128 Hash
);

public sealed record FlightSceneFingerprint
(
    GeometryHash128    SceneHash,
    int                L0CountX,
    int                L0CountY,
    int                L0CountZ,
    FlightRegionHash[] ActiveRegions
);
