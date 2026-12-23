using DotRecast.Detour;
using Navex.Core.Build;
using Navex.Core.Data.Ground;

namespace Navex.Core.Data;

public sealed class GroundNavData
(
    NavDataMetadata metadata,
    DtNavMesh       mesh,
    int             generatedDropDownLinkCount   = 0,
    int             generatedUpwardJumpLinkCount = 0,
    DiveLayerData?  diveLayer                    = null
)
{
    private readonly Lazy<GroundConnectivityIndex> connectivity = new
    (
        () => GroundConnectivityIndex.Build(mesh),
        LazyThreadSafetyMode.ExecutionAndPublication
    );

    public NavDataMetadata Metadata { get; } = metadata;

    public DtNavMesh Mesh { get; } = mesh;

    public DiveLayerData DiveLayer { get; } = diveLayer ?? DiveLayerData.Empty;

    public GroundConnectivityIndex Connectivity =>
        connectivity.Value;

    public int GeneratedDropDownLinkCount { get; } = generatedDropDownLinkCount;

    public int GeneratedUpwardJumpLinkCount { get; } = generatedUpwardJumpLinkCount;

    public GroundSceneFingerprint? Fingerprint { get; init; }

    public void Release() =>
        Mesh.Release();
}
