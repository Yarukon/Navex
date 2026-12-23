using Navex.Core.Build;
using Navex.Core.Data.Flight;

namespace Navex.Core.Data;

public sealed class FlightNavData
(
    NavDataMetadata metadata,
    FlightVolume    volume,
    FlightGraph     graph
)
{
    public NavDataMetadata Metadata { get; } = metadata;

    public FlightVolume Volume { get; } = volume;

    public FlightGraph Graph { get; } = graph;

    public FlightSceneFingerprint? Fingerprint { get; init; }
}
