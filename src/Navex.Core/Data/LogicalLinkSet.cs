using System.Collections.Immutable;

namespace Navex.Core.Data;

public sealed class LogicalLinkSet
{
    public static LogicalLinkSet Empty { get; } = new([]);

    public ImmutableArray<LogicalLink> Links { get; }

    public bool HasHeuristicSensitiveLinks { get; }

    public int Count =>
        Links.Length;

    public LogicalLinkSet
    (
        IEnumerable<LogicalLink> links
    )
    {
        Links = [.. links];
        HasHeuristicSensitiveLinks = Links.Any
        (link =>
             link.DistanceScale < 1f || link.Kind is LogicalLinkKind.Teleport or LogicalLinkKind.ClientPath
        );
    }

    public LogicalLinkSet AddRange
    (
        IEnumerable<LogicalLink> additionalLinks
    ) =>
        new(Links.AddRange(additionalLinks));

    public LogicalLinkSet Filter
    (
        Func<LogicalLink, bool> predicate
    ) =>
        new(Links.Where(predicate));
}
