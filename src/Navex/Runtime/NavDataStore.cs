using Navex.Core.Data;

namespace Navex.Runtime;

public sealed class NavDataStore
{
    private readonly Lock transitionLock = new();

    private NavData? current;

    private long sessionEpoch;

    public NavData? Current =>
        Volatile.Read(ref current);

    public string CurrentSceneKey =>
        Current?.SceneKey ?? string.Empty;

    public long SessionEpoch =>
        Volatile.Read(ref sessionEpoch);

    public event Action<NavData?>? Changed;

    public event Action<long>? SessionInvalidated;

    public void Publish
    (
        NavData data
    )
    {
        long epoch;

        lock (transitionLock)
        {
            Interlocked.Exchange(ref current, data);
            epoch = Interlocked.Increment(ref sessionEpoch);
        }

        SessionInvalidated?.Invoke(epoch);
        Changed?.Invoke(data);
    }

    public void PublishGround
    (
        string         sceneKey,
        GroundNavData  ground,
        LogicalLinkSet links
    ) =>
        Publish(new NavData(sceneKey, ground, null, links));

    public bool PublishReusedInPlace
    (
        string         sceneKey,
        GroundNavData  ground,
        FlightNavData? flight,
        LogicalLinkSet links
    )
    {
        NavData updated;
        bool    sameRefs;
        long    epoch = 0;

        lock (transitionLock)
        {
            var previous = current;
            sameRefs = previous != null &&
                       ReferenceEquals(previous.Ground, ground) &&
                       ReferenceEquals(previous.Flight, flight);

            updated = new(sceneKey, ground, flight, links);
            Interlocked.Exchange(ref current, updated);

            if (!sameRefs)
                epoch = Interlocked.Increment(ref sessionEpoch);
        }

        if (!sameRefs)
            SessionInvalidated?.Invoke(epoch);

        Changed?.Invoke(updated);
        return sameRefs;
    }

    public bool TryAttachFlight
    (
        string        sceneKey,
        FlightNavData flight
    )
    {
        NavData? updated;

        lock (transitionLock)
        {
            var snapshot = current;

            if (snapshot == null || !string.Equals(snapshot.SceneKey, sceneKey, StringComparison.Ordinal))
                return false;

            updated = snapshot.WithFlight(flight);
            Interlocked.Exchange(ref current, updated);
        }

        Changed?.Invoke(updated);
        return true;
    }

    public bool TryUpdateLinks
    (
        string         sceneKey,
        LogicalLinkSet links
    )
    {
        NavData? updated;

        lock (transitionLock)
        {
            var snapshot = current;
            if (snapshot == null || !string.Equals(snapshot.SceneKey, sceneKey, StringComparison.Ordinal))
                return false;

            updated = snapshot.WithLinks(links);
            Interlocked.Exchange(ref current, updated);
        }

        Changed?.Invoke(updated);
        return true;
    }

    public void Clear()
    {
        NavData? previous;
        long     epoch;

        lock (transitionLock)
        {
            previous = Interlocked.Exchange(ref current, null);
            epoch    = Interlocked.Increment(ref sessionEpoch);
        }

        SessionInvalidated?.Invoke(epoch);

        if (previous == null)
            return;

        Changed?.Invoke(null);
    }
}
