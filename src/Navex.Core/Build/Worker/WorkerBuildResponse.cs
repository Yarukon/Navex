namespace Navex.Core.Build.Worker;

public sealed record WorkerBuildResponse
(
    bool    Success,
    string? GroundOutputPath,
    string? FlightOutputPath,
    string? Error,
    double  DurationMs,
    string? ProfileSummary = null
);
