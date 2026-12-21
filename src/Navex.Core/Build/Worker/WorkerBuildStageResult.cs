namespace Navex.Core.Build.Worker;

public sealed record WorkerBuildStageResult
(
    BuildTargetKind Target,
    string          OutputPath,
    string?         ProfileSummary = null
);
