using System.Buffers.Binary;
using System.IO.Pipes;
using System.Text.Json;
using Navex.Core.Build.Worker;

namespace Navex.Worker;

internal sealed class WorkerPipeChannel
(
    NamedPipeClientStream pipe,
    JsonSerializerOptions jsonOptions
) : IAsyncDisposable
{
    private readonly SemaphoreSlim writeGate = new(1, 1);

    private readonly Lock stateLock = new();

    private int progressDone;

    private BuildTargetKind activeStage;

    private bool hasActiveStage;

    private int groundPermille = -1;

    private int flightPermille = -1;

    private BuildTargetKind progressSentStage;

    private int progressSentValue = -1;

    private Task reporterTask = Task.CompletedTask;

    public void StartProgressLoop() =>
        reporterTask = Task.Run(RunProgressLoopAsync);

    public void SetActiveStage
    (
        BuildTargetKind stage
    )
    {
        lock (stateLock)
        {
            activeStage    = stage;
            hasActiveStage = true;
        }
    }

    public void SetProgress
    (
        BuildTargetKind stage,
        double          progress
    )
    {
        var permille = (int)Math.Clamp(Math.Round(progress * 1000d), 0, 999);

        lock (stateLock)
        {
            switch (stage)
            {
                case BuildTargetKind.Ground:
                    groundPermille = permille;
                    break;

                case BuildTargetKind.Flight:
                    flightPermille = permille;
                    break;
            }

            if (!hasActiveStage)
            {
                activeStage    = stage;
                hasActiveStage = true;
            }
        }
    }

    public async Task CompleteStageAsync
    (
        BuildTargetKind  completedStage,
        string           outputPath,
        BuildTargetKind? nextStage,
        string?          profileSummary = null
    )
    {
        await writeGate.WaitAsync();

        try
        {
            lock (stateLock)
            {
                if (nextStage is { } next)
                {
                    activeStage    = next;
                    hasActiveStage = true;

                    switch (next)
                    {
                        case BuildTargetKind.Ground:
                            groundPermille = Math.Max(groundPermille, 0);
                            break;

                        case BuildTargetKind.Flight:
                            flightPermille = Math.Max(flightPermille, 0);
                            break;
                    }

                    progressSentStage = next;
                    progressSentValue = -1;
                }
                else
                    hasActiveStage = false;
            }

            await WriteMessageCoreAsync
            (
                new
                (
                    "stage_completed",
                    null,
                    new(completedStage, outputPath, profileSummary),
                    null
                )
            );
        }
        finally
        {
            writeGate.Release();
        }
    }

    public async Task StopProgressLoopAsync()
    {
        Volatile.Write(ref progressDone, 1);

        try
        {
            await reporterTask;
        }
        catch (Exception ex)
        {
            Console.Error.WriteLine(ex);
        }
    }

    public async Task WriteMessageAsync
    (
        WorkerBuildMessage message
    )
    {
        await writeGate.WaitAsync();

        try
        {
            await WriteMessageCoreAsync(message);
        }
        finally
        {
            writeGate.Release();
        }
    }

    public async ValueTask DisposeAsync()
    {
        await StopProgressLoopAsync();
        writeGate.Dispose();
        await pipe.DisposeAsync();
    }

    private async Task WriteMessageCoreAsync
    (
        WorkerBuildMessage message
    )
    {
        var payload = JsonSerializer.SerializeToUtf8Bytes(message, jsonOptions);
        var length  = new byte[sizeof(int)];
        BinaryPrimitives.WriteInt32LittleEndian(length, payload.Length);
        await pipe.WriteAsync(length);
        await pipe.WriteAsync(payload);
        await pipe.FlushAsync();
    }

    private async Task RunProgressLoopAsync()
    {
        while (Volatile.Read(ref progressDone) == 0)
        {
            await ReportProgressIfNeededAsync();
            await Task.Delay(100);
        }

        await ReportProgressIfNeededAsync();
    }

    private async Task ReportProgressIfNeededAsync()
    {
        await writeGate.WaitAsync();

        try
        {
            BuildTargetKind stage;
            int             current;

            lock (stateLock)
            {
                if (!hasActiveStage)
                    return;

                stage = activeStage;
                current = stage switch
                {
                    BuildTargetKind.Ground => groundPermille,
                    BuildTargetKind.Flight => flightPermille,
                    _                      => -1
                };

                if (current < 0 ||
                    (stage   == progressSentStage &&
                     current == progressSentValue))
                    return;

                progressSentStage = stage;
                progressSentValue = current;
            }

            await WriteMessageCoreAsync(new("progress", new(stage, current / 1000d), null, null));
        }
        finally
        {
            writeGate.Release();
        }
    }
}
