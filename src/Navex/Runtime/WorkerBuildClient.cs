using System.Buffers.Binary;
using System.Diagnostics;
using System.Globalization;
using System.IO.Pipes;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using Dalamud.Plugin.Services;
using Navex.Core.Build;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Worker;
using Navex.Hosting;

namespace Navex.Runtime;

public sealed class WorkerBuildClient
{
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        IncludeFields = true,
        Converters =
        {
            new JsonStringEnumConverter()
        }
    };

    private readonly PluginPaths paths;

    private readonly IPluginLog log;

    private int nextBuildSequence;

    public WorkerBuildClient
    (
        PluginPaths paths,
        IPluginLog  log
    )
    {
        this.paths = paths;
        this.log   = log;
        paths.WorkerStateDirectory.Create();
    }

    public async Task<FileInfo> BuildGroundAsync
    (
        string             cacheKey,
        BuildScene         scene,
        GroundBuildOptions options,
        Action<double>?    onProgress,
        CancellationToken  cancel,
        string?            baseGroundPath = null
    )
    {
        var outputPath = CreateTempPath(cacheKey, "ground.nvx");
        var response = await RunWorkerAsync
                       (
                           cacheKey,
                           scene,
                           BuildTargetKind.Ground,
                           outputPath,
                           null,
                           options,
                           null,
                           onProgress == null ?
                               null :
                               (_, progress) => onProgress(progress),
                           null,
                           cancel,
                           baseGroundPath,
                           null
                       );

        return string.IsNullOrWhiteSpace(response.GroundOutputPath) ||
               !File.Exists(response.GroundOutputPath) ?
                   throw new InvalidOperationException("外置构建未生成地面缓存文件") :
                   new(response.GroundOutputPath);
    }

    public async Task<FileInfo> BuildFlightAsync
    (
        string             cacheKey,
        BuildScene         scene,
        FlightBuildOptions options,
        Action<double>?    onProgress,
        CancellationToken  cancel,
        string?            baseFlightPath = null
    )
    {
        var outputPath = CreateTempPath(cacheKey, "flight.nvx");
        var response = await RunWorkerAsync
                       (
                           cacheKey,
                           scene,
                           BuildTargetKind.Flight,
                           null,
                           outputPath,
                           null,
                           options,
                           onProgress == null ?
                               null :
                               (_, progress) => onProgress(progress),
                           null,
                           cancel,
                           null,
                           baseFlightPath
                       );

        return string.IsNullOrWhiteSpace(response.FlightOutputPath) ||
               !File.Exists(response.FlightOutputPath) ?
                   throw new InvalidOperationException("外置构建未生成飞行缓存文件") :
                   new(response.FlightOutputPath);
    }

    public async Task<FileInfo> BuildAllAsync
    (
        string             cacheKey,
        BuildScene         scene,
        GroundBuildOptions groundOptions,
        FlightBuildOptions flightOptions,
        Action<double>?    onGroundProgress,
        Action<FileInfo>?  onGroundReady,
        Action<double>?    onFlightProgress,
        CancellationToken  cancel,
        string?            baseGroundPath = null,
        string?            baseFlightPath = null
    )
    {
        var groundOutputPath = CreateTempPath(cacheKey, "ground.nvx");
        var flightOutputPath = CreateTempPath(cacheKey, "flight.nvx");
        var response = await RunWorkerAsync
                       (
                           cacheKey,
                           scene,
                           BuildTargetKind.All,
                           groundOutputPath,
                           flightOutputPath,
                           groundOptions,
                           flightOptions,
                           (stage, progress) =>
                           {
                               switch (stage)
                               {
                                   case BuildTargetKind.Ground:
                                       onGroundProgress?.Invoke(progress);
                                       break;

                                   case BuildTargetKind.Flight:
                                       onFlightProgress?.Invoke(progress);
                                       break;
                               }
                           },
                           onGroundReady,
                           cancel,
                           baseGroundPath,
                           baseFlightPath
                       );

        return string.IsNullOrWhiteSpace(response.FlightOutputPath) ||
               !File.Exists(response.FlightOutputPath) ?
                   throw new InvalidOperationException("外置构建未生成飞行缓存文件") :
                   new(response.FlightOutputPath);
    }

    private async Task<WorkerBuildResponse> RunWorkerAsync
    (
        string                           cacheKey,
        BuildScene                       scene,
        BuildTargetKind                  target,
        string?                          groundOutputPath,
        string?                          flightOutputPath,
        GroundBuildOptions?              groundOptions,
        FlightBuildOptions?              flightOptions,
        Action<BuildTargetKind, double>? onProgress,
        Action<FileInfo>?                onGroundReady,
        CancellationToken                cancel,
        string?                          baseGroundPath = null,
        string?                          baseFlightPath = null
    )
    {
        paths.WorkerStateDirectory.Create();

        var totalStartTicks = Stopwatch.GetTimestamp();
        var buildId         = CreateBuildId(cacheKey);
        var scenePath       = Path.Combine(paths.WorkerStateDirectory.FullName, $"{buildId}.scene.bin");
        var manifestPath    = Path.Combine(paths.WorkerStateDirectory.FullName, $"{buildId}.manifest.json");
        var pipeName        = $"navex-worker-{Environment.ProcessId}-{buildId}";

        var sceneWriteStart = Stopwatch.GetTimestamp();
        var sceneSizeBytes  = 0L;

        await using (var sceneStream = new FileStream
                         (scenePath, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 22, FileOptions.SequentialScan | FileOptions.Asynchronous))
        await using (var sceneWriter = new BinaryWriter(sceneStream, Encoding.UTF8, true))
        {
            scene.Write(sceneWriter);
            sceneWriter.Flush();
            await sceneStream.FlushAsync(cancel);
            sceneSizeBytes = sceneStream.Length;
        }

        var sceneWriteMs = Stopwatch.GetElapsedTime(sceneWriteStart).TotalMilliseconds;
        var sceneSizeMB  = sceneSizeBytes / (1024d * 1024d);

        var manifest = new WorkerBuildManifest
        (
            scenePath,
            cacheKey,
            target,
            groundOutputPath,
            flightOutputPath,
            groundOptions,
            flightOptions,
            baseGroundPath,
            baseFlightPath
        );

        await File.WriteAllTextAsync(manifestPath, JsonSerializer.Serialize(manifest, JsonOptions), new UTF8Encoding(false), cancel);

        var             workerStartTicks = Stopwatch.GetTimestamp();
        await using var pipe             = new NamedPipeServerStream(pipeName, PipeDirection.In, 1, PipeTransmissionMode.Byte, PipeOptions.Asynchronous);
        using var       process          = StartWorker(pipeName, manifestPath, target);
        var             exitTask         = process.WaitForExitAsync(cancel);

        try
        {
            var connectTask   = pipe.WaitForConnectionAsync(cancel);
            var completedTask = await Task.WhenAny(connectTask, exitTask);

            if (completedTask == exitTask)
            {
                await exitTask;
                throw new InvalidOperationException($"外置构建进程提前退出，退出码: {process.ExitCode}");
            }

            await connectTask;
            var workerStartMs = Stopwatch.GetElapsedTime(workerStartTicks).TotalMilliseconds;

            WorkerBuildResponse? response = null;

            while (response == null)
            {
                var message = await ReadMessageAsync(pipe, cancel);

                switch (message.Type)
                {
                    case "progress":
                        if (message.Progress != null)
                            onProgress?.Invoke(message.Progress.Stage, message.Progress.Progress);

                        break;

                    case "stage_completed":
                        if (message.StageResult == null)
                            throw new InvalidOperationException("外置构建阶段结果为空");

                        if (message.StageResult.Target == BuildTargetKind.Ground)
                        {
                            if (string.IsNullOrWhiteSpace(message.StageResult.OutputPath) ||
                                !File.Exists(message.StageResult.OutputPath))
                                throw new InvalidOperationException("外置构建未生成地面缓存文件");

                            if (!string.IsNullOrWhiteSpace(message.StageResult.ProfileSummary))
                                log.Information($"[WorkerBuildClient] Ground 阶段完成: {cacheKey} | {message.StageResult.ProfileSummary}");

                            onGroundReady?.Invoke(new(message.StageResult.OutputPath));
                        }

                        break;

                    case "final":
                        response = message.Response ?? throw new InvalidOperationException("外置构建返回空结果");
                        break;

                    default:
                        throw new InvalidOperationException($"未知外置构建消息类型: {message.Type}");
                }
            }

            if (!response.Success)
                throw new InvalidOperationException($"外置构建失败: {response.Error}");

            await exitTask;

            if (process.ExitCode != 0)
                throw new InvalidOperationException($"外置构建进程退出码异常: {process.ExitCode}");

            var totalMs = Stopwatch.GetElapsedTime(totalStartTicks).TotalMilliseconds;
            var profileText = !string.IsNullOrWhiteSpace(response.ProfileSummary) ?
                                  $" | {response.ProfileSummary}" :
                                  string.Empty;
#if DEBUG
            const string BUILD_CONFIG = "Debug";
#else
            const string BUILD_CONFIG = "Release";
#endif
            log.Information($"[WorkerBuildClient] {target} 外置构建完成 ({BUILD_CONFIG}): {cacheKey} | Total={totalMs:F0}ms (SceneWrite={sceneWriteMs:F0}ms/{sceneSizeMB:F2}MB, WorkerStart={workerStartMs:F0}ms, Worker={response.DurationMs:F0}ms){profileText}");
            return response;
        }
        finally
        {
            if (!process.HasExited)
            {
                try
                {
                    process.Kill(true);
                }
                catch
                {
                    // ignored
                }
            }

            TryDelete(scenePath);
            TryDelete(manifestPath);
        }
    }

    private Process StartWorker
    (
        string          pipeName,
        string          manifestPath,
        BuildTargetKind target
    )
    {
        var workerPath = Path.Combine(paths.PluginDirectory.FullName, "Navex.Worker.exe");

        if (!File.Exists(workerPath))
            throw new FileNotFoundException("找不到 Navex.Worker.exe", workerPath);

        var startInfo = new ProcessStartInfo
        {
            FileName         = workerPath,
            WorkingDirectory = paths.PluginDirectory.FullName,
            UseShellExecute  = false,
            CreateNoWindow   = true
        };
        startInfo.ArgumentList.Add("--pipe");
        startInfo.ArgumentList.Add(pipeName);
        startInfo.ArgumentList.Add("--manifest");
        startInfo.ArgumentList.Add(manifestPath);
        startInfo.ArgumentList.Add("--target");
        startInfo.ArgumentList.Add(target.ToString().ToLowerInvariant());

        var processorCount = Environment.ProcessorCount;
        var reservedCores  = Math.Clamp(processorCount / 4, 2, 6);
        var workerThreads  = Math.Max(1, processorCount - reservedCores);
        startInfo.Environment["DOTNET_PROCESSOR_COUNT"] = workerThreads.ToString(CultureInfo.InvariantCulture);
        startInfo.Environment["DOTNET_gcServer"]        = "1";

        var process = Process.Start(startInfo) ?? throw new InvalidOperationException("无法启动 Navex.Worker.exe");
        process.PriorityClass = ProcessPriorityClass.Normal;
        return process;
    }

    private string CreateTempPath
    (
        string cacheKey,
        string suffix
    ) =>
        Path.Combine(paths.WorkerStateDirectory.FullName, $"{CreateBuildId(cacheKey)}.{suffix}");

    private string CreateBuildId
    (
        string cacheKey
    )
    {
        var safe = string.Concat
        (
            cacheKey.Select
            (static c => char.IsLetterOrDigit(c) || c is '-' or '_' or '.' ?
                             c :
                             '_'
            )
        );
        return $"{safe}.{Environment.ProcessId}.{Interlocked.Increment(ref nextBuildSequence):X}";
    }

    private static async Task<WorkerBuildMessage> ReadMessageAsync
    (
        Stream            stream,
        CancellationToken cancel
    )
    {
        var lenBuf = new byte[sizeof(int)];
        await ReadExactlyAsync(stream, lenBuf, cancel);

        var len = BinaryPrimitives.ReadInt32LittleEndian(lenBuf);

        if (len is <= 0 or > 16 * 1024 * 1024)
            throw new InvalidOperationException($"外置构建消息长度异常: {len}");

        var payload = new byte[len];
        await ReadExactlyAsync(stream, payload, cancel);

        return JsonSerializer.Deserialize<WorkerBuildMessage>(payload, JsonOptions) ??
               throw new InvalidOperationException("外置构建消息解析为空");
    }

    private static async Task ReadExactlyAsync
    (
        Stream            stream,
        byte[]            buffer,
        CancellationToken cancel
    )
    {
        var offset = 0;

        while (offset < buffer.Length)
        {
            var read = await stream.ReadAsync(buffer.AsMemory(offset), cancel);

            if (read == 0)
                throw new InvalidOperationException("外置构建管道提前断开");

            offset += read;
        }
    }

    private static void TryDelete
    (
        string path
    )
    {
        try
        {
            if (File.Exists(path))
                File.Delete(path);
        }
        catch
        {
            // ignored
        }
    }
}
