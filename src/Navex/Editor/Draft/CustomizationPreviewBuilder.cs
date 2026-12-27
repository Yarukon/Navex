using Dalamud.Plugin.Services;
using Navex.Core.Build.Abstractions;
using Navex.Core.Data;
using Navex.Customization.Abstractions;
using Navex.Game.Scene;
using Navex.Runtime;

namespace Navex.Editor.Draft;

internal sealed class CustomizationPreviewBuilder
(
    IGroundBuilder               groundBuilder,
    IFlightBuilder               flightBuilder,
    INavmeshCustomizationSource  customizationSource,
    LayoutClientPathRuleProvider clientPathRuleProvider,
    IDataManager                 dataManager,
    IPluginLog                   log
)
    : IDisposable
{
    public enum Operation
    {
        Original,
        Extract,
        Build,
        Import
    }

    public sealed record Result
    (
        Operation           Mode,
        SceneExtractor      Extractor,
        NavData?            Navigation,
        CustomizationDraft? Imported
    );

    private sealed class BuildProgress : IBuildProgressReporter
    {
        private readonly float         start;
        private readonly float         span;
        private readonly Action<float> setter;

        public BuildProgress
        (
            float         start,
            float         span,
            Action<float> setter
        )
        {
            this.start  = start;
            this.span   = span;
            this.setter = setter;
        }

        public void Report
        (
            double value
        ) =>
            setter(Math.Clamp(start + ((float)value * span), 0f, 1f));
    }

    private CancellationTokenSource? cancellation;
    private Task<Result>?            pending;
    private float                    progressValue;

    public bool Running => pending != null;

    public float Progress => Volatile.Read(ref progressValue);

    public void Start
    (
        Operation          mode,
        SceneDefinition    scene,
        CustomizationDraft draft
    )
    {
        Cancel();
        cancellation = new();
        Volatile.Write(ref progressValue, 0f);
        var token = cancellation.Token;
        var customization = mode switch
        {
            Operation.Import   => customizationSource.ResolveForScene(scene),
            Operation.Original => new NavmeshCustomization(),
            _                  => customizationSource.ResolveForScene(scene, new CustomizationDraftCustomization(new(), draft.Clone()))
        };

        pending = Task.Run
        (
            () =>
            {
                var extractor = new SceneExtractor(scene, dataManager);
                token.ThrowIfCancellationRequested();
                customization.CustomizeScene(extractor);

                if (mode is Operation.Extract or Operation.Original)
                    return new Result(mode, extractor, null, null);

                if (mode == Operation.Import)
                {
                    var manualLinks = NavDataLoader.BuildLogicalLinks(customization);
                    var imported    = CustomizationDraftSeedBuilder.Capture(scene, extractor, customization, manualLinks, customizationSource, dataManager, token);
                    return new Result(mode, extractor, null, imported);
                }

                var links = NavDataLoader.BuildLogicalLinks(scene, customization, clientPathRuleProvider.GetRules(), log);

                var key           = $"editor-{scene.TerritoryID}-{Guid.NewGuid():N}";
                var groundOptions = NavDataLoader.CreateGroundOptions(scene, customization);
                var flyable       = customization.IsFlyingSupported(scene);
                var groundSpan = flyable ?
                                     0.6f :
                                     1f;
                var groundReporter = new BuildProgress(0f, groundSpan, v => Volatile.Write(ref progressValue, v));
                var ground         = groundBuilder.Build(key, extractor, groundOptions, groundReporter, token);

                try
                {
                    FlightNavData? flight = null;

                    if (flyable)
                    {
                        var flightOptions = new FlightBuildOptions
                        {
                            CustomizationVersion = customization.Version
                        };
                        var flightReporter = new BuildProgress(0.6f, 0.4f, v => Volatile.Write(ref progressValue, v));
                        flight = flightBuilder.Build(key, extractor, flightOptions, flightReporter, token);
                    }

                    var navData = new NavData(key, ground, flight, links);
                    return new Result(mode, extractor, navData, null);
                }
                catch
                {
                    ground.Release();
                    throw;
                }
            },
            token
        );
    }

    public Result? Poll()
    {
        if (pending is not { IsCompleted: true } completed)
            return null;

        pending = null;
        cancellation?.Dispose();
        cancellation = null;

        if (completed.Exception is { } failure)
            throw failure.GetBaseException();

        return completed.IsCompletedSuccessfully ?
                   completed.Result :
                   null;
    }

    public void Dispose() =>
        Cancel();

    public void Cancel()
    {
        if (pending == null)
            return;

        cancellation!.Cancel();
        _            = DiscardAsync(pending, cancellation);
        cancellation = null;
        pending      = null;
    }

    private async Task DiscardAsync
    (
        Task<Result>            task,
        CancellationTokenSource source
    )
    {
        try
        {
            var result = await task.ConfigureAwait(false);
            result.Navigation?.Release();
        }
        catch (OperationCanceledException)
        {
            // ignored
        }
        catch (Exception error)
        {
            log.Error(error, "释放编辑器构建结果失败");
        }
        finally
        {
            source.Dispose();
        }
    }
}
