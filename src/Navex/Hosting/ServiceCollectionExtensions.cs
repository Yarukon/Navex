using System.Reflection;
using Dalamud.Plugin;
using Microsoft.Extensions.DependencyInjection;
using Navex.Core.Build.Abstractions;
using Navex.Core.Build.Flight;
using Navex.Core.Build.Ground;
using Navex.Core.Codec;
using Navex.Core.Jump;
using Navex.Core.Logging;
using Navex.Core.Query;
using Navex.Core.Query.Flight;
using Navex.Core.Query.Ground;
using Navex.Core.Query.Hybrid;
using Navex.Customization;
using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;
using Navex.Editor.Draft;
using Navex.Editor.View;
using Navex.Game;
using Navex.Game.Scene;
using Navex.Integration;
using Navex.Runtime;
using Navex.UI;
using Navex.UI.Debug.Collision;
using Navex.UI.Debug.Common;
using Navex.UI.Debug.Layout;
using Navex.UI.Views;
using Navex.UI.Windows;

namespace Navex.Hosting;

internal static class ServiceCollectionExtensions
{
    extension
    (
        IServiceCollection services
    )
    {
        public IServiceCollection AddNavexServices
        (
            IDalamudPluginInterface pluginInterface
        )
        {
            var assembly        = Assembly.GetExecutingAssembly();
            var version         = assembly.GetName().Version ?? new Version(1, 0, 0, 0);
            var pluginFile      = new FileInfo(pluginInterface.AssemblyLocation.FullName);
            var pluginDirectory = pluginFile.Directory ?? throw new InvalidOperationException("无法定位插件目录");

            services.AddSingleton(new PluginInfo(version, pluginInterface.Manifest.Name));
            services.AddSingleton(new PluginPaths(pluginDirectory, pluginInterface.ConfigDirectory));

            services.AddSingleton<GameWorldState>();
            services.AddSingleton<GameLayoutService>();
            services.AddSingleton<LayoutClientPathRuleProvider>();
            services.AddSingleton<GameControlService>();
            services.AddSingleton<BGCollisionSupportProbe>();
            services.AddSingleton<IGroundSupportProbe>(sp => sp.GetRequiredService<BGCollisionSupportProbe>());
            services.AddSingleton<MovementInputHook>();

            services.AddSingleton
                (sp => new PluginConfigStore(sp.GetRequiredService<IDalamudPluginInterface>(), sp.GetRequiredService<GameWorldState>().ClientLanguage));
            services.AddSingleton<DalamudNavigationLogger>();
            services.AddSingleton<INavigationLogger>(sp => sp.GetRequiredService<DalamudNavigationLogger>());

            RegisterCustomizations(services, assembly);
            services.AddSingleton<INavmeshCustomizationSource, CustomizationRegistry>();

            services.AddSingleton<IGroundBuilder, GroundNavBuilder>();
            services.AddSingleton<IFlightBuilder, FlightNavBuilder>();
            services.AddSingleton<IGroundNavCodec, GroundNavCodec>();
            services.AddSingleton<IFlightNavCodec, FlightNavCodec>();
            services.AddSingleton<IGroundSpatialQuery, GroundSpatialQuery>();
            services.AddSingleton<IFlightSpatialQuery, FlightSpatialQuery>();
            services.AddSingleton<IHybridSpatialQuery, HybridSpatialQuery>();
            services.AddSingleton<IGroundPlanner, GroundPlanner>();
            services.AddSingleton<IFlightPlanner, FlightPlanner>();
            services.AddSingleton<IHybridPlanner, HybridPlanner>();

            services.AddSingleton<NavDataStore>();
            services.AddSingleton<NavigationService>();
            services.AddSingleton<NavCacheStore>();
            services.AddSingleton<WorkerBuildClient>();
            services.AddSingleton<NavDataLoader>();
            services.AddSingleton<NavigationPlanStore>();
            services.AddSingleton<NavigationMoveExecutor>();
            services.AddSingleton<SceneTransitionCleaner>();

            services.AddSingleton<PluginDTR>();
            services.AddSingleton<PluginCommands>();
            services.AddSingleton<PluginIPC>();

            services.AddSingleton<UIFontService>();
            services.AddSingleton<DebugDrawer>();
            services.AddSingleton<SettingsView>();
            services.AddSingleton<WaypointOverlayRenderer>();
            services.AddSingleton<JumpPredictionOverlayRenderer>();
            services.AddSingleton<DebugGameCollision>();
            services.AddSingleton<DebugLayout>();
            services.AddSingleton<MainWindow>();
            services.AddSingleton<DebugWindow>();
            services.AddSingleton<CustomizationEditorWindow>();
            services.AddSingleton<WindowHost>();

            services.AddSingleton<CustomizationPreviewBuilder>();
            services.AddSingleton<WorldEditor>();
            services.AddSingleton<DraftInspector>();
            services.AddSingleton<CustomizationEditorView>();

            services.AddSingleton<IPluginLifecycle>(sp => sp.GetRequiredService<UIFontService>());
            services.AddSingleton<IPluginLifecycle>(sp => sp.GetRequiredService<SceneTransitionCleaner>());
            services.AddSingleton<IPluginLifecycle>(sp => sp.GetRequiredService<PluginDTR>());
            services.AddSingleton<IPluginLifecycle>(sp => sp.GetRequiredService<WindowHost>());
            services.AddSingleton<IPluginLifecycle>(sp => sp.GetRequiredService<PluginCommands>());
            services.AddSingleton<IPluginLifecycle>(sp => sp.GetRequiredService<PluginIPC>());
            services.AddSingleton<PluginHost>();

            return services;
        }
    }

    private static void RegisterCustomizations
    (
        IServiceCollection services,
        Assembly           assembly
    )
    {
        var baseType = typeof(NavmeshCustomization);

        foreach (var type in assembly.DefinedTypes)
        {
            if (!type.IsSubclassOf(baseType) ||
                type.IsAbstract              ||
                type.IsDefined(typeof(CustomizationIgnoreAttribute), false))
                continue;

            services.AddSingleton(baseType, type.AsType());
        }
    }
}
