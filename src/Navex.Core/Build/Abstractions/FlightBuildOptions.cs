using System.Globalization;
using Navex.Core.World;

namespace Navex.Core.Build.Abstractions;

public sealed record FlightBuildOptions
{
    // 飞行构建逻辑变更时递增，旧缓存会因签名不匹配自动失效重建
    public const int BUILD_VERSION = 6;

    public int CustomizationVersion { get; init; }

    public static string ComputeBuildSignature() =>
        string.Create
        (
            CultureInfo.InvariantCulture,
            $"v={BUILD_VERSION};r={WorldCharacterPhysics.FLIGHT_CAPSULE_RADIUS:F2};gc={WorldCharacterPhysics.FLIGHT_GROUND_CLEARANCE:F2};hc={WorldCharacterPhysics.FLIGHT_HEAD_CLEARANCE:F2};"
        );
}
