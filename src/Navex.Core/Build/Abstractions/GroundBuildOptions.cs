namespace Navex.Core.Build.Abstractions;

public sealed record GroundBuildOptions
{
    // 地面构建逻辑变更时递增，旧缓存会因签名不匹配自动失效重建
    public const int BUILD_VERSION = 27;

    public bool GenerateUpwardJumpLinks { get; init; } = true;

    public bool GenerateDropDownLinks { get; init; } = true;

    // 仅可飞行区域启用：标记禁止降落的地面，加载时据此剔除无法抵达的部分
    public bool ClassifyUnlandableGround { get; init; }

    public int CustomizationVersion { get; init; }

    public string ComputeBuildSignature()
    {
        var up = GenerateUpwardJumpLinks ?
                     '1' :
                     '0';
        var drop = GenerateDropDownLinks ?
                       '1' :
                       '0';
        var land = ClassifyUnlandableGround ?
                       '1' :
                       '0';
        return $"v={BUILD_VERSION};up={up};drop={drop};land={land};";
    }
}
