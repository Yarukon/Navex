using System.Globalization;
using System.Text;
using Dalamud.Plugin.Services;
using Navex.Core.Build;
using Navex.Core.Codec;
using Navex.Core.Data;
using Navex.Hosting;

namespace Navex.Runtime;

public sealed record SiblingGroundMatch
(
    FileInfo               ConcreteFile,
    GroundSceneFingerprint Fingerprint,
    bool                   IsExactMatch
);

public sealed record SiblingFlightMatch
(
    FileInfo               ConcreteFile,
    FlightSceneFingerprint Fingerprint,
    bool                   IsExactMatch
);

public sealed class NavCacheStore
{
    private const uint ALIAS_MAGIC = 0x4158564Eu;

    private const int ALIAS_VERSION = 1;

    private const string GROUND_EXTENSION = ".ground.nvx";

    private const string FLIGHT_EXTENSION = ".flight.nvx";

    private const string ACCESS_SUFFIX = ".lastaccess";

    private readonly PluginConfigStore configStore;

    private readonly IGroundNavCodec groundCodec;

    private readonly IFlightNavCodec flightCodec;

    private readonly IPluginLog log;

    public DirectoryInfo CacheDirectory { get; }

    public NavCacheStore
    (
        PluginPaths       paths,
        PluginConfigStore configStore,
        IGroundNavCodec   groundCodec,
        IFlightNavCodec   flightCodec,
        IPluginLog        log
    )
    {
        this.configStore = configStore;
        this.groundCodec = groundCodec;
        this.flightCodec = flightCodec;
        this.log         = log;
        CacheDirectory   = paths.MeshCacheDirectory;
        CacheDirectory.Create();
    }

    public NavCacheSummary GetSummary()
    {
        try
        {
            if (!CacheDirectory.Exists)
                return new(0, 0L);

            var count = 0;
            var bytes = 0L;

            foreach (var file in CacheDirectory.EnumerateFiles("*.nvx"))
            {
                count++;
                bytes += file.Length;
            }

            return new(count, bytes);
        }
        catch
        {
            // ignored
        }

        return new(0, 0L);
    }

    public int RemoveAll()
    {
        var removed = 0;

        try
        {
            if (!CacheDirectory.Exists)
                return 0;

            foreach (var file in CacheDirectory.EnumerateFiles("*.nvx"))
            {
                TryDelete(file.FullName);
                TryDelete(file.FullName + ACCESS_SUFFIX);
                removed++;
            }
        }
        catch (Exception ex)
        {
            log.Warning($"[NavCacheStore] 清理全部缓存失败: {ex.Message}");
        }

        return removed;
    }

    public FileInfo GetGroundCacheFile
    (
        string cacheKey
    ) =>
        new(Path.Combine(CacheDirectory.FullName, cacheKey + GROUND_EXTENSION));

    public FileInfo GetFlightCacheFile
    (
        string cacheKey
    ) =>
        new(Path.Combine(CacheDirectory.FullName, cacheKey + FLIGHT_EXTENSION));

    public NavCodecReadResult<GroundNavData>? TryReadGround
    (
        FileInfo          file,
        int               expectedCustomizationVersion,
        string            expectedBuildSignature,
        CancellationToken cancel = default
    )
    {
        if (!File.Exists(file.FullName))
            return null;

        try
        {
            var alias = TryReadAlias(file);

            if (alias != null)
            {
                if (alias.Value.CustomizationVersion != expectedCustomizationVersion ||
                    !string.Equals(alias.Value.BuildSignature, expectedBuildSignature, StringComparison.Ordinal))
                    return null;

                var targetFile = new FileInfo(Path.Combine(CacheDirectory.FullName, Path.GetFileName(alias.Value.TargetFileName)));

                if (!targetFile.Exists || PeekMagic(targetFile) != GroundNavCodec.MAGIC)
                    return null;

                using var targetStream = new FileStream(targetFile.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan);
                using var targetReader = new BinaryReader(targetStream, Encoding.UTF8, true);

                var aliasResult = groundCodec is GroundNavCodec concreteGround ?
                                      concreteGround.TryReadWithoutVersionCheck(targetReader, cancel) :
                                      groundCodec.TryRead(targetReader, expectedCustomizationVersion, expectedBuildSignature, cancel);

                if (aliasResult != null &&
                    aliasResult.Data.Metadata.CustomizationVersion == expectedCustomizationVersion &&
                    string.Equals(aliasResult.Data.Metadata.BuildSignature, expectedBuildSignature, StringComparison.Ordinal))
                {
                    RecordAccess(file);
                    RecordAccess(targetFile);
                    return aliasResult;
                }

                return null;
            }

            using var stream = new FileStream(file.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan);
            using var reader = new BinaryReader(stream, Encoding.UTF8, true);
            var       result = groundCodec.TryRead(reader, expectedCustomizationVersion, expectedBuildSignature, cancel);

            if (result != null)
                RecordAccess(file);

            return result;
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch (Exception ex)
        {
            log.Warning($"[NavCacheStore] 读取地面缓存失败: {file.FullName}，原因: {ex.Message}");
            return null;
        }
    }

    public NavCodecReadResult<FlightNavData>? TryReadFlight
    (
        FileInfo          file,
        int               expectedCustomizationVersion,
        string            expectedBuildSignature,
        CancellationToken cancel = default
    )
    {
        if (!File.Exists(file.FullName))
            return null;

        try
        {
            var alias = TryReadAlias(file);

            if (alias != null)
            {
                if (alias.Value.CustomizationVersion != expectedCustomizationVersion ||
                    !string.Equals(alias.Value.BuildSignature, expectedBuildSignature, StringComparison.Ordinal))
                    return null;

                var targetFile = new FileInfo(Path.Combine(CacheDirectory.FullName, Path.GetFileName(alias.Value.TargetFileName)));

                if (!targetFile.Exists || PeekMagic(targetFile) != FlightNavCodec.MAGIC)
                    return null;

                using var targetStream = new FileStream(targetFile.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan);
                using var targetReader = new BinaryReader(targetStream, Encoding.UTF8, true);

                var aliasResult = flightCodec is FlightNavCodec concreteFlight ?
                                      concreteFlight.TryReadWithoutVersionCheck(targetReader, cancel) :
                                      flightCodec.TryRead(targetReader, expectedCustomizationVersion, expectedBuildSignature, cancel);

                if (aliasResult != null &&
                    aliasResult.Data.Metadata.CustomizationVersion == expectedCustomizationVersion &&
                    string.Equals(aliasResult.Data.Metadata.BuildSignature, expectedBuildSignature, StringComparison.Ordinal))
                {
                    RecordAccess(file);
                    RecordAccess(targetFile);
                    return aliasResult;
                }

                return null;
            }

            using var stream = new FileStream(file.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 20, FileOptions.SequentialScan);
            using var reader = new BinaryReader(stream, Encoding.UTF8, true);
            var       result = flightCodec.TryRead(reader, expectedCustomizationVersion, expectedBuildSignature, cancel);

            if (result != null)
                RecordAccess(file);

            return result;
        }
        catch (OperationCanceledException)
        {
            throw;
        }
        catch (Exception ex)
        {
            log.Warning($"[NavCacheStore] 读取飞行缓存失败: {file.FullName}，原因: {ex.Message}");
            return null;
        }
    }

    public FileInfo? TryResolveConcreteGroundFile
    (
        FileInfo file
    ) =>
        TryResolveConcreteFile(file, GroundNavCodec.MAGIC);

    public FileInfo? TryResolveConcreteFlightFile
    (
        FileInfo file
    ) =>
        TryResolveConcreteFile(file, FlightNavCodec.MAGIC);

    public void WriteGroundAlias
    (
        FileInfo aliasFile,
        FileInfo targetFile,
        int      customizationVersion,
        string   buildSignature
    ) =>
        WriteAlias(aliasFile, targetFile, GroundNavCodec.MAGIC, customizationVersion, buildSignature);

    public void WriteFlightAlias
    (
        FileInfo aliasFile,
        FileInfo targetFile,
        int      customizationVersion,
        string   buildSignature
    ) =>
        WriteAlias(aliasFile, targetFile, FlightNavCodec.MAGIC, customizationVersion, buildSignature);

    public SiblingGroundMatch? FindBestGroundSibling
    (
        string                 cacheKey,
        GroundSceneFingerprint targetFingerprint,
        int                    expectedCustomizationVersion,
        string                 expectedBuildSignature
    )
    {
        var prefix = ExtractTerritoryPrefix(cacheKey);

        if (prefix == null || !CacheDirectory.Exists)
            return null;

        var selfName   = cacheKey + GROUND_EXTENSION;
        var seen       = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        var candidates = new List<(FileInfo File, DateTime LastAccess)>();

        foreach (var file in CacheDirectory.EnumerateFiles($"{prefix}__*{GROUND_EXTENSION}"))
        {
            if (string.Equals(file.Name, selfName, StringComparison.OrdinalIgnoreCase))
                continue;

            var concrete = TryResolveConcreteGroundFile(file);

            if (concrete == null ||
                string.Equals(concrete.Name, selfName, StringComparison.OrdinalIgnoreCase) ||
                !seen.Add(concrete.FullName))
                continue;

            candidates.Add((concrete, ReadAccessTime(concrete)));
        }

        candidates.Sort((a, b) => b.LastAccess.CompareTo(a.LastAccess));

        SiblingGroundMatch? bestMatch   = null;
        var                 bestOverlap = 0;

        foreach (var (concrete, _) in candidates)
        {
            try
            {
                using var stream = new FileStream(concrete.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16, FileOptions.RandomAccess);
                var       fp     = GroundNavCodec.TryReadFingerprint(stream, expectedCustomizationVersion, expectedBuildSignature);

                if (fp == null || fp.TilesPerAxis != targetFingerprint.TilesPerAxis)
                    continue;

                if (fp.SceneHash == targetFingerprint.SceneHash)
                    return new(concrete, fp, true);

                var overlap = CountGroundTileOverlap(targetFingerprint.TileHashes, fp.TileHashes);

                if (overlap > bestOverlap)
                {
                    bestOverlap = overlap;
                    bestMatch   = new(concrete, fp, false);
                }
            }
            catch
            {
                // ignored
            }
        }

        return bestMatch;
    }

    public SiblingFlightMatch? FindBestFlightSibling
    (
        string                 cacheKey,
        FlightSceneFingerprint targetFingerprint,
        int                    expectedCustomizationVersion,
        string                 expectedBuildSignature
    )
    {
        var prefix = ExtractTerritoryPrefix(cacheKey);

        if (prefix == null || !CacheDirectory.Exists)
            return null;

        var selfName   = cacheKey + FLIGHT_EXTENSION;
        var seen       = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        var candidates = new List<(FileInfo File, DateTime LastAccess)>();

        foreach (var file in CacheDirectory.EnumerateFiles($"{prefix}__*{FLIGHT_EXTENSION}"))
        {
            if (string.Equals(file.Name, selfName, StringComparison.OrdinalIgnoreCase))
                continue;

            var concrete = TryResolveConcreteFlightFile(file);

            if (concrete == null ||
                string.Equals(concrete.Name, selfName, StringComparison.OrdinalIgnoreCase) ||
                !seen.Add(concrete.FullName))
                continue;

            candidates.Add((concrete, ReadAccessTime(concrete)));
        }

        candidates.Sort((a, b) => b.LastAccess.CompareTo(a.LastAccess));

        SiblingFlightMatch? bestMatch   = null;
        var                 bestOverlap = 0;

        foreach (var (concrete, _) in candidates)
        {
            try
            {
                using var stream = new FileStream(concrete.FullName, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16, FileOptions.RandomAccess);
                var       fp     = FlightNavCodec.TryReadFingerprint(stream, expectedCustomizationVersion, expectedBuildSignature);

                if (fp == null ||
                    fp.L0CountX != targetFingerprint.L0CountX ||
                    fp.L0CountY != targetFingerprint.L0CountY ||
                    fp.L0CountZ != targetFingerprint.L0CountZ)
                    continue;

                if (fp.SceneHash == targetFingerprint.SceneHash)
                    return new(concrete, fp, true);

                var overlap = CountFlightRegionOverlap(targetFingerprint.ActiveRegions, fp.ActiveRegions);

                if (overlap > bestOverlap)
                {
                    bestOverlap = overlap;
                    bestMatch   = new(concrete, fp, false);
                }
            }
            catch
            {
                // ignored
            }
        }

        return bestMatch;
    }

    public void MoveToCache
    (
        FileInfo sourceFile,
        FileInfo destinationFile
    )
    {
        destinationFile.Directory?.Create();

        try
        {
            File.Move(sourceFile.FullName, destinationFile.FullName, true);
        }
        catch (Exception)
        {
            File.Copy(sourceFile.FullName, destinationFile.FullName, true);
            TryDelete(sourceFile.FullName);
        }

        destinationFile.Refresh();
        RecordAccess(destinationFile);
    }

    public int RemoveExpired()
    {
        var retentionDays = configStore.Current.CacheRetentionDays;

        if (retentionDays <= 0)
            return 0;

        var removed = 0;

        try
        {
            var cutoff           = DateTime.UtcNow.AddDays(-retentionDays);
            var files            = CacheDirectory.EnumerateFiles("*.nvx").ToList();
            var protectedTargets = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            var danglingAliases  = new List<FileInfo>();

            foreach (var file in files)
            {
                var alias = TryReadAlias(file);

                if (alias == null)
                    continue;

                var targetPath = Path.Combine(CacheDirectory.FullName, Path.GetFileName(alias.Value.TargetFileName));

                if (!File.Exists(targetPath))
                {
                    danglingAliases.Add(file);
                    continue;
                }

                if (ReadAccessTime(file) > cutoff)
                    protectedTargets.Add(Path.GetFullPath(targetPath));
            }

            foreach (var aliasFile in danglingAliases)
            {
                TryDelete(aliasFile.FullName);
                TryDelete(aliasFile.FullName + ACCESS_SUFFIX);
                removed++;
            }

            foreach (var file in files)
            {
                if (!File.Exists(file.FullName))
                    continue;

                if (ReadAccessTime(file) > cutoff)
                    continue;

                if (protectedTargets.Contains(Path.GetFullPath(file.FullName)))
                    continue;

                TryDelete(file.FullName);
                TryDelete(file.FullName + ACCESS_SUFFIX);
                removed++;
            }

            if (removed > 0)
                log.Debug($"[NavCacheStore] 已清理 {removed} 个超过 {retentionDays} 天未访问的导航缓存");
        }
        catch (Exception ex)
        {
            log.Warning($"[NavCacheStore] 清理过期缓存失败: {ex.Message}");
        }

        return removed;
    }

    private readonly record struct AliasRecord
    (
        string TargetFileName,
        int    CustomizationVersion,
        string BuildSignature
    );

    private FileInfo? TryResolveConcreteFile
    (
        FileInfo file,
        uint     expectedMagic
    )
    {
        if (!File.Exists(file.FullName))
            return null;

        var magic = PeekMagic(file);

        if (magic == expectedMagic)
            return file;

        if (magic != ALIAS_MAGIC)
            return null;

        var alias = TryReadAlias(file);

        if (alias == null)
            return null;

        var target = new FileInfo(Path.Combine(CacheDirectory.FullName, Path.GetFileName(alias.Value.TargetFileName)));
        return target.Exists && PeekMagic(target) == expectedMagic ?
                   target :
                   null;
    }

    private void WriteAlias
    (
        FileInfo aliasFile,
        FileInfo targetFile,
        uint     expectedMagic,
        int      customizationVersion,
        string   buildSignature
    )
    {
        var resolvedTarget = TryResolveConcreteFile(targetFile, expectedMagic);

        if (resolvedTarget == null)
            return;

        if (string.Equals(Path.GetFullPath(aliasFile.FullName), Path.GetFullPath(resolvedTarget.FullName), StringComparison.OrdinalIgnoreCase))
            return;

        aliasFile.Directory?.Create();
        var tempPath = $"{aliasFile.FullName}.{Environment.ProcessId}.{Environment.CurrentManagedThreadId}.alias.tmp";

        try
        {
            using (var stream = new FileStream(tempPath, FileMode.Create, FileAccess.Write, FileShare.None))
            using (var writer = new BinaryWriter(stream, Encoding.UTF8, false))
            {
                writer.Write(ALIAS_MAGIC);
                writer.Write(ALIAS_VERSION);
                writer.Write(resolvedTarget.Name);
                writer.Write(customizationVersion);
                writer.Write(buildSignature);
                writer.Flush();
            }

            File.Move(tempPath, aliasFile.FullName, true);
            aliasFile.Refresh();
            RecordAccess(aliasFile);
            RecordAccess(resolvedTarget);
        }
        catch (Exception ex)
        {
            log.Debug($"[NavCacheStore] 写入缓存别名失败: {aliasFile.Name} -> {resolvedTarget.Name}，原因: {ex.Message}");
        }
        finally
        {
            TryDelete(tempPath);
        }
    }

    private static uint PeekMagic
    (
        FileInfo file
    )
    {
        try
        {
            using var stream = new FileStream(file.FullName, FileMode.Open, FileAccess.Read, FileShare.ReadWrite);
            Span<byte> buf = stackalloc byte[sizeof(uint)];

            if (stream.Read(buf) < sizeof(uint))
                return 0u;

            return System.Buffers.Binary.BinaryPrimitives.ReadUInt32LittleEndian(buf);
        }
        catch
        {
            return 0u;
        }
    }

    private static AliasRecord? TryReadAlias
    (
        FileInfo file
    )
    {
        try
        {
            using var stream = new FileStream(file.FullName, FileMode.Open, FileAccess.Read, FileShare.ReadWrite);

            if (stream.Length < sizeof(uint) + sizeof(int))
                return null;

            using var reader = new BinaryReader(stream, Encoding.UTF8, true);

            if (reader.ReadUInt32() != ALIAS_MAGIC)
                return null;

            if (reader.ReadInt32() != ALIAS_VERSION)
                return null;

            var targetName           = reader.ReadString();
            var customizationVersion = reader.ReadInt32();
            var buildSignature       = reader.ReadString();

            if (string.IsNullOrWhiteSpace(targetName))
                return null;

            return new(targetName, customizationVersion, buildSignature);
        }
        catch
        {
            return null;
        }
    }

    private static string? ExtractTerritoryPrefix
    (
        string cacheKey
    )
    {
        var idx = cacheKey.IndexOf("__", StringComparison.Ordinal);
        return idx > 0 ?
                   cacheKey[..idx] :
                   null;
    }

    private static int CountGroundTileOverlap
    (
        GeometryHash128[] a,
        GeometryHash128[] b
    )
    {
        var len     = Math.Min(a.Length, b.Length);
        var overlap = 0;

        for (var i = 0; i < len; ++i)
        {
            if (!a[i].IsZero && a[i] == b[i])
                overlap++;
        }

        return overlap;
    }

    private static int CountFlightRegionOverlap
    (
        FlightRegionHash[] a,
        FlightRegionHash[] b
    )
    {
        var i       = 0;
        var j       = 0;
        var overlap = 0;

        while (i < a.Length && j < b.Length)
        {
            var cmp = a[i].L0Index.CompareTo(b[j].L0Index);

            if (cmp < 0)
                i++;
            else if (cmp > 0)
                j++;
            else
            {
                if (a[i].Hash == b[j].Hash)
                    overlap++;

                i++;
                j++;
            }
        }

        return overlap;
    }

    private void RecordAccess
    (
        FileInfo file
    )
    {
        var accessPath = file.FullName + ACCESS_SUFFIX;
        var tempPath   = $"{accessPath}.{Environment.ProcessId}.{Environment.CurrentManagedThreadId}.tmp";

        try
        {
            File.WriteAllText(tempPath, DateTime.UtcNow.ToString("O", CultureInfo.InvariantCulture), new UTF8Encoding(false));
            File.Move(tempPath, accessPath, true);
        }
        catch (Exception ex)
        {
            log.Debug($"[NavCacheStore] 写入缓存访问记录失败: {ex.Message}");
        }
        finally
        {
            TryDelete(tempPath);
        }
    }

    private static DateTime ReadAccessTime
    (
        FileInfo file
    )
    {
        var accessPath = file.FullName + ACCESS_SUFFIX;

        try
        {
            if (File.Exists(accessPath))
                return DateTime.Parse(File.ReadAllText(accessPath), CultureInfo.InvariantCulture, DateTimeStyles.RoundtripKind).ToUniversalTime();
        }
        catch
        {
            // ignored
        }

        return DateTime.MinValue;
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
