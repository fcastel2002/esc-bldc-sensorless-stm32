using System.Text.Json;

namespace Esc.Stirrer;

public sealed record StaircaseStep(int Rpm, int Seconds, Rotation Rotation = Rotation.Forward);

/// <summary>A staircase saved to a file by the user.</summary>
public sealed record StaircaseFile(int Cycles, IReadOnlyList<StaircaseStep> Steps);

public sealed record StirrerSettings
{
    /// <summary>
    /// Speeds of the five basic levels. Kept between the stable floor of the motor (about 400 rpm)
    /// and the lowest decoupling speed measured (about 2050 rpm, empty beaker).
    /// </summary>
    public IReadOnlyList<int> LevelRpm { get; init; } = [500, 850, 1200, 1600, 2000];
    public int Level { get; init; } = 2;
    public Rotation BasicRotation { get; init; } = Rotation.Forward;
    public bool TimerEnabled { get; init; } = true;
    public int TimerSeconds { get; init; } = 600;
    public IReadOnlyList<StaircaseStep> Steps { get; init; } = [new(500, 60), new(1000, 60), new(1500, 60)];
    public int Cycles { get; init; } = 1;
    public int AlternatingRpm { get; init; } = 800;
    public int ForwardSeconds { get; init; } = 10;
    public int ReverseSeconds { get; init; } = 10;
    public int ReversePauseSeconds { get; init; } = 3;
    /// <summary>Name in <see cref="Liquids.Common"/>, or null for custom values.</summary>
    public string? Liquid { get; init; } = "Agua";
    public double ViscosityMPas { get; init; } = 0.89;
    public double DensityGCm3 { get; init; } = 0.997;

    public static string DefaultPath { get; } = Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData, Environment.SpecialFolderOption.Create),
        "Agitador", "settings.json");

    /// <summary>Falls back to the defaults when the file is missing or unusable.</summary>
    public static StirrerSettings Load(string path)
    {
        try
        {
            StirrerSettings? s = JsonSerializer.Deserialize<StirrerSettings>(File.ReadAllText(path));
            return s is { LevelRpm.Count: 5, Steps.Count: > 0, Level: >= 0 and < 5 } ? s : new StirrerSettings();
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or JsonException)
        {
            return new StirrerSettings();
        }
    }

    public void Save(string path)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(path)!);
        File.WriteAllText(path, JsonSerializer.Serialize(this, JsonIndented));
    }

    public static JsonSerializerOptions JsonIndented { get; } = new() { WriteIndented = true };
}
