namespace Esc.Stirrer;

public enum Rotation { Forward, Reverse }

public enum MotorActivity
{
    Stopped,
    /// <summary>Spinning up, or re-locking after losing synchronism.</summary>
    Starting,
    Running,
    /// <summary>Active electrical braking before stopping or reversing.</summary>
    Braking,
    /// <summary>Something else owns the motor (manual test, configuration, hardware error).</summary>
    Busy,
}

public sealed record DriveStatus(
    bool Connected,
    MotorActivity Activity,
    int Rpm,
    int MinRpm,
    int MaxRpm,
    bool SupportsReverse,
    string Description)
{
    /// <summary>null when not connected or not reported.</summary>
    public string? FirmwareVersion { get; init; }
    public string? SerialNumber { get; init; }
    /// <summary>Active rotation direction reported by the ESC, or null when unsupported/disconnected.</summary>
    public Rotation? ActualRotation { get; init; }
}

/// <summary>What the stirring engine needs from the motor. Commands return an error message, or null when accepted.</summary>
public interface IStirrerDrive
{
    DriveStatus Status { get; }

    /// <summary>Called periodically, outside the engine lock: reconnects and tracks link health.</summary>
    Task MaintainAsync(CancellationToken cancellationToken = default);

    Task<string?> StartAsync(int rpm, Rotation rotation, CancellationToken cancellationToken = default);
    Task<string?> SetSpeedAsync(int rpm, CancellationToken cancellationToken = default);
    Task<string?> StopAsync(CancellationToken cancellationToken = default);
}
