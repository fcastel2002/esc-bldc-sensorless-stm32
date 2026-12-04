using System.Text.Json;
using System.Text.Json.Serialization;
using Esc.Bridge;
using Esc.Protocol;

namespace Esc.Web.Services;

/// <summary>
/// GUI preferences and form values that must survive page navigation and restarts (test plans,
/// motor constants, plot options). Single local user, so one shared instance is enough; pages bind
/// straight to the mutable sections and call <see cref="Save"/> after a change. The file is written
/// debounced and atomically to <c>%LOCALAPPDATA%\EscGui\ui-state.json</c> (override with
/// <c>GuiState:Path</c>). Nothing here reaches the MCU.
/// </summary>
public sealed class UiStateStore : IDisposable
{
    private static readonly JsonSerializerOptions JsonOptions = new(JsonSerializerDefaults.Web)
    {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() }
    };

    private readonly object _gate = new();
    private readonly object _writeGate = new();
    private readonly ILogger<UiStateStore> _logger;
    private readonly string? _path;
    private readonly Timer _timer;
    private string? _pendingJson;
    private bool _disposed;

    public UiStateStore(ILogger<UiStateStore> logger, IConfiguration configuration)
    {
        _logger = logger;
        _path = configuration["GuiState:Path"] ?? DefaultPath();
        State = Load();
        _timer = new Timer(_ => Flush(), null, Timeout.Infinite, Timeout.Infinite);
    }

    public UiState State { get; }

    /// <summary>Snapshot the current state and write it shortly after (coalesces bursts of edits).</summary>
    public void Save()
    {
        lock (_gate)
        {
            if (_disposed) return;
            _pendingJson = JsonSerializer.Serialize(State, JsonOptions);
            _timer.Change(400, Timeout.Infinite);
        }
    }

    public void Dispose()
    {
        lock (_gate)
        {
            _disposed = true;
        }
        _timer.Dispose();
        Flush();
    }

    private UiState Load()
    {
        if (_path is null || !File.Exists(_path))
        {
            return new UiState();
        }

        try
        {
            return JsonSerializer.Deserialize<UiState>(File.ReadAllText(_path), JsonOptions) ?? new UiState();
        }
        catch (Exception ex) when (ex is JsonException or IOException or UnauthorizedAccessException)
        {
            _logger.LogWarning(ex, "Ignoring unreadable GUI state file {Path}.", _path);
            return new UiState();
        }
    }

    private void Flush()
    {
        string? json;
        lock (_gate)
        {
            json = _pendingJson;
            _pendingJson = null;
        }
        if (json is null || _path is null) return;

        lock (_writeGate)
        {
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(_path)!);
                string temp = _path + ".tmp";
                File.WriteAllText(temp, json);
                File.Move(temp, _path, overwrite: true);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                _logger.LogWarning(ex, "Could not write GUI state file {Path}.", _path);
            }
        }
    }

    private static string? DefaultPath()
    {
        string root = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
        return string.IsNullOrWhiteSpace(root) ? null : Path.Combine(root, "EscGui", "ui-state.json");
    }
}

public sealed class UiState
{
    public StepResponseUiState StepResponse { get; set; } = new();
    public LoadCurvesUiState LoadCurves { get; set; } = new();
    public ScopeUiState Scope { get; set; } = new();
    public DebugUiState Debug { get; set; } = new();
}

/// <summary>/escalon: test plan, fit options and the motor constants used for J.</summary>
public sealed class StepResponseUiState
{
    public int TargetRpm { get; set; } = 1500;
    public double DeltaPercent { get; set; } = 5;
    public int SettleMs { get; set; } = 2000;
    public int SampleDiv { get; set; } = 2;
    public int PreSamples { get; set; } = 16;
    public bool StopAtEnd { get; set; }
    public bool FitDeadTime { get; set; } = true;
    public double KtNmPerA { get; set; }
    public double KeVsPerRad { get; set; }
    public double ResistanceOhm { get; set; }
    public double ClosedLoopRatio { get; set; } = 0.5;
}

/// <summary>/curvas: sweep plan and plot options. Hidden curves only live while the app runs.</summary>
public sealed class LoadCurvesUiState
{
    public LoadSweepMode Mode { get; set; } = LoadSweepMode.Staircase;
    public int StartRpm { get; set; } = 1000;
    public int EndRpm { get; set; } = 3000;
    public int StepOrRate { get; set; } = 250;
    public int SettleMs { get; set; } = 1500;
    public int WindowMs { get; set; } = 1000;
    public bool StopAtEnd { get; set; } = true;
    public LoadCurveMetric Metric { get; set; } = LoadCurveMetric.BusCurrent;
    public bool SubtractTare { get; set; }
    public bool ShowCurrent { get; set; } = true;

    [JsonIgnore]
    public HashSet<Guid> HiddenCurves { get; } = new();
}

/// <summary>Dashboard speed scope.</summary>
public sealed class ScopeUiState
{
    public int WindowSeconds { get; set; } = 30;
}

/// <summary>/debug drafts used when the MCU has nothing requested yet.</summary>
public sealed class DebugUiState
{
    public CommutationStep Step { get; set; } = CommutationStep.UV;
    public double StepDutyPercent { get; set; } = 5.0;
    public double SineFrequencyHz { get; set; } = 2.0;
    public double SineAmplitudePercent { get; set; } = 20.0;
    public double AutoDetectDutyPercent { get; set; } = CommConstants.DefaultZcAutoDetectDutyPercent;
}
