using System.Collections.ObjectModel;
using System.Text.Json;
using Avalonia.Threading;

namespace Esc.Stirrer.Desktop;

public enum StirMode { Basic, Staircase, Alternating }

public sealed record LevelItem(int Number, string Name, int Rpm);

public sealed class StepItem(int rpm, int seconds, Rotation rotation = Rotation.Forward) : ObservableObject
{
    private decimal? _rpm = rpm;
    private decimal? _minutes = seconds / 60;
    private decimal? _secs = seconds % 60;
    private Rotation _rotation = rotation;
    private int _number;
    private bool _isCurrent;

    public decimal? Rpm { get => _rpm; set => Set(ref _rpm, value); }
    public decimal? Minutes { get => _minutes; set => Set(ref _minutes, value); }
    public decimal? Seconds { get => _secs; set => Set(ref _secs, value); }
    public Rotation Rotation
    {
        get => _rotation;
        set
        {
            if (Set(ref _rotation, value)) Raise(nameof(DirectionText));
        }
    }
    public string DirectionText => _rotation == Rotation.Forward ? "Sentido A" : "Sentido B";
    public int Number { get => _number; set => Set(ref _number, value); }
    public bool IsCurrent { get => _isCurrent; set => Set(ref _isCurrent, value); }

    public StaircaseStep ToStep() => new((int)(Rpm ?? 0), (int)((Minutes ?? 0) * 60 + (Seconds ?? 0)), Rotation);
}

/// <summary>Everything on screen that follows the machine rather than the user.</summary>
public sealed record Display(
    string Rpm, string Target, string TimeCaption, string Time, string Phase, string Message, bool IsFault,
    string Direction, double Progress, string Connection, bool Connected,
    string StartText, bool CanStart, bool CanPause, bool CanStop, bool CanEdit, bool CanPickLevel)
{
    public static Display Empty { get; } =
        new("0", "", "", "", "", "", false, "", 0, "", false, "Iniciar", false, false, false, true, true);
}

public sealed class MainViewModel : ObservableObject, IDisposable
{
    private const string CustomLiquid = "(Personalizado)";
    private static readonly string[] LevelNames = ["Muy suave", "Suave", "Media", "Fuerte", "Muy fuerte"];

    private readonly StirEngine _engine;
    private readonly IStirrerDrive _hardware;
    private readonly StirrerSettings _initial;
    private readonly string _settingsPath;
    private readonly DispatcherTimer _timer = new() { Interval = TimeSpan.FromMilliseconds(200) };

    private int _mode;
    private int _level;
    private Rotation _basicRotation;
    private bool _timerEnabled;
    private decimal? _hours, _minutes, _seconds;
    private decimal? _cycles;
    private decimal? _alternatingRpm, _forwardSeconds, _reverseSeconds, _pauseSeconds;
    private string _liquid;
    private decimal? _viscosity, _density;
    private bool _pickingLiquid;
    private bool _demo;
    private bool _starting;
    private string? _notice;
    private Display _display = Display.Empty;
    private IReadOnlyList<StaircaseStep> _preview = [];

    public MainViewModel(StirEngine engine, IStirrerDrive hardware, bool demo, string? settingsPath = null)
    {
        _engine = engine;
        _hardware = hardware;
        _settingsPath = settingsPath ?? StirrerSettings.DefaultPath;
        StirrerSettings s = _initial = StirrerSettings.Load(_settingsPath);

        Levels = s.LevelRpm.Select((rpm, i) => new LevelItem(i + 1, LevelNames[i], rpm)).ToArray();
        _level = s.Level;
        _basicRotation = s.BasicRotation;
        _timerEnabled = s.TimerEnabled;
        _hours = s.TimerSeconds / 3600;
        _minutes = s.TimerSeconds / 60 % 60;
        _seconds = s.TimerSeconds % 60;
        _cycles = s.Cycles;
        _alternatingRpm = s.AlternatingRpm;
        _forwardSeconds = s.ForwardSeconds;
        _reverseSeconds = s.ReverseSeconds;
        _pauseSeconds = s.ReversePauseSeconds;
        LiquidNames = [.. Liquids.Common.Select(l => l.Name), CustomLiquid];
        _liquid = s.Liquid is { } name && LiquidNames.Contains(name) ? name : CustomLiquid;
        _viscosity = (decimal)s.ViscosityMPas;
        _density = (decimal)s.DensityGCm3;
        SetSteps(s.Steps);

        _timer.Tick += (_, _) => Refresh();
        _timer.Start();
        Refresh();
        if (demo) _ = SetDemoAsync(true);
    }

    public IReadOnlyList<LevelItem> Levels { get; }
    public ObservableCollection<StepItem> Steps { get; } = [];
    public IReadOnlyList<string> LiquidNames { get; }

    public Display Display { get => _display; private set => Set(ref _display, value); }
    public IReadOnlyList<StaircaseStep> Preview { get => _preview; private set => Set(ref _preview, value); }

    public int Mode
    {
        get => _mode;
        set
        {
            // A TabControl reports -1 while it rebuilds its items.
            if (value < 0 || !Set(ref _mode, value)) return;
            Raise(nameof(UsesTimer));
            Refresh();
        }
    }

    public bool UsesTimer => (StirMode)Mode != StirMode.Staircase;

    public int Level
    {
        get => _level;
        set
        {
            if (value < 0 || !Set(ref _level, value)) return;
            if (_engine.State.Active) _ = ChangeLevelAsync(Levels[value].Rpm);
        }
    }

    public bool BasicForward
    {
        get => _basicRotation == Rotation.Forward;
        set
        {
            if (value && Set(ref _basicRotation, Rotation.Forward))
            {
                Raise(nameof(BasicReverse));
                Refresh();
            }
        }
    }

    public bool BasicReverse
    {
        get => _basicRotation == Rotation.Reverse;
        set
        {
            if (value && Set(ref _basicRotation, Rotation.Reverse))
            {
                Raise(nameof(BasicForward));
                Refresh();
            }
        }
    }

    public bool TimerEnabled
    {
        get => _timerEnabled;
        set { if (Set(ref _timerEnabled, value)) Raise(nameof(Continuous)); }
    }

    public bool Continuous { get => !TimerEnabled; set => TimerEnabled = !value; }
    public decimal? Hours { get => _hours; set => Set(ref _hours, value); }
    public decimal? Minutes { get => _minutes; set => Set(ref _minutes, value); }
    public decimal? Seconds { get => _seconds; set => Set(ref _seconds, value); }
    public decimal? Cycles { get => _cycles; set => Set(ref _cycles, value); }
    public decimal? AlternatingRpm { get => _alternatingRpm; set => Set(ref _alternatingRpm, value); }
    public decimal? ForwardSeconds { get => _forwardSeconds; set => Set(ref _forwardSeconds, value); }
    public decimal? ReverseSeconds { get => _reverseSeconds; set => Set(ref _reverseSeconds, value); }
    public decimal? PauseSeconds { get => _pauseSeconds; set => Set(ref _pauseSeconds, value); }

    public string LiquidName
    {
        get => _liquid;
        set
        {
            if (value is null || !Set(ref _liquid, value)) return;
            if (Liquids.Common.FirstOrDefault(l => l.Name == value) is not { } liquid) return;
            _pickingLiquid = true;
            Viscosity = (decimal)liquid.ViscosityMPas;
            Density = (decimal)liquid.DensityGCm3;
            _pickingLiquid = false;
        }
    }

    public decimal? Viscosity { get => _viscosity; set { if (Set(ref _viscosity, value)) LiquidEdited(); } }
    public decimal? Density { get => _density; set { if (Set(ref _density, value)) LiquidEdited(); } }

    public bool Demo => _demo;

    private void LiquidEdited()
    {
        Raise(nameof(SpeedLimitText));
        if (!_pickingLiquid) LiquidName = CustomLiquid;
    }

    private int? LiquidMaxRpm => DecouplingModel.MaxRpm((double)(Viscosity ?? 0), (double)(Density ?? 0));

    public string SpeedLimitText => LiquidMaxRpm is { } rpm
        ? $"Velocidad limitada a {rpm} rpm para este líquido."
        : "Estos datos todavía no limitan la velocidad.";

    private TimeSpan? Timer => TimerEnabled
        ? TimeSpan.FromSeconds((double)((Hours ?? 0) * 3600 + (Minutes ?? 0) * 60 + (Seconds ?? 0)))
        : null;

    public StirProgram BuildProgram() => (StirMode)Mode switch
    {
        StirMode.Staircase => StirProgram.Profile(
            Steps.Select(s => s.ToStep()).Select(s => new StirSegment(s.Rpm, TimeSpan.FromSeconds(s.Seconds), s.Rotation)),
            (int)(Cycles ?? 1), LiquidMaxRpm),
        StirMode.Alternating => StirProgram.Alternating(
            (int)(AlternatingRpm ?? 0),
            TimeSpan.FromSeconds((double)(ForwardSeconds ?? 0)),
            TimeSpan.FromSeconds((double)(ReverseSeconds ?? 0)),
            TimeSpan.FromSeconds((double)(PauseSeconds ?? 0)),
            Timer, LiquidMaxRpm),
        _ => StirProgram.Basic(Levels[Level].Rpm, Timer, LiquidMaxRpm, _basicRotation),
    };

    public async Task StartAsync()
    {
        if (!Display.CanStart) return;
        SaveSettings();
        _starting = true;
        _notice = null;
        Refresh();
        try
        {
            _notice = _engine.State.Phase == StirPhase.Paused
                ? await _engine.ResumeAsync()
                : await _engine.StartAsync(BuildProgram());
        }
        finally { _starting = false; }
        Refresh();
    }

    public async Task PauseAsync()
    {
        if (!Display.CanPause) return;
        _notice = null;
        await _engine.PauseAsync();
        Refresh();
    }

    public async Task StopAsync()
    {
        _notice = null;
        await _engine.StopAsync();
        Refresh();
    }

    public string AboutText
    {
        get
        {
            DriveStatus drive = _engine.Drive.Status;
            string unknown = Demo ? "— (modo demostración)" : drive.Connected ? "no informado" : "— (agitador no conectado)";
            return $"""
                Agitador magnético
                Software de control del agitador

                Versión del programa: {typeof(MainViewModel).Assembly.GetName().Version?.ToString(3)}
                Versión de firmware: {drive.FirmwareVersion ?? unknown}
                Número de serie: {drive.SerialNumber ?? unknown}
                """;
        }
    }

    public bool IsStirring => _engine.State.Active;

    private async Task ChangeLevelAsync(int rpm)
    {
        _notice = await _engine.ChangeSpeedAsync(rpm);
        Refresh();
    }

    public async Task SetDemoAsync(bool demo)
    {
        if (await _engine.UseDriveAsync(demo ? new SimulatedStirrerDrive() : _hardware)) _demo = demo;
        _notice = null;
        Raise(nameof(Demo));
        Refresh();
    }

    public void AddStep()
    {
        StaircaseStep last = Steps[^1].ToStep();
        Append(last);
    }

    public void RemoveStep(StepItem step)
    {
        if (Steps.Count > 1) Steps.Remove(step);
        StepsChanged();
    }

    public void MoveStep(StepItem step, int offset)
    {
        int from = Steps.IndexOf(step);
        int to = from + offset;
        if (to >= 0 && to < Steps.Count) Steps.Move(from, to);
        StepsChanged();
    }

    public void ToggleStepDirection(StepItem step)
    {
        step.Rotation = step.Rotation == Rotation.Forward ? Rotation.Reverse : Rotation.Forward;
        StepsChanged();
        Refresh();
    }

    private void SetSteps(IEnumerable<StaircaseStep> steps)
    {
        Steps.Clear();
        foreach (StaircaseStep step in steps) Append(step);
    }

    private void Append(StaircaseStep values)
    {
        var step = new StepItem(values.Rpm, values.Seconds, values.Rotation);
        step.PropertyChanged += (_, e) =>
        {
            if (e.PropertyName is nameof(StepItem.Rpm) or nameof(StepItem.Minutes) or nameof(StepItem.Seconds) or nameof(StepItem.Rotation)) StepsChanged();
        };
        Steps.Add(step);
        StepsChanged();
    }

    private void StepsChanged()
    {
        for (int i = 0; i < Steps.Count; i++) Steps[i].Number = i + 1;
        Preview = Steps.Select(s => s.ToStep()).ToArray();
    }

    public string ExportStaircase() => JsonSerializer.Serialize(
        new StaircaseFile((int)(Cycles ?? 1), Preview), StirrerSettings.JsonIndented);

    /// <summary>Returns false, changing nothing, when the text is not a saved staircase.</summary>
    public bool ImportStaircase(string json)
    {
        try
        {
            if (JsonSerializer.Deserialize<StaircaseFile>(json) is not { Steps.Count: > 0 } file) return false;
            SetSteps(file.Steps);
            Cycles = Math.Max(1, file.Cycles);
            Mode = (int)StirMode.Staircase;
            return true;
        }
        catch (JsonException) { return false; }
    }

    public void SaveSettings()
    {
        try
        {
            (_initial with
            {
                Level = Level,
                BasicRotation = _basicRotation,
                TimerEnabled = TimerEnabled,
                TimerSeconds = (int)((Hours ?? 0) * 3600 + (Minutes ?? 0) * 60 + (Seconds ?? 0)),
                Steps = Preview,
                Cycles = (int)(Cycles ?? 1),
                AlternatingRpm = (int)(AlternatingRpm ?? 0),
                ForwardSeconds = (int)(ForwardSeconds ?? 0),
                ReverseSeconds = (int)(ReverseSeconds ?? 0),
                ReversePauseSeconds = (int)(PauseSeconds ?? 0),
                Liquid = LiquidName == CustomLiquid ? null : LiquidName,
                ViscosityMPas = (double)(Viscosity ?? 0),
                DensityGCm3 = (double)(Density ?? 0),
            }).Save(_settingsPath);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            // Losing the remembered values must not get in the way of stirring.
        }
    }

    public void Dispose() => _timer.Stop();

    public void Refresh()
    {
        StirState state = _engine.State;
        DriveStatus drive = _engine.Drive.Status;
        bool idle = !state.Active && !_starting;
        bool braking = idle && drive.Connected && drive.Activity == MotorActivity.Braking;
        bool externallyTurning = idle && drive.Connected && drive.Activity is not (MotorActivity.Stopped or MotorActivity.Braking);
        bool paused = state.Phase == StirPhase.Paused;
        bool stopping = state.Phase == StirPhase.Stopping;
        bool turning = state.Phase is StirPhase.Starting or StirPhase.Stirring;

        string? blocked = idle && drive.Connected && !externallyTurning && !braking ? BuildProgram().Validate(drive) : null;
        bool fault = _notice is not null || ((idle || stopping) && state.Outcome == StirOutcome.Fault);

        string message =
            stopping && !drive.Connected
                ? $"{state.Message} La detención se enviará al reconectar. Si el motor sigue girando, corte la alimentación."
            : _notice
            ?? (braking ? "Frenando el agitador…"
            : externallyTurning ? "El equipo está en marcha sin un programa. Pulse Detener."
            : idle && !drive.Connected ? "Conecte el agitador por USB."
            : blocked ?? state.Message);

        for (int i = 0; i < Steps.Count; i++)
            Steps[i].IsCurrent = turning && Mode == (int)StirMode.Staircase && i == state.SegmentIndex;

        Rotation activeRotation = drive.ActualRotation ?? state.Rotation;
        Display = new Display(
            Rpm: drive.Rpm.ToString(),
            Target: idle ? "" : $"Velocidad fijada: {state.TargetRpm} rpm",
            TimeCaption: idle ? "Tiempo programado" : state.Remaining is null ? "Tiempo transcurrido" : "Tiempo restante",
            Time: idle ? PlannedTime() : Format(state.Remaining ?? state.Elapsed),
            Phase: _starting ? "ARRANCANDO" : state.Phase switch
            {
                StirPhase.Starting => "ARRANCANDO",
                StirPhase.Stirring => "AGITANDO",
                StirPhase.ReversePause => "INVIRTIENDO",
                StirPhase.Paused => "EN PAUSA",
                StirPhase.Stopping => "DETENIENDO",
                _ when braking => "FRENANDO",
                _ when fault => "ERROR",
                _ when state.Outcome == StirOutcome.Completed => "FINALIZADO",
                _ => "DETENIDO",
            },
            Message: message,
            IsFault: fault,
            Direction: turning && (Mode == (int)StirMode.Alternating || drive.ActualRotation is not null)
                ? activeRotation == Rotation.Forward ? "Sentido A" : "Sentido B"
                : "",
            Progress: state.Active || state.Outcome == StirOutcome.Completed ? state.Progress ?? 0 : 0,
            Connection: drive.Description,
            Connected: drive.Connected,
            StartText: paused ? "Continuar" : "Iniciar",
            CanStart: drive.Connected && ((idle && !externallyTurning && !braking && blocked is null) || (paused && !_starting && drive.Activity == MotorActivity.Stopped)),
            CanPause: turning || state.Phase == StirPhase.ReversePause,
            CanStop: !idle || externallyTurning || braking,
            CanEdit: idle && !braking,
            CanPickLevel: (idle && !braking) || ((turning || paused) && Mode == (int)StirMode.Basic));
    }

    private string PlannedTime()
    {
        if ((StirMode)Mode == StirMode.Staircase)
            return Format(TimeSpan.FromSeconds(Preview.Sum(s => s.Seconds) * (double)(Cycles ?? 1)));
        return Timer is { } timer ? Format(timer) : "Continuo";
    }

    /// <summary>Rounds up so the countdown reaches 00:00:00 when it actually ends.</summary>
    private static string Format(TimeSpan time)
    {
        long seconds = (long)Math.Ceiling(time.TotalSeconds);
        return $"{seconds / 3600:00}:{seconds / 60 % 60:00}:{seconds % 60:00}";
    }
}
