namespace Esc.Stirrer;

public enum StirPhase { Idle, Starting, Stirring, ReversePause, Paused, Stopping }

public enum StirOutcome { None, Completed, StoppedByUser, Fault }

public sealed record StirState(
    StirPhase Phase,
    StirOutcome Outcome,
    string Message,
    StirProgram? Program,
    int SegmentIndex,
    int Cycle,
    int TargetRpm,
    Rotation Rotation,
    TimeSpan Elapsed,
    TimeSpan? Remaining,
    double? Progress)
{
    public static StirState Initial { get; } =
        new(StirPhase.Idle, StirOutcome.None, "", null, 0, 0, 0, Rotation.Forward, TimeSpan.Zero, null, null);

    public bool Active => Phase != StirPhase.Idle;
}

/// <summary>Runs a <see cref="StirProgram"/> from the PC: the firmware has no timer, so this must keep ticking.</summary>
public sealed class StirEngine(IStirrerDrive drive, TimeProvider? timeProvider = null)
{
    /// <summary>The firmware retries a failed startup forever (about 8 s per attempt); give it a few.</summary>
    private static readonly TimeSpan LockTimeout = TimeSpan.FromSeconds(25);
    private static readonly TimeSpan UnexpectedStopGrace = TimeSpan.FromSeconds(2);
    private static readonly TimeSpan RetryInterval = TimeSpan.FromMilliseconds(500);

    private readonly TimeProvider _time = timeProvider ?? TimeProvider.System;
    private readonly SemaphoreSlim _gate = new(1, 1);
    private volatile StirState _state = StirState.Initial;

    private IStirrerDrive _drive = drive;
    private StirProgram? _program;
    private StirPhase _phase;
    private StirOutcome _outcome;
    private string _message = "";
    private int _segment;
    private int _cycle;
    private int _targetRpm;
    private int _appliedRpm;
    private bool _clockRunning;
    private bool _resumeRequested;
    private long _lastTimestamp;
    private TimeSpan _elapsed;
    private TimeSpan _segmentElapsed;
    private TimeSpan _phaseTime;
    private TimeSpan _unlockedTime;
    private TimeSpan _retryWait;

    public StirState State => _state;
    public IStirrerDrive Drive => _drive;

    public async Task<bool> UseDriveAsync(IStirrerDrive drive)
    {
        await _gate.WaitAsync().ConfigureAwait(false);
        try
        {
            if (_phase != StirPhase.Idle) return false;
            _drive = drive;
            _state = StirState.Initial;
            return true;
        }
        finally { _gate.Release(); }
    }

    public async Task<string?> StartAsync(StirProgram program)
    {
        await _gate.WaitAsync().ConfigureAwait(false);
        try
        {
            if (_phase != StirPhase.Idle) return "Ya hay una agitación en curso.";
            DriveStatus status = _drive.Status;
            if (!status.Connected) return "El agitador no está conectado.";
            if (status.Activity != MotorActivity.Stopped) return "El agitador está en marcha. Deténgalo antes de iniciar.";
            if (program.Validate(status) is { } invalid) return invalid;

            _program = program;
            _segment = _cycle = 0;
            _elapsed = _segmentElapsed = TimeSpan.Zero;
            _clockRunning = false;
            _outcome = StirOutcome.None;
            _lastTimestamp = _time.GetTimestamp();
            await SpinUpAsync().ConfigureAwait(false);
            return _outcome == StirOutcome.Fault ? _message : null;
        }
        finally
        {
            Publish();
            _gate.Release();
        }
    }

    /// <summary>Stops the motor and freezes the program; <see cref="ResumeAsync"/> continues where it left off.</summary>
    public async Task PauseAsync()
    {
        await _gate.WaitAsync().ConfigureAwait(false);
        try
        {
            if (_phase is not (StirPhase.Starting or StirPhase.Stirring or StirPhase.ReversePause)) return;
            _clockRunning = false;
            _resumeRequested = false;
            if (await _drive.StopAsync().ConfigureAwait(false) is { } error)
                await EndAsync(StirOutcome.Fault, error).ConfigureAwait(false);
            else
                Enter(StirPhase.Paused, "Agitación en pausa.");
        }
        finally
        {
            Publish();
            _gate.Release();
        }
    }

    public async Task<string?> ResumeAsync()
    {
        await _gate.WaitAsync().ConfigureAwait(false);
        try
        {
            if (_phase != StirPhase.Paused) return null;
            if (!_drive.Status.Connected) return "El agitador no está conectado.";
            // The spin-up itself waits, in the next ticks, until the rotor has coasted down.
            _resumeRequested = true;
            _message = "Reanudando…";
            return null;
        }
        finally
        {
            Publish();
            _gate.Release();
        }
    }

    /// <summary>Stops the motor whether or not this engine started it.</summary>
    public async Task StopAsync()
    {
        await _gate.WaitAsync().ConfigureAwait(false);
        try
        {
            await EndAsync(StirOutcome.StoppedByUser, "Agitación detenida.").ConfigureAwait(false);
        }
        finally
        {
            Publish();
            _gate.Release();
        }
    }

    /// <summary>Changes the speed of a running or paused basic program.</summary>
    public async Task<string?> ChangeSpeedAsync(int rpm)
    {
        await _gate.WaitAsync().ConfigureAwait(false);
        try
        {
            if (_program is not { Segments.Count: 1 } program || _phase is not (StirPhase.Starting or StirPhase.Stirring or StirPhase.Paused))
                return null;
            StirProgram changed = program with { Segments = [program.Segments[0] with { Rpm = rpm }] };
            if (changed.Validate(_drive.Status) is { } invalid) return invalid;
            _program = changed;
            _targetRpm = LimitedRpm();
            return null;
        }
        finally
        {
            Publish();
            _gate.Release();
        }
    }

    public async Task TickAsync()
    {
        await _gate.WaitAsync().ConfigureAwait(false);
        try
        {
            long now = _time.GetTimestamp();
            TimeSpan dt = _time.GetElapsedTime(_lastTimestamp, now);
            _lastTimestamp = now;
            if (_phase != StirPhase.Idle) await AdvanceAsync(dt).ConfigureAwait(false);
        }
        finally
        {
            Publish();
            _gate.Release();
        }
    }

    private async Task AdvanceAsync(TimeSpan dt)
    {
        _phaseTime += dt;
        _retryWait -= dt;

        if (_phase == StirPhase.Stopping)
        {
            if (_retryWait <= TimeSpan.Zero) await TryStopAsync().ConfigureAwait(false);
            return;
        }

        if (_phase == StirPhase.Paused)
        {
            // The motor is off: losing the link here does not end the program.
            if (_resumeRequested && _phaseTime >= StirProgram.MinCoastDown && _drive.Status.Activity == MotorActivity.Stopped)
                await SpinUpAsync().ConfigureAwait(false);
            return;
        }

        DriveStatus status = _drive.Status;
        if (!status.Connected)
        {
            await EndAsync(StirOutcome.Fault, "Se perdió la conexión con el agitador.").ConfigureAwait(false);
            return;
        }

        if (_clockRunning) _elapsed += dt;
        if (_program!.TimeLimit is { } limit && _elapsed >= limit)
        {
            await EndAsync(StirOutcome.Completed, "Agitación finalizada.").ConfigureAwait(false);
            return;
        }

        switch (_phase)
        {
            case StirPhase.Starting:
                if (status.Activity == MotorActivity.Running)
                {
                    _clockRunning = true;
                    Enter(StirPhase.Stirring, "Agitando.");
                }
                else
                {
                    await FailIfNotTurningAsync(status, _phaseTime, "El agitador no pudo arrancar.").ConfigureAwait(false);
                }
                break;

            case StirPhase.Stirring:
                await StirAsync(status, dt).ConfigureAwait(false);
                break;

            case StirPhase.ReversePause:
                if (_phaseTime >= _program.ReversePause && status.Activity == MotorActivity.Stopped)
                    await SpinUpAsync().ConfigureAwait(false);
                break;
        }
    }

    private async Task StirAsync(DriveStatus status, TimeSpan dt)
    {
        if (status.Activity == MotorActivity.Running)
        {
            _unlockedTime = TimeSpan.Zero;
            _message = "Agitando.";
        }
        else
        {
            _unlockedTime += dt;
            _message = "Recuperando la velocidad…";
            if (await FailIfNotTurningAsync(status, _unlockedTime, "El agitador se detuvo de forma inesperada.").ConfigureAwait(false))
                return;
        }

        _segmentElapsed += dt;
        while (CurrentSegment.Duration is { } duration && _segmentElapsed >= duration)
        {
            _segmentElapsed -= duration;
            Rotation previous = CurrentSegment.Rotation;
            if (++_segment == _program!.Segments.Count)
            {
                _segment = 0;
                _cycle++;
                if (_program.Cycles > 0 && _cycle >= _program.Cycles)
                {
                    await EndAsync(StirOutcome.Completed, "Agitación finalizada.").ConfigureAwait(false);
                    return;
                }
            }

            _targetRpm = LimitedRpm();
            if (CurrentSegment.Rotation != previous)
            {
                _segmentElapsed = TimeSpan.Zero;
                if (await _drive.StopAsync().ConfigureAwait(false) is { } error)
                    await EndAsync(StirOutcome.Fault, error).ConfigureAwait(false);
                else
                    Enter(StirPhase.ReversePause, "Invirtiendo el sentido de giro…");
                return;
            }
        }

        // A rejected or lost setpoint is retried; a dead link ends the run through Status.Connected.
        if (_appliedRpm != _targetRpm && _retryWait <= TimeSpan.Zero)
        {
            if (await _drive.SetSpeedAsync(_targetRpm).ConfigureAwait(false) is null) _appliedRpm = _targetRpm;
            else _retryWait = RetryInterval;
        }
    }

    private async Task<bool> FailIfNotTurningAsync(DriveStatus status, TimeSpan waited, string message)
    {
        bool gaveUp = status.Activity is MotorActivity.Stopped or MotorActivity.Braking or MotorActivity.Busy
            && waited >= UnexpectedStopGrace;
        if (!gaveUp && waited < LockTimeout) return false;
        await EndAsync(StirOutcome.Fault, message).ConfigureAwait(false);
        return true;
    }

    private async Task SpinUpAsync()
    {
        _targetRpm = _appliedRpm = LimitedRpm();
        Enter(StirPhase.Starting, "Arrancando…");
        if (await _drive.StartAsync(_targetRpm, CurrentSegment.Rotation).ConfigureAwait(false) is { } error)
            await EndAsync(StirOutcome.Fault, error).ConfigureAwait(false);
    }

    private async Task EndAsync(StirOutcome outcome, string message)
    {
        _outcome = outcome;
        Enter(StirPhase.Stopping, message);
        await TryStopAsync().ConfigureAwait(false);
    }

    /// <summary>Leaves Stopping only once the drive confirms, so a stop lost with the link is sent on reconnection.</summary>
    private async Task TryStopAsync()
    {
        string? error = _drive.Status.Connected
            ? await _drive.StopAsync().ConfigureAwait(false)
            : "El agitador no está conectado.";
        if (error is null)
        {
            Enter(StirPhase.Idle, _message);
            return;
        }
        _retryWait = RetryInterval;
    }

    private void Enter(StirPhase phase, string message)
    {
        _phase = phase;
        _message = message;
        _phaseTime = _unlockedTime = _retryWait = TimeSpan.Zero;
    }

    private StirSegment CurrentSegment => _program!.Segments[_segment];

    private int LimitedRpm()
    {
        DriveStatus status = _drive.Status;
        int rpm = Math.Min(CurrentSegment.Rpm, _program!.MaxRpm ?? int.MaxValue);
        return Math.Clamp(rpm, status.MinRpm, Math.Max(status.MinRpm, status.MaxRpm));
    }

    private void Publish()
    {
        TimeSpan? total = null;
        TimeSpan done = _elapsed;
        if (_program is { } program)
        {
            total = program.TimeLimit;
            if (total is null && program.Cycles > 0 && program.CycleDuration is { } cycle)
            {
                total = cycle * program.Cycles;
                done = _cycle * cycle + _segmentElapsed;
                for (int i = 0; i < _segment; i++) done += program.Segments[i].Duration!.Value;
            }
        }

        TimeSpan? remaining = total - done;
        if (remaining < TimeSpan.Zero || _outcome == StirOutcome.Completed) remaining = total is null ? null : TimeSpan.Zero;
        double? progress = total is { } t && t > TimeSpan.Zero ? Math.Clamp(1 - remaining!.Value / t, 0, 1) : null;

        _state = new StirState(_phase, _outcome, _message, _program, _segment, _cycle, _targetRpm,
            _program is null ? Rotation.Forward : CurrentSegment.Rotation, _elapsed, remaining, progress);
    }
}
