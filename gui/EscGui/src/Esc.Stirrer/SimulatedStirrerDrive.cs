namespace Esc.Stirrer;

/// <summary>Stand-in for the hardware in demo mode and tests.</summary>
public sealed class SimulatedStirrerDrive(TimeProvider? timeProvider = null) : IStirrerDrive
{
    private const double SpinUpSeconds = 3;
    private const double RampRpmPerSecond = 300;

    private readonly TimeProvider _time = timeProvider ?? TimeProvider.System;
    private readonly Lock _lock = new();
    private long _last;
    private long _startedAt;
    private bool _on;
    private Rotation _rotation = Rotation.Forward;
    private double _target;
    private double _rpm;

    public bool SupportsReverse { get; set; } = true;
    public bool LinkUp { get; set; } = true;
    public List<string> Commands { get; } = [];

    public DriveStatus Status
    {
        get
        {
            lock (_lock)
            {
                long now = _time.GetTimestamp();
                double dt = _time.GetElapsedTime(_last, now).TotalSeconds;
                _last = now;
                bool spinning = _on && _time.GetElapsedTime(_startedAt, now).TotalSeconds >= SpinUpSeconds;
                if (!_on) _rpm = 0;
                else if (!spinning) _rpm = 280;
                else _rpm += Math.Clamp(_target - _rpm, -RampRpmPerSecond * dt, RampRpmPerSecond * dt);
                return new DriveStatus(
                    LinkUp,
                    !_on ? MotorActivity.Stopped : spinning ? MotorActivity.Running : MotorActivity.Starting,
                    (int)Math.Round(_rpm),
                    200, 5400, SupportsReverse, "Modo demostración")
                {
                    ActualRotation = _on ? _rotation : null,
                };
            }
        }
    }

    public Task MaintainAsync(CancellationToken cancellationToken = default) => Task.CompletedTask;

    public Task<string?> StartAsync(int rpm, Rotation rotation, CancellationToken cancellationToken = default) =>
        Send($"start {rpm} {rotation}", () =>
        {
            _on = true;
            _rotation = rotation;
            _target = rpm;
            _startedAt = _last = _time.GetTimestamp();
        });

    public Task<string?> SetSpeedAsync(int rpm, CancellationToken cancellationToken = default) =>
        Send($"speed {rpm}", () => _target = rpm);

    public Task<string?> StopAsync(CancellationToken cancellationToken = default) => Send("stop", () => _on = false);

    private Task<string?> Send(string name, Action apply)
    {
        lock (_lock)
        {
            if (!LinkUp) return Task.FromResult<string?>("Sin conexión.");
            Commands.Add(name);
            apply();
            return Task.FromResult<string?>(null);
        }
    }
}
