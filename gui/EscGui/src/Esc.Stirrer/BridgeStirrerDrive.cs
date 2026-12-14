using Esc.Bridge;
using Esc.Protocol;

namespace Esc.Stirrer;

/// <summary>Stirrer on top of the existing ESC bridge (USB HID).</summary>
public sealed class BridgeStirrerDrive(EscBridgeService bridge, TimeProvider? timeProvider = null) : IStirrerDrive
{
    /// <summary>The stir bar decouples on abrupt speed-ups, so a ramp is set (RAM only) when the ESC has none.</summary>
    public const int DefaultRampRpmPerSecond = 300;

    private static readonly TimeSpan LinkTimeout = TimeSpan.FromSeconds(3);
    private static readonly TimeSpan ReconnectInterval = TimeSpan.FromSeconds(2);

    private readonly TimeProvider _time = timeProvider ?? TimeProvider.System;
    private long _lastHealthy;
    private long? _lastConnectAttempt;
    private bool _linkAlive;

    public DriveStatus Status
    {
        get
        {
            BridgeSnapshot snapshot = bridge.Snapshot;
            EscStatus? status = snapshot.Status;
            bool connected = snapshot.TransportOpen && status is not null && _linkAlive;
            MotorActivity activity = status is null ? MotorActivity.Stopped : ActivityOf(status);
            bool supportsReverse = connected && status!.Direction is not null;
            Rotation? actualRotation = connected && status!.Direction is { } dir
                ? (dir.Commanded == MotorDirection.Reverse ? Rotation.Reverse : Rotation.Forward)
                : null;
            return new DriveStatus(
                connected,
                activity,
                connected && activity is MotorActivity.Starting or MotorActivity.Running ? status!.ActualSpeedRpm : 0,
                snapshot.ActiveSpeedLimits?.MinRpm ?? 200,
                snapshot.ActiveSpeedLimits?.MaxRpm ?? 5400,
                SupportsReverse: supportsReverse,
                connected ? "Agitador conectado (USB)"
                    : snapshot.State == DeviceConnectionState.Error ? $"Error de conexión: {snapshot.LastError}"
                    : snapshot.Devices.Count > 0 ? "Conectando…"
                    : "Agitador no conectado")
            {
                FirmwareVersion = connected ? TextOrNull(snapshot.CurrentDevice?.FirmwareVersion) : null,
                SerialNumber = connected ? TextOrNull(snapshot.CurrentDevice?.SerialNumber) : null,
                ActualRotation = actualRotation,
            };
        }
    }

    public async Task MaintainAsync(CancellationToken cancellationToken = default)
    {
        BridgeSnapshot snapshot = bridge.Snapshot;
        long now = _time.GetTimestamp();
        // The bridge keeps reporting Connected, with the last known status, while requests time out.
        // LastError is what tells them apart: a successful refresh clears it.
        if (snapshot.TransportOpen && snapshot.Status is not null && snapshot.LastError is null)
        {
            _lastHealthy = now;
            _linkAlive = true;
            return;
        }

        if (!snapshot.TransportOpen) _linkAlive = false;
        else if (_time.GetElapsedTime(_lastHealthy, now) < LinkTimeout) return;
        else if (_linkAlive)
        {
            _linkAlive = false;
            await bridge.DisconnectAsync(cancellationToken).ConfigureAwait(false);
        }

        if (snapshot.Devices.Count == 0) return;
        if (_lastConnectAttempt is { } last && _time.GetElapsedTime(last, now) < ReconnectInterval) return;
        _lastConnectAttempt = now;
        await bridge.ConnectAsync(cancellationToken: cancellationToken).ConfigureAwait(false);
    }

    public async Task<string?> StartAsync(int rpm, Rotation rotation, CancellationToken cancellationToken = default)
    {
        if (rotation == Rotation.Reverse && !Status.SupportsReverse)
            return "Este equipo todavía no admite invertir el sentido de giro.";

        // Wait briefly if the ESC is still finishing its active braking cycle.
        for (int i = 0; i < 50 && bridge.Snapshot.Status?.AppState == 13; i++)
        {
            await Task.Delay(50, cancellationToken).ConfigureAwait(false);
            await bridge.RefreshStatusAsync(cancellationToken).ConfigureAwait(false);
        }

        if (bridge.Snapshot.ActiveControllerConfig is { SpeedRampRpmPerSecond: 0 })
        {
            CommandResult ramp = await bridge.SetConfigAsync(
                ConfigParam.SpeedRamp, DefaultRampRpmPerSecond, cancellationToken).ConfigureAwait(false);
            if (!ramp.Success) return ErrorOf(ramp);
            // Outside CLOSEDLOOP the firmware applies it through a short CONFIG state, in which RUN is rejected.
            for (int i = 0; i < 10; i++)
            {
                await bridge.RefreshStatusAsync(cancellationToken).ConfigureAwait(false);
                if (bridge.Snapshot.Status?.AppState == 0) break;
                await Task.Delay(50, cancellationToken).ConfigureAwait(false);
            }
        }

        if (bridge.Snapshot.Status?.Direction is not null)
        {
            MotorDirection desired = rotation == Rotation.Reverse ? MotorDirection.Reverse : MotorDirection.Forward;
            CommandResult dir = await bridge.SetDirectionAsync(desired, cancellationToken).ConfigureAwait(false);
            if (!dir.Success) return ErrorOf(dir);
        }

        CommandResult speed = await bridge.SetSpeedRpmAsync(rpm, cancellationToken).ConfigureAwait(false);
        if (!speed.Success) return ErrorOf(speed);
        return ErrorOf(await bridge.RunAsync(cancellationToken).ConfigureAwait(false));
    }

    public async Task<string?> SetSpeedAsync(int rpm, CancellationToken cancellationToken = default) =>
        ErrorOf(await bridge.SetSpeedRpmAsync(rpm, cancellationToken).ConfigureAwait(false));

    public async Task<string?> StopAsync(CancellationToken cancellationToken = default)
    {
        CommandResult stop = await bridge.StopAsync(cancellationToken).ConfigureAwait(false);
        // STOP is rejected in transient firmware states; ESTOP never is.
        if (!stop.Success) stop = await bridge.EmergencyStopAsync(cancellationToken).ConfigureAwait(false);
        return ErrorOf(stop);
    }

    private static string? TextOrNull(string? text) => string.IsNullOrWhiteSpace(text) ? null : text;

    private static string? ErrorOf(CommandResult result) =>
        result.Success ? null : $"El agitador rechazó el comando. {result.Message}";

    private static MotorActivity ActivityOf(EscStatus status) => status.LoadSweepActive
        ? MotorActivity.Busy
        : status.AppStateName switch
        {
            "IDLE" => MotorActivity.Stopped,
            "STARTUP" or "FOC_STARTUP" or "RUNNING" or "READY" => MotorActivity.Starting,
            "CLOSEDLOOP" => MotorActivity.Running,
            "BRAKING" => MotorActivity.Braking,
            _ => MotorActivity.Busy,
        };
}
