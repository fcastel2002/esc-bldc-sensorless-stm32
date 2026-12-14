namespace Esc.Protocol;

public sealed record EscStatus(
    byte AppState,
    string AppStateName,
    string Transport,
    bool MotorStalled,
    bool ConsistentZeroCrossing,
    ushort SpeedSetpointRpm,
    ushort ActualSpeedRpm,
    ushort MaxPwm,
    PowerMonitorReading? Power = null,
    ushort? ReferenceRpm = null,
    ushort? DutyE4 = null,
    bool LoadSweepActive = false,
    ZcRunDiagnostics? ZcDiagnostics = null,
    DirectionStatus? Direction = null)
{
    /// <summary>Commanded PWM duty in percent (GET_STATUS bytes 28..29), when reported.</summary>
    public double? DutyPercent => DutyE4 is { } duty ? duty / 100.0 : null;
}

public enum MotorDirection : byte
{
    Forward = 0,
    Reverse = 1,
}

public enum SensedDirection : byte
{
    Unknown = 0,
    Forward = 1,
    Reverse = 2,
}

public enum BrakeStage : byte
{
    None = 0,
    ShortCircuit = 1,
    DcHold = 2,
    VerifyStop = 3,
}

/// <summary>Direction and active braking state carried by GET_STATUS byte 50.</summary>
public sealed record DirectionStatus(
    MotorDirection Commanded,
    MotorDirection Target,
    bool ReversePending,
    SensedDirection Sensed,
    BrakeStage BrakeStage);

/// <summary>
/// Zero-crossing diagnostics for the current run (GET_STATUS bytes 31..49). Counters reset on RUN.
/// The W intervals are the four that fed the last RUNNING to CLOSEDLOOP consistency check, oldest first.
/// </summary>
public sealed record ZcRunDiagnostics(
    bool SampledDetector,
    ushort RestartCount,
    ushort ZcEvents,
    ushort Glitches,
    ushort WChecksPassed,
    ushort WChecksFailed,
    IReadOnlyList<ushort> WPeriodTicks,
    byte WRisingMask)
{
    /// <summary>TIM2 tick: 72 MHz / (PSC 399 + 1).</summary>
    public const double TickMicroseconds = 400.0 / 72.0;

    /// <summary>Tolerance of the firmware consistency check (SPEED_TOLERANCE_PCT).</summary>
    public const double ToleranceFraction = 0.25;

    public bool HasWCheck => WPeriodTicks.Any(p => p != 0);

    public double PeriodMs(int index) => WPeriodTicks[index] * TickMicroseconds / 1000.0;

    public bool EndsOnRisingEdge(int index) => (WRisingMask & (1 << index)) != 0;

    public double? MeanPeriodMs => HasWCheck ? WPeriodTicks.Average(p => (double)p) * TickMicroseconds / 1000.0 : null;

    /// <summary>Largest deviation of one interval from the mean, as a fraction (the check fails above 0.25).</summary>
    public double? MaxDeviationFraction
    {
        get
        {
            if (!HasWCheck) return null;
            double mean = WPeriodTicks.Average(p => (double)p);
            return mean <= 0 ? null : WPeriodTicks.Max(p => Math.Abs(p - mean)) / mean;
        }
    }

    /// <summary>
    /// (mean of intervals ending on a rising edge - mean of those ending on a falling edge) / overall mean.
    /// A large value means rising and falling crossings are detected with different delays.
    /// </summary>
    public double? RiseFallAsymmetryFraction
    {
        get
        {
            if (!HasWCheck) return null;
            var rising = Enumerable.Range(0, WPeriodTicks.Count).Where(EndsOnRisingEdge).Select(i => (double)WPeriodTicks[i]).ToList();
            var falling = Enumerable.Range(0, WPeriodTicks.Count).Where(i => !EndsOnRisingEdge(i)).Select(i => (double)WPeriodTicks[i]).ToList();
            if (rising.Count == 0 || falling.Count == 0) return null;
            double mean = WPeriodTicks.Average(p => (double)p);
            return mean <= 0 ? null : (rising.Average() - falling.Average()) / mean;
        }
    }
}

[Flags]
public enum PowerMonitorFlags : byte
{
    None = 0,
    Present = 1 << 0,
    Valid = 1 << 1,
    Overflow = 1 << 2,
    Disabled = 1 << 3,
}

public enum PowerMonitorError : byte
{
    None = 0,
    NotFound = 1,
    Nack = 2,
    Timeout = 3,
    Bus = 4,
    Busy = 5,
    Other = 6,
}

public enum PowerMonitorStage : byte
{
    None = 0,
    Probe = 1,
    ConfigWrite = 2,
    ConfigVerify = 3,
    ReadShunt = 4,
    ReadBus = 5,
    IdleBusy = 6,
}

/// <summary>INA219 DC-bus reading carried by the extended GET_STATUS payload (bytes 10..17).</summary>
public sealed record PowerMonitorReading(
    PowerMonitorFlags Flags,
    byte I2cAddress,
    ushort BusMillivolts,
    int CurrentMicroamps,
    PowerMonitorError LastError = PowerMonitorError.None,
    byte ErrorCount = 0,
    byte? LineState = null,
    PowerMonitorStage FailStage = PowerMonitorStage.None,
    ushort ConfigReadback = 0,
    ushort BusyRecoveries = 0)
{
    public bool? SclIdleHigh => LineState is { } s ? (s & 0x01) != 0 : null;
    public bool? SdaIdleHigh => LineState is { } s ? (s & 0x02) != 0 : null;
    public bool Present => Flags.HasFlag(PowerMonitorFlags.Present);
    public bool Valid => Flags.HasFlag(PowerMonitorFlags.Valid);
    public bool Overflow => Flags.HasFlag(PowerMonitorFlags.Overflow);
    public bool Disabled => Flags.HasFlag(PowerMonitorFlags.Disabled);
    public double BusVolts => BusMillivolts / 1000.0;
    public double CurrentAmps => CurrentMicroamps / 1_000_000.0;
    public double PowerWatts => BusVolts * CurrentAmps;
}
