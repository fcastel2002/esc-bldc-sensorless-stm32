namespace Esc.Protocol;

/// <summary>STEP_RESPONSE START request (9-byte payload).</summary>
/// <param name="TargetRpm">Closed-loop operating point before the step.</param>
/// <param name="DeltaE4">Open-loop duty step in 1/10000 (signed).</param>
/// <param name="SettleMs">Wait at the operating point before the capture starts.</param>
/// <param name="SampleDiv">Sample period = 2 ms * SampleDiv.</param>
/// <param name="PreSamples">Samples held at the settled duty before the step.</param>
public sealed record StepResponseRequest(
    ushort TargetRpm,
    short DeltaE4,
    ushort SettleMs,
    byte SampleDiv,
    byte PreSamples,
    StepResponseOptions Options = StepResponseOptions.None);

/// <summary>STEP_RESPONSE GET_STATUS response (31-byte payload).</summary>
public sealed record StepResponseStatus(
    StepResponseState State,
    StepResponseAbortReason AbortReason,
    ushort SampleCount,
    ushort Capacity,
    ushort TargetRpm,
    short DeltaE4,
    ushort SettleMs,
    byte SampleDiv,
    byte PreSamples,
    StepResponseOptions Options,
    ushort U0E4,
    ushort U1E4,
    ushort BusMillivoltsBefore,
    ushort BusMillivoltsAfter,
    short BusCurrentMaX10Before,
    short BusCurrentMaX10After,
    uint ElapsedMs)
{
    public bool IsActive => State is >= StepResponseState.Starting and <= StepResponseState.Capturing;
    public double SamplePeriodMs => SampleDiv * CommConstants.ControlPeriodMs;
    public double U0Percent => U0E4 / 100.0;
    public double U1Percent => U1E4 / 100.0;
    public double BusVoltsBefore => BusMillivoltsBefore / 1000.0;
    public double BusVoltsAfter => BusMillivoltsAfter / 1000.0;
    public double BusCurrentMaBefore => BusCurrentMaX10Before / 10.0;
    public double BusCurrentMaAfter => BusCurrentMaX10After / 10.0;

    /// <summary>
    /// Time of sample <paramref name="index"/> relative to the duty step, in ms. The firmware records
    /// sample k after (k + 1) sample periods and applies u1 right after sample PreSamples - 1.
    /// </summary>
    public double SampleTimeMs(int index) => (index + 1 - PreSamples) * SamplePeriodMs;
}

/// <summary>STEP_RESPONSE GET_SAMPLES response: up to 24 consecutive speed samples.</summary>
public sealed record StepResponseSampleBatch(ushort FirstIndex, IReadOnlyList<ushort> Rpm);
