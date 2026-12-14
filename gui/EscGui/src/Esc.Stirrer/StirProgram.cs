namespace Esc.Stirrer;

/// <param name="Duration">null = until stopped or until the program time limit.</param>
public sealed record StirSegment(int Rpm, TimeSpan? Duration, Rotation Rotation = Rotation.Forward);

/// <param name="Cycles">How many times the segments run; 0 = until the time limit or a manual stop.</param>
/// <param name="TimeLimit">Total time counted from the first moment the motor is stirring.</param>
/// <param name="MaxRpm">Ceiling imposed by the liquid, when a model provides one.</param>
public sealed record StirProgram(
    string Name,
    IReadOnlyList<StirSegment> Segments,
    int Cycles = 1,
    TimeSpan? TimeLimit = null,
    TimeSpan ReversePause = default,
    int? MaxRpm = null)
{
    /// <summary>STOP only cuts the bridge and the firmware reports 0 rpm at once, so the coast-down is timed.</summary>
    public static readonly TimeSpan MinCoastDown = TimeSpan.FromSeconds(2);

    public static StirProgram Basic(int rpm, TimeSpan? timer, int? maxRpm = null, Rotation rotation = Rotation.Forward) =>
        new("Básico", [new StirSegment(rpm, null, rotation)], TimeLimit: timer,
            ReversePause: rotation == Rotation.Reverse ? MinCoastDown : default, MaxRpm: maxRpm);

    public static StirProgram Staircase(IEnumerable<(int Rpm, TimeSpan Duration)> steps, int cycles, int? maxRpm = null) =>
        Profile(steps.Select(s => new StirSegment(s.Rpm, s.Duration)), cycles, maxRpm);

    public static StirProgram Profile(
        IEnumerable<StirSegment> steps,
        int cycles,
        int? maxRpm = null,
        TimeSpan? reversePause = null)
    {
        StirSegment[] segments = steps.ToArray();
        bool usesReverse = segments.Any(s => s.Rotation == Rotation.Reverse);
        return new("Perfil", segments, cycles, ReversePause: usesReverse ? (reversePause ?? MinCoastDown) : default, MaxRpm: maxRpm);
    }

    public static StirProgram Alternating(
        int rpm, TimeSpan forward, TimeSpan reverse, TimeSpan pause, TimeSpan? timer, int? maxRpm = null) =>
        new("Doble sentido",
            [new StirSegment(rpm, forward), new StirSegment(rpm, reverse, Rotation.Reverse)],
            Cycles: 0, TimeLimit: timer, ReversePause: pause, MaxRpm: maxRpm);

    /// <summary>Length of one pass over the segments, or null when some segment is open-ended.</summary>
    public TimeSpan? CycleDuration => Segments.Any(s => s.Duration is null)
        ? null
        : Segments.Aggregate(TimeSpan.Zero, (sum, s) => sum + s.Duration!.Value);

    /// <summary>Reason why the program cannot run on this drive, or null.</summary>
    public string? Validate(DriveStatus drive)
    {
        if (Segments.Count == 0) return "El programa no tiene escalones.";
        if (Segments.Any(s => s.Duration is { } d && d <= TimeSpan.Zero)) return "Cada tramo debe durar al menos 1 segundo.";
        if (TimeLimit is { } limit && limit <= TimeSpan.Zero) return "El temporizador está en cero.";
        if (Segments.FirstOrDefault(s => s.Rpm < drive.MinRpm || s.Rpm > drive.MaxRpm) is { } bad)
            return $"La velocidad {bad.Rpm} rpm está fuera del rango del equipo ({drive.MinRpm}–{drive.MaxRpm} rpm).";
        if (Segments.Any(s => s.Rotation == Rotation.Reverse))
        {
            if (!drive.SupportsReverse) return "Este equipo todavía no admite invertir el sentido de giro.";
            if (ReversePause < MinCoastDown)
                return $"La pausa al invertir debe ser de al menos {MinCoastDown.TotalSeconds:0} segundos.";
        }
        return null;
    }
}
