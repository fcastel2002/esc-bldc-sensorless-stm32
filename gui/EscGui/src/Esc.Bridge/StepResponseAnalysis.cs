using Esc.Protocol;

namespace Esc.Bridge;

/// <summary>One speed sample of a step capture, time relative to the duty step.</summary>
public readonly record struct StepSample(double TimeMs, double Rpm);

/// <summary>
/// First-order-plus-dead-time fit of a duty step:
/// omega(t) = Omega0 for t &lt; theta, Omega0 + DeltaRpm * (1 - exp(-(t - theta) / tau)) afterwards.
/// </summary>
public sealed record StepResponseFit(
    double Omega0Rpm,
    double DeltaRpm,
    double TauMs,
    double DeadTimeMs,
    double RmseRpm,
    double? Tau63Ms,
    double DutyStepFraction)
{
    public double FinalRpm => Omega0Rpm + DeltaRpm;

    /// <summary>Static gain in RPM per unit duty (duty as a 0..1 fraction).</summary>
    public double GainRpmPerUnitDuty => DeltaRpm / DutyStepFraction;

    /// <summary>Static gain in RPM per PI output count (canonical ARR = 2000).</summary>
    public double GainRpmPerCount => GainRpmPerUnitDuty / StepResponseAnalysis.CanonicalArr;

    public double Evaluate(double timeMs) =>
        timeMs < DeadTimeMs ? Omega0Rpm : Omega0Rpm + DeltaRpm * (1.0 - Math.Exp(-(timeMs - DeadTimeMs) / TauMs));
}

/// <summary>Motor constants entered by the user (SI units, line-to-line convention).</summary>
public sealed record MotorConstants(double KtNmPerA, double KeVsPerRad, double ResistanceOhm);

/// <summary>Mechanical parameters derived from a fit and the motor constants.</summary>
/// <param name="InertiaKgM2">J = tau * kt * Vbus / (R * K), K in rad/s per unit duty.</param>
/// <param name="TotalDampingNmsPerRad">B_tot = J / tau = kt*ke/R + B.</param>
/// <param name="MechanicalDampingNmsPerRad">B = B_tot - kt*ke/R (friction plus linearised fluid drag).</param>
public sealed record MechanicalEstimate(
    double InertiaKgM2,
    double TotalDampingNmsPerRad,
    double MechanicalDampingNmsPerRad);

/// <summary>PI gains in firmware units: KP counts/RPM, KI counts/(RPM*s), canonical ARR = 2000.</summary>
public sealed record PiSuggestion(double ClosedLoopTauMs, double Kp, double Ki);

public static class StepResponseAnalysis
{
    public const double CanonicalArr = 2000.0;
    private const double RpmToRadPerSecond = 2.0 * Math.PI / 60.0;
    private const int TauGridPoints = 60;
    private const int GoldenIterations = 40;

    /// <summary>Samples with their time relative to the duty step.</summary>
    public static IReadOnlyList<StepSample> BuildSamples(StepResponseStatus status, IReadOnlyList<ushort> rpm)
    {
        ArgumentNullException.ThrowIfNull(status);
        ArgumentNullException.ThrowIfNull(rpm);
        var samples = new StepSample[rpm.Count];
        for (int i = 0; i < rpm.Count; i++)
        {
            samples[i] = new StepSample(status.SampleTimeMs(i), rpm[i]);
        }
        return samples;
    }

    /// <summary>
    /// Separable least squares: for each candidate (theta, tau) the offset and amplitude are linear and
    /// solved in closed form; tau is searched on a log grid and refined by golden section, theta on a grid.
    /// Returns null when there are too few samples after the step or the step is degenerate.
    /// </summary>
    public static StepResponseFit? Fit(
        IReadOnlyList<StepSample> samples,
        double dutyStepFraction,
        double samplePeriodMs,
        bool fitDeadTime = true)
    {
        ArgumentNullException.ThrowIfNull(samples);
        if (dutyStepFraction == 0 || samplePeriodMs <= 0) return null;
        StepSample[] valid = samples.Where(s => s.Rpm > 0 && double.IsFinite(s.Rpm)).ToArray();
        int after = valid.Count(s => s.TimeMs > 0);
        if (after < 5) return null;

        double span = valid[^1].TimeMs;
        double tauMin = samplePeriodMs / 4.0;
        double tauMax = Math.Max(span * 5.0, samplePeriodMs * 2.0);
        double thetaMax = fitDeadTime ? Math.Min(span * 0.25, 20 * samplePeriodMs) : 0.0;
        double thetaStep = samplePeriodMs / 4.0;

        Candidate best = Candidate.Worst;
        for (double theta = 0; theta <= thetaMax + 1e-9; theta += thetaStep)
        {
            Candidate candidate = FitTau(valid, theta, tauMin, tauMax);
            if (candidate.Sse < best.Sse) best = candidate;
            if (!fitDeadTime) break;
        }
        if (!double.IsFinite(best.Sse) || best.Delta == 0) return null;

        double rmse = Math.Sqrt(best.Sse / valid.Length);
        return new StepResponseFit(
            best.Offset, best.Delta, best.Tau, best.Theta, rmse, Tau63(valid), dutyStepFraction);
    }

    /// <summary>
    /// Model-free estimate: time from the step to 63.2 % of the change between the mean before the
    /// step and the mean of the last 10 % of the capture.
    /// </summary>
    public static double? Tau63(IReadOnlyList<StepSample> samples)
    {
        var before = samples.Where(s => s.TimeMs <= 0).Select(s => s.Rpm).ToArray();
        var afterStep = samples.Where(s => s.TimeMs > 0).ToArray();
        if (afterStep.Length < 10) return null;
        double start = before.Length > 0 ? before.Average() : afterStep[0].Rpm;
        int tail = Math.Max(1, afterStep.Length / 10);
        double end = afterStep[^tail..].Average(s => s.Rpm);
        double delta = end - start;
        if (Math.Abs(delta) < 1e-9) return null;
        double level = start + 0.632 * delta;

        double previousTime = 0;
        double previousValue = start;
        foreach (StepSample sample in afterStep)
        {
            bool crossed = delta > 0 ? sample.Rpm >= level : sample.Rpm <= level;
            if (crossed)
            {
                double fraction = (level - previousValue) / (sample.Rpm - previousValue);
                return previousTime + Math.Clamp(fraction, 0, 1) * (sample.TimeMs - previousTime);
            }
            previousTime = sample.TimeMs;
            previousValue = sample.Rpm;
        }
        return null;
    }

    /// <summary>J and damping from the voltage-driven DC-motor model; null for non-physical inputs.</summary>
    public static MechanicalEstimate? EstimateMechanics(StepResponseFit fit, MotorConstants motor, double busVolts)
    {
        ArgumentNullException.ThrowIfNull(fit);
        ArgumentNullException.ThrowIfNull(motor);
        if (motor.KtNmPerA <= 0 || motor.ResistanceOhm <= 0 || busVolts <= 0) return null;
        double gainRad = fit.GainRpmPerUnitDuty * RpmToRadPerSecond;
        if (gainRad <= 0 || fit.TauMs <= 0) return null;

        double totalDamping = motor.KtNmPerA * busVolts / (motor.ResistanceOhm * gainRad);
        double inertia = totalDamping * fit.TauMs / 1000.0;
        double mechanical = totalDamping - motor.KtNmPerA * motor.KeVsPerRad / motor.ResistanceOhm;
        return new MechanicalEstimate(inertia, totalDamping, mechanical);
    }

    /// <summary>Pole-zero cancellation: Ti = tau, Kp = tau / (K * tcl), Ki = 1 / (K * tcl).</summary>
    public static PiSuggestion? SuggestPi(StepResponseFit fit, double closedLoopTauMs)
    {
        ArgumentNullException.ThrowIfNull(fit);
        double gain = fit.GainRpmPerCount;
        if (gain <= 0 || closedLoopTauMs <= 0 || fit.TauMs <= 0) return null;
        double tcl = closedLoopTauMs / 1000.0;
        double kp = fit.TauMs / 1000.0 / (gain * tcl);
        double ki = 1.0 / (gain * tcl);
        return new PiSuggestion(closedLoopTauMs, kp, ki);
    }

    private static Candidate FitTau(StepSample[] samples, double theta, double tauMin, double tauMax)
    {
        double logMin = Math.Log(tauMin);
        double logMax = Math.Log(tauMax);
        double stride = (logMax - logMin) / (TauGridPoints - 1);
        int bestIndex = 0;
        Candidate best = Candidate.Worst;
        for (int i = 0; i < TauGridPoints; i++)
        {
            Candidate candidate = Solve(samples, theta, Math.Exp(logMin + i * stride));
            if (candidate.Sse < best.Sse)
            {
                best = candidate;
                bestIndex = i;
            }
        }

        double a = logMin + Math.Max(0, bestIndex - 1) * stride;
        double b = logMin + Math.Min(TauGridPoints - 1, bestIndex + 1) * stride;
        double ratio = (Math.Sqrt(5) - 1) / 2;
        double c = b - ratio * (b - a);
        double d = a + ratio * (b - a);
        Candidate fc = Solve(samples, theta, Math.Exp(c));
        Candidate fd = Solve(samples, theta, Math.Exp(d));
        for (int i = 0; i < GoldenIterations; i++)
        {
            if (fc.Sse < fd.Sse)
            {
                b = d;
                d = c;
                fd = fc;
                c = b - ratio * (b - a);
                fc = Solve(samples, theta, Math.Exp(c));
            }
            else
            {
                a = c;
                c = d;
                fc = fd;
                d = a + ratio * (b - a);
                fd = Solve(samples, theta, Math.Exp(d));
            }
        }

        Candidate refined = fc.Sse < fd.Sse ? fc : fd;
        return refined.Sse < best.Sse ? refined : best;
    }

    /// <summary>Closed-form least squares of y = offset + delta * g(t) for a fixed (theta, tau).</summary>
    private static Candidate Solve(StepSample[] samples, double theta, double tau)
    {
        double n = samples.Length;
        double sg = 0, sgg = 0, sy = 0, sgy = 0;
        foreach (StepSample s in samples)
        {
            double g = s.TimeMs <= theta ? 0.0 : 1.0 - Math.Exp(-(s.TimeMs - theta) / tau);
            sg += g;
            sgg += g * g;
            sy += s.Rpm;
            sgy += g * s.Rpm;
        }

        double det = n * sgg - sg * sg;
        if (Math.Abs(det) < 1e-12) return Candidate.Worst;
        double delta = (n * sgy - sg * sy) / det;
        double offset = (sy - delta * sg) / n;

        double sse = 0;
        foreach (StepSample s in samples)
        {
            double g = s.TimeMs <= theta ? 0.0 : 1.0 - Math.Exp(-(s.TimeMs - theta) / tau);
            double r = s.Rpm - offset - delta * g;
            sse += r * r;
        }
        return new Candidate(offset, delta, tau, theta, sse);
    }

    private readonly record struct Candidate(double Offset, double Delta, double Tau, double Theta, double Sse)
    {
        public static Candidate Worst => new(0, 0, 0, 0, double.PositiveInfinity);
    }
}
