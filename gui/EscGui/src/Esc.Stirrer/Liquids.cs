namespace Esc.Stirrer;

/// <summary>Approximate properties at 25 °C.</summary>
public sealed record Liquid(string Name, double ViscosityMPas, double DensityGCm3)
{
    public override string ToString() => Name;
}

public static class Liquids
{
    public static IReadOnlyList<Liquid> Common { get; } =
    [
        new("Agua", 0.89, 0.997),
        new("Solución fisiológica / PBS", 0.91, 1.004),
        new("Acetato de etilo", 0.42, 0.894),
        new("Aceite de oliva", 70, 0.911),
        new("Acetona", 0.31, 0.784),
        new("Acetonitrilo", 0.37, 0.776),
        new("Ácido acético glacial", 1.06, 1.044),
        new("Cloroformo", 0.54, 1.479),
        new("Diclorometano", 0.41, 1.317),
        new("Dimetilformamida (DMF)", 0.79, 0.944),
        new("Dimetilsulfóxido (DMSO)", 1.99, 1.096),
        new("Etanol", 1.07, 0.785),
        new("Etilenglicol", 16.1, 1.110),
        new("Glicerol", 934, 1.258),
        new("Glicerol 50 % p/p", 5.0, 1.124),
        new("Hexano", 0.30, 0.655),
        new("Isopropanol", 2.04, 0.781),
        new("Metanol", 0.54, 0.787),
        new("Propilenglicol", 40.4, 1.033),
        new("Sacarosa 40 % p/p", 5.2, 1.174),
        new("Tolueno", 0.56, 0.862),
    ];
}

public static class DecouplingModel
{
    /// <summary>
    /// Highest speed before the stir bar decouples, or null when unknown.
    /// Placeholder: the Simulink model that will provide it does not exist yet, so nothing is limited today.
    /// </summary>
    public static int? MaxRpm(double viscosityMPas, double densityGCm3) => null;
}
