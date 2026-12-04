namespace Esc.Web.Components.Plot;

public readonly record struct PlotPoint(double X, double Y);

/// <summary>One curve of an <see cref="XYPlot"/>. Color is any CSS color, usually <c>var(--chart-N)</c>.</summary>
public sealed record PlotSeries(
    string Label,
    IReadOnlyList<PlotPoint> Points,
    string Color,
    bool Line = true,
    bool Markers = false,
    bool Dashed = false,
    double LineWidth = 1.8,
    double MarkerRadius = 2.6);

/// <summary>Dashed reference line: vertical at X = Value or horizontal at Y = Value.</summary>
public sealed record PlotRule(double Value, string? Label, bool Vertical, string? Color = null);

public static class PlotColors
{
    private static readonly string[] Palette =
    [
        "var(--chart-1)", "var(--chart-2)", "var(--chart-3)", "var(--chart-4)",
        "var(--chart-5)", "var(--chart-6)", "var(--chart-7)", "var(--chart-8)"
    ];

    public static string At(int index) => Palette[((index % Palette.Length) + Palette.Length) % Palette.Length];
}
