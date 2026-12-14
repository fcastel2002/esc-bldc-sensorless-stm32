using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;

namespace Esc.Stirrer.Desktop;

/// <summary>Progress bar made of blocks, as in Windows XP.</summary>
public sealed class BlockProgress : Control
{
    public static readonly StyledProperty<double> ValueProperty = AvaloniaProperty.Register<BlockProgress, double>(nameof(Value));

    private static readonly IBrush Block = new LinearGradientBrush
    {
        StartPoint = RelativePoint.TopLeft,
        EndPoint = new RelativePoint(0, 1, RelativeUnit.Relative),
        GradientStops = { new(Color.Parse("#9DB0C2"), 0), new(Color.Parse("#4A6785"), 0.5), new(Color.Parse("#8FA5BA"), 1) },
    };
    private static readonly Pen Frame = new(new SolidColorBrush(Color.Parse("#8A8F96")));

    static BlockProgress() => AffectsRender<BlockProgress>(ValueProperty);

    /// <summary>0 to 1.</summary>
    public double Value { get => GetValue(ValueProperty); set => SetValue(ValueProperty, value); }

    public override void Render(DrawingContext context)
    {
        const double step = 10, gap = 2, inset = 3;
        var area = new Rect(Bounds.Size);
        context.DrawRectangle(Brushes.White, Frame, area.Deflate(0.5), 2, 2);
        double width = area.Width - 2 * inset;
        for (double x = 0; x < width * Value; x += step)
            context.FillRectangle(Block, new Rect(inset + x, inset, Math.Min(step - gap, width - x), area.Height - 2 * inset));
    }
}

/// <summary>Speed against time of the staircase being edited.</summary>
public sealed class StaircasePreview : Control
{
    public static readonly StyledProperty<IReadOnlyList<StaircaseStep>?> StepsProperty =
        AvaloniaProperty.Register<StaircasePreview, IReadOnlyList<StaircaseStep>?>(nameof(Steps));

    private static readonly Pen Frame = new(new SolidColorBrush(Color.Parse("#8A8F96")));
    private static readonly Pen Grid = new(new SolidColorBrush(Color.Parse("#E1E3E6")));
    private static readonly Pen Line = new(new SolidColorBrush(Color.Parse("#34495E")), 1.5);
    private static readonly Pen ReverseLine = new(new SolidColorBrush(Color.Parse("#9A4D1F")), 1.5);
    private static readonly IBrush Fill = new SolidColorBrush(Color.Parse("#C9D4DF"));
    private static readonly IBrush ReverseFill = new SolidColorBrush(Color.Parse("#EBD2BA"));
    private static readonly IBrush Ink = new SolidColorBrush(Color.Parse("#5A5F66"));

    static StaircasePreview() => AffectsRender<StaircasePreview>(StepsProperty);

    public IReadOnlyList<StaircaseStep>? Steps { get => GetValue(StepsProperty); set => SetValue(StepsProperty, value); }

    public override void Render(DrawingContext context)
    {
        var area = new Rect(Bounds.Size).Deflate(0.5);
        context.DrawRectangle(Brushes.White, Frame, area);
        double total = Steps?.Sum(s => s.Seconds) ?? 0;
        int max = Steps?.Select(s => s.Rpm).DefaultIfEmpty().Max() ?? 0;
        if (total <= 0 || max <= 0) return;

        double top = Math.Ceiling(max / 500.0) * 500;
        Rect plot = area.Deflate(new Thickness(38, 8, 8, 8));
        double Y(double rpm) => plot.Bottom - rpm / top * plot.Height;
        foreach (double rpm in new[] { 0, top / 2, top })
        {
            context.DrawLine(Grid, new Point(plot.Left, Y(rpm)), new Point(plot.Right, Y(rpm)));
            var label = new FormattedText($"{rpm:0}", CultureInfo.CurrentCulture,
                FlowDirection.LeftToRight, Typeface.Default, 9, Ink);
            context.DrawText(label, new Point(plot.Left - label.Width - 4, Y(rpm) - label.Height / 2));
        }

        double x = plot.Left;
        double? previousY = null;
        foreach (StaircaseStep step in Steps!)
        {
            double width = step.Seconds / total * plot.Width;
            double y = Y(step.Rpm);
            bool rev = step.Rotation == Rotation.Reverse;
            IBrush fill = rev ? ReverseFill : Fill;
            Pen pen = rev ? ReverseLine : Line;
            context.FillRectangle(fill, new Rect(x, y, width, plot.Bottom - y));
            if (previousY is { } from) context.DrawLine(pen, new Point(x, from), new Point(x, y));
            context.DrawLine(pen, new Point(x, y), new Point(x + width, y));
            x += width;
            previousY = y;
        }
    }
}
