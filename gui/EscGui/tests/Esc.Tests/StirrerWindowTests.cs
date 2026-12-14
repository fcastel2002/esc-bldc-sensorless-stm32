using Avalonia;
using Avalonia.Controls;
using Avalonia.Controls.Presenters;
using Avalonia.Controls.Primitives;
using Avalonia.Headless;
using Avalonia.Media;
using Avalonia.Media.TextFormatting;
using Avalonia.Threading;
using Avalonia.VisualTree;
using Esc.Stirrer;
using Esc.Stirrer.Desktop;

namespace Esc.Tests;

/// <summary>Lays out the real stirrer window off-screen, with real fonts, and checks that every text fits.</summary>
public sealed class StirrerWindowTests
{
    private const double Tolerance = 0.75;

    private static readonly HeadlessUnitTestSession Session = HeadlessUnitTestSession.StartNew(typeof(HeadlessApp));

    private static readonly DriveStatus Ready = new(true, MotorActivity.Stopped, 0, 200, 5400, true, "Agitador conectado (USB)");

    public static TheoryData<StirMode, bool> Layouts()
    {
        var data = new TheoryData<StirMode, bool>();
        foreach (StirMode mode in Enum.GetValues<StirMode>())
        {
            data.Add(mode, false);
            data.Add(mode, true);
        }
        return data;
    }

    [Theory, MemberData(nameof(Layouts))]
    public Task EveryTextFitsWhileIdle(StirMode mode, bool minimumSize) => OnUiAsync(Ready, (window, vm, _, _) =>
    {
        Show(window, vm, mode, minimumSize);
        AssertTextsFit(window);
        return Task.CompletedTask;
    });

    [Theory, MemberData(nameof(Layouts))]
    public Task EveryTextFitsWhileStirring(StirMode mode, bool minimumSize) => OnUiAsync(Ready, async (window, vm, drive, engine) =>
    {
        Show(window, vm, mode, minimumSize);
        await vm.StartAsync();
        drive.Status = Ready with { Activity = MotorActivity.Running, Rpm = 5400 };
        await engine.TickAsync();
        Refresh(window, vm);
        Assert.Equal("AGITANDO", vm.Display.Phase);
        AssertTextsFit(window);
    });

    [Theory, MemberData(nameof(Layouts))]
    public Task EveryTextFitsWhilePaused(StirMode mode, bool minimumSize) => OnUiAsync(Ready, async (window, vm, drive, engine) =>
    {
        Show(window, vm, mode, minimumSize);
        await vm.StartAsync();
        Assert.True(vm.Display.CanPause);
        await vm.PauseAsync();
        Refresh(window, vm);
        Assert.Equal(("EN PAUSA", "Continuar", true, false, true),
            (vm.Display.Phase, vm.Display.StartText, vm.Display.CanStart, vm.Display.CanPause, vm.Display.CanStop));
        AssertTextsFit(window);
    });

    [Theory, MemberData(nameof(Layouts))]
    public Task EveryTextFitsAfterLosingTheLink(StirMode mode, bool minimumSize) => OnUiAsync(Ready, async (window, vm, drive, engine) =>
    {
        Show(window, vm, mode, minimumSize);
        await vm.StartAsync();
        drive.Status = Ready with
        {
            Connected = false,
            Description = "Error de conexión: " + string.Concat(Enumerable.Repeat("Timed out waiting for GetStatus response. ", 4)),
        };
        await engine.TickAsync();
        Refresh(window, vm);
        Assert.True(vm.Display.IsFault);
        AssertTextsFit(window);
    });

    [Theory, MemberData(nameof(Layouts))]
    public Task EveryTextFitsWithTheLongestValues(StirMode mode, bool minimumSize) => OnUiAsync(Ready with { SupportsReverse = false }, (window, vm, _, _) =>
    {
        vm.Hours = 99;
        vm.Minutes = vm.Seconds = 59;
        vm.Viscosity = 100000;
        vm.Density = 19.999m;
        vm.Cycles = 999;
        vm.AlternatingRpm = 5400;
        vm.ForwardSeconds = vm.ReverseSeconds = 3600;
        vm.Steps[0].Rpm = 5400;
        vm.Steps[0].Minutes = 999;
        vm.Steps[0].Seconds = 59;
        Show(window, vm, mode, minimumSize);
        AssertTextsFit(window);
        return Task.CompletedTask;
    });

    [Fact]
    public Task NumberFieldsShowTheirWholeValue() => OnUiAsync(Ready, (window, vm, _, _) =>
    {
        Show(window, vm, StirMode.Basic, minimumSize: false);
        TextPresenter[] fields = window.GetVisualDescendants().OfType<TextPresenter>().Where(p => p.IsEffectivelyVisible).ToArray();
        Assert.Equal(5, fields.Length); // h, m, s, viscosity, density
        Assert.All(fields, f => Assert.True(f.Bounds.Height >= f.FontSize, $"'{f.Text}' is {f.Bounds.Height} px tall"));
        return Task.CompletedTask;
    });

    [Fact]
    public Task BrakingStateShowsFrenandoAndFits() => OnUiAsync(Ready with { Activity = MotorActivity.Braking }, (window, vm, _, _) =>
    {
        Show(window, vm, StirMode.Alternating, minimumSize: true);
        Assert.Equal(("FRENANDO", false, true), (vm.Display.Phase, vm.Display.CanStart, vm.Display.CanStop));
        AssertTextsFit(window);
        return Task.CompletedTask;
    });

    [Fact]
    public Task AboutShowsTheFirmwareVersion() => OnUiAsync(Ready with { FirmwareVersion = "2.01" }, (_, vm, drive, _) =>
    {
        Assert.Contains("Versión de firmware: 2.01", vm.AboutText);
        drive.Status = Ready with { Connected = false };
        Assert.Contains("Versión de firmware: — (agitador no conectado)", vm.AboutText);
        return Task.CompletedTask;
    });

    private static void Show(MainWindow window, MainViewModel vm, StirMode mode, bool minimumSize)
    {
        if (minimumSize) (window.Width, window.Height) = (window.MinWidth, window.MinHeight);
        vm.Mode = (int)mode;
        window.Show();
        Refresh(window, vm);
    }

    private static void Refresh(MainWindow window, MainViewModel vm)
    {
        vm.Refresh();
        Dispatcher.UIThread.RunJobs();
        window.UpdateLayout();
    }

    private static void AssertTextsFit(MainWindow window)
    {
        var problems = new List<string>();
        int checkedTexts = 0;
        foreach (Control control in window.GetVisualDescendants().OfType<Control>().Where(c => c.IsEffectivelyVisible))
        {
            (string? text, Typeface face, double size, TextWrapping wrapping) = control switch
            {
                // Trimmed texts end in an ellipsis on purpose.
                TextBlock t when t.TextTrimming == TextTrimming.None =>
                    (t.Text, new Typeface(t.FontFamily, t.FontStyle, t.FontWeight), t.FontSize, t.TextWrapping),
                TextPresenter p => (p.Text, new Typeface(p.FontFamily, p.FontStyle, p.FontWeight), p.FontSize, p.TextWrapping),
                _ => (null, default, 0d, TextWrapping.NoWrap),
            };
            if (control is AccessText) text = text?.Replace("_", "");
            if (string.IsNullOrEmpty(text)) continue;
            checkedTexts++;

            double maxWidth = wrapping == TextWrapping.NoWrap ? double.PositiveInfinity : control.Bounds.Width;
            using var needed = new TextLayout(text, face, size, null, textWrapping: wrapping, maxWidth: maxWidth);
            if (needed.Height > control.Bounds.Height + Tolerance || needed.Width > control.Bounds.Width + Tolerance)
                problems.Add($"'{text}' needs {needed.Width:0.#}x{needed.Height:0.#} but got {control.Bounds.Width:0.#}x{control.Bounds.Height:0.#}");

            // A text laid out at full size can still stick out of a container that is too small for it.
            for (Visual? ancestor = control.GetVisualParent(); ancestor is not null; ancestor = ancestor.GetVisualParent())
            {
                if (ancestor is ScrollContentPresenter && control is not TextPresenter) break;
                if (control.TransformToVisual(ancestor) is not { } transform) break;
                Rect inAncestor = new Rect(control.Bounds.Size).TransformToAABB(transform);
                if (new Rect(ancestor.Bounds.Size).Inflate(Tolerance).Contains(inAncestor)) continue;
                problems.Add($"'{text}' sticks out of {ancestor.GetType().Name} {ancestor.Bounds.Size}: {inAncestor}");
                break;
            }
        }

        Assert.True(checkedTexts > 20, $"Only {checkedTexts} texts were found: the window was not laid out.");
        Assert.True(problems.Count == 0, string.Join(Environment.NewLine, problems));
    }

    private static Task OnUiAsync(DriveStatus status, Func<MainWindow, MainViewModel, StubDrive, StirEngine, Task> test) =>
        Session.Dispatch(async () =>
        {
            string settings = Path.Combine(Path.GetTempPath(), $"agitador-{Guid.NewGuid():N}", "settings.json");
            var drive = new StubDrive { Status = status };
            var engine = new StirEngine(drive);
            var vm = new MainViewModel(engine, drive, demo: false, settings);
            var window = new MainWindow { DataContext = vm };
            try
            {
                await test(window, vm, drive, engine);
            }
            finally
            {
                vm.Dispose();
                // Hide rather than Close: closing a running program asks for confirmation.
                window.Hide();
                if (Directory.Exists(Path.GetDirectoryName(settings))) Directory.Delete(Path.GetDirectoryName(settings)!, recursive: true);
            }
            return 0;
        }, CancellationToken.None);

    private static class HeadlessApp
    {
        public static AppBuilder BuildAvaloniaApp() => AppBuilder.Configure<App>()
            .UseSkia()
            .WithInterFont()
            .UseHeadless(new AvaloniaHeadlessPlatformOptions { UseHeadlessDrawing = false });
    }

    private sealed class StubDrive : IStirrerDrive
    {
        public required DriveStatus Status { get; set; }
        public Task MaintainAsync(CancellationToken cancellationToken = default) => Task.CompletedTask;
        public Task<string?> StartAsync(int rpm, Rotation rotation, CancellationToken cancellationToken = default) => Task.FromResult<string?>(null);
        public Task<string?> SetSpeedAsync(int rpm, CancellationToken cancellationToken = default) => Task.FromResult<string?>(null);
        public Task<string?> StopAsync(CancellationToken cancellationToken = default) => Task.FromResult<string?>(null);
    }
}
