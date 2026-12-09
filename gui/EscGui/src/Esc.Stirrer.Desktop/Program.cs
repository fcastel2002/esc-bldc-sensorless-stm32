using Avalonia;
using Esc.Bridge;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Hosting;
using Microsoft.Extensions.Logging;

namespace Esc.Stirrer.Desktop;

internal static class Program
{
    private static readonly TimeSpan TickInterval = TimeSpan.FromMilliseconds(100);

    /// <summary>Set before the UI starts; Avalonia builds <see cref="App"/> by itself.</summary>
    public static StirEngine Engine { get; private set; } = null!;
    public static IStirrerDrive Hardware { get; private set; } = null!;
    public static bool StartInDemo { get; private set; }

    [STAThread]
    public static int Main(string[] args)
    {
        HostApplicationBuilder builder = Host.CreateApplicationBuilder(args);
        builder.Logging.ClearProviders().AddDebug();
        builder.Services.AddEscBridge();
        using IHost host = builder.Build();

        Hardware = new BridgeStirrerDrive(host.Services.GetRequiredService<EscBridgeService>());
        Engine = new StirEngine(Hardware);
        StartInDemo = args.Contains("--demo");

        host.Start();
        using var stop = new CancellationTokenSource();
        Task ticking = Task.Run(() => RunEngineAsync(host.Services.GetRequiredService<ILogger<StirEngine>>(), stop.Token));

        int exitCode = BuildAvaloniaApp().StartWithClassicDesktopLifetime(args);

        // The firmware keeps the motor turning on its own, so never leave without trying to stop it.
        if (Engine.State.Active) Engine.StopAsync().Wait(TimeSpan.FromSeconds(4));
        stop.Cancel();
        ticking.Wait(TimeSpan.FromSeconds(2));
        host.StopAsync(TimeSpan.FromSeconds(2)).Wait(TimeSpan.FromSeconds(3));
        return exitCode;
    }

    public static AppBuilder BuildAvaloniaApp() => AppBuilder.Configure<App>().UsePlatformDetect().WithInterFont();

    private static async Task RunEngineAsync(ILogger logger, CancellationToken cancellationToken)
    {
        while (!cancellationToken.IsCancellationRequested)
        {
            try
            {
                await Engine.Drive.MaintainAsync(cancellationToken).ConfigureAwait(false);
                await Engine.TickAsync().ConfigureAwait(false);
                await Task.Delay(TickInterval, cancellationToken).ConfigureAwait(false);
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                return;
            }
            catch (Exception ex)
            {
                // The timer lives here: a failed iteration must not end the loop.
                logger.LogError(ex, "Stirring engine iteration failed.");
                await Task.Delay(TickInterval, CancellationToken.None).ConfigureAwait(false);
            }
        }
    }
}
