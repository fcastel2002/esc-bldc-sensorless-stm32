using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Platform.Storage;

namespace Esc.Stirrer.Desktop;

public sealed partial class MainWindow : Window
{
    private static readonly FilePickerFileType StaircaseType = new("Perfil de agitación") { Patterns = ["*.perfil.json", "*.json"] };
    private bool _closeConfirmed;

    public MainWindow() => InitializeComponent();

    private MainViewModel Vm => (MainViewModel)DataContext!;

    protected override async void OnKeyDown(KeyEventArgs e)
    {
        base.OnKeyDown(e);
        if (e.Key == Key.F5) await Vm.StartAsync();
        else if (e.Key == Key.F7) await Vm.PauseAsync();
        else if (e.Key == Key.F6 && Vm.Display.CanStop) await Vm.StopAsync();
    }

    protected override async void OnClosing(WindowClosingEventArgs e)
    {
        base.OnClosing(e);
        Vm.SaveSettings();
        // On an OS shutdown there is no time to ask: Program.Main stops the motor on the way out.
        if (_closeConfirmed || !Vm.IsStirring || e.CloseReason == WindowCloseReason.OSShutdown) return;

        e.Cancel = true;
        if (!await MessageDialog.ShowAsync(this, "Agitador magnético",
                "Hay una agitación en curso. Si cierra el programa, el agitador se detendrá.", "Detener y salir", "Cancelar")) return;
        await Vm.StopAsync();
        _closeConfirmed = true;
        Close();
    }

    private async void OnStart(object? sender, RoutedEventArgs e) => await Vm.StartAsync();
    private async void OnPause(object? sender, RoutedEventArgs e) => await Vm.PauseAsync();
    private async void OnStop(object? sender, RoutedEventArgs e) => await Vm.StopAsync();
    private async void OnToggleDemo(object? sender, RoutedEventArgs e) => await Vm.SetDemoAsync(!Vm.Demo);
    private void OnExit(object? sender, RoutedEventArgs e) => Close();

    private async void OnAbout(object? sender, RoutedEventArgs e) =>
        await MessageDialog.ShowAsync(this, "Acerca de", Vm.AboutText);

    private void OnStepAdd(object? sender, RoutedEventArgs e) => Vm.AddStep();
    private void OnStepToggleDirection(object? sender, RoutedEventArgs e) => Vm.ToggleStepDirection(StepOf(sender));
    private void OnStepUp(object? sender, RoutedEventArgs e) => Vm.MoveStep(StepOf(sender), -1);
    private void OnStepDown(object? sender, RoutedEventArgs e) => Vm.MoveStep(StepOf(sender), 1);
    private void OnStepRemove(object? sender, RoutedEventArgs e) => Vm.RemoveStep(StepOf(sender));
    private static StepItem StepOf(object? sender) => (StepItem)((Control)sender!).DataContext!;

    private async void OnOpenStaircase(object? sender, RoutedEventArgs e)
    {
        IReadOnlyList<IStorageFile> files = await StorageProvider.OpenFilePickerAsync(
            new FilePickerOpenOptions { Title = "Abrir perfil", FileTypeFilter = [StaircaseType] });
        if (files.Count == 0) return;
        try
        {
            await using Stream stream = await files[0].OpenReadAsync();
            using var reader = new StreamReader(stream);
            if (Vm.ImportStaircase(await reader.ReadToEndAsync())) return;
            await MessageDialog.ShowAsync(this, "Abrir perfil", "El archivo no contiene un perfil válido.");
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            await MessageDialog.ShowAsync(this, "Abrir perfil", $"No se pudo leer el archivo. {ex.Message}");
        }
    }

    private async void OnSaveStaircase(object? sender, RoutedEventArgs e)
    {
        IStorageFile? file = await StorageProvider.SaveFilePickerAsync(new FilePickerSaveOptions
        {
            Title = "Guardar perfil",
            SuggestedFileName = "agitacion.perfil.json",
            FileTypeChoices = [StaircaseType],
        });
        if (file is null) return;
        try
        {
            await using Stream stream = await file.OpenWriteAsync();
            stream.SetLength(0);
            await using var writer = new StreamWriter(stream);
            await writer.WriteAsync(Vm.ExportStaircase());
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            await MessageDialog.ShowAsync(this, "Guardar perfil", $"No se pudo guardar el archivo. {ex.Message}");
        }
    }
}
