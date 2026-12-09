using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace Esc.Stirrer.Desktop;

public sealed class MessageDialog : Window
{
    private MessageDialog(string title, string text, string accept, string? cancel)
    {
        Title = title;
        Width = 400;
        SizeToContent = SizeToContent.Height;
        CanResize = false;
        ShowInTaskbar = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;

        var buttons = new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, HorizontalAlignment = HorizontalAlignment.Right };
        var ok = new Button { Content = accept, MinWidth = 90, IsDefault = true, IsCancel = cancel is null };
        ok.Click += (_, _) => Close(true);
        buttons.Children.Add(ok);
        if (cancel is not null)
        {
            var no = new Button { Content = cancel, MinWidth = 90, IsCancel = true };
            no.Click += (_, _) => Close(false);
            buttons.Children.Add(no);
        }

        Content = new StackPanel
        {
            Margin = new Thickness(18),
            Spacing = 18,
            Children = { new TextBlock { Text = text, TextWrapping = TextWrapping.Wrap }, buttons },
        };
    }

    // Styles select on the exact type; without this the dialog would not get the Window ones.
    protected override Type StyleKeyOverride => typeof(Window);

    public static Task<bool> ShowAsync(Window owner, string title, string text, string accept = "Aceptar", string? cancel = null) =>
        new MessageDialog(title, text, accept, cancel).ShowDialog<bool>(owner);
}
