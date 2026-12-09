namespace Esc.Transport;

public sealed record HidDeviceDescriptor(
    string DevicePath,
    int VendorId,
    int ProductId,
    string FriendlyName,
    string Manufacturer,
    string ProductName,
    string SerialNumber,
    int MaxInputReportLength,
    int MaxOutputReportLength)
{
    /// <summary>USB bcdDevice, which the firmware uses as its version ("2.01"); empty when unreadable.</summary>
    public string FirmwareVersion { get; init; } = string.Empty;

    public string DisplayName => string.IsNullOrWhiteSpace(ProductName)
        ? FriendlyName
        : ProductName;
}
