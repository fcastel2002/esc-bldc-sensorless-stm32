using Esc.Bridge;
using Esc.Protocol;
using Esc.Stirrer;
using Esc.Transport;
using Microsoft.Extensions.Logging.Abstractions;

namespace Esc.Tests;

public sealed class BridgeStirrerDriveTests
{
    private readonly FakeEsc _esc = new();
    private readonly EscBridgeService _bridge;
    private readonly BridgeStirrerDrive _drive;

    public BridgeStirrerDriveTests()
    {
        _bridge = new EscBridgeService(_esc, _esc, new TelemetryStore(), NullLogger<EscBridgeService>.Instance);
        _drive = new BridgeStirrerDrive(_bridge);
    }

    [Fact]
    public async Task ConnectsByItselfOnceTheDeviceShowsUp()
    {
        await _drive.MaintainAsync();
        Assert.False(_drive.Status.Connected);

        await ConnectAsync();
        Assert.True(_drive.Status.Connected);
        Assert.Equal(MotorActivity.Stopped, _drive.Status.Activity);
        Assert.Equal((200, 5400), (_drive.Status.MinRpm, _drive.Status.MaxRpm));
    }

    [Fact]
    public async Task ReportsTheFirmwareVersionOnlyWhileConnected()
    {
        Assert.Null(_drive.Status.FirmwareVersion);
        await ConnectAsync();
        Assert.Equal("2.01", _drive.Status.FirmwareVersion);
        Assert.Equal("ABC123", _drive.Status.SerialNumber);
    }

    [Theory, InlineData(0x0201, "2.01"), InlineData(0x0200, "2.00"), InlineData(0x1234, "12.34")]
    public void FirmwareVersionIsDecodedFromBcd(int bcd, string expected) =>
        Assert.Equal(expected, HidSharpDeviceEnumerator.FormatBcd(bcd));

    [Fact]
    public async Task StartSetsARampWhenTheEscHasNoneAndNeverSavesIt()
    {
        await ConnectAsync();
        _esc.Opcodes.Clear();
        Assert.Null(await _drive.StartAsync(1200, Rotation.Forward));

        Assert.Equal(BridgeStirrerDrive.DefaultRampRpmPerSecond, _esc.Config[ConfigParam.SpeedRamp]);
        Assert.Equal(1200, _esc.Setpoint);
        Assert.True(_esc.Opcodes.IndexOf(CommOpcode.SetConfig) < _esc.Opcodes.IndexOf(CommOpcode.Run));
        Assert.DoesNotContain(CommOpcode.SaveConfig, _esc.Opcodes);
        Assert.Equal(MotorActivity.Running, _drive.Status.Activity);
    }

    [Fact]
    public async Task StartKeepsARampConfiguredOnTheEsc()
    {
        _esc.Config[ConfigParam.SpeedRamp] = 150;
        await ConnectAsync();
        Assert.Null(await _drive.StartAsync(1200, Rotation.Forward));
        Assert.Equal(150, _esc.Config[ConfigParam.SpeedRamp]);
    }

    [Fact]
    public async Task StopFallsBackToEmergencyStop()
    {
        await ConnectAsync();
        _esc.Reject.Add(CommOpcode.Stop);
        Assert.Null(await _drive.StopAsync());
        Assert.Contains(CommOpcode.EmergencyStop, _esc.Opcodes);
    }

    [Fact]
    public async Task ReverseNeverReachesTheEscOnLegacyFirmware()
    {
        await ConnectAsync();
        _esc.Opcodes.Clear();
        Assert.False(_drive.Status.SupportsReverse);
        Assert.NotNull(await _drive.StartAsync(1200, Rotation.Reverse));
        Assert.Empty(_esc.Opcodes);
    }

    [Fact]
    public async Task ReverseAndBrakingWorkWhenFirmwareReportsDirection()
    {
        _esc.ReportDirection = true;
        await ConnectAsync();
        _esc.Opcodes.Clear();

        Assert.True(_drive.Status.SupportsReverse);
        Assert.Null(await _drive.StartAsync(1200, Rotation.Reverse));
        Assert.Equal(MotorDirection.Reverse, _esc.Direction);
        Assert.Equal(Rotation.Reverse, _drive.Status.ActualRotation);
        Assert.True(_esc.Opcodes.IndexOf(CommOpcode.SetDirection) < _esc.Opcodes.IndexOf(CommOpcode.Run));

        _esc.StopEntersBraking = true;
        Assert.Null(await _drive.StopAsync());
        Assert.Equal(MotorActivity.Braking, _drive.Status.Activity);
    }

    private async Task ConnectAsync()
    {
        await _bridge.ScanAsync();
        await _drive.MaintainAsync();
        await _drive.MaintainAsync();
    }

    private sealed class FakeEsc : IEscTransport, IEscDeviceEnumerator
    {
        private static readonly HidDeviceDescriptor Device = new("path", 0x3232, 0xEC32, "ESC", "", "ESC", "ABC123", 65, 65) { FirmwareVersion = "2.01" };
        private readonly Queue<EscFrame> _responses = new();
        private byte _appState;

        public Dictionary<ConfigParam, double> Config { get; } = new()
        {
            [ConfigParam.KpRpm] = 0.28, [ConfigParam.KiRpm] = 1, [ConfigParam.KdRpm] = 0,
            [ConfigParam.PolePairs] = 2, [ConfigParam.PwmFreq] = 18_000,
            [ConfigParam.MinSpeed] = 200, [ConfigParam.MaxSpeed] = 5400,
            [ConfigParam.StartupInitialAmplitude] = 20, [ConfigParam.StartupFinalAmplitude] = 100,
            [ConfigParam.StartupInitialFrequency] = 2.09, [ConfigParam.StartupFinalFrequency] = 9.28,
            [ConfigParam.StartupDuration] = 3, [ConfigParam.StartupHandoffDuty] = 45, [ConfigParam.SpeedRamp] = 0,
        };
        public List<CommOpcode> Opcodes { get; } = [];
        public HashSet<CommOpcode> Reject { get; } = [];
        public bool ReportDirection { get; set; }
        public bool StopEntersBraking { get; set; }
        public MotorDirection Direction { get; private set; }
        public int Setpoint { get; private set; }
        public bool IsOpen { get; private set; }
        public HidDeviceDescriptor? CurrentDevice => IsOpen ? Device : null;

        public Task<IReadOnlyList<HidDeviceDescriptor>> ListAsync(CancellationToken cancellationToken = default) =>
            Task.FromResult<IReadOnlyList<HidDeviceDescriptor>>([Device]);

        public Task OpenAsync(HidDeviceDescriptor descriptor, CancellationToken cancellationToken = default)
        {
            IsOpen = true;
            return Task.CompletedTask;
        }

        public Task CloseAsync(CancellationToken cancellationToken = default)
        {
            IsOpen = false;
            return Task.CompletedTask;
        }

        public Task WriteFrameAsync(byte[] frame, CancellationToken cancellationToken = default)
        {
            EscFrame request = EscProtocol.Parse(frame);
            Opcodes.Add(request.Opcode);
            byte[] payload = [];
            CommStatus status = Reject.Contains(request.Opcode) ? CommStatus.InvalidState : CommStatus.Ok;
            if (status == CommStatus.Ok)
            {
                switch (request.Opcode)
                {
                    case CommOpcode.GetStatus:
                        payload = new byte[ReportDirection ? 51 : 10];
                        payload[0] = _appState;
                        if (ReportDirection)
                        {
                            byte dir = (byte)Direction;
                            payload[50] = (byte)(dir | (dir << 1) | (_appState == 13 ? 1 << 5 : 0));
                        }
                        break;
                    case CommOpcode.GetConfig:
                        payload = EscProtocol.ConfigPayload((ConfigParam)request.Parameter, Config[(ConfigParam)request.Parameter]);
                        break;
                    case CommOpcode.SetConfig when request.Parameter == (byte)ConfigParam.SpeedRamp:
                        Config[ConfigParam.SpeedRamp] = BitConverter.ToUInt16(request.Payload);
                        break;
                    case CommOpcode.SetDirection:
                        Direction = (MotorDirection)request.Payload[0];
                        payload = [request.Payload[0]];
                        break;
                    case CommOpcode.SetSpeedRpm: Setpoint = BitConverter.ToUInt16(request.Payload); break;
                    case CommOpcode.Run: _appState = 6; break;
                    case CommOpcode.Stop: _appState = (byte)(StopEntersBraking && _appState == 6 ? 13 : 0); break;
                    case CommOpcode.EmergencyStop: _appState = 0; break;
                }
            }
            _responses.Enqueue(EscProtocol.Parse(EscProtocol.BuildFrame(
                request.Sequence, request.Opcode, request.Parameter, payload, CommFrameType.Response, status)));
            return Task.CompletedTask;
        }

        public Task<EscFrame?> ReadFrameAsync(TimeSpan timeout, CancellationToken cancellationToken = default) =>
            Task.FromResult(_responses.TryDequeue(out EscFrame? frame) ? frame : null);

        public ValueTask DisposeAsync() => ValueTask.CompletedTask;
    }
}
