using System.Buffers.Binary;
using Esc.Bridge;
using Esc.Protocol;

namespace Esc.Tests;

public sealed class StepResponseProtocolTests
{
    [Fact]
    public void StepResponseUsesAssignedOpcodeAndCommands()
    {
        Assert.Equal((byte)0x61, (byte)CommOpcode.StepResponse);
        Assert.Equal((byte)0, (byte)StepResponseCommand.Start);
        Assert.Equal((byte)1, (byte)StepResponseCommand.Abort);
        Assert.Equal((byte)2, (byte)StepResponseCommand.GetStatus);
        Assert.Equal((byte)3, (byte)StepResponseCommand.GetSamples);
    }

    [Fact]
    public void StartPayloadUsesExactLittleEndianWireShape()
    {
        byte[] payload = EscProtocol.StepResponseStartPayload(new StepResponseRequest(
            1500, -500, 0x0102, 4, 16, StepResponseOptions.StopAtEnd));

        Assert.Equal([0xDC, 0x05, 0x0C, 0xFE, 0x02, 0x01, 0x04, 0x10, 0x01], payload);
    }

    [Fact]
    public void DecodeStatusReadsExactPayload()
    {
        byte[] payload = new byte[31];
        payload[0] = (byte)StepResponseState.Done;
        payload[1] = (byte)StepResponseAbortReason.None;
        BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(2, 2), 256);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(4, 2), 256);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(6, 2), 1500);
        BinaryPrimitives.WriteInt16LittleEndian(payload.AsSpan(8, 2), -300);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(10, 2), 2000);
        payload[12] = 3;
        payload[13] = 16;
        payload[14] = (byte)StepResponseOptions.StopAtEnd;
        BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(15, 2), 3500);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(17, 2), 3200);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(19, 2), 12_050);
        BinaryPrimitives.WriteUInt16LittleEndian(payload.AsSpan(21, 2), 12_010);
        BinaryPrimitives.WriteInt16LittleEndian(payload.AsSpan(23, 2), 1234);
        BinaryPrimitives.WriteInt16LittleEndian(payload.AsSpan(25, 2), -5);
        BinaryPrimitives.WriteUInt32LittleEndian(payload.AsSpan(27, 4), 9_876);
        byte[] raw = EscProtocol.BuildFrame(
            7, CommOpcode.StepResponse, (byte)StepResponseCommand.GetStatus, payload, CommFrameType.Response, CommStatus.Ok);

        StepResponseStatus status = EscProtocol.DecodeStepResponseStatus(EscProtocol.Parse(raw));

        Assert.Equal(StepResponseState.Done, status.State);
        Assert.False(status.IsActive);
        Assert.Equal((ushort)256, status.SampleCount);
        Assert.Equal((ushort)1500, status.TargetRpm);
        Assert.Equal((short)-300, status.DeltaE4);
        Assert.Equal((ushort)2000, status.SettleMs);
        Assert.Equal(6.0, status.SamplePeriodMs);
        Assert.Equal((byte)16, status.PreSamples);
        Assert.Equal(StepResponseOptions.StopAtEnd, status.Options);
        Assert.Equal(35.0, status.U0Percent);
        Assert.Equal(32.0, status.U1Percent);
        Assert.Equal(12.05, status.BusVoltsBefore, 6);
        Assert.Equal(123.4, status.BusCurrentMaBefore, 6);
        Assert.Equal(-0.5, status.BusCurrentMaAfter, 6);
        Assert.Equal(9_876u, status.ElapsedMs);
        Assert.Equal(-6.0, status.SampleTimeMs(14));
        Assert.Equal(0.0, status.SampleTimeMs(15));
        Assert.Equal(6.0, status.SampleTimeMs(16));
    }

    [Fact]
    public void DecodeStatusRejectsWrongLength()
    {
        byte[] raw = EscProtocol.BuildFrame(
            7, CommOpcode.StepResponse, (byte)StepResponseCommand.GetStatus, new byte[30], CommFrameType.Response, CommStatus.Ok);

        Assert.Throws<EscProtocolException>(() => EscProtocol.DecodeStepResponseStatus(EscProtocol.Parse(raw)));
    }

    [Fact]
    public void DecodeSamplesReadsBatch()
    {
        byte[] payload = [0x18, 0x00, 0x02, 0xDC, 0x05, 0xE8, 0x03];
        byte[] raw = EscProtocol.BuildFrame(
            7, CommOpcode.StepResponse, (byte)StepResponseCommand.GetSamples, payload, CommFrameType.Response, CommStatus.Ok);

        StepResponseSampleBatch batch = EscProtocol.DecodeStepResponseSamples(EscProtocol.Parse(raw));

        Assert.Equal((ushort)24, batch.FirstIndex);
        Assert.Equal([(ushort)1500, (ushort)1000], batch.Rpm);
    }

    [Fact]
    public void DecodeSamplesRejectsCountMismatch()
    {
        byte[] payload = [0x00, 0x00, 0x03, 0xDC, 0x05];
        byte[] raw = EscProtocol.BuildFrame(
            7, CommOpcode.StepResponse, (byte)StepResponseCommand.GetSamples, payload, CommFrameType.Response, CommStatus.Ok);

        Assert.Throws<EscProtocolException>(() => EscProtocol.DecodeStepResponseSamples(EscProtocol.Parse(raw)));
    }

    [Fact]
    public void FitRecoversFirstOrderPlusDeadTime()
    {
        const double period = 4.0;
        StepSample[] samples = Synthetic(period, pre: 16, count: 256, omega0: 1500, delta: 600, tauMs: 120, thetaMs: 8, noise: 0);

        StepResponseFit? fit = StepResponseAnalysis.Fit(samples, 0.05, period);

        Assert.NotNull(fit);
        Assert.Equal(1500, fit.Omega0Rpm, 0);
        Assert.Equal(600, fit.DeltaRpm, 0);
        Assert.InRange(fit.TauMs, 119, 121);
        Assert.InRange(fit.DeadTimeMs, 7, 9);
        Assert.Equal(12_000, fit.GainRpmPerUnitDuty, 0);
        Assert.Equal(6.0, fit.GainRpmPerCount, 3);
        Assert.NotNull(fit.Tau63Ms);
        Assert.InRange(fit.Tau63Ms!.Value, 120, 136);
    }

    [Fact]
    public void FitToleratesNoiseAndNegativeSteps()
    {
        const double period = 2.0;
        StepSample[] samples = Synthetic(period, pre: 32, count: 256, omega0: 2500, delta: -400, tauMs: 80, thetaMs: 0, noise: 15);

        StepResponseFit? fit = StepResponseAnalysis.Fit(samples, -0.04, period, fitDeadTime: false);

        Assert.NotNull(fit);
        Assert.InRange(fit.TauMs, 70, 90);
        Assert.InRange(fit.DeltaRpm, -420, -380);
        Assert.Equal(0, fit.DeadTimeMs);
        Assert.True(fit.GainRpmPerUnitDuty > 0);
    }

    [Fact]
    public void FitReturnsNullWithoutEnoughData()
    {
        StepSample[] samples = [new(-2, 1000), new(0, 1000), new(2, 1010)];
        Assert.Null(StepResponseAnalysis.Fit(samples, 0.05, 2));
        Assert.Null(StepResponseAnalysis.Fit(Synthetic(2, 4, 64, 1000, 100, 20, 0, 0), 0, 2));
    }

    [Fact]
    public void MechanicsAndPiFollowTheVoltageDrivenModel()
    {
        // Plant: J = 2e-5 kg*m2, kt = ke = 0.02, R = 1 ohm, B = 1e-5, Vbus = 12 V.
        const double j = 2e-5, kt = 0.02, ke = 0.02, r = 1.0, b = 1e-5, v = 12.0;
        double bTotal = b + kt * ke / r;
        double tauMs = j / bTotal * 1000.0;
        double gainRadPerUnit = kt * v / (r * bTotal);
        double gainRpmPerUnit = gainRadPerUnit * 60.0 / (2.0 * Math.PI);
        var fit = new StepResponseFit(1000, gainRpmPerUnit * 0.05, tauMs, 0, 0, null, 0.05);

        MechanicalEstimate? mech = StepResponseAnalysis.EstimateMechanics(fit, new MotorConstants(kt, ke, r), v);
        PiSuggestion? pi = StepResponseAnalysis.SuggestPi(fit, tauMs / 2);

        Assert.NotNull(mech);
        Assert.Equal(j, mech.InertiaKgM2, 9);
        Assert.Equal(bTotal, mech.TotalDampingNmsPerRad, 9);
        Assert.Equal(b, mech.MechanicalDampingNmsPerRad, 9);
        Assert.NotNull(pi);
        double gainCount = gainRpmPerUnit / 2000.0;
        Assert.Equal(2.0 / gainCount, pi.Kp, 6);
        Assert.Equal(1.0 / (gainCount * tauMs / 2000.0), pi.Ki, 6);
        Assert.Null(StepResponseAnalysis.EstimateMechanics(fit, new MotorConstants(kt, ke, 0), v));
    }

    [Fact]
    public void BuildSamplesPlacesTheStepAfterThePreSamples()
    {
        var status = new StepResponseStatus(
            StepResponseState.Done, StepResponseAbortReason.None, 4, 256, 1500, 500, 0, 5, 2,
            StepResponseOptions.None, 3000, 3500, 12000, 12000, 100, 150, 1000);

        IReadOnlyList<StepSample> samples = StepResponseAnalysis.BuildSamples(status, [10, 11, 12, 13]);

        Assert.Equal([-10.0, 0.0, 10.0, 20.0], samples.Select(s => s.TimeMs));
        Assert.Equal([10.0, 11.0, 12.0, 13.0], samples.Select(s => s.Rpm));
    }

    [Fact]
    public void StepResponsePageDrivesTheTestThroughTheBridge()
    {
        string markup = File.ReadAllText(
            Path.Combine(AppContext.BaseDirectory, "TestAssets", "StepResponse.razor"));
        string layout = File.ReadAllText(
            Path.Combine(AppContext.BaseDirectory, "TestAssets", "MainLayout.razor"));

        Assert.Contains("@page \"/escalon\"", markup, StringComparison.Ordinal);
        Assert.Contains("Bridge.StartStepResponseAsync", markup, StringComparison.Ordinal);
        Assert.Contains("Bridge.AbortStepResponseAsync", markup, StringComparison.Ordinal);
        Assert.DoesNotContain("HidSharpEscTransport", markup, StringComparison.Ordinal);
        Assert.Contains("href=\"/escalon\"", layout, StringComparison.Ordinal);
    }

    private static StepSample[] Synthetic(
        double period, int pre, int count, double omega0, double delta, double tauMs, double thetaMs, double noise)
    {
        var random = new Random(1234);
        var samples = new StepSample[count];
        for (int i = 0; i < count; i++)
        {
            double t = (i + 1 - pre) * period;
            double y = t < thetaMs ? omega0 : omega0 + delta * (1 - Math.Exp(-(t - thetaMs) / tauMs));
            samples[i] = new StepSample(t, Math.Round(y + (random.NextDouble() * 2 - 1) * noise));
        }
        return samples;
    }
}
