using Esc.Stirrer;

namespace Esc.Tests;

public sealed class StirEngineTests
{
    private readonly FakeTime _time = new();
    private readonly SimulatedStirrerDrive _drive;
    private readonly StirEngine _engine;

    public StirEngineTests()
    {
        _drive = new SimulatedStirrerDrive(_time);
        _engine = new StirEngine(_drive, _time);
    }

    [Fact]
    public async Task TimerStartsOnceTheMotorIsUpAndStopsItAtTheEnd()
    {
        Assert.Null(await _engine.StartAsync(StirProgram.Basic(1000, TimeSpan.FromSeconds(10))));
        await RunAsync(2.9);
        Assert.Equal(StirPhase.Starting, _engine.State.Phase);
        Assert.Equal(TimeSpan.FromSeconds(10), _engine.State.Remaining);

        await RunAsync(5.1);
        Assert.Equal(StirPhase.Stirring, _engine.State.Phase);
        Assert.Equal(5, _engine.State.Remaining!.Value.TotalSeconds, 0.2);

        await RunAsync(6);
        Assert.Equal(StirPhase.Idle, _engine.State.Phase);
        Assert.Equal(StirOutcome.Completed, _engine.State.Outcome);
        Assert.Equal(["start 1000 Forward", "stop"], _drive.Commands);
    }

    [Fact]
    public async Task WithoutTimerItRunsUntilTheUserStops()
    {
        await _engine.StartAsync(StirProgram.Basic(1000, null));
        await RunAsync(3600, 1);
        Assert.Equal(StirPhase.Stirring, _engine.State.Phase);
        Assert.Null(_engine.State.Remaining);

        await _engine.StopAsync();
        Assert.Equal(StirOutcome.StoppedByUser, _engine.State.Outcome);
        Assert.Equal(MotorActivity.Stopped, _drive.Status.Activity);
    }

    [Fact]
    public async Task LevelChangesWhileStirringWithoutRestarting()
    {
        await _engine.StartAsync(StirProgram.Basic(500, TimeSpan.FromMinutes(1)));
        await RunAsync(5);
        Assert.Null(await _engine.ChangeSpeedAsync(1600));
        await RunAsync(1);
        Assert.Equal(["start 500 Forward", "speed 1600"], _drive.Commands);
    }

    [Fact]
    public async Task StaircaseRunsEveryStepInEveryCycleAndFinishesOnTime()
    {
        StirProgram program = StirProgram.Staircase(
            [(500, TimeSpan.FromSeconds(5)), (1000, TimeSpan.FromSeconds(10))], cycles: 2);
        await _engine.StartAsync(program);
        await RunAsync(3.1);
        Assert.Equal(30, _engine.State.Remaining!.Value.TotalSeconds, 0.2);

        await RunAsync(7);
        Assert.Equal(1, _engine.State.SegmentIndex);
        Assert.Equal(23, _engine.State.Remaining!.Value.TotalSeconds, 0.3);

        await RunAsync(22);
        Assert.Equal(StirPhase.Stirring, _engine.State.Phase);
        await RunAsync(2);
        Assert.Equal(StirOutcome.Completed, _engine.State.Outcome);
        Assert.Equal(["start 500 Forward", "speed 1000", "speed 500", "speed 1000", "stop"], _drive.Commands);
    }

    [Fact]
    public async Task MixedDirectionStaircaseBrakesAndReversesBetweenSteps()
    {
        StirProgram program = StirProgram.Profile(
            [new StirSegment(600, TimeSpan.FromSeconds(5), Rotation.Forward), new StirSegment(900, TimeSpan.FromSeconds(5), Rotation.Reverse)],
            cycles: 1);
        Assert.Null(await _engine.StartAsync(program));
        await RunAsync(8.5);
        Assert.Equal(StirPhase.ReversePause, _engine.State.Phase);

        await RunAsync(2.5);
        Assert.Equal(Rotation.Reverse, _engine.State.Rotation);

        await RunAsync(10);
        Assert.Equal(StirOutcome.Completed, _engine.State.Outcome);
        Assert.Equal(["start 600 Forward", "stop", "start 900 Reverse", "stop"], _drive.Commands);
    }

    [Fact]
    public async Task AlternatingStopsAndWaitsBeforeReversing()
    {
        StirProgram program = StirProgram.Alternating(
            800, TimeSpan.FromSeconds(10), TimeSpan.FromSeconds(10), TimeSpan.FromSeconds(3), TimeSpan.FromMinutes(1));
        await _engine.StartAsync(program);
        await RunAsync(13.5);
        Assert.Equal(StirPhase.ReversePause, _engine.State.Phase);
        Assert.Equal(MotorActivity.Stopped, _drive.Status.Activity);

        await RunAsync(2);
        Assert.Equal(StirPhase.ReversePause, _engine.State.Phase);
        await RunAsync(2);
        Assert.Equal(Rotation.Reverse, _engine.State.Rotation);

        await RunAsync(60);
        Assert.Equal(StirOutcome.Completed, _engine.State.Outcome);
        Assert.Equal(
            // The time limit falls in a reversal pause, where the motor is already off: hence the last, redundant stop.
            ["start 800 Forward", "stop", "start 800 Reverse", "stop", "start 800 Forward", "stop", "start 800 Reverse", "stop", "stop"],
            _drive.Commands);
    }

    [Fact]
    public async Task PauseStopsTheMotorAndFreezesTheTimer()
    {
        await _engine.StartAsync(StirProgram.Basic(1000, TimeSpan.FromSeconds(20)));
        await RunAsync(8);
        await _engine.PauseAsync();
        TimeSpan remaining = _engine.State.Remaining!.Value;
        Assert.Equal(15, remaining.TotalSeconds, 0.2);
        Assert.Equal(MotorActivity.Stopped, _drive.Status.Activity);

        await RunAsync(60);
        Assert.Equal(StirPhase.Paused, _engine.State.Phase);
        Assert.Equal(remaining, _engine.State.Remaining);

        Assert.Null(await _engine.ResumeAsync());
        await RunAsync(2.5);
        Assert.Equal(StirPhase.Starting, _engine.State.Phase);
        Assert.Equal(remaining, _engine.State.Remaining);

        await RunAsync(14);
        Assert.Equal(StirPhase.Stirring, _engine.State.Phase);
        await RunAsync(3);
        Assert.Equal(StirOutcome.Completed, _engine.State.Outcome);
        Assert.Equal(["start 1000 Forward", "stop", "start 1000 Forward", "stop"], _drive.Commands);
    }

    [Fact]
    public async Task PausedStaircaseContinuesInTheSameStep()
    {
        await _engine.StartAsync(StirProgram.Staircase(
            [(500, TimeSpan.FromSeconds(5)), (1000, TimeSpan.FromSeconds(10))], cycles: 1));
        await RunAsync(10);
        await _engine.PauseAsync();
        await _engine.ResumeAsync();
        await RunAsync(6);
        Assert.Equal(1, _engine.State.SegmentIndex);
        Assert.Equal("start 1000 Forward", _drive.Commands[^1]);
        await RunAsync(8);
        Assert.Equal(StirOutcome.Completed, _engine.State.Outcome);
    }

    [Fact]
    public async Task ResumingWaitsForTheRotorToCoastDown()
    {
        await _engine.StartAsync(StirProgram.Basic(1000, null));
        await RunAsync(5);
        await _engine.PauseAsync();
        await _engine.ResumeAsync();
        await RunAsync(1.5);
        Assert.Equal("stop", _drive.Commands[^1]);
        await RunAsync(1);
        Assert.Equal("start 1000 Forward", _drive.Commands[^1]);
    }

    [Fact]
    public async Task PauseSurvivesALostLinkAndAllowsALowerSpeed()
    {
        await _engine.StartAsync(StirProgram.Basic(2000, TimeSpan.FromMinutes(1)));
        await RunAsync(5);
        await _engine.PauseAsync();
        _drive.LinkUp = false;
        await RunAsync(5);
        Assert.Equal(StirPhase.Paused, _engine.State.Phase);
        Assert.NotNull(await _engine.ResumeAsync());

        _drive.LinkUp = true;
        Assert.Null(await _engine.ChangeSpeedAsync(850));
        Assert.Null(await _engine.ResumeAsync());
        await RunAsync(1);
        Assert.Equal("start 850 Forward", _drive.Commands[^1]);
    }

    [Fact]
    public async Task StopEndsAPausedProgram()
    {
        await _engine.StartAsync(StirProgram.Basic(1000, null));
        await RunAsync(5);
        await _engine.PauseAsync();
        await _engine.StopAsync();
        Assert.Equal(StirPhase.Idle, _engine.State.Phase);
        Assert.Equal(StirOutcome.StoppedByUser, _engine.State.Outcome);
    }

    [Fact]
    public async Task AlternatingIsRefusedWhenTheHardwareCannotReverse()
    {
        _drive.SupportsReverse = false;
        string? error = await _engine.StartAsync(StirProgram.Alternating(
            800, TimeSpan.FromSeconds(10), TimeSpan.FromSeconds(10), TimeSpan.FromSeconds(3), null));
        Assert.NotNull(error);
        Assert.Empty(_drive.Commands);
    }

    [Fact]
    public async Task LostLinkEndsTheRunAndTheStopIsSentOnReconnection()
    {
        await _engine.StartAsync(StirProgram.Basic(1000, TimeSpan.FromMinutes(5)));
        await RunAsync(5);
        _drive.LinkUp = false;
        await RunAsync(5);
        Assert.Equal(StirPhase.Stopping, _engine.State.Phase);
        Assert.NotNull(await _engine.StartAsync(StirProgram.Basic(1000, null)));
        Assert.DoesNotContain("stop", _drive.Commands);

        _drive.LinkUp = true;
        await RunAsync(1);
        Assert.Equal("stop", _drive.Commands[^1]);
        Assert.Equal(StirPhase.Idle, _engine.State.Phase);
        Assert.Equal(StirOutcome.Fault, _engine.State.Outcome);
    }

    [Fact]
    public async Task UnexpectedStopIsReportedAsAFault()
    {
        await _engine.StartAsync(StirProgram.Basic(1000, TimeSpan.FromMinutes(5)));
        await RunAsync(5);
        await _drive.StopAsync();
        await RunAsync(3);
        Assert.Equal(StirPhase.Idle, _engine.State.Phase);
        Assert.Equal(StirOutcome.Fault, _engine.State.Outcome);
    }

    [Fact]
    public async Task LiquidLimitCapsTheSpeed()
    {
        await _engine.StartAsync(StirProgram.Basic(2000, null, maxRpm: 900));
        Assert.Equal("start 900 Forward", _drive.Commands[0]);
        Assert.Equal(900, _engine.State.TargetRpm);
    }

    [Fact]
    public void InvalidProgramsAreRefused()
    {
        DriveStatus drive = _drive.Status;
        Assert.NotNull(StirProgram.Staircase([], 1).Validate(drive));
        Assert.NotNull(StirProgram.Staircase([(1000, TimeSpan.Zero)], 1).Validate(drive));
        Assert.NotNull(StirProgram.Basic(100, null).Validate(drive));
        Assert.NotNull(StirProgram.Basic(1000, TimeSpan.Zero).Validate(drive));
        Assert.NotNull(StirProgram.Alternating(
            800, TimeSpan.FromSeconds(1), TimeSpan.FromSeconds(1), TimeSpan.FromSeconds(1), null).Validate(drive));
        Assert.Null(StirProgram.Basic(1000, null).Validate(drive));
    }

    [Fact]
    public void SettingsSurviveARoundTripAndABrokenFileGivesTheDefaults()
    {
        string path = Path.Combine(Path.GetTempPath(), $"agitador-{Guid.NewGuid():N}", "settings.json");
        try
        {
            Assert.Equal(5, StirrerSettings.Load(path).LevelRpm.Count);
            (new StirrerSettings { Level = 4, Steps = [new(700, 90)], Liquid = null }).Save(path);
            StirrerSettings loaded = StirrerSettings.Load(path);
            Assert.Equal(4, loaded.Level);
            Assert.Equal(new StaircaseStep(700, 90), Assert.Single(loaded.Steps));
            Assert.Null(loaded.Liquid);

            File.WriteAllText(path, "{ not json");
            Assert.Equal(2, StirrerSettings.Load(path).Level);
        }
        finally
        {
            Directory.Delete(Path.GetDirectoryName(path)!, recursive: true);
        }
    }

    private async Task RunAsync(double seconds, double step = 0.1)
    {
        int ticks = (int)Math.Round(seconds / step);
        for (int i = 0; i < ticks; i++)
        {
            _time.Advance(TimeSpan.FromSeconds(step));
            await _engine.TickAsync();
        }
    }

    private sealed class FakeTime : TimeProvider
    {
        private long _ticks = TimeSpan.TicksPerDay;
        public override long TimestampFrequency => TimeSpan.TicksPerSecond;
        public override long GetTimestamp() => _ticks;
        public void Advance(TimeSpan time) => _ticks += time.Ticks;
    }
}
