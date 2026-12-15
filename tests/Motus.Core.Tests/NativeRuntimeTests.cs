using Motus.Native;
using Motus.OMPL.Native;
using System.Runtime.Loader;

namespace Motus.Core.Tests;

public class NativeRuntimeTests
{
    private static bool ExpectFullNative =>
        string.Equals(Environment.GetEnvironmentVariable("MOTUS_NATIVE_FULL"), "1", StringComparison.Ordinal);

    private static bool ExpectStub =>
        string.Equals(Environment.GetEnvironmentVariable("MOTUS_NATIVE_STUB"), "1", StringComparison.Ordinal);

    [Fact]
    public void NativeLibrary_LoadsFromPackageLayout()
    {
        // A managed-only checkout can omit the native build. Both CI profiles must load it.
        if (!ExpectFullNative && !ExpectStub) return;
        Assert.False(ExpectFullNative && ExpectStub, "Select either MOTUS_NATIVE_FULL or MOTUS_NATIVE_STUB.");
        Assert.True(NativeBindings.LibraryLoaded,
            $"Could not load motus_native for {System.Runtime.InteropServices.RuntimeInformation.RuntimeIdentifier} from the test output.");
        // The managed availability helpers return false for missing symbols, just like a working stub.
        Assert.Equal(ExpectFullNative ? 1 : 0, NativeBindings.motus_ompl_is_available());
        Assert.Equal(ExpectFullNative ? 1 : 0, NativeBindings.motus_fcl_is_available());
    }

    [Fact]
    public async Task ConcurrentFirstQueries_SeeTheLoadedLibrary()
    {
        if (!NativeBindings.LibraryLoaded) return;

        // Get fresh resolver state even when earlier tests have used the default assembly.
        var context = new AssemblyLoadContext("native-first-use", isCollectible: true);
        try
        {
            var bindings = context.LoadFromAssemblyPath(typeof(NativeBindings).Assembly.Location)
                .GetType(typeof(NativeBindings).FullName!, throwOnError: true)!;
            var loaded = bindings.GetProperty(nameof(NativeBindings.LibraryLoaded))!
                .GetMethod!.CreateDelegate<Func<bool>>();
            const int workers = 8;
            using var start = new Barrier(workers);
            var queries = Enumerable.Range(0, workers).Select(_ => Task.Factory.StartNew(() =>
            {
                Assert.True(start.SignalAndWait(TimeSpan.FromSeconds(15)), "Native query workers did not start.");
                return loaded();
            }, CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default)).ToArray();
            Assert.All(await Task.WhenAll(queries), value => Assert.True(value));
        }
        finally
        {
            context.Unload();
        }
    }

    [Fact]
    public void NativeAvailability_MatchesBuildProfile()
    {
        var ompl = NativeBindings.OmplIsAvailable();
        var fcl = NativeBindings.FclIsAvailable();
        if (ExpectFullNative)
        {
            Assert.True(ompl, $"OMPL unavailable: {NativeBindings.LastError()}");
            Assert.True(fcl, $"FCL unavailable: {NativeBindings.LastError()}");
            Assert.True(NativeOmpl.IsAvailable);
        }
        else
        {
            Assert.False(ompl);
            Assert.False(fcl);
        }
    }
}
