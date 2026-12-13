using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

public sealed class TransformKernelTests
{
    [Fact]
    public void MultiplyMatchesScalarAccumulationBitForBit()
    {
        var rng = new Random(487);
        var dest = new double[19];
        double Next(int i) => (i % 23) switch
        {
            0 => -0.0,
            1 => 0.0,
            2 => double.Epsilon,
            _ => Math.ScaleB(2 * rng.NextDouble() - 1, rng.Next(-60, 61))
        };
        for (var i = 0; i < 2048; i++)
        {
            var a = Enumerable.Range(0, 16).Select(j => Next(i + j)).ToArray();
            var b = Enumerable.Range(0, 16).Select(j => Next(i + j + 7)).ToArray();
            var expected = new double[16];
            Scalar(expected, a, b);
            Transforms.MultiplyInto(dest, a, b);
            Assert.Equal(Bits(expected), Bits(dest.Take(16)));
            Assert.Equal(Bits(expected), Bits(Transforms.Multiply(a, b)));
        }
        Assert.All(dest.Skip(16), v => Assert.Equal(0.0, v));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void AliasedBuffersKeepTheExistingScalarBehavior(bool aliasLeft)
    {
        var a = Transforms.FromFrame(new Frame(.2, .4, -1.3, .64, .1, .2, .5));
        var b = Transforms.FromFrame(new Frame(-.1, 1.2, .46, .74, .2, .3, .1));
        var ea = a.ToArray(); var eb = b.ToArray();
        var expected = aliasLeft ? ea : eb;
        var actual = aliasLeft ? a : b;
        Scalar(expected, ea, eb);
        Transforms.MultiplyInto(actual, a, b);
        Assert.Equal(Bits(expected), Bits(actual));
    }

    [Fact]
    public void RigidInverseMatchesReferenceTransposeAndTranslation()
    {
        var rng = new Random(365);
        double R() => rng.NextDouble() * 2 - 1;
        for (var i = 0; i < 1024; i++)
        {
            var m = Transforms.FromFrame(new Frame(R(), R(), R(), R(), R(), R(), R()));
            var expected = new double[16];
            for (var row = 0; row < 3; row++)
            {
                for (var col = 0; col < 3; col++) expected[row * 4 + col] = m[col * 4 + row];
                expected[row * 4 + 3] = -(expected[row * 4] * m[3] + expected[row * 4 + 1] * m[7] + expected[row * 4 + 2] * m[11]);
            }
            expected[15] = 1;
            Assert.Equal(Bits(expected), Bits(Transforms.Inverse(m)));
        }
    }

    private static long[] Bits(IEnumerable<double> m) => m.Select(BitConverter.DoubleToInt64Bits).ToArray();

    private static void Scalar(double[] result, double[] a, double[] b)
    {
        for (var row = 0; row < 4; row++)
        for (var col = 0; col < 4; col++)
        {
            var sum = 0.0;
            for (var k = 0; k < 4; k++) sum += a[row * 4 + k] * b[k * 4 + col];
            result[row * 4 + col] = sum;
        }
    }
}
