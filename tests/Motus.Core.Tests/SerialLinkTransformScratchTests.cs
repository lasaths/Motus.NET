using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

public sealed class SerialLinkTransformScratchTests
{
    [Fact]
    public void LinkMatricesMatchAllocatingOracleWithSharedSolverAndPrivateOutputs()
    {
        var chain = new SerialJointChain(
        [
            new(0.1, -0.02, 0.3, 0.5, 0, -0.3, 2, 0, 0, 0.1),
            new(-0.2, 0, 0.6, 0.1, -0.2, 0.15, 0, 3, -1, -0.2, Motion: JointMotionType.Prismatic),
            new(0, 0.02, 0.06, 0, -0.2, 0.35, 0, 0, 0, 0)
        ]);
        var solver = new SerialForwardKinematics(chain);
        Parallel.For(0, 4, worker =>
        {
            var random = new Random(11 + worker);
            var mats = new[] { new double[16], new double[16], new double[16], Enumerable.Repeat(123.0, 16).ToArray() };
            for (var n = 0; n < 128; n++)
            {
                var qs = Enumerable.Range(0, 3).Select(_ => random.NextDouble() * 2 - 1).ToArray();
                var expected = Transforms.Identity();
                solver.ComputeLinkTransformsInto(qs, mats);
                for (var i = 0; i < chain.Joints.Length; i++)
                {
                    var j = chain.Joints[i];
                    var origin = Transforms.FromRpy(j.OriginX, j.OriginY, j.OriginZ, j.Roll, j.Pitch, j.Yaw);
                    var motion = j.Motion == JointMotionType.Prismatic
                        ? Transforms.FromPrismatic(j.AxisX, j.AxisY, j.AxisZ, qs[i] + j.ThetaOffset)
                        : Transforms.FromAxisAngle(j.AxisX, j.AxisY, j.AxisZ, qs[i] + j.ThetaOffset);
                    expected = Transforms.Multiply(expected, Transforms.Multiply(origin, motion));
                    Assert.Equal(expected.Select(BitConverter.DoubleToInt64Bits), mats[i].Select(BitConverter.DoubleToInt64Bits));
                }
                Assert.All(mats[^1], x => Assert.Equal(123.0, x));
            }
        });
    }
}
