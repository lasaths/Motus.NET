using Motus.Core;
using Motus.Geometry;

namespace Motus.Core.Tests;

public sealed class MixedAttachedContactTests
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void AttachedSphereMeshContactIsInvariantUnderCommonBaseTranslation(bool spherePayload)
    {
        static CollisionObject Triangle(string name) => CollisionObject.Mesh(name, Frame.Identity,
            [new double[] { 0, -.2, -.2 }, new double[] { 0, .2, -.2 }, new double[] { 0, 0, .2 }], [0, 1, 2]);
        static CollisionObject Sphere(string name) => CollisionObject.Sphere(name, Frame.Identity, .15);

        // Joint two slides the payload along X relative to the first link, independent of base pose.
        var chain = new SerialJointChain(
        [
            new(0, 0, 0, 0, 0, 0, 1, 0, 0, Motion: JointMotionType.Prismatic),
            new(0, 0, 0, 0, 0, 0, 1, 0, 0, Motion: JointMotionType.Prismatic)
        ]);
        var preset = new RobotPreset { AxisCount = 2, JointLimits = [JointLimit.Meters(-2, 2), JointLimit.Meters(-2, 2)] };
        var link = spherePayload ? Triangle("link-shape") : Sphere("link-shape");
        var payload = spherePayload ? Sphere("payload") : Triangle("payload");
        var robot = new RobotModel(preset, new RobotCollisionModel([new(0, "fixed-link", link)]));
        var checker = new RobotMeshCollisionChecker(robot, chain, [new AttachedBody("payload", Frame.Identity, payload)]);
        var overlapping = new JointState([0, 0]);
        var separated = new JointState([0, 1]);
        var empty = new CollisionScene();
        var allowed = new CollisionScene(allowedPairs: [("payload", CollisionBodies.RobotLink(0))]);

        // Reuse the checker across base and joint changes. At contact the sphere penetrates the
        // triangle interior; this is not a tangency or a threshold comparison.
        foreach (var x in new[] { 0.0, 2.0, -2.0, 0.0 })
        {
            checker.SetBase(new BaseFrame(new Frame(x, 0, 0)));
            Assert.True(checker.IsCollisionFree(separated, empty));
            Assert.Empty(checker.FindContacts(separated, empty));
            var contact = Assert.Single(checker.FindContacts(overlapping, empty));
            Assert.Equal(CollisionContactKind.Attached, contact.Kind);
            Assert.Equal("payload", contact.BodyA);
            Assert.Equal("link-shape", contact.BodyB);
            Assert.Equal("fixed-link", contact.LinkB);
            Assert.False(checker.IsCollisionFree(overlapping, empty));
            Assert.True(checker.IsCollisionFree(overlapping, allowed));
            Assert.Empty(checker.FindContacts(overlapping, allowed));
        }
    }
}
