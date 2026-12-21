<p align="center">
  <picture>
    <source srcset="../../resources/branding/motus-readme-badge.svg">
    <img src="https://raw.githubusercontent.com/lasaths/Motus.NET/master/resources/branding/motus-readme-badge.svg" width="112" height="112" alt="Motus logo">
  </picture>
</p>

# Motus.Core

Motus.Core is a standalone .NET 8 library for robot models, joint states, trajectory
planning contracts, validation, and JSON/CSV export. It also includes a deterministic
joint-space interpolation planner. The package does not require Rhino, native
planners, or a connection to a robot.

## Install

In a .NET 8 project:

```bash
dotnet add package Motus.Core
```

Starting from scratch? Run `dotnet new console -n MotusQuickstart -f net8.0`,
change into `MotusQuickstart`, and run the install command above.

## Plan and export a joint move

Replace `Program.cs` with this example. It uses a synthetic two-joint model, so
you only need the Core package. Both axes are revolute; positions are in radians.

```csharp
using System;
using System.IO;
using Motus.Core;

var robot = new RobotPreset
{
    ModelName = "Two-joint example",
    AxisCount = 2,
    JointLimits = new[] { JointLimit.Radians(-Math.PI, Math.PI), JointLimit.Radians(-Math.PI, Math.PI) }
}.ToModel();

var request = new PlanningRequest(
    robot,
    new JointState(new[] { 0.0, 0.0 }),
    new JointState(new[] { 0.5, -0.25 }));

var result = new JointLinearPlanner().Plan(request);
if (!result.Success || result.Trajectory is not { } trajectory)
{
    foreach (var error in result.Errors)
        Console.Error.WriteLine(error);
    return 1;
}

File.WriteAllText("trajectory.json", TrajectoryExport.ToJson(trajectory));
Console.WriteLine("Wrote trajectory.json");
return 0;
```

Run `dotnet run`. The example validates joint limits and writes
`trajectory.json` in the working directory. It does **not** check for collisions:
there is no scene or collision checker in this example. Core does not send motion
commands to hardware.

## Where to go next

- [Motus.NET documentation](https://github.com/lasaths/Motus.NET#packages):
  find packages for kinematics, collision checking, sampling planners, and robot presets.
- [Motus.Grasshopper](https://github.com/lasaths/Motus.Grasshopper):
  use Motus from Rhino and Grasshopper.
- [Source](https://github.com/lasaths/Motus.NET) · [Issues](https://github.com/lasaths/Motus.NET/issues) ·
  [MIT license](https://github.com/lasaths/Motus.NET/blob/master/LICENSE).
