#requires -Version 7.4
param([Parameter(Mandatory)][string]$BambinoTestOutput)
$ErrorActionPreference = 'Stop'
$directory = (Resolve-Path -LiteralPath $BambinoTestOutput).Path
foreach ($name in 'Core','Geometry','Construction','Presets','Bambino') {
    [void][Reflection.Assembly]::LoadFrom((Join-Path $directory "Motus.$name.dll"))
}
$urdf = Join-Path $directory 'robot/handler9.urdf'
$kinematics = [Motus.Bambino.Handler9Kinematics]::new([Motus.Presets.UrdfRobotLoader]::LoadTree($urdf))
$fast = [Motus.Bambino.Handler9Collision]::new($kinematics.Tree,$urdf,$null)
$exact = [Motus.Bambino.Handler9Collision]::new($kinematics.Tree,$urdf,$null)
$exact.GetType().GetProperty('ExactOnly',[Reflection.BindingFlags]'Instance,NonPublic').SetValue($exact,$true)
$q = [double[]]::new($kinematics.Tree.DriverCount)
$slide = $kinematics.Slot('main_clamp_blue_slide')
$z = $kinematics.ClampFrame($q, 'handler_1_clamp')[11]
$distant = [Motus.Bambino.Handler9Collision]::Cane([double[]](3,0,.3), [double[]](0,1,0), 1.2)
$near = [Motus.Bambino.Handler9Collision]::Cane([double[]](1.3,0,$z), [double[]](1,0,0), 2.6)
$touch = [string[]]@()
foreach ($mode in 'fixed','moving') {
    foreach ($scene in 'distant','near') {
        $rod = if ($scene -eq 'near') { $near } else { $distant }
        $reference = @{}
        foreach ($engine in 'exact','optimized') {
            $checker = if ($engine -eq 'exact') { $exact } else { $fast }
            $times = @()
            $bytes = 0
            for ($i = 0; $i -lt 55; $i++) {
                $q[$slide] = if ($mode -eq 'moving') { ($i % 10)*.001 } else { 0 }
                $hit = $null
                $timer = [Diagnostics.Stopwatch]::new()
                $start = [GC]::GetAllocatedBytesForCurrentThread()
                $timer.Start()
                $ok = $checker.IsSelfCollisionFree($q,[ref]$hit,$rod,$touch)
                $timer.Stop()
                $allocated = [GC]::GetAllocatedBytesForCurrentThread() - $start
                if ($engine -eq 'exact') { $reference[$i] = "$ok/$hit" }
                elseif ($reference[$i] -cne "$ok/$hit") { throw "Verdict or hit changed at $mode $scene $i" }
                if ($i -eq 0) { $first = $timer.Elapsed.TotalMilliseconds }
                if ($i -ge 5) { $times += $timer.Elapsed.TotalMilliseconds; $bytes += $allocated }
            }
            $times = $times | Sort-Object
            [pscustomobject]@{
                Mode=$mode; Scene=$scene; Engine=$engine; FirstMs=$first
                MedianMs=($times[24]+$times[25])/2; P95Ms=$times[47]; BytesPerCall=$bytes/50
            }
        }
    }
}
