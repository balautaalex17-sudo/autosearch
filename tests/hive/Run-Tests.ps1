param([string]$JavaHome='C:\Program Files\Android\Android Studio\jbr')
$ErrorActionPreference='Stop'
$taskRoot=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$output=Join-Path $taskRoot 'build\hive-tests'
$sdk=Join-Path $taskRoot 'build\hive-sdk12'
New-Item -ItemType Directory -Path $output,$sdk -Force | Out-Null
Add-Type -AssemblyName System.IO.Compression.FileSystem
foreach($artifact in @('RobotCore','Hardware')) {
    $cache=Join-Path $env:USERPROFILE ('.gradle\caches\modules-2\files-2.1\org.firstinspires.ftc\'+$artifact+'\12.0.0')
    $aar=Get-ChildItem -LiteralPath $cache -Recurse -Filter '*.aar' | Select-Object -First 1
    if($null -eq $aar){throw 'FTC12 cache missing; run Android assembleDebug first.'}
    $zip=[IO.Compression.ZipFile]::OpenRead($aar.FullName)
    try{[IO.Compression.ZipFileExtensions]::ExtractToFile($zip.GetEntry('classes.jar'),(Join-Path $sdk ($artifact+'-12.0.0.jar')),$true)}finally{$zip.Dispose()}
}
$pedroCache=Join-Path $env:USERPROFILE '.gradle\caches\modules-2\files-2.1\com.pedropathing\core\2.1.1'
$pedro=Get-ChildItem -LiteralPath $pedroCache -Recurse -Filter 'core-2.1.1.jar' | Select-Object -First 1
if($null -eq $pedro){throw 'Pedro 2.1.1 cache missing; run Android assembleDebug first.'}
$json=Join-Path $sdk 'json-20240303.jar'
if(-not (Test-Path -LiteralPath $json)) {
    Invoke-WebRequest -Uri 'https://repo.maven.apache.org/maven2/org/json/json/20240303/json-20240303.jar' -OutFile $json
}
$android=Join-Path $env:LOCALAPPDATA 'Android\Sdk\platforms\android-35\android.jar'
$classpath="$sdk\RobotCore-12.0.0.jar;$sdk\Hardware-12.0.0.jar;$json;$android;$($pedro.FullName)"
$source=Join-Path $taskRoot 'TeamCode\src\main\java\org\firstinspires\ftc\teamcode\hive'
$sources=@(Get-ChildItem -LiteralPath $source -Filter '*.java' | ForEach-Object FullName)
$sources+=@(Get-ChildItem -LiteralPath (Join-Path $source 'wrapper') -Filter '*.java' | ForEach-Object FullName)
$sources+=@(Join-Path $source 'robot\RobotCalibration.java')
$sources+=@(Get-ChildItem -LiteralPath $PSScriptRoot -Filter '*.java' | ForEach-Object FullName)
& (Join-Path $JavaHome 'bin\javac.exe') --release 8 -cp $classpath -d $output @sources
if($LASTEXITCODE -ne 0){throw 'Hive fixture compilation failed.'}
foreach($test in @('org.firstinspires.ftc.teamcode.hive.tests.IntegrationSafetyTest','org.firstinspires.ftc.teamcode.hive.tests.CameraFollowTest','org.firstinspires.ftc.teamcode.hive.tests.CandidateStopTest','org.firstinspires.ftc.teamcode.hive.tests.RunTimelineTest','org.firstinspires.ftc.teamcode.hive.tests.DiagnosticsTest','com.qualcomm.robotcore.eventloop.opmode.StoppedTelemetryTest','org.firstinspires.ftc.teamcode.hive.tests.AllTests','org.firstinspires.ftc.teamcode.hive.wrapper.WrapperLogicTest')) {
    & (Join-Path $JavaHome 'bin\java.exe') -cp "$output;$classpath" $test 2>&1 | ForEach-Object {Write-Output $_.ToString()}
    if($LASTEXITCODE -ne 0){throw "Hive fixture failed: $test"}
}
$driveOutput=Join-Path $output 'full-auto-test'
& (Join-Path $JavaHome 'bin\java.exe') -cp "$output;$classpath" org.firstinspires.ftc.teamcode.hive.tests.CoordinateTrackingTest
if($LASTEXITCODE -ne 0){throw 'Coordinate tracking replay failed.'}
New-Item -ItemType Directory -Path $driveOutput -Force | Out-Null
$driveSources=@(Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'drive-fixtures') -Filter '*.java' | ForEach-Object FullName)
$driveSources+=@(Join-Path $source 'robot\HiveAuto.java')
$driveSources+=@(Join-Path $source 'robot\HiveRobot.java')
$driveSources+=@(Join-Path (Split-Path $source) 'Hardware\DrivetrainHardware.java')
& (Join-Path $JavaHome 'bin\javac.exe') --release 8 -cp "$output;$classpath" -d $driveOutput @driveSources
if($LASTEXITCODE -ne 0){throw 'Full Hive Auto fixture compilation failed.'}
& (Join-Path $JavaHome 'bin\java.exe') -cp "$driveOutput;$output;$classpath" HiveAutoBehaviorTest 2>&1 | ForEach-Object {Write-Output $_.ToString()}
if($LASTEXITCODE -ne 0){throw 'Full Hive Auto fixture failed.'}
& (Join-Path $JavaHome 'bin\java.exe') -cp "$driveOutput;$output;$classpath" DrivetrainReferenceTest 2>&1 | ForEach-Object {Write-Output $_.ToString()}
if($LASTEXITCODE -ne 0){throw 'DECODE direction and photographed-target replay failed.'}
Write-Host 'Hive tests passed using real SDK12/Pedro libraries and disposable camera/motor fixtures. No robot connection.'
