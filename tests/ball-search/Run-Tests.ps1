param(
    [string]$JavaHome='C:\Program Files\Android\Android Studio\jbr',
    [string]$PythonExe
)
$ErrorActionPreference='Stop'
& (Join-Path $PSScriptRoot 'Check-Ftc12Reference.ps1')
$taskRoot=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$output=Join-Path $taskRoot 'build\autotest-behavior-tests'
$sdk=Join-Path $taskRoot 'build\ball-search-sdk12'
New-Item -ItemType Directory -Path $output,$sdk -Force | Out-Null
if(-not $PythonExe){$PythonExe=Join-Path $taskRoot 'build\pollen-vision-venv\Scripts\python.exe'}
if(-not (Test-Path -LiteralPath $PythonExe)){throw 'Pass -PythonExe with a Python environment containing OpenCV and NumPy.'}
$movementFixtures=Join-Path $output 'yellow-movement.json'
& $PythonExe (Join-Path $PSScriptRoot 'export_yellow_movement_fixtures.py') $movementFixtures
if($LASTEXITCODE -ne 0){throw 'Python movement fixture generation failed.'}
Add-Type -AssemblyName System.IO.Compression.FileSystem
foreach($artifact in @('RobotCore','Hardware')){
    $cache=Join-Path $env:USERPROFILE ('.gradle\caches\modules-2\files-2.1\org.firstinspires.ftc\'+$artifact+'\12.0.0')
    $aar=Get-ChildItem -LiteralPath $cache -Recurse -Filter '*.aar' | Select-Object -First 1
    if($null -eq $aar){throw 'FTC12 cache missing; run Android assembleDebug first.'}
    $zip=[IO.Compression.ZipFile]::OpenRead($aar.FullName)
    try{[IO.Compression.ZipFileExtensions]::ExtractToFile($zip.GetEntry('classes.jar'),(Join-Path $sdk ($artifact+'-12.0.0.jar')),$true)}finally{$zip.Dispose()}
}
$json=Join-Path $sdk 'json-20240303.jar'
if(-not (Test-Path -LiteralPath $json)){
    Invoke-WebRequest -Uri 'https://repo.maven.apache.org/maven2/org/json/json/20240303/json-20240303.jar' -OutFile $json
}
$android=Join-Path $env:LOCALAPPDATA 'Android\Sdk\platforms\android-35\android.jar'
$classpath="$sdk\RobotCore-12.0.0.jar;$sdk\Hardware-12.0.0.jar;$json;$android"
$reference='C:\Users\cycla\Downloads\FtcRobotController-12.0 (2)\FtcRobotController-12.0\FtcRobotController-12.0\TeamCode\src\main\java\org\firstinspires\ftc\teamcode\Auto\AutoTest.java'
$referenceCopy=Join-Path $output 'ReferenceAutoTest.java'
$referenceCode=(Get-Content -Raw -Encoding UTF8 -LiteralPath $reference).Replace('public class AutoTest extends','public class ReferenceAutoTest extends')
[IO.File]::WriteAllText($referenceCopy,$referenceCode,[Text.UTF8Encoding]::new($false))
$source=Join-Path $taskRoot 'TeamCode\src\main\java\org\firstinspires\ftc\teamcode'
$sources=@(
    $referenceCopy,
    (Join-Path $source 'Auto\Auto_BALL_SEARCH.java'),
    (Join-Path $source 'Hardware\DrivetrainHardware.java'),
    (Join-Path $source 'Hardware\LimelightGPDetection.java'),
    (Join-Path $source 'Hardware\PollenTargetFilter.java'),
    (Join-Path $PSScriptRoot 'autotest-fixtures\LinearOpMode.java'),
    (Join-Path $PSScriptRoot 'AutoTestBehaviorTest.java')
)
& (Join-Path $JavaHome 'bin\javac.exe') --release 8 -cp $classpath -d $output @sources
if($LASTEXITCODE -ne 0){throw 'AutoTest fixture compilation failed.'}
& (Join-Path $JavaHome 'bin\java.exe') -cp "$output;$classpath" AutoTestBehaviorTest $movementFixtures 2>&1 | ForEach-Object {Write-Output $_.ToString()}
if($LASTEXITCODE -ne 0){throw 'AutoTest behavior test failed.'}
Write-Host 'No robot connection; real LimelightGPDetection and SDK12 results run against a test-only camera and lifecycle.'
