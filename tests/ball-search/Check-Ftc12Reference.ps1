param(
    [string]$ReferenceMain = 'C:\Users\cycla\Downloads\FtcRobotController-12.0 (2)\FtcRobotController-12.0\FtcRobotController-12.0\TeamCode\src\main'
)
$ErrorActionPreference='Stop'
$taskRoot=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$reference=Join-Path $ReferenceMain 'java\org\firstinspires\ftc\teamcode'
$current=Join-Path $taskRoot 'TeamCode\src\main\java\org\firstinspires\ftc\teamcode'
function Code([string]$path) {
    $text=Get-Content -Raw -LiteralPath $path
    $pattern='(?s)"(?:\\.|[^"\\])*"|''(?:\\.|[^''\\])*''|/\*.*?\*/|//[^\r\n]*'
    $text=[regex]::Replace($text,$pattern,[System.Text.RegularExpressions.MatchEvaluator]{
        param($match)
        if($match.Value.StartsWith('//') -or $match.Value.StartsWith('/*')) { return '' }
        return $match.Value
    })
    return [regex]::Replace($text,'\s+','')
}
$originalAuto=Code (Join-Path $reference 'Auto\AutoTest.java')
$activeAuto=(Code (Join-Path $current 'Auto\Auto_BALL_SEARCH.java')).Replace('Auto_BALL_SEARCH','AutoTest')
$searchBranch = '}else{doublesearchTurn=0.45;drivetrain.leftfront.setPower(searchTurn);drivetrain.rightfront.setPower(-searchTurn);drivetrain.leftback.setPower(searchTurn);drivetrain.rightback.setPower(-searchTurn);telemetry.addData("Target","SEARCHINGRIGHT");}'
$stopBranch = '}else{drivetrain.leftfront.setPower(0);drivetrain.rightfront.setPower(0);drivetrain.leftback.setPower(0);drivetrain.rightback.setPower(0);telemetry.addData("Target","NOTFOUND");}'
if(-not $activeAuto.Contains($searchBranch)){throw 'Expected the requested clockwise in-place search branch.'}
$expectedAuto=$originalAuto.Replace('importcom.qualcomm.robotcore.eventloop.opmode.Autonomous;', 'importcom.qualcomm.hardware.limelightvision.LLResult;importcom.qualcomm.robotcore.eventloop.opmode.Autonomous;')
$expectedAuto=$expectedAuto.Replace('if(gamePieceDetection.hasTarget()){', 'LLResultresult=gamePieceDetection.getResult();if(LimelightGPDetection.hasTarget(result)){')
$expectedAuto=$expectedAuto.Replace('doubletx=gamePieceDetection.getTx();', 'doubletx=result.getTx();').Replace($stopBranch,$searchBranch)
$diagnostics='telemetry.addData("Limelightvalid",result!=null&&result.isValid());telemetry.addData("Detector","yellow_pollen.pyv2");telemetry.addData("Pollenevidence",result!=null&&org.firstinspires.ftc.teamcode.Hardware.PollenTargetFilter.accepts(result.getPythonOutput()));telemetry.addData("Resultage(ms)",result==null?-1:result.getStaleness());telemetry.addData("Pipeline",result==null?-1:result.getPipelineIndex());telemetry.addData("Pipelinetype",result==null?"NODATA":result.getPipelineType());telemetry.addData("TA(%)",result==null?0:result.getTa());telemetry.addData("Leftpower",drivetrain.leftfront.getPower());telemetry.addData("Rightpower",drivetrain.rightfront.getPower());telemetry.addData("Drivesetup","RIGHTMOTORSREVERSED");telemetry.addData("Leftdirection",drivetrain.leftfront.getDirection());telemetry.addData("Rightdirection",drivetrain.rightfront.getDirection());telemetry.addData("Leftrearpower",drivetrain.leftback.getPower());telemetry.addData("Rightrearpower",drivetrain.rightback.getPower());'
$expectedAuto=$expectedAuto.Replace('telemetry.update();',$diagnostics+'telemetry.update();')
if($activeAuto -cne $expectedAuto){throw 'Active OpMode differs beyond clockwise search, one camera reading and camera/motor diagnostics.'}
$expectedCamera=Code (Join-Path $reference 'Hardware\LimelightGPDetection.java')
$expectedCamera=$expectedCamera.Replace('publicclassLimelightGPDetection{', 'publicclassLimelightGPDetection{publicstaticfinallongMAX_RESULT_AGE_MS=200;')
$oldTarget='publicbooleanhasTarget(){LLResultresult=limelight.getLatestResult();returnresult!=null&&result.isValid();}'
$newTarget='publicbooleanhasTarget(){returnhasTarget(getResult());}publicstaticbooleanhasTarget(LLResultresult){if(result==null){returnfalse;}longageMs=result.getStaleness();returnresult.isValid()&&result.getPipelineIndex()==0&&ageMs>=0&&ageMs<=MAX_RESULT_AGE_MS&&Double.isFinite(result.getTx())&&Double.isFinite(result.getTy())&&PollenTargetFilter.accepts(result.getPythonOutput());}'
$expectedCamera=$expectedCamera.Replace($oldTarget,$newTarget).Replace('if(result!=null&&result.isValid()){','if(hasTarget(result)){')
if((Code (Join-Path $current 'Hardware\LimelightGPDetection.java')) -cne $expectedCamera){throw 'Limelight differs beyond the requested usable-result checks; pipeline/start/stop must remain unchanged.'}
$originalDrive=Code (Join-Path $reference 'Hardware\DrivetrainHardware.java')

$expectedDrive=$originalDrive.Replace('rightfront.setDirection(DcMotorSimple.Direction.FORWARD);','rightfront.setDirection(DcMotorSimple.Direction.REVERSE);').Replace('rightback.setDirection(DcMotorSimple.Direction.FORWARD);','rightback.setDirection(DcMotorSimple.Direction.REVERSE);')
$activeDrive=Code (Join-Path $current 'Hardware\DrivetrainHardware.java')
if(-not $activeDrive.StartsWith($expectedDrive.Substring(0,$expectedDrive.Length-1),[StringComparison]::Ordinal)){throw 'Drivetrain differs beyond the explicit right-motor direction correction.'}
$deps=Get-Content -Raw -LiteralPath (Join-Path $taskRoot 'build.dependencies.gradle')
foreach($artifact in @('Inspection','Blocks','RobotCore','RobotServer','OnBotJava','Hardware','FtcCommon','Vision')){
    if(-not $deps.Contains('org.firstinspires.ftc:'+$artifact+':12.0.0')){throw "SDK12 dependency missing: $artifact"}
}
[xml]$manifest=Get-Content -Raw -LiteralPath (Join-Path $taskRoot 'FtcRobotController\src\main\AndroidManifest.xml')
if($manifest.manifest.versionName -ne '12.0' -or $manifest.manifest.versionCode -ne '63'){throw 'Expected FTC12 app version 12.0 / code 63.'}
Write-Host 'PASS: AutoTest equations, clockwise search and camera checks preserved; both right motors explicitly reversed for reported mounting. SDK12 and app version preserved.'
