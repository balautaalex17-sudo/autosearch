param(
    [Parameter(Mandatory=$true)][string]$InputProfile,
    [string]$OutputProfile
)
$ErrorActionPreference='Stop'
$inputPath=(Resolve-Path -LiteralPath $InputProfile).Path
if([string]::IsNullOrWhiteSpace($OutputProfile)) {
    $taskRoot=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
    $OutputProfile=Join-Path $taskRoot 'build\hive-camera\Hive_v2-confidence50.vpr'
}
$outputPath=[IO.Path]::GetFullPath($OutputProfile)
if($inputPath -eq $outputPath -or (Test-Path -LiteralPath $outputPath)) {
    throw 'Choose a new output filename. The original camera export is never overwritten.'
}
$profile=Get-Content -LiteralPath $inputPath -Raw | ConvertFrom-Json
if($profile.pipeline_type -ne 'pipe_neuraldetector' -or $null -eq $profile.detector_conf) {
    throw 'Expected a Limelight Neural Detector .vpr export containing detector_conf.'
}
# Match the save-once routine, preserving the export's numeric/string representation.
$profile.detector_conf=if($profile.detector_conf -is [string]) {'0.50'} else {0.50}
New-Item -ItemType Directory -Path (Split-Path -Parent $outputPath) -Force | Out-Null
$profile | ConvertTo-Json -Depth 100 | Set-Content -LiteralPath $outputPath -Encoding utf8
Write-Output "Prepared $outputPath (detector_conf=0.50). Import into pipeline 1 and save. No camera contacted."
