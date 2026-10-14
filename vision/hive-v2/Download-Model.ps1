$ErrorActionPreference='Stop'
$taskRoot=(Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\..')).Path
$output=Join-Path $taskRoot 'build\hive-camera'
New-Item -ItemType Directory -Path $output -Force | Out-Null
$source='https://raw.githubusercontent.com/hivevisionftc/Hive-Vision/5181638d3856124a09bff3f9c345d8eb21034c2a/releases/v2.0.0/'
$files=@{
    'best_limelight3a_ssd_mobilenetv2_300x300_v2_int8_dets25.tflite'='5EF2727847F9B1CFF89B3C271E7A8416A67F797E43D533707037A9E41F1139DC'
    'labels.txt'='03C482BB077AC04496FF8D5D8DA849688A254179172C595738C451595AE5B51A'
}
foreach($name in $files.Keys) {
    $target=Join-Path $output $name
    if(-not (Test-Path -LiteralPath $target) -or (Get-FileHash -LiteralPath $target -Algorithm SHA256).Hash -ne $files[$name]) {
        $download=Join-Path $output ($name+'.download')
        Invoke-WebRequest -Uri ($source+$name) -OutFile $download
        if((Get-FileHash -LiteralPath $download -Algorithm SHA256).Hash -ne $files[$name]) {
            throw "Downloaded file failed SHA256 verification: $name. Nothing uploaded to the camera."
        }
        Move-Item -LiteralPath $download -Destination $target -Force
    }
    Write-Output "Verified $target"
}
Write-Output 'Upload both files to Limelight pipeline 1, Neural Detector, CPU, 300x300. This script does not contact your robot.'
