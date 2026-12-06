param(
    [Parameter(Mandatory = $true)]
    [string]$NncaseCliDll,
    [string]$DotnetExe = "dotnet"
)

$ErrorActionPreference = "Stop"
$modelDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$onnxPath = Join-Path $modelDir "steel_ball_yolo11n_pilot_v1_320.onnx"
$calibrationDir = Join-Path $modelDir "calibration_bin"
$dumpDir = Join-Path $modelDir "nncase_dump"
$outputPath = Join-Path $modelDir "steel_ball_yolo11n_pilot_v1_uint8_320.kmodel"

if (-not (Test-Path -LiteralPath $NncaseCliDll)) {
    throw "nncase CLI not found: $NncaseCliDll"
}
if (-not (Test-Path -LiteralPath $onnxPath)) {
    throw "ONNX model not found: $onnxPath"
}
if (-not (Test-Path -LiteralPath $calibrationDir)) {
    throw "calibration directory not found: $calibrationDir"
}

New-Item -ItemType Directory -Force -Path $dumpDir | Out-Null

& $DotnetExe $NncaseCliDll compile $onnxPath $outputPath k230 `
    --input-format onnx `
    --dump-dir $dumpDir `
    --quant-type UInt8 `
    --wquant-type UInt8 `
    --dataset $calibrationDir `
    --dataset-format Pytest `
    --model-quant-mode UsePTQ `
    --calib-method NoClip `
    --pre-process `
    --input-layout NCHW `
    --output-layout NCHW `
    --input-type Uint8 `
    --input-shape 1 3 320 320 `
    --input-range 0 255 `
    --mean 0 0 0 `
    --std 255 255 255 `
    --letter-box-value 114 `
    --model-layout NCHW

if ($LASTEXITCODE -ne 0) {
    throw "nncase conversion failed with exit code $LASTEXITCODE"
}

Get-FileHash -Algorithm SHA256 -LiteralPath $outputPath
