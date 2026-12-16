# Run from the repository root in PowerShell. No network access for the sandbox suite.
param([switch]$Replay, [switch]$Compare, [switch]$CameraControl, [int]$Seed = 1)
$ErrorActionPreference = 'Stop'
$reports = 'artifacts/vision'
New-Item -ItemType Directory -Force -Path $reports | Out-Null
dotnet build src/Kite.Sandbox -c Release --nologo
if ($LASTEXITCODE) { throw 'Sandbox build failed' }
$exe = 'src/Kite.Sandbox/bin/Release/net9.0/Kite.Sandbox.exe'

function Invoke-VisionRun([string]$name, [string[]]$options) {
    $path = "$reports/$name.json"
    & $exe @options --vision-report $path > "$reports/$name.log"
    if ($LASTEXITCODE) { throw "$name failed. See $reports/$name.log" }
    $m = (Get-Content -Raw -LiteralPath $path | ConvertFrom-Json).metrics
    [pscustomobject]@{
        Run = $name
        Frames = $m.frames
        FPS = $m.fps
        P95ms = $m.endToEndMs.P95
        Precision = $m.precision
        Recall = $m.recall
        IoU = $m.iou
        Switches = $m.idSwitches
        Dropped = $m.dropped
    }
}

if (!$Replay) {
    $cases = @(
        @('S03',40,7), @('S04',40,7), @('S64',47,6), @('S58',45,7), @('S59',42,7), @('S51',74,6), @('S50',60,6)
    )
    foreach ($case in $cases) {
        $scenario, $start, $seconds = $case
        $options = @('--scenario',$scenario,'--seed',$Seed,'--at',$start,'--vision-seconds',$seconds)
        if ($scenario -in 'S03','S04') { $options += '--vision-stress' }
        Invoke-VisionRun $scenario ($options + @('--vision','shadow','--screenshot',"$reports/$scenario.png"))
        if ($CameraControl -and $scenario -eq 'S58') {
            Invoke-VisionRun 'S58-control' ($options + @('--vision','control','--validated-shadow',"$reports/S58.json",'--screenshot',"$reports/S58-control.png"))
        }
    }
}

function Get-VisionFile([string]$url, [string]$path, [string]$hash) {
    if (!(Test-Path -LiteralPath $path)) {
        curl.exe -fsSL --create-dirs -o "$path.part" $url
        if ($LASTEXITCODE -or (Get-FileHash -LiteralPath "$path.part").Hash -ne $hash) { throw "Download failed: $url" }
        Move-Item -LiteralPath "$path.part" -Destination $path
    }
    if ((Get-FileHash -LiteralPath $path).Hash -ne $hash) { throw "Unexpected file: $path" }
}

if ($Replay) {
    Get-VisionFile 'https://motchallenge.net/sequenceVideos/TUD-Campus-raw.webm' 'artifacts/TUD-Campus.webm' 'BA253533CB9A0CE66B9D52C9D52BA1D2077919F2B57C4E932260BC651CC28F78'
    Get-VisionFile 'https://raw.githubusercontent.com/cheind/py-motmetrics/develop/motmetrics/data/TUD-Campus/gt.txt' 'artifacts/TUD-Campus.txt' '6EA5C56DFFA72DB2D286BF3C4593465583BFE43E9ECAA110001CCCE2C4D10E39'
}

if ($Replay -or $Compare) {
    $models = @(
        @('rfdetr_nano','eae21cee0687a91bcf9fa071605c48d7705d2d91','9CBAC6B11CE34A03034E4D5A24CFAC5F18632FD6761D1311DD640232088D7FEE'),
        @('rfdetr_small','63463b68b200177d1fea7015f11f3cebb0ba4eeb','121CC1476A7B69D865CA4BDC2BCA59A3239020D227E4C3F35A811BEF81AEB7F1'),
        @('dfine_s_coco','a3cf03147a9b86c78475139115c8ac142577352d','CD8A49A945FEDA6D28C6304AE8AE85C2759BA1D78A5A83A22C5CE8DB82EF7238'),
        @('yolo26n','a8dc7e14743e1cea8ccd493bd99b4c2827de1acf','CDA08D9440217E243E075EE839F40383C59B3F973E493F9F6C7452922A69436E')
    )
    foreach ($entry in $models) {
        $model, $revision, $hash = $entry
        $path = "models/$model.onnx"
        Get-VisionFile "https://huggingface.co/onnx-community/$model-ONNX/resolve/$revision/onnx/model.onnx" $path $hash
        if ($Replay) {
            $inputOptions = @('--video','artifacts/TUD-Campus.webm','--mot','artifacts/TUD-Campus.txt','--vision-size','640x480','--vision-fps','25','--model',$path)
            foreach ($threshold in '0.3','0.6') {
                Invoke-VisionRun "$model-$threshold" ($inputOptions + @('--confidence',$threshold))
            }
        }
        if ($Compare) {
            foreach ($scenario in 'S03','S04') {
                Invoke-VisionRun "$scenario-$model" @('--vision','shadow','--scenario',$scenario,'--seed',$Seed,'--at','40','--vision-seconds','3','--model',$path)
            }
        }
    }
}
