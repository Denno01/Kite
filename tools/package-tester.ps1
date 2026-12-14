<#
.SYNOPSIS
  Builds the tester package: the sandbox and kite-brief with the model built in, nothing else to install.

.DESCRIPTION
  Output (default dist\Kite-tester):
    Kite.cmd                 starts the sandbox from its own folder
    Kite.Sandbox.exe, kite-brief.exe, .NET runtime (self-contained, win-x64)
    llama\                   llama.cpp server, Vulkan build (AMD, NVIDIA and Intel GPUs; CPU if there is none)
    models\<model>.gguf      the model the server loads (with -NoModel: downloaded by the app on first use, 7 GB)
    kite-llm.json            settings: the app starts llama\llama-server.exe itself, reasoning off
    samples\eval\            the evaluation suite (kite-brief eval)
    LEGGIMI.txt, licences

  The llama.cpp build is taken from vendor\llama (git-ignored): `kite-brief setup` fetches it there (pinned build,
  checked with SHA-256) when there is no kite-llm.json.
  Aerial images (assets\maps) are not included: Google imagery licensing.

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File tools\package-tester.ps1 -Zip
#>
param(
    [string]$Model = "$env:USERPROFILE\.lmstudio\models\lmstudio-community\gemma-4-12B-it-QAT-GGUF\gemma-4-12B-it-QAT-Q4_0.gguf",
    [string]$ModelLicense = "",
    [string]$Llama = "vendor\llama",
    [string]$Out = "dist\Kite-tester",
    [int]$ContextSize = 8192,
    [switch]$NoModel,
    [switch]$Zip
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
$env:DOTNET_CLI_UI_LANGUAGE = 'en'

if (-not (Test-Path (Join-Path $Llama 'llama-server.exe'))) {
    throw "llama-server.exe not found in $Llama. Fetch it with: dotnet run --project src\Kite.BriefCli -- setup (without a kite-llm.json), or unzip llama-<build>-bin-win-vulkan-x64.zip from https://github.com/ggml-org/llama.cpp/releases there."
}
if (-not (Test-Path (Join-Path $Llama 'LICENSE-llama.cpp.txt'))) {
    Write-Warning "llama.cpp's MIT licence is not in $Llama (the release zip lacks it; kite-brief setup adds it): add LICENSE-llama.cpp.txt before sending the package"
}
if (-not $NoModel -and -not (Test-Path $Model)) { throw "model not found: $Model (pass -Model path\to\model.gguf)" }
# without the model, the settings name the built-in one: the app offers to download it (pinned, checked) on first use
$builtIn = 'gemma-4-12B-it-QAT-Q4_0.gguf'
$modelName = if ($NoModel) { $builtIn } else { Split-Path -Leaf $Model }

if (Test-Path $Out) { Remove-Item -Recurse -Force $Out }
New-Item -ItemType Directory -Force $Out | Out-Null

foreach ($p in 'src\Kite.Sandbox', 'src\Kite.BriefCli') {
    Write-Host "publishing $p..."
    # PathMap: source and debug paths become /_/ (no local user folder in the binaries; stack traces keep line numbers);
    # a full rebuild, since an incremental one keeps assemblies built before with local paths
    dotnet build $p -c Release -r win-x64 --self-contained true --no-incremental -v quiet -nologo "-p:PathMap=$root=/_/"
    if ($LASTEXITCODE -ne 0) { throw "build of $p failed" }
    dotnet publish $p -c Release -r win-x64 --self-contained true --no-build -o $Out -v quiet -nologo "-p:PathMap=$root=/_/"
    if ($LASTEXITCODE -ne 0) { throw "publish of $p failed" }
}

Write-Host "copying the llama.cpp server..."
Copy-Item -Recurse $Llama (Join-Path $Out 'llama')
New-Item -ItemType Directory -Force (Join-Path $Out 'models'), (Join-Path $Out 'missions'), (Join-Path $Out 'samples') | Out-Null
if (-not $NoModel) {
    Write-Host "copying the model ($([math]::Round((Get-Item $Model).Length / 1GB, 1)) GB)..."
    Copy-Item $Model (Join-Path $Out "models\$modelName")
}
Copy-Item -Recurse 'samples\eval' (Join-Path $Out 'samples\eval')

$settings = @"
{
  // Kite tester package: the app starts the bundled llama.cpp server itself (paths relative to this file).
  "model": "$([IO.Path]::GetFileNameWithoutExtension($modelName))",
  "temperature": 0.2,
  "seed": 7,
  "maxTokens": 2500,
  "timeoutS": 180,
  "stream": true,
  "reasoningEffort": "none",
  "schemaMode": "jsonSchema",
  "server": {
    "executable": "llama/llama-server.exe",
    "modelPath": "models/$modelName",
    "gpuLayers": -1,          // -1 = automatic (as much as the video memory takes), 0 = CPU only (much slower)
    "contextSize": $ContextSize
  }
}
"@
[IO.File]::WriteAllText((Join-Path $Out 'kite-llm.json'), $settings, (New-Object Text.UTF8Encoding $false))

$launcher = "@echo off`r`ncd /d `"%~dp0`"`r`nstart `"`" Kite.Sandbox.exe --start-in brief %*`r`n"
[IO.File]::WriteAllText((Join-Path $Out 'Kite.cmd'), $launcher, (New-Object Text.ASCIIEncoding))

$readme = @"
KITE - pacchetto per il tester
==============================

Avvio: doppio clic su Kite.cmd. Al primo "Written brief" il programma avvia da solo il modello
(llama\llama-server.exe con models\$modelName): il caricamento richiede da qualche secondo a un minuto.
$(if ($NoModel) { "Il modello (7 GB) non e' incluso: la prima volta, sopra la casella della richiesta, premi
""Download the model"". Il download si puo' mettere in pausa e riprende da dove era rimasto; il file viene
verificato prima dell'uso. In alternativa, da riga di comando: kite-brief.exe setup" })

Requisiti: Windows 10 o 11 a 64 bit; scheda video con circa 8 GB di memoria (AMD, NVIDIA o Intel, driver
aggiornati). Senza scheda adatta il modello gira sul processore, molto piu' lentamente.

Guida completa (avvio, richieste, come correggere il piano, cosa mandarci): GUIDA.md.

Le richieste, le risposte del modello e i piani finiscono in logs\brief\: mandaci quella cartella insieme
alle tue osservazioni.

Da riga di comando:
  kite-brief.exe plan --env citylife --text "fai un giro attorno alla torre generali"
  kite-brief.exe eval --fly          (la suite di valutazione, risultati in logs\eval\)

Impostazioni: kite-llm.json (gpuLayers -1 = automatico, 0 = solo processore).
Licenze: LICENSE (Kite, MIT), llama\ (llama.cpp, MIT), il modello secondo la sua licenza (vedi MODEL-LICENSE.txt).
"@
[IO.File]::WriteAllText((Join-Path $Out 'LEGGIMI.txt'), $readme, (New-Object Text.UTF8Encoding $true))
Copy-Item 'LICENSE' (Join-Path $Out 'LICENSE')
Copy-Item 'docs\GUIDA.md' (Join-Path $Out 'GUIDA.md')
if ($ModelLicense -and (Test-Path $ModelLicense)) {
    Copy-Item $ModelLicense (Join-Path $Out 'MODEL-LICENSE.txt')
} elseif ($modelName -eq $builtIn) {
    $notice = "gemma-4-12B-it-QAT-Q4_0.gguf: Google's Gemma 4 12B (instruction-tuned, quantisation-aware trained), GGUF by`nlmstudio-community, released under the Apache License 2.0:`n  https://huggingface.co/lmstudio-community/gemma-4-12B-it-QAT-GGUF`n  https://www.apache.org/licenses/LICENSE-2.0`n"
    [IO.File]::WriteAllText((Join-Path $Out 'MODEL-LICENSE.txt'), $notice, (New-Object Text.UTF8Encoding $false))
} else {
    Write-Warning "no -ModelLicense given: add the model's licence text as MODEL-LICENSE.txt before sending the package"
}

if ($Zip) {
    $zipPath = "$Out.zip"
    if (Test-Path $zipPath) { Remove-Item -Force $zipPath }
    Write-Host "zipping..."
    # Compress-Archive (PowerShell 5.1) fails on files over 2 GB; Windows' tar (bsdtar) writes zip64
    tar.exe -a -c -f $zipPath -C $Out *
    if ($LASTEXITCODE -ne 0) { throw "zip failed" }
    Write-Host "package: $zipPath"
} else {
    Write-Host "package: $Out"
}
