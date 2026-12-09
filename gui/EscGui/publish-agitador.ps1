# Publica la app de escritorio del agitador: .\publish-agitador.ps1 [-Runtime win-x64|linux-x64|osx-x64|osx-arm64]
param(
    [ValidateSet("win-x64", "linux-x64", "linux-arm64", "osx-x64", "osx-arm64")]
    [string]$Runtime = "win-x64"
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$project = Join-Path $PSScriptRoot "src\Esc.Stirrer.Desktop\Esc.Stirrer.Desktop.csproj"
$outputDir = Join-Path $PSScriptRoot "publish\agitador-$Runtime"

dotnet publish $project -c Release -r $Runtime --self-contained -p:PublishSingleFile=true -p:IncludeNativeLibrariesForSelfExtract=true -p:DebugType=none -o $outputDir
if ($LASTEXITCODE -ne 0) { throw "La publicacion fallo." }

Write-Host "Listo: $outputDir"
