# Builds the Yarnball route search library from third_party/yarnball.
# Cross builds need the selected Rust target and a linker for that platform.

[CmdletBinding()]
param(
    [string]$CargoExe = "cargo",
    [ValidateSet("win-x64", "linux-x64", "osx-arm64")]
    [string]$Rid = $(if ($env:OS -eq "Windows_NT") { "win-x64" } elseif ($IsMacOS) { "osx-arm64" } else { "linux-x64" }),
    [string]$OutDir
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

# The macOS install name is fixed, because the linker would otherwise record the build path.
$runtimes = @{
    "win-x64"   = @{ Triple = "x86_64-pc-windows-msvc";   Library = "yarnball.dll"; CargoArgs = @() }
    "linux-x64" = @{ Triple = "x86_64-unknown-linux-gnu"; Library = "libyarnball.so"; CargoArgs = @() }
    "osx-arm64" = @{ Triple = "aarch64-apple-darwin";     Library = "libyarnball.dylib"; CargoArgs = @("--config", "target.aarch64-apple-darwin.rustflags=['-Clink-arg=-Wl,-install_name,@rpath/libyarnball.dylib']") }
}
$triple = $runtimes[$Rid].Triple
$library = $runtimes[$Rid].Library
$cargoArgs = $runtimes[$Rid].CargoArgs
if (-not $OutDir) { $OutDir = Join-Path $PSScriptRoot "native/$Rid" }

$workspace = Join-Path $PSScriptRoot "../third_party/yarnball"
if (-not (Test-Path -LiteralPath (Join-Path $workspace "Cargo.toml") -PathType Leaf)) {
    throw "yarnball workspace not found at $workspace"
}

if (-not (Get-Command $CargoExe -ErrorAction SilentlyContinue)) {
    throw "cargo not found ('$CargoExe'). Install Rust from https://rustup.rs, or pass -CargoExe <path>."
}

Write-Host "building $library (release, $triple) with $CargoExe ..."
Push-Location $workspace
try {
    & $CargoExe build --locked --release --package yarnball-capi --target $triple @cargoArgs
    if ($LASTEXITCODE -ne 0) { throw "cargo build failed with exit code $LASTEXITCODE" }
}
finally {
    Pop-Location
}

$built = Join-Path $workspace "target/$triple/release/$library"
if (-not (Test-Path -LiteralPath $built -PathType Leaf)) {
    throw "cargo reported success but $built does not exist"
}

New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
Copy-Item -LiteralPath $built -Destination (Join-Path $OutDir $library) -Force
Write-Host "wrote $(Join-Path $OutDir $library)"

# Keep the optional MSVC import library and debug symbols beside the DLL.
if ($Rid -eq "win-x64") {
    foreach ($extra in @("yarnball.dll.lib", "yarnball.pdb")) {
        $p = Join-Path $workspace "target/$triple/release/$extra"
        if (Test-Path -LiteralPath $p -PathType Leaf) { Copy-Item -LiteralPath $p -Destination $OutDir -Force }
    }
}
