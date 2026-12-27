#requires -Version 7.0

[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$RepositoryRoot,

    [Parameter(Mandatory = $true)]
    [ValidateSet("win-x64", "linux-x64", "osx-arm64")]
    [string]$RuntimeIdentifier,

    [ValidateSet("Debug", "Release")]
    [string]$Configuration = "Release",

    [string]$ArtifactsRoot,
    [string]$CargoExe = "cargo",
    [string]$ZigExe = "zig",
    [switch]$SkipNativeBuild
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$RepositoryRoot = [IO.Path]::GetFullPath($RepositoryRoot)
if (-not $ArtifactsRoot) {
    $ArtifactsRoot = Join-Path ([IO.Path]::GetTempPath()) "afc-guidance-native"
}
$ArtifactsRoot = [IO.Path]::GetFullPath($ArtifactsRoot)

$hostRid = if ($IsWindows) { "win-x64" } elseif ($IsMacOS) { "osx-arm64" } else { "linux-x64" }
if ($RuntimeIdentifier -ne $hostRid) {
    throw "RuntimeIdentifier is $RuntimeIdentifier, but this host is $hostRid. Native ABI checks must run on the target platform."
}

$projects = [ordered]@{
    Numerics = "AdvancedFlightComputer/Features/Guidance/Numerics/AdvancedFlightComputer.Guidance.Numerics.csproj"
    Conic = "AdvancedFlightComputer/Features/Guidance/Conic/AdvancedFlightComputer.Guidance.Conic.csproj"
    Gfold = "AdvancedFlightComputer/Features/Guidance/Gfold/AdvancedFlightComputer.Guidance.Gfold.csproj"
    Scvx = "AdvancedFlightComputer/Features/Guidance/Scvx/AdvancedFlightComputer.Guidance.Scvx.csproj"
    GfoldConsole = "tests/AdvancedFlightComputer.Guidance.Tests/Gfold/AdvancedFlightComputer.Guidance.Tests.Gfold.csproj"
    ScvxConsole = "tests/AdvancedFlightComputer.Guidance.Tests/Scvx/AdvancedFlightComputer.Guidance.Tests.Scvx.csproj"
    WorkerTests = "tests/AdvancedFlightComputer.Guidance.Tests/Worker.Tests/Worker.Tests.csproj"
    UiLogicTests = "tests/AdvancedFlightComputer.UiLogic.Tests/UiLogic.Tests.csproj"
    RoutesEngine = "AdvancedFlightComputer/Features/Routes/Engine/AdvancedFlightComputer.Routes.Engine.csproj"
    RoutesTests = "tests/AdvancedFlightComputer.Routes.Tests/AdvancedFlightComputer.Routes.Tests.csproj"
    PlannerTests = "tests/AdvancedFlightComputer.Planner.Tests/AdvancedFlightComputer.Planner.Tests.csproj"
    NativeChecks = "build/NativeChecks/NativeChecks.csproj"
}
foreach ($relativePath in $projects.Values) {
    if (-not (Test-Path -LiteralPath (Join-Path $RepositoryRoot $relativePath) -PathType Leaf)) {
        throw "Required project not found at $relativePath."
    }
}

function Invoke-Checked {
    param(
        [Parameter(Mandatory = $true)][string]$FilePath,
        [Parameter(Mandatory = $true)][string[]]$ArgumentList,
        [Parameter(Mandatory = $true)][string]$FailureMessage
    )

    & $FilePath @ArgumentList
    if ($LASTEXITCODE -ne 0) {
        throw "$FailureMessage Exit code $LASTEXITCODE."
    }
}

$nativeNames = if ($RuntimeIdentifier -eq "win-x64") {
    @("clarabel_c.dll", "scs.dll", "yarnball.dll")
}
elseif ($RuntimeIdentifier -eq "osx-arm64") {
    @("libclarabel_c.dylib", "libscs.dylib", "libyarnball.dylib")
}
else {
    @("libclarabel_c.so", "libscs.so", "libyarnball.so")
}
$nativeDir = Join-Path $RepositoryRoot "build/native/$RuntimeIdentifier"

if (-not $SkipNativeBuild) {
    $clarabelScript = Join-Path $RepositoryRoot "build/build-clarabel.ps1"
    $scsScript = Join-Path $RepositoryRoot "build/build-scs.ps1"
    $yarnballScript = Join-Path $RepositoryRoot "build/build-yarnball.ps1"
    & $clarabelScript -CargoExe $CargoExe -Rid $RuntimeIdentifier -OutDir $nativeDir
    & $scsScript -ZigExe $ZigExe -Configuration $Configuration -Rid $RuntimeIdentifier -OutDir $nativeDir
    & $yarnballScript -CargoExe $CargoExe -Rid $RuntimeIdentifier -OutDir $nativeDir
}

foreach ($fileName in $nativeNames) {
    $nativePath = Join-Path $nativeDir $fileName
    if (-not (Test-Path -LiteralPath $nativePath -PathType Leaf)) {
        throw "The native build did not produce $nativePath."
    }
    if ((Get-Item -LiteralPath $nativePath).Length -eq 0) {
        throw "The native build produced an empty file at $nativePath."
    }
}

# Restore every runtime to match the lock files, then build for one.
# Passing --runtime to restore narrows that set and causes NU1004 in locked mode.
$restoreArguments = @(
    "-p:Configuration=$Configuration",
    "-p:RestoreLockedMode=true",
    "--disable-build-servers"
)
foreach ($project in $projects.GetEnumerator()) {
    $projectPath = Join-Path $RepositoryRoot $project.Value
    Write-Host "Restoring $($project.Key) against its lock file."
    Invoke-Checked -FilePath "dotnet" -ArgumentList (@("restore", $projectPath) + $restoreArguments) -FailureMessage "The $($project.Key) restore failed."
}

$commonBuildArguments = @(
    "--no-restore",
    "--configuration", $Configuration,
    "--runtime", $RuntimeIdentifier,
    "-p:DeployToMods=false",
    "-p:GenerateLaunchProfile=false",
    "--disable-build-servers"
)
foreach ($project in $projects.GetEnumerator()) {
    $projectPath = Join-Path $RepositoryRoot $project.Value
    Write-Host "Building $($project.Key) for $RuntimeIdentifier."
    Invoke-Checked -FilePath "dotnet" -ArgumentList (@("build", $projectPath) + $commonBuildArguments) -FailureMessage "The $($project.Key) build failed."
}

$targetFramework = "net10.0"
$conicAssembly = Join-Path $RepositoryRoot "AdvancedFlightComputer/Features/Guidance/Conic/bin/$Configuration/$targetFramework/$RuntimeIdentifier/AdvancedFlightComputer.Guidance.Conic.dll"
$gfoldConsoleDir = Join-Path $RepositoryRoot "tests/AdvancedFlightComputer.Guidance.Tests/Gfold/bin/$Configuration/$targetFramework/$RuntimeIdentifier"
$routesAssembly = Join-Path $RepositoryRoot "AdvancedFlightComputer/Features/Routes/Engine/bin/$Configuration/$targetFramework/$RuntimeIdentifier/AdvancedFlightComputer.Routes.Engine.dll"
$routesTestsDir = Join-Path $RepositoryRoot "tests/AdvancedFlightComputer.Routes.Tests/bin/$Configuration/$targetFramework/$RuntimeIdentifier"
$scvxConsoleDir = Join-Path $RepositoryRoot "tests/AdvancedFlightComputer.Guidance.Tests/Scvx/bin/$Configuration/$targetFramework/$RuntimeIdentifier"

foreach ($fileName in $nativeNames) {
    Copy-Item -LiteralPath (Join-Path $nativeDir $fileName) -Destination (Split-Path -Parent $conicAssembly) -Force
    Copy-Item -LiteralPath (Join-Path $nativeDir $fileName) -Destination $gfoldConsoleDir -Force
    Copy-Item -LiteralPath (Join-Path $nativeDir $fileName) -Destination $scvxConsoleDir -Force
    Copy-Item -LiteralPath (Join-Path $nativeDir $fileName) -Destination (Split-Path -Parent $routesAssembly) -Force
    Copy-Item -LiteralPath (Join-Path $nativeDir $fileName) -Destination $routesTestsDir -Force
}

$nativeCheckProject = Join-Path $RepositoryRoot $projects.NativeChecks
$nativeCheckBase = @(
    "run", "--no-build",
    "--project", $nativeCheckProject,
    "--configuration", $Configuration,
    "--runtime", $RuntimeIdentifier,
    "--"
)
# Fixed counts catch removed bindings that the layout and export checks would no longer see.
# Review binding changes before updating these values.
$expectedClarabelChecks = 63
$expectedClarabelExports = 9
$expectedScsChecks = 73
$expectedScsExports = 6
$expectedYarnballChecks = 98
$expectedYarnballExports = 19
Invoke-Checked -FilePath "dotnet" -ArgumentList ($nativeCheckBase + @("clarabel", $conicAssembly,"--rid", $RuntimeIdentifier, "--zig", $ZigExe, "--expect-checks", $expectedClarabelChecks, "--expect-exports", $expectedClarabelExports)) -FailureMessage "The Clarabel ABI check failed."
Invoke-Checked -FilePath "dotnet" -ArgumentList ($nativeCheckBase + @("scs", $conicAssembly,"--rid", $RuntimeIdentifier, "--zig", $ZigExe, "--expect-checks", $expectedScsChecks, "--expect-exports", $expectedScsExports)) -FailureMessage "The SCS ABI check failed."
Invoke-Checked -FilePath "dotnet" -ArgumentList ($nativeCheckBase + @("yarnball", $routesAssembly, "--rid", $RuntimeIdentifier, "--zig", $ZigExe, "--expect-checks", $expectedYarnballChecks, "--expect-exports", $expectedYarnballExports)) -FailureMessage "The Yarnball ABI check failed."

$gfoldProject = Join-Path $RepositoryRoot $projects.GfoldConsole
$gfoldBase = @(
    "run", "--no-build",
    "--project", $gfoldProject,
    "--configuration", $Configuration,
    "--runtime", $RuntimeIdentifier,
    "--"
)
# Only the modes whose exit code asserts something. The default run writes its plans as CSVs to the working directory.
foreach ($command in @(@("81", "120"), @("--clarabel-smoke"), @("--realtime"), @("--terminal-braking"), @("--accel-limit"))) {
    Invoke-Checked -FilePath "dotnet" -ArgumentList ($gfoldBase + $command) -FailureMessage "The Gfold $($command -join ' ') check failed."
}

$scvxProject = Join-Path $RepositoryRoot $projects.ScvxConsole
$scvxBase = @(
    "run", "--no-build",
    "--project", $scvxProject,
    "--configuration", $Configuration,
    "--runtime", $RuntimeIdentifier,
    "--"
)
foreach ($command in @("--fd", "--aero", "--impact", "--clarabel-workspace", "--sub-scs", "--loop", "--ascent", "--ascent-glimit", "--ascent-qceiling", "--ascent-high-twr", "--cold-shift", "--hermite", "--slope", "--bellyflop-axes", "--3dof", "--3dof-model", "--3dof-ksa", "--orbital-entry", "--6dof-blend")) {
    Invoke-Checked -FilePath "dotnet" -ArgumentList ($scvxBase + $command) -FailureMessage "The Scvx $command check failed."
}

$workerProject = Join-Path $RepositoryRoot $projects.WorkerTests
$workerArguments = @(
    "run", "--no-build",
    "--project", $workerProject,
    "--configuration", $Configuration,
    "--runtime", $RuntimeIdentifier
)
Invoke-Checked -FilePath "dotnet" -ArgumentList $workerArguments -FailureMessage "The Worker.Tests check failed."

# The pure console rules of the mod UI. They need no native library, but they run here so CI checks them on every push.
$uiLogicProject = Join-Path $RepositoryRoot $projects.UiLogicTests
$uiLogicArguments = @(
    "run", "--no-build",
    "--project", $uiLogicProject,
    "--configuration", $Configuration,
    "--runtime", $RuntimeIdentifier
)
Invoke-Checked -FilePath "dotnet" -ArgumentList $uiLogicArguments -FailureMessage "The UiLogic.Tests check failed."

# The flyby route search through its native library, against independent orbit propagation.
$routesProject = Join-Path $RepositoryRoot $projects.RoutesTests
$routesArguments = @(
    "run", "--no-build",
    "--project", $routesProject,
    "--configuration", $Configuration,
    "--runtime", $RuntimeIdentifier
)
Invoke-Checked -FilePath "dotnet" -ArgumentList $routesArguments -FailureMessage "The Routes.Tests check failed."

# The mission planner against the solver it was ported from. It needs no native library.
$plannerProject = Join-Path $RepositoryRoot $projects.PlannerTests
$plannerArguments = @(
    "run", "--no-build",
    "--project", $plannerProject,
    "--configuration", $Configuration,
    "--runtime", $RuntimeIdentifier
)
Invoke-Checked -FilePath "dotnet" -ArgumentList $plannerArguments -FailureMessage "The Planner.Tests check failed."

$artifactDir = Join-Path $ArtifactsRoot $RuntimeIdentifier
New-Item -ItemType Directory -Force -Path $artifactDir | Out-Null
foreach ($fileName in $nativeNames) {
    Copy-Item -LiteralPath (Join-Path $nativeDir $fileName) -Destination (Join-Path $artifactDir $fileName) -Force
}

$expected = [Collections.Generic.HashSet[string]]::new([StringComparer]::Ordinal)
foreach ($fileName in $nativeNames) { [void]$expected.Add($fileName) }
$actualFiles = @(Get-ChildItem -LiteralPath $artifactDir -File -Recurse)
$actual = [Collections.Generic.HashSet[string]]::new([StringComparer]::Ordinal)
foreach ($file in $actualFiles) {
    $relative = [IO.Path]::GetRelativePath($artifactDir, $file.FullName).Replace('\', '/')
    [void]$actual.Add($relative)
}
if (-not $actual.SetEquals($expected)) {
    $missing = @($expected | Where-Object { -not $actual.Contains($_) })
    $unexpected = @($actual | Where-Object { -not $expected.Contains($_) })
    throw "The artifact allowlist failed. Missing files are '$($missing -join ', ')'. Unexpected files are '$($unexpected -join ', ')'."
}
if ($actualFiles.Count -ne $nativeNames.Count) {
    throw "The artifact directory contains $($actualFiles.Count) files, but it must contain exactly $($nativeNames.Count) native libraries."
}

Write-Host "Guidance checks passed for $RuntimeIdentifier. The artifact contains only these files."
Get-FileHash -LiteralPath $actualFiles.FullName -Algorithm SHA256
