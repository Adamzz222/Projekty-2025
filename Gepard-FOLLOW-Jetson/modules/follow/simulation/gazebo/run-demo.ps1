param(
    [string]$Distribution = 'Ubuntu',
    [double]$Duration = 0,
    [ValidateRange(0, 11.11111111111111)][double]$Speed = 0,
    [ValidateSet('random', 'slalom', 'maneuvers', 'circle')][string]$Scenario = 'random',
    [ValidateSet('fpv', 'chase', 'overview')][string]$View = 'fpv',
    [ValidateSet('vision', 'ground-truth')][string]$TargetSource = 'vision',
    [Nullable[long]]$Seed = $null,
    [Nullable[double]]$WorkAreaNorthMax = $null,
    [switch]$ExpectAreaStop,
    [switch]$Headless
)
$ErrorActionPreference = 'Stop'

try {
    if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
        throw 'WSL is missing. Install WSL2 with Ubuntu and run simulation/gazebo/setup.sh first.'
    }
    $modulePath = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
    $linuxPathLines = & wsl.exe --distribution $Distribution --exec wslpath -a -u $modulePath
    if ($LASTEXITCODE -ne 0) {
        throw "Cannot resolve the module folder in WSL distribution '$Distribution'. Check wsl --list --verbose."
    }
    $linuxModulePath = ($linuxPathLines | Select-Object -Last 1).Trim()
    if (-not $linuxModulePath.StartsWith('/')) {
        throw 'WSL returned an invalid module path.'
    }
    $linuxPython = "$linuxModulePath/.venv/bin/python"
    & wsl.exe --distribution $Distribution --exec test -x $linuxPython
    if ($LASTEXITCODE -ne 0) {
        throw 'The Linux Python environment is missing. In Ubuntu, run bash simulation/gazebo/setup.sh from the module folder.'
    }
    $culture = [System.Globalization.CultureInfo]::InvariantCulture
    $launchArgs = @(
        '--distribution', $Distribution, '--exec',
        $linuxPython, "$linuxModulePath/tools/run_gazebo.py",
        '--duration', $Duration.ToString($culture),
        '--scenario', $Scenario, '--view', $View, '--target-source', $TargetSource
    )
    if ($Speed -gt 0) { $launchArgs += @('--speed', $Speed.ToString($culture)) }
    if ($null -ne $Seed) { $launchArgs += @('--seed', $Seed.ToString($culture)) }
    if ($null -ne $WorkAreaNorthMax) { $launchArgs += @('--work-area-north-max', $WorkAreaNorthMax.ToString($culture)) }
    if ($ExpectAreaStop) { $launchArgs += '--expect-area-stop' }
    if ($Headless) { $launchArgs += '--headless' }

    Write-Host 'Gepard FOLLOW 3D - Gazebo + isolated ArduPilot SITL'
    Write-Host 'Starting the simulator. GPS/estimator startup and takeoff can take about a minute.'
    Write-Host 'Close the Gazebo window or press Ctrl+C to end this simulation.'
    & wsl.exe @launchArgs
    $demoExitCode = $LASTEXITCODE
    if ($demoExitCode -ne 0) {
        Write-Host "Simulation ended with exit code $demoExitCode. The session log path is printed above." -ForegroundColor Red
    }
    exit $demoExitCode
}
catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
    exit 1
}

