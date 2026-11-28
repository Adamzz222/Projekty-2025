param(
    [string]$Distribution = 'Ubuntu',
    [ValidateSet('clean', 'worn', 'cut', 'severe')][string]$Damage = 'worn',
    [ValidateRange(0, 4294967295)][long]$DamageSeed = 17,
    [ValidateRange(0, 1)][double]$Speed = 0,
    [ValidateRange(5, 30)][double]$Height = 30,
    [ValidateRange(10, 300)][double]$Duration = 180,
    [ValidateSet('visible', 'late', 'lost', 'terminal-loss')][string]$Scenario = 'visible',
    [switch]$Headless
)
$ErrorActionPreference = 'Stop'
try {
    $modulePath = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
    $linuxPathLines = & wsl.exe --distribution $Distribution --exec wslpath -a -u $modulePath
    if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve module path in WSL.' }
    $linuxModulePath = ($linuxPathLines | Select-Object -Last 1).Trim()
    if (-not $linuxModulePath.StartsWith('/')) { throw 'Invalid WSL path.' }
    $culture = [System.Globalization.CultureInfo]::InvariantCulture
    $launchArgs = @('--distribution', $Distribution, '--exec',
        "$linuxModulePath/.venv/bin/python", "$linuxModulePath/tools/run_damaged_landing.py",
        '--damage', $Damage, '--damage-seed', $DamageSeed.ToString($culture),
        '--speed', $Speed.ToString($culture), '--height', $Height.ToString($culture),
        '--duration', $Duration.ToString($culture), '--scenario', $Scenario)
    if ($Headless) { $launchArgs += '--headless' }
    Write-Host "Gepard landing: physical board damage '$Damage', seed $DamageSeed"
    Write-Host 'Same detector and controller; downward camera and GPS error 7 m.'
    Write-Host 'Initial GPS alignment and takeoff can take 1-2 minutes.'
    & wsl.exe @launchArgs
    exit $LASTEXITCODE
}
catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
    exit 1
}
