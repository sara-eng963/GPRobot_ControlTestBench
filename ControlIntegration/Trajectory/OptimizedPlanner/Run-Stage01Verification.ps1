param(
    [string]$SourceRoot = (Join-Path $PSScriptRoot '../../../../Simulation-ControlGP-performance'),
    [string]$Matlab = 'C:/Program Files/MATLAB/R2025b/bin/matlab.exe',
    [string]$GitExecutable
)
$ErrorActionPreference = 'Stop'
$source = (Resolve-Path -LiteralPath $SourceRoot).Path
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../..')).Path
$manifest = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'dependency-manifest.json') -Raw | ConvertFrom-Json
if (-not $GitExecutable) {
    $git = Get-Command git -ErrorAction SilentlyContinue
    if ($git) {
        $GitExecutable = $git.Source
    } else {
        $GitExecutable = Get-ChildItem "$env:LOCALAPPDATA/GitHubDesktop/app-*/resources/app/git/cmd/git.exe" |
            Select-Object -Last 1 -ExpandProperty FullName
    }
}
if (-not $GitExecutable) { throw 'Pass the local Git executable with -GitExecutable.' }
$revision = & $GitExecutable --no-optional-locks -c "safe.directory=$source" -C $source rev-parse HEAD
if ($LASTEXITCODE -ne 0 -or $revision -ne $manifest.sourceRevision) { throw 'Source checkout does not match the pinned revision.' }
$changes = & $GitExecutable --no-optional-locks -c "safe.directory=$source" -C $source status --porcelain --untracked-files=no
if ($LASTEXITCODE -ne 0 -or $changes) { throw 'The pinned source checkout has tracked modifications.' }
$results = Join-Path $root 'evidence/trajectory-integration/stage-01'
$log = Join-Path $root 'outputs/stage01-verification.log'
New-Item -ItemType Directory -Path (Split-Path -Parent $log) -Force | Out-Null
# MATLAB gets filesystem paths as data, without interpolating them into code.
$env:TRAJECTORY_STAGE01_SOURCE_ROOT = $source
$env:TRAJECTORY_STAGE01_EVIDENCE_DIR = $results
Push-Location -LiteralPath $root
try {
    & $Matlab -wait -logfile $log -batch "addpath(fullfile(pwd,'ControlIntegration','Trajectory','OptimizedPlanner')); runStage01Verification(getenv('TRAJECTORY_STAGE01_SOURCE_ROOT'),getenv('TRAJECTORY_STAGE01_EVIDENCE_DIR'));"
    if ($LASTEXITCODE -ne 0) { throw "MATLAB compatibility checks failed. See $log" }
} finally {
    Pop-Location
    Remove-Item Env:TRAJECTORY_STAGE01_SOURCE_ROOT -ErrorAction SilentlyContinue
    Remove-Item Env:TRAJECTORY_STAGE01_EVIDENCE_DIR -ErrorAction SilentlyContinue
}
