param([switch]$SyncOnly, [switch]$Evaluation)

$ErrorActionPreference = 'Stop'
$dist = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\ORDA_Qualifier')).Path
$source = Join-Path $PSScriptRoot 'ORDA\ORDA_Qualifier\ros2_ws\src\hanyang_autonomy'
$target = Join-Path $dist 'ros2_ws\src\hanyang_autonomy'
$launcher = Join-Path $dist 'scripts\windows-native.ps1'

foreach ($required in @((Join-Path $source 'package.xml'), $launcher, (Join-Path $dist 'simulator\ORDA_Qualifier.exe'))) {
    if (!(Test-Path -LiteralPath $required -PathType Leaf)) {
        throw "Required file missing: $required"
    }
}
if (Get-Process -Name ORDA_Qualifier -ErrorAction SilentlyContinue) {
    throw 'Close the running ORDA simulator before syncing.'
}
if ((Resolve-Path -LiteralPath $target).Path -ne $target) {
    throw 'Unexpected participant package path.'
}

$backup = Join-Path $dist ('backup-participant-' + (Get-Date -Format yyyyMMdd-HHmmss-fff))
New-Item -ItemType Directory -Path $backup | Out-Null
$stage = Join-Path $backup incoming
$previous = Join-Path $backup hanyang_autonomy
Copy-Item -LiteralPath $source -Destination $stage -Recurse
Move-Item -LiteralPath $target -Destination $previous
try {
    Move-Item -LiteralPath $stage -Destination $target
} catch {
    Move-Item -LiteralPath $previous -Destination $target
    throw
}

Write-Host "Synced participant package: $target"
Write-Host "Backup: $previous"
if (!$SyncOnly) {
    try {
        & $launcher -Mode Run -Evaluation:$Evaluation
    } finally {
        # Keep each run's logs (the launcher overwrites logs/native-ros*.log on every run).
        $keep = Join-Path $dist ('logs\runs\' + (Get-Date -Format yyyyMMdd-HHmmss))
        New-Item -ItemType Directory -Force -Path $keep | Out-Null
        Get-ChildItem -LiteralPath (Join-Path $dist 'logs') -Filter 'native-ros*.log' -File |
            Copy-Item -Destination $keep
        Write-Host "Logs kept: $keep"
    }
}
