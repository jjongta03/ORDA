# Unattended ORDA runs: for each variant, sync the checked-out package, apply parameter overrides to the
# deployed config/fast.yaml, then run the simulator in evaluation mode N times. Each run ends when a new
# race-*.json appears (or after -TimeoutSec); the simulator is then closed and the next run starts.
# Results: ORDA_Qualifier\results\<Tag>\<variant>\, logs: ORDA_Qualifier\logs\runs\<Tag>-<variant>-<n>\
#
#   .\run_orda_batch.ps1                      # variants from orda_variants.txt, 3 runs each
#   .\run_orda_batch.ps1 -Runs 5 -Tag v12
#
# orda_variants.txt: one variant per line:  name | key=value, key=value   (empty after | = no override)
param([int]$Runs = 3, [string]$Tag = ('batch-' + (Get-Date -Format MMdd-HHmm)),
      [string]$VariantsFile = (Join-Path $PSScriptRoot 'orda_variants.txt'), [int]$TimeoutSec = 180)

$ErrorActionPreference = 'Stop'
$dist = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..\ORDA_Qualifier')).Path
$launcher = Join-Path $dist 'scripts\windows-native.ps1'
$results = Join-Path $dist 'results'
$yaml = Join-Path $dist 'ros2_ws\src\hanyang_autonomy\config\fast.yaml'

$variants = @()
if (Test-Path -LiteralPath $VariantsFile) {
    foreach ($line in Get-Content -LiteralPath $VariantsFile -Encoding UTF8) {
        $t = $line.Trim()
        if ($t -eq '' -or $t.StartsWith('#')) { continue }
        $parts = $t.Split('|', 2)
        $over = @{}
        if ($parts.Count -gt 1) {
            foreach ($kv in $parts[1].Split(',')) {
                $p = $kv.Trim()
                if ($p -eq '') { continue }
                $k, $v = $p.Split('=', 2)
                $over[$k.Trim()] = $v.Trim()
            }
        }
        $variants += [pscustomobject]@{ Name = $parts[0].Trim(); Over = $over }
    }
}
if ($variants.Count -eq 0) { $variants = @([pscustomobject]@{ Name = 'base'; Over = @{} }) }

$summary = @()
foreach ($var in $variants) {
    Write-Host "=== variant $($var.Name) ===" -ForegroundColor Cyan
    & (Join-Path $PSScriptRoot 'run_orda.ps1') -SyncOnly
    if ($var.Over.Count -gt 0) {
        $text = [System.IO.File]::ReadAllText($yaml)
        foreach ($k in $var.Over.Keys) {
            $pattern = '(?m)^(\s+' + [regex]::Escape($k) + ':\s*)[^\r\n#]*'
            if (-not [regex]::IsMatch($text, $pattern)) { throw "Parameter not found in fast.yaml: $k" }
            $text = [regex]::Replace($text, $pattern, '${1}' + $var.Over[$k])
            Write-Host "  override $k = $($var.Over[$k])"
        }
        [System.IO.File]::WriteAllText($yaml, $text)
    }
    $outDir = Join-Path $results (Join-Path $Tag $var.Name)
    New-Item -ItemType Directory -Force -Path $outDir | Out-Null
    for ($i = 1; $i -le $Runs; $i++) {
        Write-Host "--- $($var.Name) run $i/$Runs ---"
        $before = @(Get-ChildItem -LiteralPath $results -Filter 'race-*.json' -File | ForEach-Object Name)
        $proc = Start-Process powershell.exe -PassThru -WindowStyle Minimized -ArgumentList @(
            '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', ('"' + $launcher + '"'), '-Mode', 'Run', '-Evaluation')
        $start = Get-Date; $found = $null
        while (((Get-Date) - $start).TotalSeconds -lt $TimeoutSec -and -not $proc.HasExited) {
            Start-Sleep -Seconds 2
            $new = @(Get-ChildItem -LiteralPath $results -Filter 'race-*.json' -File | Where-Object { $before -notcontains $_.Name })
            if ($new.Count -gt 0) { Start-Sleep -Seconds 2; $found = $new[0]; break }
        }
        Get-Process -Name ORDA_Qualifier -ErrorAction SilentlyContinue | Stop-Process
        if (-not $proc.WaitForExit(40000)) { Write-Warning 'launcher still running'; }
        $keep = Join-Path $dist ('logs\runs\' + $Tag + '-' + $var.Name + '-' + $i)
        New-Item -ItemType Directory -Force -Path $keep | Out-Null
        Get-ChildItem -LiteralPath (Join-Path $dist 'logs') -Filter 'native-ros*.log' -File | Copy-Item -Destination $keep
        if ($found) {
            Move-Item -LiteralPath $found.FullName -Destination $outDir
            $r = Get-Content -LiteralPath (Join-Path $outDir $found.Name) -Raw | ConvertFrom-Json
            $line = '{0,-14} run {1}: {2} total {3:N2} + penalty {4} laps {5}' -f $var.Name, $i, $r.status, $r.totalSeconds, $r.penaltySeconds, (($r.lapSeconds | ForEach-Object { '{0:N2}' -f $_ }) -join ' / ')
        } else {
            $line = '{0,-14} run {1}: no result (timeout {2} s)' -f $var.Name, $i, $TimeoutSec
        }
        Write-Host $line; $summary += $line
        Start-Sleep -Seconds 3
    }
}
& (Join-Path $PSScriptRoot 'run_orda.ps1') -SyncOnly | Out-Null    # leave the plain checked-out config deployed
$summary | Set-Content -LiteralPath (Join-Path $results (Join-Path $Tag 'summary.txt')) -Encoding UTF8
Write-Host "`n=== summary ===" -ForegroundColor Cyan; $summary | ForEach-Object { Write-Host $_ }
