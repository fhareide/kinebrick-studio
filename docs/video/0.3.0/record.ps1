# Records the 0.3.0 video's shots, each in its own window, into target/video-0.3.0/<shot>/video.mp4.
# Shots showing the app's panes are recorded at 2560x1440. Showcase shots are recorded at
# 3840x2160: the UI stays at 100%, so the 3D view is about 2200x1250, enough to crop to a full
# 1080p frame in Resolve.
# Captions and title cards are left out (--no-captions); the UI shots keep the cursor and keys,
# the showcase shots leave them out too (--no-cursor).
#
#   .\docs\video\0.3.0\record.ps1              # every shot
#   .\docs\video\0.3.0\record.ps1 3a-cam 4b-seesaw
param([string[]]$Shots)

$ErrorActionPreference = 'Stop'
$root = Resolve-Path "$PSScriptRoot\..\..\.."
$exe = Join-Path $root 'target\release\kinebrick-studio.exe'
$out = Join-Path $root 'target\video-0.3.0'
$uiShots = '1a-snap-gear', '1b-place-pin', '1c-submodel', '2a-chain', '2b-band', '2c-hose', '2d-cable', '5a-controllers'

$recipes = Get-ChildItem "$PSScriptRoot\*.ron" | Sort-Object Name
if ($Shots) { $recipes = $recipes | Where-Object { $Shots -contains $_.BaseName } }
$failed = @()
foreach ($r in $recipes) {
    $ui = $uiShots -contains $r.BaseName
    $size = if ($ui) { '2560x1440' } else { '3840x2160' }
    $argv = @('--record-tutorial', "`"$($r.FullName)`"", '--no-captions', '--size', $size, '--out', "`"$out`"")
    if (-not $ui) { $argv += '--no-cursor' }
    Write-Host "recording $($r.BaseName) at $size"
    $p = Start-Process -FilePath $exe -ArgumentList $argv -Wait -PassThru -NoNewWindow
    if ($p.ExitCode -ne 0) { $failed += $r.BaseName }
}
if ($failed) { Write-Host "failed: $($failed -join ', ')"; exit 1 }
Write-Host "done: $out"
