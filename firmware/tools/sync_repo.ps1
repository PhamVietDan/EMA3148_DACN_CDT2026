# 1. Refreshes this folder with the pieces kept in the shared F405 working folder (GCS, host tests, analysis tools,
#    PROJECT_PLAN.md, PROGRESS.md), so D:\Drone_H743 alone holds every file listed in tools\phan_cong\ and can be
#    sent to the team as it is.
# 2. Mirrors it into <repo>\firmware of the group repository clone, ready for each member to commit their own files
#    (PHAN_CONG.md).
# Usage: .\tools\sync_repo.ps1 [-Repo D:\EMA3148_DACN_CDT2026] [-Shared D:\Drone] [-NoRepo]
# Not published: build output, IDE settings, flight logs, CLAUDE.md, commit_phan_cong.ps1 (all in .gitignore too),
# and firmware\.agents (teammate's files, kept as they are in the repo).
param([string]$Repo = "D:\EMA3148_DACN_CDT2026", [string]$Shared = "D:\Drone", [switch]$NoRepo)
$src = Split-Path $PSScriptRoot -Parent

# 1. Shared pieces -> this folder. Only the published files: no flight logs, no __pycache__.
robocopy (Join-Path $Shared "gcs") (Join-Path $src "gcs") gcs.py requirements.txt /NFL /NDL /NJH /NP | Out-Null
robocopy (Join-Path $Shared "tests") (Join-Path $src "tests") /MIR /XD __pycache__ /NFL /NDL /NJH /NP | Out-Null
robocopy (Join-Path $Shared "tools") (Join-Path $src "tools") flow_cal.py replay_kf.py /NFL /NDL /NJH /NP | Out-Null
robocopy $Shared $src PROJECT_PLAN.md PROGRESS.md /NFL /NDL /NJH /NP | Out-Null
if ($LASTEXITCODE -ge 8) { Write-Error "robocopy loi $LASTEXITCODE"; exit 1 }

# Every file of the ownership lists must exist here (paths in the lists start with firmware/).
$missing = @()
foreach ($list in Get-ChildItem (Join-Path $src "tools\phan_cong") -Filter *.txt) {
    foreach ($p in Get-Content $list.FullName) {
        if ($p -and -not (Test-Path (Join-Path $src ($p -replace '^firmware/', '')))) { $missing += "$($list.Name): $p" }
    }
}
if ($missing) { $missing | ForEach-Object { Write-Host "THIEU $_" -ForegroundColor Red }; exit 1 }
if ($NoRepo) { Write-Host "Da cap nhat $src (khong dong bo repo)."; exit 0 }

# 2. This folder -> repo. Excluded names are neither copied nor deleted in the destination.
$dst = Join-Path $Repo "firmware"
if (-not (Test-Path (Join-Path $Repo ".git"))) { Write-Error "Khong thay repo git o $Repo"; exit 1 }
$xd = @(".git", "build", "Debug", "Release", ".metadata", ".settings", ".vscode", "__pycache__", ".agents", "logs")
$xf = @("*.launch", "*.pyc", "CLAUDE.md", "commit_phan_cong.ps1")
robocopy $src $dst /MIR /XD @xd /XF @xf /NFL /NDL /NJH /NP | Out-Null
if ($LASTEXITCODE -ge 8) { Write-Error "robocopy loi $LASTEXITCODE"; exit 1 }
git -C $Repo status --short
exit 0
