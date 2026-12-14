$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')
if (Test-Path '..\rust_learn\scripts\env.ps1') {
    . ..\rust_learn\scripts\env.ps1
}

Write-Host "=== 1. Cargo unit tests (arm-kinematics & workspace) ==="
cargo test --workspace
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "=== 2. Cargo clippy (-D warnings) ==="
cargo clippy --workspace --all-targets -- -D warnings
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "=== 3. Build arm-demo ==="
cargo build -p arm-demo
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "=== 4. Headless deterministic scenario (Pick-and-Place + Obstacle + E-Stop) ==="
New-Item -ItemType Directory -Force -Path data, artifacts | Out-Null
Remove-Item -Force -ErrorAction SilentlyContinue data\qa.sqlite, data\qa.sqlite-wal, data\qa.sqlite-shm
.\target\debug\arm-demo.exe --db data\qa.sqlite --pack content\arm-cell scenario scenarios\pick_and_place.scenario.json
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "=== 5. GPU smoke screenshot ==="
.\target\debug\arm-demo.exe --db data\qa.sqlite play --start --smoke-frames 30 --screenshot artifacts\arm-cell-smoke.png
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "=== ALL VERIFICATION CHECKS PASSED ==="
