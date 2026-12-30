param(
    [Parameter(Mandatory = $true)]
    [string]$RemoteHost,
    [ValidateSet("verify", "test", "arm-check", "sitl", "sitl-udp", "build-x7", "flash-x7")]
    [string]$Mode = "verify",
    [string]$RemoteDir = "~/Projects/rustpilot"
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot

Write-Host "[1/2] Syncing $RepoRoot -> ${RemoteHost}:${RemoteDir} ..." -ForegroundColor Cyan
$TarPath = Join-Path $env:TEMP "rustpilot-sync.tar"
if (Test-Path $TarPath) { Remove-Item $TarPath -Force }

Push-Location $RepoRoot
try {
    tar --exclude='.git' --exclude='target' --exclude='*.bin' -cf $TarPath .
} finally {
    Pop-Location
}

ssh -o BatchMode=yes $RemoteHost "mkdir -p $RemoteDir"
if ($LASTEXITCODE -ne 0) { throw "ssh mkdir failed" }
scp -o BatchMode=yes -q $TarPath "${RemoteHost}:/tmp/rustpilot-sync.tar"
if ($LASTEXITCODE -ne 0) { throw "scp sync archive failed" }
ssh -o BatchMode=yes $RemoteHost "tar -xf /tmp/rustpilot-sync.tar -C $RemoteDir && rm -f /tmp/rustpilot-sync.tar"
if ($LASTEXITCODE -ne 0) { throw "remote tar extract failed" }
Remove-Item $TarPath -Force

Write-Host "[2/2] Running mode '$Mode' on $RemoteHost ..." -ForegroundColor Cyan
$EnvSetup = "source ~/.cargo/env 2>/dev/null; cd $RemoteDir"

switch ($Mode) {
    "verify" {
        ssh -o BatchMode=yes $RemoteHost "$EnvSetup && cargo test --workspace && cargo run --bin board-gen -- boards && cargo run --bin param-meta-gen -- --out target/apm.pdef.xml && cargo check --target thumbv7em-none-eabihf -p rp-math -p rp-bus -p rp-pal -p rp-params -p rp-estimator -p rp-control -p rp-flight-core -p rp-vehicles -p rp-ap-compat -p rp-protocols -p rp-drivers -p rp-logger -p rp-scripting -p rp-hal-stm32 -p rp-hal-imxrt -p rp-hal-gd32 && cargo run --bin rustpilot-sitl -- --steps 2000 --log target/sitl_verify.bin"
    }
    "test" {
        ssh -o BatchMode=yes $RemoteHost "$EnvSetup && cargo test --workspace"
    }
    "arm-check" {
        ssh -o BatchMode=yes $RemoteHost "$EnvSetup && cargo check --target thumbv7em-none-eabihf -p rp-math -p rp-bus -p rp-pal -p rp-params -p rp-estimator -p rp-control -p rp-flight-core -p rp-vehicles -p rp-ap-compat -p rp-protocols -p rp-drivers -p rp-logger -p rp-scripting -p rp-hal-stm32 -p rp-hal-imxrt -p rp-hal-gd32"
    }
    "sitl" {
        ssh -o BatchMode=yes $RemoteHost "$EnvSetup && cargo run --bin rustpilot-sitl -- --steps 4000 --log target/sitl.bin"
    }
    "sitl-udp" {
        ssh -o BatchMode=yes $RemoteHost "$EnvSetup && cargo run --bin rustpilot-sitl -- --udp 0.0.0.0:14550 --realtime"
    }
    "build-x7" {
        ssh -o BatchMode=yes $RemoteHost "$EnvSetup && cargo run --bin board-gen -- boards && cd boards/cuav-x7plus && cargo build --release"
    }
    "flash-x7" {
        ssh -o BatchMode=yes $RemoteHost "$EnvSetup && cd boards/cuav-x7plus && cargo build --release && openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -c 'adapter speed 2000' -c 'program target/thumbv7em-none-eabihf/release/rustpilot-cuav-x7plus verify reset exit'"
    }
}
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}
