# Push LoRa_STM32_V2.2 len GitHub BachVan-hust/Project-Sam-Sara_v1 (nhanh main)
# Khong can thiep vao thu muc LoRa_STM32_V2 hay cac thu muc khac.
$ErrorActionPreference = "Continue"

$ws      = "c:\Users\ADMIN\Desktop\ECG\Firmware Test (main)"
$src     = Join-Path $ws "LoRa_STM32_V2.2"
$gitRepo = Join-Path $ws "_SamSara_Git"
$dst     = Join-Path $gitRepo "LoRa_STM32_V2.2"

if (-not (Test-Path $gitRepo)) {
    Write-Error "Khong tim thay repo _SamSara_Git tai $gitRepo"
    exit 1
}

git -C $gitRepo fetch origin
git -C $gitRepo checkout main
git -C $gitRepo pull origin main --ff-only

if (-not (Test-Path $dst)) { New-Item -ItemType Directory -Path $dst -Force | Out-Null }

# Dong bo code + tools + map points (bo qua build, __pycache__, csv/log tam)
robocopy $src $dst /MIR /XD .pio __pycache__ /XF *.pyc ui_crash.log ui_settings.json lora_channel_*.csv lora_raw_*.log session_*.csv /NFL /NDL /NJH /NJS | Out-Null

git -C $gitRepo add LoRa_STM32_V2.2
$status = git -C $gitRepo status --porcelain LoRa_STM32_V2.2
if (-not $status) {
    Write-Host "Khong co thay doi nao trong LoRa_STM32_V2.2 de push."
    exit 0
}

$msg = if ($args.Count -gt 0) { $args[0] } else { "Release LoRa_STM32_V2.2: V2.1 base + Closed-Loop ADR truth & auto-resync + verified TX/RX builds" }
git -C $gitRepo commit -m $msg
git -C $gitRepo push origin main
exit $LASTEXITCODE
