param(
    [string]$Message = ""
)
$ErrorActionPreference = "Stop"
$git  = "C:\Program Files\Git\cmd\git.exe"
$src  = "c:\Users\ADMIN\Desktop\ECG\Firmware Test (main)\LoRa_STM32_LowPower_V2_OTA"
$repo = "c:\Users\ADMIN\Desktop\ECG\Firmware Test (main)\_SamSara_Git"
$dst  = Join-Path $repo "LoRa_STM32_V2"

if (-not (Test-Path (Join-Path $repo ".git"))) {
    & $git clone https://github.com/BachVan-hust/Project-Sam-Sara_v1.git $repo
}

if (Test-Path $dst) {
    Remove-Item -Path $dst -Recurse -Force
}
New-Item -ItemType Directory -Path $dst -Force | Out-Null

Get-ChildItem -Path $src -Exclude "logs",".pio",".git","__pycache__" | ForEach-Object {
    Copy-Item -Path $_.FullName -Destination $dst -Recurse -Force
}
# Clean any nested __pycache__ or .pyc
Get-ChildItem -Path $dst -Recurse -Include "__pycache__","*.pyc" -Force -ErrorAction SilentlyContinue | Remove-Item -Recurse -Force -ErrorAction SilentlyContinue

& $git -C $repo config user.name  "BachVan-hust"
& $git -C $repo config user.email "BachVan-hust@users.noreply.github.com"
& $git -C $repo add "LoRa_STM32_V2"

$status = & $git -C $repo status --porcelain "LoRa_STM32_V2"
if (-not $status) {
    Write-Output "NO_CHANGES_TO_COMMIT"
    exit 0
}

if (-not $Message) {
    $Message = "Update LoRa_STM32_V2 (LowPower V2 + 500Hz ECG DSP + OTA) - " + (Get-Date -Format "yyyy-MM-dd HH:mm")
}
& $git -C $repo commit -m $Message
& $git -C $repo push origin main
