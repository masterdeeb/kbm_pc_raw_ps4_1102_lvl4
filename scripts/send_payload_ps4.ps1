# PowerShell 1-Click PS4 11.02 BinLoader Sender (Port 9090)
# Target Console IP: 192.168.1.50 | Payload: kbm_pc_raw.bin
param(
    [string]$Ps4Ip = "192.168.1.50",
    [int]$BinPort = 9090,
    [string]$PayloadPath = ".\kbm_pc_raw.bin"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path $PayloadPath)) {
    Write-Error "kbm_pc_raw.bin not found! Download it from GitHub Actions Artifacts first."
    exit 1
}

Write-Host "Sending $PayloadPath to PS4 11.02 ($($Ps4Ip):$BinPort)..." -ForegroundColor Cyan
$bytes = [System.IO.File]::ReadAllBytes((Resolve-Path $PayloadPath))
$client = New-Object System.Net.Sockets.TcpClient
$client.Connect($Ps4Ip, $BinPort)
$stream = $client.GetStream()
$stream.Write($bytes, 0, $bytes.Length)
$stream.Flush()
$stream.Close()
$client.Close()

Write-Host "Done! kbm_pc_raw.bin is now running on your PS4." -ForegroundColor Green
Write-Host "Use Shift + PageUp / PageDown to change sensitivity (1 to 10)." -ForegroundColor Yellow
