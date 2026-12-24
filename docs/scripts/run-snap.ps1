param([string]$Image = 'D:\hackios\out\fdT.img',
      [string]$Tag = 'run29',
      [int]$Snaps = 10,
      [int]$GapSeconds = 15)
$ErrorActionPreference = 'Continue'
$tmp = 'C:\Users\18246\Documents\deepseek-harness\default-workspace\.tmp'
New-Item -ItemType Directory -Force -Path $tmp | Out-Null
$env:TEMP = $tmp; $env:TMP = $tmp
$adb = 'C:\Users\18246\Documents\deepseek-harness\default-workspace\tools\platform-tools\adb.exe'
$fb  = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\fastboot.exe"
$dir = "D:\hackios\out\$Tag"; New-Item -ItemType Directory -Force -Path $dir | Out-Null

function Invoke-Fb {
  param([string[]]$FbArgs, [int]$TimeoutMs = 25000)
  $p = Start-Process -FilePath $fb -ArgumentList $FbArgs -NoNewWindow -PassThru
  if (-not $p.WaitForExit($TimeoutMs)) { $p.Kill(); return $false }
  return $true
}

function Wait-Loader([int]$Seconds = 60) {
  for ($i = 0; $i -lt ($Seconds * 2); $i++) {
    if ((((& $fb devices 2>$null) -join ' ')) -match 'xnuloader') { return $true }
    Start-Sleep -Milliseconds 500
  }
  return $false
}

# 1. bootloader
& $adb reboot bootloader 2>&1 | Out-Null
$ok = $false
for ($i = 0; $i -lt 30; $i++) {
  Start-Sleep -Milliseconds 800
  if (((& $fb devices 2>$null) -join ' ') -match 'fastboot') { $ok = $true; break }
}
if (-not $ok) { 'FAIL: bootloader not reached'; exit 1 }
'bootloader ok'

# 2. memory boot
$out = & $fb boot $Image 2>&1 | Out-String
'boot: ' + (($out -split "`n" | Where-Object { $_ -match 'Sending|Booting|FAILED' }) -join ' | ')

# 3. our loader
if (-not (Wait-Loader 45)) { 'FAIL: xnuloader not seen'; exit 1 }
'xnuloader ok'

# 4. run the kernel
$null = Invoke-Fb -FbArgs @('-s', 'xnuloader', 'oem', 'run') -TimeoutMs 20000
'oem run sent'

# 5. snapshots; the loader's USB drops for a few seconds right after the kernel starts, so wait
#    for it to come back instead of giving up
$best = ''; $bestLen = 0
for ($i = 0; $i -lt $Snaps; $i++) {
  Start-Sleep -Seconds $GapSeconds
  if (-not (Wait-Loader 60)) { "loader gone for good at snapshot $i"; break }
  if (-not (Invoke-Fb -FbArgs @('-s', 'xnuloader', 'oem', 'log') -TimeoutMs 20000)) { "oem log timed out at snapshot $i"; break }
  $f = Join-Path $dir ("live$i.txt")
  if (-not (Invoke-Fb -FbArgs @('-s', 'xnuloader', 'get_staged', $f) -TimeoutMs 40000)) { "get_staged timed out at snapshot $i"; break }
  if (Test-Path $f) {
    $len = (Get-Item $f).Length
    "snap $i len=$len"
    if ($len -gt $bestLen) { $bestLen = $len; $best = $f }
  }
}
"best=$best len=$bestLen"
if ($best) {
  '---- tail of the largest snapshot ----'
  Get-Content $best -Tail 25
}
'===== done ====='
