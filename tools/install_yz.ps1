param(
    [Parameter(Mandatory=$true)][string]$Target,
    [string]$Source = ''
)
$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrWhiteSpace($Source)) { $Source = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path) }
function Get-YZFileSha([string]$Path) {
    $stream = [IO.File]::OpenRead($Path)
    $algorithm = [Security.Cryptography.SHA256]::Create()
    try { return [BitConverter]::ToString($algorithm.ComputeHash($stream)).Replace('-','').ToLowerInvariant() }
    finally { $stream.Dispose(); $algorithm.Dispose() }
}
$sourceAbs = (Resolve-Path -LiteralPath $Source).Path.TrimEnd('\','/')
if (-not (Test-Path -LiteralPath $Target)) { New-Item -ItemType Directory -Path $Target | Out-Null }
$targetAbs = (Resolve-Path -LiteralPath $Target).Path.TrimEnd('\','/')
if ($sourceAbs -eq $targetAbs) { throw '请先解压至新目录；Source和Target不能相同。' }
$manifestPath = Join-Path $sourceAbs 'delivery_source_manifest.json'
$manifest = Get-Content -LiteralPath $manifestPath -Raw -Encoding UTF8 | ConvertFrom-Json
$protected = @('configs/tcp_guard_reference.json','configs/tcp_guard_alarm.json','configs/h_local_paths.json','configs/h_site.json','configs/h_config.json','configs/h_yz_site.json','configs/h_yz_config.json','configs/h2_site_registration.json','configs/h_xy_calibration.json','calibrations/selected.json')
$preserved = @(); $installed = @()
foreach ($relative in $protected) {
    $existing = Join-Path $targetAbs $relative
    if (Test-Path -LiteralPath $existing) { $preserved += @{file=$relative;sha256=(Get-YZFileSha $existing)} }
}
foreach ($entry in $manifest) {
    $relative = [string]$entry.file
    if ([IO.Path]::IsPathRooted($relative) -or $relative.Split('/').Contains('..')) { throw ('不安全的清单路径: '+$relative) }
    $from = [IO.Path]::GetFullPath((Join-Path $sourceAbs $relative))
    $to = [IO.Path]::GetFullPath((Join-Path $targetAbs $relative))
    if (-not $from.StartsWith($sourceAbs+[IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase) -or -not $to.StartsWith($targetAbs+[IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase)) { throw '清单路径越界。' }
    if ((Get-YZFileSha $from) -ne $entry.sha256) { throw ('来源摘要不符: '+$relative) }
    if ($protected -contains $relative -and (Test-Path -LiteralPath $to)) {
        continue
    }
    New-Item -ItemType Directory -Force -Path (Split-Path -Parent $to) | Out-Null
    Copy-Item -LiteralPath $from -Destination $to -Force
    if ((Get-YZFileSha $to) -ne $entry.sha256) { throw ('安装后摘要不符: '+$relative) }
    $installed += $relative
}
foreach ($item in $preserved) {
    if ((Get-YZFileSha (Join-Path $targetAbs $item.file)) -ne $item.sha256) { throw '现场文件在安装期间变化，请人工核查。' }
}
$profileErrors = @()
try {
    $configuration = Get-Content -LiteralPath (Join-Path $targetAbs 'configs/h_yz_config.json') -Raw -Encoding UTF8 | ConvertFrom-Json
    if ($configuration.experiment_plane -ne 'YZ' -or ($configuration.base_axes -join ',') -ne 'Y,Z') { $profileErrors += 'h_yz_config.json必须显式绑定YZ及[Y,Z]，旧值仅供历史离线。' }
    $sitePath = [string]$configuration.site_file
    if (-not [IO.Path]::IsPathRooted($sitePath)) { $sitePath = Join-Path $targetAbs $sitePath }
    $siteConfiguration = Get-Content -LiteralPath $sitePath -Raw -Encoding UTF8 | ConvertFrom-Json
    if ($siteConfiguration.camera.serial -ne 'DA8770877') { $profileErrors += 'YZ相机配置须绑定DA8770877。' }
} catch { $profileErrors += ('YZ配置待核查: '+$_.Exception.Message) }
$receipt = @{source=$sourceAbs;target=$targetAbs;at=(Get-Date).ToString('o');installed=$installed;preserved=$preserved;motion_sends=0;SDK_connections=0;yz_profile_valid=($profileErrors.Count -eq 0);profile_errors=$profileErrors}
$receipt | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath (Join-Path $targetAbs 'yz_install_receipt.json') -Encoding UTF8
Write-Output ('已安装 '+$installed.Count+' 个文件；保留 '+$preserved.Count+' 个已有现场文件。先核对YZ配置，再从BAT进入设中心/标定流程。')
if ($profileErrors.Count) { Write-Output ('现场运动保持阻塞，请先修正保留的配置: '+($profileErrors -join '; ')) }

