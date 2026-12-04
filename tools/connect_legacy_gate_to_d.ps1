$ErrorActionPreference='Stop'
$workspaceDirectory=Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$oldGatePath=[IO.Path]::GetFullPath((Join-Path $workspaceDirectory '.h_hardware_sessions'))
$dBasePath='D:\UR10_Data\H_GROUP'
$dGatePath=Join-Path $dBasePath '.h_hardware_sessions'
if (-not $oldGatePath.StartsWith($workspaceDirectory+[IO.Path]::DirectorySeparatorChar,[StringComparison]::OrdinalIgnoreCase)) { throw 'Legacy gate path escaped workspace.' }
if (-not ([IO.Path]::GetFullPath($dGatePath)).StartsWith($dBasePath+'\',[StringComparison]::OrdinalIgnoreCase)) { throw 'D gate path escaped intended directory.' }
$active=@(Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^python(w)?\.exe$' -and $_.CommandLine -like ('*'+$workspaceDirectory+'*') })
if ($active.Count) { throw 'A legacy C program is still running; the session namespace was not moved.' }
if (@(Get-ChildItem -LiteralPath $oldGatePath -Filter '*.json' -ErrorAction SilentlyContinue).Count -or @(Get-ChildItem -LiteralPath $dGatePath -Filter '*.json' -ErrorAction SilentlyContinue).Count) { throw 'A cabinet lock still needs its existing recovery workflow.' }
New-Item -ItemType Directory -Path $dGatePath -Force | Out-Null
$oldItem=Get-Item -LiteralPath $oldGatePath -Force
$backupPath=$null
if ($oldItem.Attributes -band [IO.FileAttributes]::ReparsePoint) {
    if ([IO.Path]::GetFullPath([string]$oldItem.Target).TrimEnd('\') -ne $dGatePath.TrimEnd('\')) { throw 'An unexpected legacy junction already exists.' }
} else {
    $unexpected=@(Get-ChildItem -LiteralPath $oldGatePath -Force | Where-Object { $_.PSIsContainer -or $_.Extension -ne '.mutex' })
    if ($unexpected.Count) { throw 'Unexpected legacy state needs review before moving.' }
    $backupPath=Join-Path $dBasePath ('legacy_mutex_backup_'+[Guid]::NewGuid().ToString('N'))
    if (-not ([IO.Path]::GetFullPath($backupPath)).StartsWith($dBasePath+'\',[StringComparison]::OrdinalIgnoreCase)) { throw 'Backup path escaped intended D directory.' }
    Move-Item -LiteralPath $oldGatePath -Destination $backupPath
    try { New-Item -ItemType Junction -Path $oldGatePath -Value $dGatePath | Out-Null }
    catch { Move-Item -LiteralPath $backupPath -Destination $oldGatePath; throw }
}
$receipt=@{legacy_path=$oldGatePath;physical_data_directory=$dGatePath;backup_directory=$backupPath;legacy_and_D_versions_share_one_gate=$true;active_locks_seen=$false;hardware_connections=0;motion_sends=0}
$receipt | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath (Join-Path $dBasePath 'legacy_gate_migration_receipt.json') -Encoding UTF8
$receipt | ConvertTo-Json -Depth 5
