param([Parameter(Mandatory=$true)][string]$OutcomeDirectory)
$ErrorActionPreference='Stop'
$allowedRoot='D:\UR10_Data\H_GROUP\network_fixes'
$out=[IO.Path]::GetFullPath($OutcomeDirectory)
if (-not $out.StartsWith($allowedRoot+'\',[StringComparison]::OrdinalIgnoreCase)) { throw 'Outcome must remain in the intended D folder.' }
New-Item -ItemType Directory -Path $out -Force | Out-Null
$result=@{started_at=(Get-Date).ToString('o');computer_ip='192.168.125.100';robot_ip='192.168.125.12';prefix_length=24;SDK_connections=0;motion_sends=0;state='starting'}
$createdAddresses=@();$dhcpBefore=$null;$nic=$null
try {
    if (-not ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) { throw 'Windows administrator rights are required to configure this network adapter.' }
    $nic=Get-NetAdapter -Name '以太网 2'
    if ($nic.InterfaceDescription -ne 'ASIX USB to Gigabit Ethernet Family Adapter' -or $nic.Status -ne 'Up') { throw 'The operator-confirmed ASIX Ethernet adapter is not present and Up.' }
    $addressesBefore=@(Get-NetIPAddress -InterfaceIndex $nic.ifIndex -AddressFamily IPv4)
    if (@($addressesBefore | Where-Object {$_.IPAddress -notlike '169.254.*' -and $_.IPAddress -ne '192.168.125.100'}).Count) { throw 'An unexpected configured IPv4 address needs review; no addresses were changed.' }
    if (@(Get-NetIPAddress -AddressFamily IPv4 | Where-Object {$_.IPAddress -eq '192.168.125.100' -and $_.InterfaceIndex -ne $nic.ifIndex}).Count) { throw 'The chosen address is already assigned to another local adapter.' }
    $dhcpBefore=(Get-NetIPInterface -InterfaceIndex $nic.ifIndex -AddressFamily IPv4).Dhcp.ToString()
    $wifiBefore=@(Get-NetIPAddress -InterfaceAlias 'WLAN' -AddressFamily IPv4 | Select-Object IPAddress,PrefixLength)
    $wifiDefaultBefore=@(Get-NetRoute -InterfaceAlias 'WLAN' -DestinationPrefix '0.0.0.0/0' | Select-Object NextHop,RouteMetric)
    $backup=@{adapter=($nic | Select-Object Name,InterfaceDescription,ifIndex,InterfaceGuid);dhcp=$dhcpBefore;
        addresses=@($addressesBefore | Select-Object IPAddress,PrefixLength,PrefixOrigin,SuffixOrigin,SkipAsSource);
        routes=@(Get-NetRoute -InterfaceIndex $nic.ifIndex -AddressFamily IPv4 | Select-Object DestinationPrefix,NextHop,RouteMetric);
        wifi=$wifiBefore;wifi_default_route=$wifiDefaultBefore}
    $backup | ConvertTo-Json -Depth 7 | Set-Content -LiteralPath (Join-Path $out 'before.json') -Encoding UTF8
    if (-not @($addressesBefore | Where-Object {$_.IPAddress -eq '192.168.125.100'}).Count) {
        New-NetIPAddress -InterfaceIndex $nic.ifIndex -IPAddress '192.168.125.100' -PrefixLength 24 -AddressFamily IPv4 | Out-Null
        $createdAddresses+='192.168.125.100'
    }
    # Preserve existing link-local reachability as well as the new robot subnet.
    foreach($old in $addressesBefore) {
        if (-not @(Get-NetIPAddress -InterfaceIndex $nic.ifIndex -IPAddress $old.IPAddress -ErrorAction SilentlyContinue).Count) {
            New-NetIPAddress -InterfaceIndex $nic.ifIndex -IPAddress $old.IPAddress -PrefixLength $old.PrefixLength -AddressFamily IPv4 | Out-Null
            $createdAddresses+=$old.IPAddress
        }
    }
    $deadline=(Get-Date).AddSeconds(8)
    do {
        $addressState=(Get-NetIPAddress -InterfaceIndex $nic.ifIndex -IPAddress '192.168.125.100').AddressState.ToString()
        if ($addressState -eq 'Duplicate') { throw 'Duplicate address detection rejected 192.168.125.100.' }
        if ($addressState -eq 'Preferred') { break }
        Start-Sleep -Milliseconds 200
    } while((Get-Date) -lt $deadline)
    if ($addressState -ne 'Preferred') { throw ('The new address is not ready: '+$addressState) }
    $wifiAfter=@(Get-NetIPAddress -InterfaceAlias 'WLAN' -AddressFamily IPv4 | Select-Object IPAddress,PrefixLength)
    $wifiDefaultAfter=@(Get-NetRoute -InterfaceAlias 'WLAN' -DestinationPrefix '0.0.0.0/0' | Select-Object NextHop,RouteMetric)
    if ((ConvertTo-Json -InputObject $wifiBefore -Compress) -ne (ConvertTo-Json -InputObject $wifiAfter -Compress) -or (ConvertTo-Json -InputObject $wifiDefaultBefore -Compress) -ne (ConvertTo-Json -InputObject $wifiDefaultAfter -Compress)) { throw 'WLAN changed during the operation; robot setup was not accepted.' }
    $ports=foreach($portNumber in @(30004,29999,30002)) {
        $probe=[Net.Sockets.TcpClient]::new();$open=$false;$errorMessage=''
        try {$pending=$probe.ConnectAsync('192.168.125.12',$portNumber);$open=$pending.Wait(2000) -and $probe.Connected;if(-not $open){$errorMessage='timeout'}}
        catch {$errorMessage=$_.Exception.GetBaseException().Message}
        finally {$probe.Dispose()}
        [PSCustomObject]@{port=$portNumber;connected=$open;error=$errorMessage}
    }
    $result.state='configured';$result.ports=@($ports);$result.wifi_unchanged=$true;$result.address_state=$addressState
    $result.RTDE_port_reachable=[bool](@($ports | Where-Object {$_.port -eq 30004 -and $_.connected}).Count)
    $result.addresses_after=@(Get-NetIPAddress -InterfaceIndex $nic.ifIndex -AddressFamily IPv4 | Select-Object IPAddress,PrefixLength,AddressState)
    $result.route_after=@(Find-NetRoute -RemoteIPAddress '192.168.125.12' | Select-Object InterfaceAlias,IPAddress,NextHop,DestinationPrefix)
} catch {
    $result.state='failed';$result.error=$_.Exception.Message
    try {
        foreach($address in $createdAddresses) { Remove-NetIPAddress -InterfaceIndex $nic.ifIndex -IPAddress $address -Confirm:$false -ErrorAction Stop }
        if ($createdAddresses.Count -and $dhcpBefore) { Set-NetIPInterface -InterfaceIndex $nic.ifIndex -AddressFamily IPv4 -Dhcp $dhcpBefore }
        $result.rollback='removed only newly added addresses and restored DHCP mode'
    } catch {$result.rollback_error=$_.Exception.Message}
} finally {
    $result.finished_at=(Get-Date).ToString('o');$result.created_addresses=$createdAddresses
    $result | ConvertTo-Json -Depth 8 | Set-Content -LiteralPath (Join-Path $out 'result.json') -Encoding UTF8
}
if ($result.state -eq 'failed') { exit 1 }
