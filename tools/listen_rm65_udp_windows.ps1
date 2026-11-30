# Passive Windows UDP probe. Never sends commands or changes robot push settings.
param([string]$ArmIp='192.168.124.18',[int]$Port=8089,[double]$Seconds=10)
$ErrorActionPreference='Stop'
$udp=New-Object System.Net.Sockets.UdpClient($Port)
$udp.Client.ReceiveTimeout=250
$peer=New-Object System.Net.IPEndPoint([System.Net.IPAddress]::Any,0)
$watch=[Diagnostics.Stopwatch]::StartNew()
$ticks=New-Object System.Collections.Generic.List[double]
$first=$null
$other=0
try {
    while($watch.Elapsed.TotalSeconds -lt $Seconds) {
        try {
            $bytes=$udp.Receive([ref]$peer)
            if($peer.Address.ToString() -eq $ArmIp) {
                $ticks.Add($watch.Elapsed.TotalSeconds)
                if($null -eq $first){ $first=[Text.Encoding]::UTF8.GetString($bytes) }
            } else { $other++ }
        } catch [System.Net.Sockets.SocketException] {
            if($_.Exception.SocketErrorCode -ne [System.Net.Sockets.SocketError]::TimedOut){throw}
        }
    }
} finally { $udp.Close() }
$hz=0
if($ticks.Count -gt 1){$hz=($ticks.Count-1)/($ticks[$ticks.Count-1]-$ticks[0])}
@{ arm_ip=$ArmIp; port=$Port; received=$ticks.Count; seconds=$watch.Elapsed.TotalSeconds;
   measured_rate_hz=$hz; other_sources=$other; first_packet=$first;
   note='Windows passive capture only. Do not run alongside another listener on this port.' } | ConvertTo-Json -Depth 6
