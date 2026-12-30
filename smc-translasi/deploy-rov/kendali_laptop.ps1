# Sisi laptop: baca tombol yang DITAHAN (boleh beberapa sekaligus), kirim ke SBC lewat UDP 20x per detik.
# Hanya aktif selama jendela ini di depan. Pindah jendela (mis. QGC) = netral.
param([string]$Sbc = "192.168.2.2", [int]$Port = 14999)
Add-Type -Namespace Kb -Name Win -MemberDefinition @'
[System.Runtime.InteropServices.DllImport("user32.dll")] public static extern short GetAsyncKeyState(int k);
[System.Runtime.InteropServices.DllImport("user32.dll")] public static extern System.IntPtr GetForegroundWindow();
'@
function Tekan([char]$c) { if (([int][Kb.Win]::GetAsyncKeyState([int]$c) -band 0x8000) -ne 0) { 1 } else { 0 } }
Write-Host "Kiri : W/S maju/mundur, A/D geser kiri/kanan"
Write-Host "Kanan: I/K naik/turun,  J/L putar kiri/kanan"
Write-Host "1/2/3 daya pelan/sedang/kuat, X keluar. Jangan pindah jendela."
Start-Sleep -Milliseconds 500
$jendela = [Kb.Win]::GetForegroundWindow()
$udp = New-Object System.Net.Sockets.UdpClient
$udp.Connect($Sbc, $Port)
$daya = 1
try {
  while ($true) {
    $m = 0; $g = 0; $n = 0; $y = 0
    $aktif = [Kb.Win]::GetForegroundWindow() -eq $jendela
    if ($aktif) {
      if (Tekan 'X') { break }
      foreach ($d in 1, 2, 3) { if (Tekan ([char](48 + $d))) { $daya = $d } }
      $m = (Tekan 'W') - (Tekan 'S'); $g = (Tekan 'D') - (Tekan 'A')
      $n = (Tekan 'I') - (Tekan 'K'); $y = (Tekan 'L') - (Tekan 'J')
    }
    $b = [System.Text.Encoding]::ASCII.GetBytes("KB $m $g $n $y $daya")
    try { [void]$udp.Send($b, $b.Length) } catch { }
    Write-Host -NoNewline ("`rmaju {0,2} samping {1,2} naik {2,2} yaw {3,2} daya {4} aktif {5}   " -f $m, $g, $n, $y, $daya, $aktif)
    Start-Sleep -Milliseconds 50
  }
} finally {
  $b = [System.Text.Encoding]::ASCII.GetBytes("KB 0 0 0 0 1")
  try { [void]$udp.Send($b, $b.Length) } catch { }
  $udp.Close()
  while ([Console]::KeyAvailable) { [void][Console]::ReadKey($true) }
  Write-Host "`nSelesai, netral."
}
