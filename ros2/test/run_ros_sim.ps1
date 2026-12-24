# One-shot ROS 2 simulation test from Windows (PowerShell 5.1, saved as UTF-8 with BOM).
#   powershell -ExecutionPolicy Bypass -File ros2\test\run_ros_sim.ps1
# Starts the simulated Pico and the gateway on Windows, the bridge node in WSL, runs
# ros_sim_check.py in WSL and stops everything. Needs ros2/setup_wsl.sh done once in WSL.
param(
  [string]$Node = "C:\Users\andre\AppData\Roaming\fnm\node-versions\v24.24.0\installation\node.exe",
  [string]$Python = "C:\Users\andre\AppData\Local\Programs\Python\Python312\python.exe",
  [string]$Distro = "Ubuntu-24.04",
  [string]$WslWorkspace = "/root/cleaner_ros2",
  [string]$WslUser = "root",
  [switch]$Rosbridge
)
$ErrorActionPreference = "Stop"
$env:WSL_UTF8 = 1
$ros2 = Split-Path -Parent $PSScriptRoot
$tmp = Join-Path $env:TEMP ("cleaner-ros-sim-" + [guid]::NewGuid().ToString("N").Substring(0, 8))
New-Item -ItemType Directory $tmp | Out-Null
$key = Join-Path $tmp "test-key.bin"
[IO.File]::WriteAllBytes($key, [byte[]](1..32 | ForEach-Object { Get-Random -Maximum 256 }))
$src = "source /opt/ros/jazzy/setup.bash && source $WslWorkspace/install/setup.bash"
$procs = @()
try {
  wsl.exe -d $Distro -u $WslUser -- bash -c "pkill -f '[c]leaner_bridge'; pkill -f '[r]osbridge'; true" | Out-Null   # leftovers from an aborted run
  "starting bridge node in WSL"
  $procs += Start-Process wsl.exe -PassThru -WindowStyle Hidden -RedirectStandardOutput "$tmp\bridge.log" -RedirectStandardError "$tmp\bridge.err" `
    -ArgumentList "-d $Distro -u $WslUser -- bash -lc `"$src && exec ros2 launch cleaner_bridge bridge.launch.py rosbridge:=$(if ($Rosbridge) { 'true' } else { 'false' })`""
  Start-Sleep -Seconds 6
  "starting simulated Pico and gateway on Windows"
  $procs += Start-Process $Node -PassThru -WindowStyle Hidden -RedirectStandardOutput "$tmp\fake.log" -RedirectStandardError "$tmp\fake.err" `
    -ArgumentList "`"$ros2\sim\fake-pico.mjs`" --key `"$key`" --port 8771 --speed 10"
  Start-Sleep -Seconds 2
  $procs += Start-Process $Python -PassThru -WindowStyle Hidden -RedirectStandardOutput "$tmp\gateway.log" -RedirectStandardError "$tmp\gateway.err" `
    -ArgumentList "`"$ros2\gateway\cleaner_gateway.py`" --key `"$key`" --fake 127.0.0.1:8771 --upstream 127.0.0.1:8770"
  "running ros_sim_check.py in WSL"
  wsl.exe -d $Distro -u $WslUser -- bash -lc "$src && python3 $WslWorkspace/test/ros_sim_check.py"
  $code = $LASTEXITCODE
  if ($Rosbridge) {
    "running rosbridge_check.mjs on Windows (web console path)"
    & $Node "$PSScriptRoot\rosbridge_check.mjs" ws://127.0.0.1:9090
    if ($LASTEXITCODE -ne 0) { $code = $LASTEXITCODE }
  }
}
finally {
  foreach ($p in $procs) { if ($p -and -not $p.HasExited) { Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue } }
  wsl.exe -d $Distro -u $WslUser -- bash -lc "pkill -f '[c]leaner_bridge'; pkill -f '[r]osbridge'; pkill -f '[r]os2 launch'" 2>$null | Out-Null
  "--- gateway log (last lines) ---"; Get-Content "$tmp\gateway.err", "$tmp\gateway.log" -ErrorAction SilentlyContinue | Select-Object -Last 8
  "--- bridge log (last lines) ---"; Get-Content "$tmp\bridge.log", "$tmp\bridge.err" -ErrorAction SilentlyContinue | Select-Object -Last 8
  Remove-Item -Recurse -Force $tmp -ErrorAction SilentlyContinue
}
exit $code
