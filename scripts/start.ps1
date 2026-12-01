param([switch]$NoBrowser)
$ErrorActionPreference='Stop'
$project=Split-Path $PSScriptRoot -Parent
$port=3120
function Get-Workbench {
 try { return Invoke-RestMethod "http://127.0.0.1:$port/api/bootstrap" -TimeoutSec 2 }
 catch { if ($_.Exception.Response) { throw }; return $null }
}
function Open-Workbench {
 if (!$NoBrowser) { Start-Process "http://127.0.0.1:$port/" }
}
$python=$env:JAKA_PYTHON
if(!$python){
 $bundledPython=Join-Path $project 'runtime\python38\python.exe'
 if(Test-Path -LiteralPath $bundledPython){$python=$bundledPython}
}
if(!$python -and (Get-Command py -ErrorAction SilentlyContinue)){
 $candidate=& py -3.8 -c 'import sys;print(sys.executable)' 2>$null
 if($LASTEXITCODE -eq 0){$python=($candidate | Select-Object -Last 1).Trim()}
}
if(!$python){throw 'Python 3.8 x64 not found. Install Python 3.8 or set JAKA_PYTHON to its python.exe.'}
$raw=& $python -c 'import sys,json,platform;print(json.dumps(dict(version=list(sys.version_info[:2]),bits=64 if sys.maxsize>2**32 else 32,implementation=platform.python_implementation(),executable=sys.executable)))'
if($LASTEXITCODE -ne 0){throw 'Cannot run the selected Python. Set JAKA_PYTHON to Python 3.8 x64.'}
$info=$raw | ConvertFrom-Json
if($info.version[0] -ne 3 -or $info.version[1] -ne 8 -or $info.bits -ne 64 -or $info.implementation -ne 'CPython'){throw "Python 3.8 x64 required. Selected: $($info.executable)"}
$python=$info.executable
$ready=Get-Workbench
if($ready){
 if($ready.service -ne 'jaka-workbench-v1'){throw 'Port 3120 belongs to another program.'}
 if($ready.runtime.sdkCompatible -eq $true){
  Write-Host "Already running: Python $($ready.runtime.version) at $($ready.runtime.executable)"
  Open-Workbench
  exit 0
 }
 # Old releases reported a fixed Python version. Require real runtime metadata.
 $headers=@{'X-Twin-Token'=$ready.token}
 $state=(Invoke-RestMethod "http://127.0.0.1:$port/api/state" -Headers $headers -TimeoutSec 3).data
 if($state.connected -or $state.running -or $state.phase -in @('connecting','disconnecting')){
  throw 'Existing service has an active device session. Disconnect from its webpage before switching Python. Nothing was stopped.'
 }
 Write-Host 'Replacing idle service with verified Python 3.8 x64.'
 $null=Invoke-RestMethod "http://127.0.0.1:$port/api/shutdown" -Method Post -Headers $headers -ContentType 'application/json' -Body '{"client":"shutdown-client"}' -TimeoutSec 8
 for($i=0;$i -lt 30;$i++){
  if(!(Get-Workbench)){break}
  Start-Sleep -Milliseconds 200
 }
 if(Get-Workbench){throw 'Previous service has not exited. No new process was started.'}
}
$runtime=Join-Path $project '.runtime'
New-Item -ItemType Directory -Force $runtime | Out-Null
Start-Process -FilePath $python -ArgumentList @('-u',('"'+(Join-Path $project 'app.py')+'"'),'--port',"$port") -WorkingDirectory $project -WindowStyle Hidden -RedirectStandardOutput (Join-Path $runtime 'server.out.log') -RedirectStandardError (Join-Path $runtime 'server.err.log') | Out-Null
for($i=0;$i -lt 30;$i++){
 try{$ready=Get-Workbench;if($ready.service -eq 'jaka-workbench-v1' -and $ready.runtime.sdkCompatible -eq $true){Open-Workbench;Write-Host "Ready: http://127.0.0.1:$port/ . Python $($ready.runtime.version) x64. No device connected.";exit 0}}catch{}
 Start-Sleep -Milliseconds 300
}
throw 'Server did not start. Check .runtime/server.err.log.'
