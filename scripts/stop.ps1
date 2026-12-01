$ErrorActionPreference='Stop'
$base='http://127.0.0.1:3120'
$boot=Invoke-RestMethod "$base/api/bootstrap" -TimeoutSec 3
if($boot.service -ne 'jaka-workbench-v1'){throw 'Unexpected service on 3120. Nothing stopped.'}
$headers=@{'X-Twin-Token'=$boot.token}
$state=(Invoke-RestMethod "$base/api/state" -Headers $headers -TimeoutSec 3).data
if($state.running){throw 'Robot trajectory is running. Request stop from webpage and verify physical standstill first.'}
$result=Invoke-RestMethod "$base/api/shutdown" -Method Post -Headers $headers -ContentType 'application/json' -Body '{"client":"shutdown-client"}' -TimeoutSec 8
Write-Host 'Workbench stopped. Original platform and MES were not changed.'
