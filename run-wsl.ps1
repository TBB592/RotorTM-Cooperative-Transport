param([ValidateSet("start","takeoff","circle")][string]$Action="start",[string]$Distro="Ubuntu-20.04",[string]$LinuxUser="root")
$ErrorActionPreference="Stop"
$mapping=@{start="start-rotortm.sh";takeoff="takeoff-rotortm.sh";circle="circle-rotortm.sh"}
$linuxRoot=(& wsl.exe -d $Distro -u $LinuxUser -- wslpath -a $PSScriptRoot).Trim()
if($LASTEXITCODE -ne 0){throw "Cannot resolve WSL project path"}
& wsl.exe -d $Distro -u $LinuxUser -- bash "$linuxRoot/$($mapping[$Action])"
exit $LASTEXITCODE
