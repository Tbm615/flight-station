# Installs the simulation on Windows 11: WSL with Ubuntu 24.04, then everything of install.sh inside it.
# Open PowerShell in this folder and run:  powershell -ExecutionPolicy Bypass -File .\install.ps1
$ErrorActionPreference = 'Stop'
$env:WSL_UTF8 = '1'
$have = try { (wsl.exe -l -q) -split "`n" | ForEach-Object { $_.Trim() } } catch { @() }
if ($have -notcontains 'Ubuntu-24.04') {
    Write-Host 'Installing Ubuntu 24.04. Windows may ask to restart; run this file again afterwards.'
    wsl.exe --install -d Ubuntu-24.04
    if ($LASTEXITCODE -ne 0) { throw 'WSL could not be installed.' }
    Write-Host 'Choose a user name and a password in the Ubuntu window, close it, and run this file again.'
    exit
}
$here = (wsl.exe -d Ubuntu-24.04 -- wslpath -a ($PSScriptRoot -replace '\\', '/')).Trim()
wsl.exe -d Ubuntu-24.04 -- bash "$here/install.sh"
