$ErrorActionPreference = 'SilentlyContinue'
$Dir = Join-Path $env:LOCALAPPDATA 'PrintSim'
Remove-Item -LiteralPath (Join-Path ([Environment]::GetFolderPath('Programs')) 'PrintSim.lnk') -Force
Remove-Item -LiteralPath (Join-Path ([Environment]::GetFolderPath('Desktop'))  'PrintSim.lnk') -Force
$cls = 'HKCU:\Software\Classes'
Remove-Item -LiteralPath "$cls\PrintSim.gcode" -Recurse -Force
foreach ($ext in @('.gcode', '.gco')) {
    Remove-ItemProperty -LiteralPath "$cls\$ext\OpenWithProgids" -Name 'PrintSim.gcode' -Force
    Remove-Item -LiteralPath "$cls\SystemFileAssociations\$ext\shell\PrintSim" -Recurse -Force
}
Remove-Item -LiteralPath 'HKCU:\Software\Microsoft\Windows\CurrentVersion\Uninstall\PrintSim' -Recurse -Force
Start-Process -WindowStyle Hidden cmd.exe -ArgumentList "/c timeout /t 2 >nul & rmdir /s /q `"$Dir`""
Write-Host 'PrintSim has been removed.'
