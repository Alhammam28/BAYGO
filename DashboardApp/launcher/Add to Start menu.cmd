@echo off
rem Adds "BAYGO Dashboard" to the Start menu (run once from this folder).
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$shell = New-Object -ComObject WScript.Shell;" ^
  "$link = $shell.CreateShortcut([Environment]::GetFolderPath('Programs') + '\BAYGO Dashboard.lnk');" ^
  "$link.TargetPath = '%~dp0BAYGO Dashboard.exe';" ^
  "$link.WorkingDirectory = '%~dp0';" ^
  "$link.IconLocation = '%~dp0BAYGO Dashboard.exe,0';" ^
  "$link.Save()"
echo BAYGO Dashboard is now in the Start menu.
pause
