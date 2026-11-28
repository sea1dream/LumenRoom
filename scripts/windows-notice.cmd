@echo off
setlocal
set "LUMEN_NOTICE_FILE=%~dp0windows-notices.json"
set "LUMEN_NOTICE_KEY=%~1"
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -NonInteractive -Command ^
  "$notices = Get-Content -LiteralPath $env:LUMEN_NOTICE_FILE -Raw -Encoding UTF8 | ConvertFrom-Json;" ^
  "$line = $notices.($env:LUMEN_NOTICE_KEY);" ^
  "if ([Console]::IsOutputRedirected) {" ^
  "  $bytes = [Text.Encoding]::UTF8.GetBytes($line + [Environment]::NewLine);" ^
  "  [Console]::OpenStandardOutput().Write($bytes, 0, $bytes.Length)" ^
  "} else { $Host.UI.WriteLine($line) }"
exit /b %errorlevel%
