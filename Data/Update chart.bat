@echo off
rem Reads every Home Assistant CSV in this folder, then opens the chart.
set "CHART_DIR=%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -Command "$ErrorActionPreference='Stop'; $d=$env:CHART_DIR; $f=@(Get-ChildItem -LiteralPath $d -File | Where-Object { $_.Extension -eq '.csv' } | Sort-Object Name | ForEach-Object { @{name=$_.Name; text=[IO.File]::ReadAllText($_.FullName)} } | Where-Object { $_.text -match '^\uFEFF?.?entity_id,' -or $_.text.StartsWith('entity_id') }); $p=Join-Path $d 'run names.txt'; $n=''; if (Test-Path -LiteralPath $p) { $n=[IO.File]::ReadAllText($p) }; [IO.File]::WriteAllText((Join-Path $d 'chart data.js'), 'window.CHART=' + (ConvertTo-Json -InputObject @{files=$f; names=$n} -Depth 4) + ';'); Write-Host ('Loaded ' + $f.Count + ' Home Assistant file(s).')"
if errorlevel 1 (
  echo.
  echo Could not update the chart. If a CSV is open in Excel, close it and try again.
  pause
  exit /b 1
)
start "" "%~dp0chiller chart.html"
