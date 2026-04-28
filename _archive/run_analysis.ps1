param(
    [string]$PythonPath = "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe"
)

$ErrorActionPreference = "Stop"

if (!(Test-Path -LiteralPath $PythonPath)) {
    throw "Python not found at: $PythonPath"
}

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$scriptPath = Join-Path $scriptDir "analyze_tevel_control.py"

Write-Host "Using Python: $PythonPath"
& $PythonPath -m pip install control --disable-pip-version-check | Out-Null
& $PythonPath $scriptPath

