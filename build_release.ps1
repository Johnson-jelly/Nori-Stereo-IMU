param(
    [string]$Python = "python",
    [string]$Output = (Join-Path $PSScriptRoot "dist"),
    [string]$TclRoot = ""
)
$ErrorActionPreference = 'Stop'
$env:PYTHONUTF8 = '1'
if ($TclRoot) {
    $env:TCL_LIBRARY = (Resolve-Path -LiteralPath (Join-Path $TclRoot 'tcl8.6')).Path
    $env:TK_LIBRARY = (Resolve-Path -LiteralPath (Join-Path $TclRoot 'tk8.6')).Path
}
& $Python -B (Join-Path $PSScriptRoot "build.py") $Output
if ($LASTEXITCODE -ne 0) { throw 'NoriCamera build failed' }
