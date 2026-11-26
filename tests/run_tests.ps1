# Builds Sources/nav.c with the PC maze simulator and runs it.
# Needs gcc on PATH (e.g. TDM-GCC or MinGW).
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$exe = Join-Path $PSScriptRoot 'nav_sim.exe'

gcc -std=c89 -Wall -Wextra -I "$root/Sources" "$root/Sources/nav.c" "$PSScriptRoot/nav_sim.c" -o $exe
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $exe
exit $LASTEXITCODE
