# Windows-side tool setup for orchard-rover (WBS section 3). Safe to re-run.
#   powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1
# Winget installers may raise a UAC prompt on screen.
$ErrorActionPreference = 'Continue'
$root = Split-Path $PSScriptRoot -Parent

# Pinned so the addon always matches the MCP server version in .mcp.json.
$FreeCadMcpCommit = '8babe9927ce8e6e8fe7dd6ae2ffa2c93776e845a'
$SavvyCanTag = 'V220'

# Inside a packaged app (the Claude desktop app) new folders under AppData are redirected
# to a private per-app location, invisible to FreeCAD or KiCad started from the Start menu.
# WSL is outside that sandbox, so profile files go through it. Works from any terminal.
function ConvertTo-WslPath([string]$path) {
    $p = $path -replace '\\', '/'
    "/mnt/$($p.Substring(0, 1).ToLower())$($p.Substring(2))"
}
function Invoke-Wsl([string]$script) {
    wsl.exe -d Ubuntu-24.04 -- bash -c $script
    if ($LASTEXITCODE -ne 0) { throw "WSL command failed: $script" }
}

Write-Host '== winget =='
foreach ($id in 'KiCad.KiCad', 'FreeCAD.FreeCAD', 'Graphviz.Graphviz') {
    winget list --id $id --exact --accept-source-agreements *> $null
    if ($LASTEXITCODE -eq 0) { Write-Host "$id already installed"; continue }
    winget install --id $id --exact --silent --source winget `
        --accept-package-agreements --accept-source-agreements
    Write-Host "$id winget exit code: $LASTEXITCODE"
}

Write-Host '== KiCad library tables =='
# The GUI creates these on first launch. kicad-cli needs them to resolve footprint
# and symbol libraries, so create them here for headless use. Never overwrite.
$kicad = Get-ChildItem "$env:LOCALAPPDATA\Programs\KiCad\*\share\kicad\template" -ErrorAction SilentlyContinue |
    Select-Object -Last 1
if ($kicad) {
    $version = $kicad.Parent.Parent.Parent.Name
    $cfg = ConvertTo-WslPath (Join-Path $env:APPDATA "kicad\$version")
    $template = ConvertTo-WslPath $kicad.FullName
    Invoke-Wsl "mkdir -p '$cfg' && cp -n '$template/sym-lib-table' '$template/fp-lib-table' '$cfg/'"
}

Write-Host '== KiBot =='
# KiBot needs KiCad's own Python for pcbnew, so it gets a venv on that interpreter
# rather than going into the project .venv.
$kibotVenv = Join-Path $env:LOCALAPPDATA 'Programs\kibot-venv'
$kicadPy = Get-ChildItem "$env:LOCALAPPDATA\Programs\KiCad\*\bin\python.exe" -ErrorAction SilentlyContinue |
    Select-Object -Last 1
if ($kicadPy -and -not (Test-Path "$kibotVenv\Scripts\kibot.exe")) {
    uv venv --quiet --python $kicadPy.FullName --system-site-packages $kibotVenv
    uv pip install --quiet --python "$kibotVenv\Scripts\python.exe" kibot lxml
}

Write-Host '== python extras =='
uv pip install --python "$root\.venv\Scripts\python.exe" -e "$root[dev,tools]"

Write-Host '== SavvyCAN =='
$savvyDir = Join-Path $env:LOCALAPPDATA 'Programs\SavvyCAN'
if (-not (Test-Path (Join-Path $savvyDir 'SavvyCAN.exe'))) {
    $tmp = Join-Path $env:TEMP "savvycan-$SavvyCanTag"
    New-Item -ItemType Directory -Force $tmp | Out-Null
    gh release download $SavvyCanTag --repo collin80/SavvyCAN `
        --pattern 'SavvyCAN-Windows_x64_CIBuild.zip' --dir $tmp --clobber
    Expand-Archive -Force (Join-Path $tmp 'SavvyCAN-Windows_x64_CIBuild.zip') $savvyDir
    # The zip may wrap everything in one folder; flatten it so the exe path is stable.
    $exe = Get-ChildItem $savvyDir -Recurse -Filter 'SavvyCAN.exe' | Select-Object -First 1
    if ($exe -and $exe.DirectoryName -ne $savvyDir) {
        $inner = $exe.DirectoryName
        Get-ChildItem $inner | Move-Item -Destination $savvyDir -Force
        Remove-Item $inner
    }
    Remove-Item -Recurse -Force $tmp
}

Write-Host '== FreeCAD MCP addon =='
$modDir = ConvertTo-WslPath (Join-Path $env:APPDATA 'FreeCAD\v1-1\Mod')
$tmp = Join-Path $env:TEMP "freecad-mcp-$($FreeCadMcpCommit.Substring(0, 8))"
if (Test-Path $tmp) { Remove-Item -Recurse -Force $tmp }
New-Item -ItemType Directory -Force $tmp | Out-Null
$tar = Join-Path $tmp 'src.tar.gz'
curl.exe -sSL -o $tar "https://github.com/neka-nat/freecad-mcp/archive/$FreeCadMcpCommit.tar.gz"
tar.exe -xzf $tar -C $tmp
$addon = Join-Path $tmp "freecad-mcp-$FreeCadMcpCommit\addon\FreeCADMCP"
if (-not (Test-Path (Join-Path $addon 'InitGui.py'))) { throw "addon not found in $addon" }
$source = ConvertTo-WslPath $addon
Invoke-Wsl "mkdir -p '$modDir' && rm -rf '$modDir/FreeCADMCP' && cp -r '$source' '$modDir/'"
Remove-Item -Recurse -Force $tmp
Write-Host "addon -> $modDir/FreeCADMCP"

Write-Host '== done =='
