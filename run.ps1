# run.ps1 - Build and run SpaceSettlers with the cooperative config (your BFS agent)
# Usage:  .\run.ps1
# Optional target arg:  .\run.ps1 coop | compete | human
# ----------------------------------------------------------------------------

param(
    [string]$Target = "coop"
)

$Root     = $PSScriptRoot
$Src      = "$Root\src"
$Build    = "$Root\build"
$Dist     = "$Root\dist"
$Lib      = "$Root\lib"

# --- Step 1: create output dirs ---
New-Item -ItemType Directory -Force -Path $Build | Out-Null
New-Item -ItemType Directory -Force -Path $Dist  | Out-Null

# --- Step 2: collect all .java source files ---
Write-Host "Collecting source files..." -ForegroundColor Cyan
$Sources = Get-ChildItem -Path $Src -Recurse -Filter "*.java" | Select-Object -ExpandProperty FullName

# Write source list to a temp file (avoids "command too long" errors)
$SourceList = "$Root\sources.txt"
$Sources | Set-Content $SourceList

# --- Step 3: build the classpath from all jars in lib\ ---
$Jars = Get-ChildItem -Path $Lib -Filter "*.jar" | Select-Object -ExpandProperty FullName
$CP   = ($Jars -join ";")

# --- Step 4: compile ---
Write-Host "Compiling..." -ForegroundColor Cyan
javac -source 11 -target 11 -d $Build -cp $CP "@$SourceList"
if ($LASTEXITCODE -ne 0) {
    Write-Host "Compilation failed." -ForegroundColor Red
    Remove-Item $SourceList -ErrorAction SilentlyContinue
    exit 1
}
Remove-Item $SourceList -ErrorAction SilentlyContinue

# --- Step 5: unpack dependency jars into build dir, then create fat jar ---
Write-Host "Packaging jar..." -ForegroundColor Cyan
foreach ($jar in $Jars) {
    & "$env:JAVA_HOME\bin\jar.exe" xf $jar 2>$null
    # jar may not be on PATH; try plain jar first, then JAVA_HOME
    jar xf $jar 2>$null
}
# Unpack into build dir properly
Push-Location $Build
foreach ($jar in $Jars) {
    jar xf $jar 2>$null
}
Pop-Location

jar cf "$Dist\spacesettlers.jar" -C $Build .
if ($LASTEXITCODE -ne 0) {
    Write-Host "Jar creation failed." -ForegroundColor Red
    exit 1
}

# --- Step 6: pick config and run ---
$ConfigMap = @{
    "coop"    = "..\config\heuristicCooperative\"
    "compete" = "..\config\heuristicCompetitive\"
    "human"   = "..\config\human\"
}

if (-not $ConfigMap.ContainsKey($Target)) {
    Write-Host "Unknown target '$Target'. Use: coop, compete, or human" -ForegroundColor Red
    exit 1
}

$ConfigPath = $ConfigMap[$Target]
Write-Host "Running SpaceSettlers [$Target]..." -ForegroundColor Green

Push-Location "$Root\src"
java -Xmx4G -cp "$Dist\spacesettlers.jar" spacesettlers.simulator.RunSimulator `
    --graphics true `
    --configPath $ConfigPath `
    --simulatorConfigFile SpaceSettlersConfig.xml
Pop-Location
