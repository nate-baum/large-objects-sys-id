$ErrorActionPreference = 'Stop'
$repoDir = Resolve-Path (Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) '..\..')
$texDir = Join-Path $repoDir 'door\tikz'
$buildDir = Join-Path $texDir 'build'
$resultsDir = Join-Path $texDir 'results'
$texFile = Join-Path $texDir 'combined.tex'
$pdfFile = Join-Path $buildDir 'combined.pdf'
$pngFile = Join-Path $resultsDir 'combined_results_spring_door.png'
$pdflatex = (Get-Command pdflatex -ErrorAction SilentlyContinue).Source
if (-not $pdflatex) { throw 'pdflatex was not found on PATH.' }
New-Item -ItemType Directory -Force -Path $buildDir | Out-Null
New-Item -ItemType Directory -Force -Path $resultsDir | Out-Null
for ($pass = 1; $pass -le 2; $pass++) {
    Push-Location $texDir
    try {
        & $pdflatex '-interaction=nonstopmode' "-output-directory=$buildDir" $texFile
    }
    finally {
        Pop-Location
    }
    if ($LASTEXITCODE -ne 0 -and -not (Test-Path $pdfFile)) {
        throw "pdflatex failed on pass $pass."
    }
}
if (-not (Test-Path $pdfFile)) { throw "Expected PDF was not produced: $pdfFile" }
$rasterScript = 'import sys, fitz; d=fitz.open(sys.argv[1]); assert len(d)==1; p=d[0].get_pixmap(matrix=fitz.Matrix(600/72,600/72),alpha=False); p.save(sys.argv[2])'
& py -c $rasterScript $pdfFile $pngFile
if ($LASTEXITCODE -ne 0 -or -not (Test-Path $pngFile)) { throw 'PDF rasterization failed.' }
Write-Host "Wrote $pngFile"
