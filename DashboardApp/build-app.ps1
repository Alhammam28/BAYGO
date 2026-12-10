<#
  Builds the BAYGO Dashboard desktop app for Windows.

    DashboardApp\build\BAYGO Dashboard\BAYGO Dashboard.exe   (app\ and runtime\ next to it)
    DashboardApp\build\BAYGO_Dashboard_App.zip

  Run it again after changing BaygoConfig or the library, so the app plans with the new values:
    powershell -ExecutionPolicy Bypass -File DashboardApp\build-app.ps1
#>
param(
    [string]$Jdk = '',
    [switch]$NoGradle,
    [switch]$NoZip
)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression.FileSystem

$appRoot = $PSScriptRoot
$project = Split-Path $appRoot -Parent
$build = Join-Path $appRoot 'build'
$work = Join-Path $build 'work'
$out = Join-Path $build 'BAYGO Dashboard'
$zip = Join-Path $build 'BAYGO_Dashboard_App.zip'

function Step($message) { Write-Host "== $message" -ForegroundColor Yellow }

if (-not $Jdk) {
    # JAVA_HOME first, then the JDK that comes with Android Studio.
    $candidates = @($env:JAVA_HOME) + (Get-ChildItem 'C:\Program Files\Android' -Directory -Filter 'Android Studio*' -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | ForEach-Object { Join-Path $_.FullName 'jbr' })
    $Jdk = $candidates | Where-Object { $_ -and (Test-Path (Join-Path $_ 'bin\javac.exe')) } | Select-Object -First 1
}
if (-not $Jdk -or -not (Test-Path (Join-Path $Jdk 'bin\javac.exe'))) { throw "No JDK found. Pass -Jdk <folder with bin\javac.exe> (Android Studio's jbr folder works)." }
$env:JAVA_HOME = $Jdk
$javac = Join-Path $Jdk 'bin\javac.exe'
$jarTool = Join-Path $Jdk 'bin\jar.exe'

# 1. Library and TeamCode classes ------------------------------------------------------------
if (-not $NoGradle) {
    Step 'Compiling BAYGO and TeamCode (Gradle)'
    Push-Location $project
    try {
        & .\gradlew.bat :BAYGO:compileDebugJavaWithJavac :TeamCode:compileDebugJavaWithJavac --console=plain -q
        if ($LASTEXITCODE -ne 0) { throw 'Gradle build failed' }
    } finally {
        Pop-Location
    }
}
$baygoClasses = Join-Path $project 'BAYGO\build\intermediates\javac\debug\compileDebugJavaWithJavac\classes'
$teamClasses = Join-Path $project 'TeamCode\build\intermediates\javac\debug\compileDebugJavaWithJavac\classes'
$resources = Join-Path $project 'BAYGO\src\main\resources'
foreach ($folder in @($baygoClasses, $teamClasses, $resources)) {
    if (-not (Test-Path $folder)) { throw "Missing $folder (build the project once in Android Studio)" }
}

# 2. FTC SDK jars the config needs (RobotCore, Hardware) from the Gradle cache ----------------
Step 'Collecting FTC SDK jars'
if (Test-Path $work) { Remove-Item $work -Recurse -Force }
New-Item -ItemType Directory -Force -Path $work | Out-Null
$dependencies = Get-Content (Join-Path $project 'build.dependencies.gradle') -Raw
$ftcVersion = [regex]::Match($dependencies, "org\.firstinspires\.ftc:RobotCore:([0-9.]+)").Groups[1].Value
if (-not $ftcVersion) { throw 'FTC SDK version not found in build.dependencies.gradle' }
$cache = Join-Path $env:USERPROFILE '.gradle\caches\modules-2\files-2.1\org.firstinspires.ftc'
$ftcJars = @()
foreach ($module in @('RobotCore', 'Hardware')) {
    $aar = Get-ChildItem -Path (Join-Path $cache "$module\$ftcVersion") -Filter "$module-$ftcVersion.aar" -Recurse -ErrorAction SilentlyContinue | Select-Object -First 1
    if (-not $aar) { throw "$module-$ftcVersion.aar is not in the Gradle cache (sync the project in Android Studio first)" }
    $archive = [System.IO.Compression.ZipFile]::OpenRead($aar.FullName)
    try {
        $entry = $archive.Entries | Where-Object { $_.FullName -eq 'classes.jar' } | Select-Object -First 1
        $target = Join-Path $work "$module.jar"
        [System.IO.Compression.ZipFileExtensions]::ExtractToFile($entry, $target, $true)
        $ftcJars += $target
    } finally {
        $archive.Dispose()
    }
}

# 3. The app class and one jar with the library, the web page and the team config ------------
Step 'Compiling the app'
$appClasses = Join-Path $work 'classes'
New-Item -ItemType Directory -Force -Path $appClasses | Out-Null
$classpath = (@($baygoClasses, $teamClasses) + $ftcJars) -join ';'
$sources = @(Get-ChildItem -Path (Join-Path $appRoot 'src') -Filter *.java -Recurse | ForEach-Object { $_.FullName })
& $javac --release 8 -Xlint:-options -encoding UTF-8 -cp $classpath -d $appClasses $sources
if ($LASTEXITCODE -ne 0) { throw 'javac failed' }

if (Test-Path $out) { Remove-Item $out -Recurse -Force }
$appFolder = Join-Path $out 'app'
New-Item -ItemType Directory -Force -Path $appFolder | Out-Null
$manifest = Join-Path $work 'MANIFEST.MF'
Set-Content -Path $manifest -Encoding ASCII -Value @(
    'Main-Class: com.baymax.baygo.app.BaygoDashboardApp',
    'Class-Path: RobotCore.jar Hardware.jar',
    ''
)
& $jarTool --create --file (Join-Path $appFolder 'baygo-dashboard.jar') --manifest $manifest `
    -C $appClasses . -C $baygoClasses . -C $teamClasses . -C $resources .
if ($LASTEXITCODE -ne 0) { throw 'jar failed' }
foreach ($jar in $ftcJars) { Copy-Item $jar $appFolder }

# 4. Java runtime (the JDK without compiler-only files) ---------------------------------------
Step 'Copying the Java runtime'
$runtime = Join-Path $out 'runtime'
& robocopy $Jdk $runtime /E /NFL /NDL /NJH /NJS /NP /XF ct.sym src.zip jvm.lib /XD include jmods demo man sample | Out-Null
if ($LASTEXITCODE -ge 8) { throw "robocopy failed ($LASTEXITCODE)" }
$global:LASTEXITCODE = 0

# 5. The Windows launcher --------------------------------------------------------------------
Step 'Building BAYGO Dashboard.exe'
$csc = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
if (-not (Test-Path $csc)) { $csc = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319\csc.exe' }
& $csc /nologo /target:winexe /optimize+ "/win32icon:$(Join-Path $appRoot 'baygo.ico')" `
    /reference:System.Windows.Forms.dll "/out:$(Join-Path $out 'BAYGO Dashboard.exe')" (Join-Path $appRoot 'launcher\Launcher.cs')
if ($LASTEXITCODE -ne 0) { throw 'csc failed' }
Copy-Item (Join-Path $appRoot 'launcher\README.txt') $out
Copy-Item (Join-Path $appRoot 'launcher\Add to Start menu.cmd') $out

# 6. Zip -------------------------------------------------------------------------------------
if (-not $NoZip) {
    Step 'Zipping'
    if (Test-Path $zip) { Remove-Item $zip -Force }
    [System.IO.Compression.ZipFile]::CreateFromDirectory($out, $zip, [System.IO.Compression.CompressionLevel]::Optimal, $true)
}
Remove-Item $work -Recurse -Force

$size = [math]::Round(((Get-ChildItem $out -Recurse -File | Measure-Object Length -Sum).Sum) / 1MB, 1)
Write-Host "Done: $out ($size MB)" -ForegroundColor Green
if (-not $NoZip) { Write-Host "Zip:  $zip ($([math]::Round((Get-Item $zip).Length / 1MB, 1)) MB)" -ForegroundColor Green }
