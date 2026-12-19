# Run from PowerShell with a JDK 17+ on PATH and cached Gradle dependencies.
$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '../..')
$oldJava = $env:JAVA_HOME
$oldAndroid = $env:ANDROID_HOME
try {
    $env:JAVA_HOME = Split-Path (Split-Path (Get-Command javac.exe).Source)
    if (!$env:ANDROID_HOME) { $env:ANDROID_HOME = "$HOME\AppData\Local\Android\Sdk" }
    $aapt = "$env:ANDROID_HOME\build-tools\36.0.0\aapt2.exe"
    $options = @('--offline')
    if (Test-Path $aapt) { $options += "-Pandroid.aapt2FromMavenOverride=$aapt" }
    & ./gradlew.bat @options :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
    if ($LASTEXITCODE) { throw 'Android build failed' }
    $classes = 'TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes'
    & "$env:JAVA_HOME/bin/java.exe" -cp $classes TeamCode/checks/AimChecks.java
    if ($LASTEXITCODE) { throw 'Offline checks failed' }
    $lab = 'TeamCode/build/offline-simulator'
    New-Item -ItemType Directory -Force $lab | Out-Null
    & "$env:JAVA_HOME/bin/javac.exe" -encoding UTF-8 -cp $classes -d $lab tools/simulator/ByebyeLab.java
    if ($LASTEXITCODE) { throw 'Lab compilation failed' }
    & "$env:JAVA_HOME/bin/java.exe" '-Djava.awt.headless=true' -cp "$classes;$lab" ByebyeLab "$lab/preview.png"
    if ($LASTEXITCODE) { throw 'Simulator checks failed' }
} finally {
    $env:JAVA_HOME = $oldJava
    $env:ANDROID_HOME = $oldAndroid
    Pop-Location
}
