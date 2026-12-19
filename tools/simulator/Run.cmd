@echo off
setlocal
cd /d "%~dp0"
set "classes=%TEMP%\ByebyeLab-%RANDOM%-%RANDOM%"
mkdir "%classes%" || exit /b 1
javac -encoding UTF-8 -d "%classes%" "..\..\TeamCode\src\main\java\org\firstinspires\ftc\teamcode\subsystems\Byebye\TurretTracker.java" ByebyeLab.java
if errorlevel 1 (pause & exit /b 1)
start "" javaw -cp "%classes%" ByebyeLab
