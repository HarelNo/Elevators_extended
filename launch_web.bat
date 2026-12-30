@echo off
setlocal
cd /d "%~dp0"

where javac >nul 2>&1
if %errorlevel%==0 (
    set "JAVAC=javac"
    set "JAVA=java"
) else if exist "C:\Users\harel\.jdks\openjdk-25.0.2\bin\javac.exe" (
    set "JAVAC=C:\Users\harel\.jdks\openjdk-25.0.2\bin\javac.exe"
    set "JAVA=C:\Users\harel\.jdks\openjdk-25.0.2\bin\java.exe"
) else (
    echo ERROR: Could not find Java JDK.
    pause
    exit /b 1
)

if not exist "out" mkdir "out"
dir /s /b "src\main\java\*.java" > "out\web_sources.txt"
"%JAVAC%" -d out @"out\web_sources.txt"
if errorlevel 1 (
    echo Compilation failed!
    pause
    exit /b 1
)
del /q "out\web_sources.txt" >nul 2>&1

start "" http://localhost:8080
"%JAVA%" -cp out com.elevators.sim.WebDashboardServer --port 8080
pause
