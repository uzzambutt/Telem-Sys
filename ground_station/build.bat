@echo off
setlocal

echo ========================================================
echo   Building UAV_GroundStation.exe (ESP-NOW Long Range + GY-271)
echo ========================================================

set CSC=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe
if not exist "%CSC%" (
    set CSC=%WINDIR%\Microsoft.NET\Framework\v4.0.30319\csc.exe
)
if not exist "%CSC%" (
    echo ERROR: Could not locate .NET Framework 4.x csc.exe!
    exit /b 1
)

set OUT=%~dp0..\UAV_GroundStation.exe
set SRC=%~dp0src

"%CSC%" /nologo /target:winexe /optimize+ /platform:anycpu /out:"%OUT%" ^
    /reference:System.dll ^
    /reference:System.Drawing.dll ^
    /reference:System.Windows.Forms.dll ^
    "%SRC%\Program.cs" ^
    "%SRC%\TelemetryPacket.cs" ^
    "%SRC%\TelemetryLogger.cs" ^
    "%SRC%\SerialReceiver.cs" ^
    "%SRC%\FlightSimulator.cs" ^
    "%SRC%\AttitudeIndicator.cs" ^
    "%SRC%\TelemetryChart.cs" ^
    "%SRC%\MainForm.cs"

if %ERRORLEVEL% NEQ 0 (
    echo.
    echo BUILD FAILED!
    exit /b %ERRORLEVEL%
)

echo.
echo BUILD SUCCEEDED: %OUT%
endlocal
