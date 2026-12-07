@echo off
setlocal

set "CSC=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
if not exist "%CSC%" set "CSC=%WINDIR%\Microsoft.NET\Framework\v4.0.30319\csc.exe"

if not exist "%CSC%" (
    echo [ERROR] Could not find .NET Framework 4.x csc.exe compiler.
    exit /b 1
)

set "SCRIPT_DIR=%~dp0"
set "SRC_DIR=%SCRIPT_DIR%src"
set "OUT_EXE=%SCRIPT_DIR%..\CubeSat_GroundStation.exe"

echo Compiling CSAT-02 CubeSat Mission Operations Ground Station (LR-250K + 3x FEC + RF Waterfall + 3D ADCS)...
"%CSC%" /nologo /target:winexe /optimize+ /platform:anycpu ^
    /out:"%OUT_EXE%" ^
    /reference:System.dll ^
    /reference:System.Drawing.dll ^
    /reference:System.Windows.Forms.dll ^
    "%SRC_DIR%\TelemetryPacket.cs" ^
    "%SRC_DIR%\TelemetryLogger.cs" ^
    "%SRC_DIR%\SerialReceiver.cs" ^
    "%SRC_DIR%\MissionSimulator.cs" ^
    "%SRC_DIR%\RfWaterfallControl.cs" ^
    "%SRC_DIR%\CubeSat3DControl.cs" ^
    "%SRC_DIR%\TelemetryChart.cs" ^
    "%SRC_DIR%\MainForm.cs" ^
    "%SRC_DIR%\Program.cs"

if errorlevel 1 (
    echo [ERROR] Build failed.
    exit /b 1
)

echo [OK] Built "%OUT_EXE%" successfully.
exit /b 0
