@echo off
rem ============================================================
rem  Double-click this file to open the project in Keil.
rem  It points TEMP/TMP to an English folder first, because
rem  armcc crashes (0xC0000417) when TEMP is a Chinese path.
rem ============================================================
setlocal
set "TMP=C:\Keil_Temp"
set "TEMP=C:\Keil_Temp"
if not exist "%TMP%" md "%TMP%" >nul 2>nul
start "" "C:\Keil_v5\UV4\UV4.exe" "%~dp0iSO-STM32.uvprojx"
endlocal
