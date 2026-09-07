@echo off
set LOCALHOST=%COMPUTERNAME%
if /i "%LOCALHOST%"=="THEJAS-G16" (taskkill /f /pid 18680)
if /i "%LOCALHOST%"=="THEJAS-G16" (taskkill /f /pid 10024)
if /i "%LOCALHOST%"=="THEJAS-G16" (taskkill /f /pid 53740)
if /i "%LOCALHOST%"=="THEJAS-G16" (taskkill /f /pid 42536)

del /F cleanup-ansys-THEJAS-G16-42536.bat
