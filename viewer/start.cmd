@echo off
setlocal
cd /d "%~dp0"
where node.exe >nul 2>nul || (echo Node.js 18+ required & pause & exit /b 1)
node.exe server.js --open
if errorlevel 1 pause
