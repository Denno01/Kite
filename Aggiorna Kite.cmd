@echo off
rem Kite: doppio clic per scaricare l'ultima versione dal repository (git pull) prima di avviarlo.
setlocal
cd /d "%~dp0"
title Aggiorna Kite

where git >nul 2>nul || goto :nogit
git pull --ff-only
if errorlevel 1 goto :pullfailed
echo.
echo Kite e' aggiornato. Avvialo con "Avvia Kite" (alla prima partenza ricompila, un minuto).
pause
exit /b

:nogit
echo.
echo Git non e' installato. Aggiorna con GitHub Desktop ("Fetch origin", poi "Pull origin"),
echo oppure installa Git da https://git-scm.com/download/win e riprova.
pause
exit /b 1

:pullfailed
echo.
echo L'aggiornamento non e' riuscito (vedi sopra). Di solito succede quando un file del
echo repository e' stato modificato a mano (per esempio una missione salvata in missions):
echo "git status" mostra quale file; le cartelle logs e models non danno problemi.
pause
exit /b 1
