@echo off
rem Kite: doppio clic per avviare la sandbox. Alla prima volta compila (1-2 minuti), poi parte in pochi secondi.
rem Le opzioni dopo il nome passano alla sandbox, per esempio:  "Avvia Kite.cmd" --env citylife
setlocal
cd /d "%~dp0"
title Kite
set DOTNET_CLI_UI_LANGUAGE=en
set DOTNET_NOLOGO=1

where dotnet >nul 2>nul || goto :nodotnet
dotnet --list-sdks 2>nul | findstr /r "^9\. ^1[0-9]\." >nul || goto :nodotnet

if not exist "src\Kite.Sandbox\bin\Release" echo Prima volta: compilo Kite, ci vuole un minuto o due...
dotnet build src\Kite.Sandbox -c Release -v quiet -nologo -clp:ErrorsOnly
if errorlevel 1 goto :buildfailed

echo.
echo Kite e' partito. Questa finestra resta aperta: se il programma si chiude da solo,
echo qui sotto c'e' il motivo (copialo e mandalo insieme alla cartella logs).
echo.
dotnet run --project src\Kite.Sandbox -c Release --no-build -- --start-in brief %*
if errorlevel 1 (
    echo.
    echo Kite si e' chiuso con un errore. Copia il testo qui sopra e mandalo, con la cartella logs.
    pause
)
exit /b

:nodotnet
echo.
echo Per far girare Kite serve il .NET SDK 9 (o piu' recente), gratuito, di Microsoft.
echo Si apre la pagina per scaricarlo: scegli "SDK 9.0 ... Windows x64 Installer", installalo
echo e fai di nuovo doppio clic su "Avvia Kite".
echo In alternativa, da un prompt:  winget install Microsoft.DotNet.SDK.9
echo.
start "" "https://dotnet.microsoft.com/download/dotnet/9.0"
pause
exit /b 1

:buildfailed
echo.
echo La compilazione non e' riuscita (vedi sopra). Prova "Aggiorna Kite" e riavvia;
echo se l'errore resta, manda il testo qui sopra.
pause
exit /b 1
