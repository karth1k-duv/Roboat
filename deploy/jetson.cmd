@echo off
setlocal
rem Deploy the committed Roboat checkout to the Jetson as a Ground Control release.
rem Double-click it, or run .\deploy\jetson.cmd. It needs the Roboat Wi-Fi and SSH access.
set "JETSON=aimmvip@10.42.43.1"
set "REPO=%~dp0.."
git -C "%REPO%" diff --quiet HEAD
if errorlevel 1 (
  echo Commit your changes first. Only committed code is deployed. 1>&2
  goto failed
)
for /f %%i in ('git -C "%REPO%" rev-parse HEAD') do set "REV=%%i"
set "UPLOAD=roboat-%REV%.tgz"
set "ARCHIVE=%TEMP%\%UPLOAD%"
git -C "%REPO%" archive --format=tar.gz -o "%ARCHIVE%" %REV%
if errorlevel 1 goto failed
scp -o StrictHostKeyChecking=yes "%ARCHIVE%" "%JETSON%:%UPLOAD%"
if errorlevel 1 goto failed
ssh -t -o StrictHostKeyChecking=yes "%JETSON%" "stage=$(mktemp -d) && tar -xzf ~/%UPLOAD% -C $stage deploy/install-gcs.sh && bash $stage/deploy/install-gcs.sh ~/%UPLOAD% %REV%; status=$?; rm -rf -- $stage ~/%UPLOAD%; exit $status"
if errorlevel 1 goto failed
del "%ARCHIVE%"
echo Deployed %REV%. Open https://10.42.43.1:8443/
pause
exit /b 0

:failed
if defined ARCHIVE if exist "%ARCHIVE%" del "%ARCHIVE%"
echo Jetson deployment did not complete. Check the message above. 1>&2
pause
exit /b 1
