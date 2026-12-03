@echo off
setlocal
set "JETSON=aimmvip@10.42.43.1"
set "UPLOAD=roboat-pilot-%RANDOM%-%RANDOM%.tgz"
set "ARCHIVE=%TEMP%\%UPLOAD%"
if exist "%ARCHIVE%" exit /b 1

tar -czf "%ARCHIVE%" -C "%~dp0.." server.py actuator.py gate.py camera_preview.py web roboat/core/records.py roboat/core/map_snapshot.py roboat/core/drive_math.py roboat/core/gcs_gateway.py roboat/telemetry/gcs_sources.py deploy/install-jetson.sh deploy/make-pilot-tls.sh
if errorlevel 1 goto failed
scp -o StrictHostKeyChecking=yes "%ARCHIVE%" "%JETSON%:%UPLOAD%"
if errorlevel 1 goto failed
ssh -t -o StrictHostKeyChecking=yes "%JETSON%" "stage=$(mktemp -d) && tar -xzf ~/%UPLOAD% -C $stage && bash $stage/deploy/install-jetson.sh $stage && rm -f -- ~/%UPLOAD%"
if errorlevel 1 goto failed
scp -o StrictHostKeyChecking=yes "%JETSON%:/etc/roboat/tls/roboat-pilot-ca.crt" "%TEMP%\roboat-pilot-ca.crt"
if errorlevel 1 goto failed
echo Roboat public certificate: "%TEMP%\roboat-pilot-ca.crt"
del "%ARCHIVE%"
exit /b 0

:failed
if exist "%ARCHIVE%" del "%ARCHIVE%"
echo Jetson deployment did not complete. Check the error above. 1>&2
exit /b 1
