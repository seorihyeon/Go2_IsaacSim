@echo off
setlocal
call "D:\IsaacSim\env.cmd"
pushd "%ISAACSIM_ROOT%"
call "%ISAACSIM_ROOT%\python.bat" %* --no-ros-env
set "navigationExitCode=%ERRORLEVEL%"
popd
exit /b %navigationExitCode%
