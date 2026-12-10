@echo off
rem Compatibility entry: the PC uses its own upper computer, not this R1 web backend.
setlocal
set "PC_UPPER=C:\Users\xiang\Desktop\TEST\上位机\start_upper.cmd"
if not exist "%PC_UPPER%" (
    echo PC upper computer not found:
    echo   %PC_UPPER%
    pause
    exit /b 1
)
call "%PC_UPPER%" %*
endlocal
