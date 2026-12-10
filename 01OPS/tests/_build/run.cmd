@echo off
chcp 65001 >nul
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b %errorlevel%
cd /d "C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\_build"
cl /nologo /TC /std:c11 /W4 /WX /Od /DOPS9_ENCODER_ENABLED=0 /DOPS9_TX_ASCII=0 /source-charset:.936 /execution-charset:utf-8 /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\mocks" /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\App" /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\Syetem\CRC" "C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\test_app.c" /Fetest_enc0_ascii0.exe /Fotest_enc0_ascii0.obj
if errorlevel 1 exit /b %errorlevel%
test_enc0_ascii0.exe
if errorlevel 1 exit /b %errorlevel%
cl /nologo /TC /std:c11 /W4 /WX /Od /DOPS9_ENCODER_ENABLED=0 /DOPS9_TX_ASCII=1 /source-charset:.936 /execution-charset:utf-8 /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\mocks" /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\App" /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\Syetem\CRC" "C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\test_app.c" /Fetest_enc0_ascii1.exe /Fotest_enc0_ascii1.obj
if errorlevel 1 exit /b %errorlevel%
test_enc0_ascii1.exe
if errorlevel 1 exit /b %errorlevel%
cl /nologo /TC /std:c11 /W4 /WX /Od /DOPS9_ENCODER_ENABLED=1 /DOPS9_TX_ASCII=0 /source-charset:.936 /execution-charset:utf-8 /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\mocks" /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\App" /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\Syetem\CRC" "C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\test_app.c" /Fetest_enc1_ascii0.exe /Fotest_enc1_ascii0.obj
if errorlevel 1 exit /b %errorlevel%
test_enc1_ascii0.exe
if errorlevel 1 exit /b %errorlevel%
cl /nologo /TC /std:c11 /W4 /WX /Od /DOPS9_ENCODER_ENABLED=1 /DOPS9_TX_ASCII=1 /source-charset:.936 /execution-charset:utf-8 /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\mocks" /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\App" /I"C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\Syetem\CRC" "C:\Users\xiang\Desktop\project\IndustrialTraining\01OPS\tests\test_app.c" /Fetest_enc1_ascii1.exe /Fotest_enc1_ascii1.obj
if errorlevel 1 exit /b %errorlevel%
test_enc1_ascii1.exe
if errorlevel 1 exit /b %errorlevel%
exit /b 0
