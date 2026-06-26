@echo off
set "src=D:\copy\somemoudle"
set "dst=D:\copy\somemoudletxt"
if not exist "%dst%" mkdir "%dst%"
for %%f in ("%src%\*.v") do (
    copy "%%f" "%dst%\%%~nf.txt"
    echo 已复制: %%~nxf -^> %%~nf.txt
)