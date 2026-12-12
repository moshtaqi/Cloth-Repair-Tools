@echo off
rem Set HFS to your Houdini install, or edit the default below.
if "%HFS%"=="" set "HFS=C:\Program Files\Side Effects Software\Houdini 22.0.368"
"%HFS%\bin\hython.exe" "%~dp0tests\test_nodes.py" %*
