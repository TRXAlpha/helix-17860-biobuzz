@echo off
rem Helix 3D sim. Double-click. Needs Android Studio (its Java is used) or any JDK 17+. No internet needed.
cd /d "%~dp0.."
set "J="
if exist "%ProgramFiles%\Android\Android Studio\jbr\bin\java.exe" set "J=%ProgramFiles%\Android\Android Studio\jbr\bin\java.exe"
if not defined J if exist "%LOCALAPPDATA%\Programs\Android Studio\jbr\bin\java.exe" set "J=%LOCALAPPDATA%\Programs\Android Studio\jbr\bin\java.exe"
if not defined J if exist "%JAVA_HOME%\bin\java.exe" set "J=%JAVA_HOME%\bin\java.exe"
if not defined J where java >nul 2>nul && set "J=java"
if not defined J echo No Java found. Install Android Studio or a JDK 17, then start again.& pause & exit /b 1
"%J%" -Xmx400m sim3d\Start.java %*
pause
