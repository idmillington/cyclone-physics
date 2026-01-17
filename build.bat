@echo off
rem DISCLAIMER: Please call vcvarsall with the x86 option or else this won't work!

rem How to Build: 1. Call vcvarsall with the x86 option, on my machine this looks like: "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvarsall" x86
rem               2. Call the build script with the demo you want as the argument. Example: build ballistic

set Demo=%1
set Demoes=ballistic bigballistic blob bridge explosion fireworks flightsim fracture platform ragdoll sailboat

if "%Demo%"=="" (
	echo USAGE: build DemoName
	echo Available demos: %Demoes%
	goto :EOF
)

set IsDemoValid=0
for %%D in (%Demoes%) do (
	if /I "%%D"=="%Demo%" set IsDemoValid=1
)

if %IsDemoValid%==0 (
	echo INVALID DEMO: "%Demo%"
	echo USAGE: build DemoName
	echo Available demos: %Demoes%
	goto :EOF
)

set CompilerFlags=
set IncludeDir="..\..\include"

pushd bin\win32

cl %CompilerFlags% /c /I%IncludeDir% ..\..\src\*.cpp ..\..\src\demos\*.cpp ..\..\src\demos\%Demo%\*.cpp
link /OUT:"%Demo%.exe" *.obj /LIBPATH:"..\..\lib\win32" winmm.lib opengl32.lib glu32.lib glut32.lib cyclone.lib
del *.obj

popd