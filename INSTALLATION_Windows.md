# Installation on Windows 10 or 11

I originally developed corolib with Visual Studio 2019 and Qt Creator 4.12.0 on a Windows 10 laptop.

Since May 2023, I have been using Visual Studio 2022 and Qt Creator 10.0.1 on a Windows 11 laptop.

In October 2026, I started using Visual Studio 2026 and Qt Creator 20.0.2 on the same Windows 11 laptop.

## corolib

Copy or clone corolib (https://github.com/JohanVanslembrouck/corolib) to your computer.

Building the Visual Studio projects makes use of the CMake support of Visual Studio:
```
File -> Open -> CMake...
```
and select the CMakeLists.txt in the top-level folder (directory).

Go to [tutorial](./examples/tutorial) or any of the [studies](./studies) subdirectories and start the executables.
(See the README.md files in these directories.)

## Boost

I originally used Boost 1.70 (now Boost 1.82), but many other versions will do.

Starting point: https://www.boost.org/

Download release 1.82 from https://boostorg.jfrog.io/artifactory/main/release/1.82.0/source/

I copied boost_1_82_0.zip to C:\local\boost and unzipped it into this directory.

In a Windows terminal (e.g. Command Prompt or PowerShell), go to C:\local\boost\boost_1_82_0

Follow the instructions in https://www.boost.org/doc/libs/1_82_0/more/getting_started/windows.html#simplified-build-from-source

Step 1: .\bootstrap.bat

This will generate b2.exe

Step 2: .\b2.exe

b2.exe generates the libraries we will need. Its execution takes a while.

The root directory for the include files is C:/local/boost/boost_1_82_0.

The root directory for the libraries is C:/local/boost/boost_1_82_0/stage/lib.

In the top-level CMakeLists.txt, adapt BOOST_ROOT to your own installation of the Boost library:
```
set(BOOST_ROOT C:/local/boost/boost_1_82_0/)
```
After installing Boost, set the BOOST_INSTALLED flag to TRUE in the top-level CMakelists.txt file
if you want to build the Boost examples in [boost](./examples/boost) and [corolab](./studies/corolab).

## Qt

The example code for Qt has been developed with Qt5.
Originally, the Qt examples were built using QtCreator only, using .pro files.
Afterwards, I added CMakeLists.txt files so that the Qt examples can also be built from Visual Studio.

I will describe two installations (one from May 2023 and one from October 2026),
because they involve different actions.
The version depends on the time you make the installation.

### Qt5 installation (May 2023)

Starting points: https://www.qt.io/download, https://www.qt.io/download-open-source

Download the Qt Online Installer for your operating system (macOS, Windows, Linux) 
(e.g., for Windows: qt-unified-windows-x64-4.5.2-online.exe).

Run the installer. I installed Qt in C:\Qt.

Edit the Environment Variables and add the following directory to the Path variable:
```
C:\Qt\5.15.2\msvc2019_64\bin
```
This directory contains the .dll files the applications need at run-time.

The version (5.15.2 in my case) will depend on your installation.

In contract to Visual Studio 2026, I did not have to configure Qt 5.12.0
in Visual Studio 2022 (see the section describing the Qt6 installation).

You can build the Qt examples from the top-level CMakeLists.txt file.
In addition, you can also build them from the qt5.pro file in the top-level directory.

#### Building with Visual Studio 2022 or 2026 using cmake

After installing Qt5, set the QT5_INSTALLED flag to TRUE in the top-level CMakelists.txt file
if you want to build the Qt5 examples in [qt5](./examples/qt5).

To use the Qt5 libraries, change the following settings in examples\Qt5\CMakeLists.txt from
```
set(USE_QT5 FALSE)
set(USE_QT6 TRUE)
```
to
```
set(USE_QT5 TRUE)
set(USE_QT6 FALSE)
```

#### Building with Qt Creator 10.0.1

Because Qt Creator 10.0.1 uses MSVC 2019 and because of the use of C++ 20 concepts
in some files in include\corolib, a modification is necessary in file include\corolib\config.h
to use the original implementation using inheritance instead of concepts
(which seem to be not supported by MSVC 2019).

Change the following lines ...
```
#define USE_ASYNC_BASE 0
#define USE_WHEN_TYPE 1
```
into ...
```
#define USE_ASYNC_BASE 1
#define USE_WHEN_TYPE 0
```
This modification is not necessary anymore with a more recent installation of Qt.
This installation is described next.

### Qt6 installation (October 2026)

Starting point: https://www.qt.io/development/download-qt-installer-oss

Download the Qt Online Installer for your operating system (macOS, Windows, Linux) 
(e.g., for Windows: qt-online-installer-windows-x64-4.11.0.exe).

Run the installer. I installed Qt in C:\Qt.

The installer installs only MinGW 13.1.0 64-bit as compiler.

If you also want to build the Qt examples with Visual Studio, an MSVC compiler
must be installed. This compiler can also be used from Qt Creator.

This requires 3 steps:

1. Add MSVC 2022 64-bit to Qt 6.12
2. Install Qt Visual Studio Tools
3. Configure Qt 6.12 in VS2026

These steps will now described in more details.

Step 1. Add MSVC 2022 64-bit to Qt 6.12

Start the Qt Maintenance Tool, located in C:\Qt\MaintenanceTool.exe

In "Maintenance actions", select "Add or remove components"

In "Customize", we see the following items:
```
Preview
Developer Tools
Extensions
Qt for Development
Visual Creation Tools
```
Expand "Qt for Development". "MinGW 13.1.0 64-bit" is already checked.
```
Qt for Development	
		Qt 6.12.0
			MinGW 13.1.0 64-bit
```
Also check
```
			MSVC 2022 64-bit
```

Step 2. Install Qt Visual Studio Tools

Start Visual Studio 2026. Do this:

1.	Extensions -> Manage Extensions
2.	Search for Qt Visual Studio Tools
3.	Select it and choose Download
4.	Restart Visual Studio to complete the installation. 

After restarting, you should have a new top-level menu:
```
Extensions -> Qt VS Tools
```

Step 3. Configure Qt 6.12 in VS2026

In Visual Studio 2026:

1.	Select Extensions -> Qt VS Tools -> Qt Versions.
2.	Click Add.
3.	For Location, point it at folder with the qmake.exe belonging to your Qt installation. 

For example, this might be:
```
C:\Qt\6.12.0\msvc2022_64\bin\
```
4.	Give it a recognizable name, such as:
```
6.12.0_msvc2022_64
```
5.	Select that version and click Default if you want new projects to use it automatically.

Alternatively, use Autodetect button to auto-detect and fill in the locations and names.

Edit the Environment Variables and add the following directory to the Path variable:
```
C:\Qt\6.12.0\msvc2022_64\bin
```
This directory contains the .dll files the applications need at run-time.

#### Building with Visual Studio 2022 or 2026 using cmake

After installing Qt6, set the QT5_INSTALLED flag to TRUE in the top-level CMakelists.txt file
if you want to build the Qt5 examples in [qt5](./examples/qt5).

No changes are necessary to build the Qt examples using Visual Studio.

#### Building with Qt Creator 20.0.2

QtCreator allows building the examples using MinGW (default) or MSVC.
Deselect MinGW and select MSVC instead.

To use MinGW, a change is necessary to the qt5.pri file in the home directory:

Change
```
win32 {
QMAKE_CXXFLAGS += /await:strict
}
unix {
QMAKE_CXXFLAGS += -fcoroutines
}
```
into
```
win32 {
QMAKE_CXXFLAGS += -fcoroutines
}
unix {
QMAKE_CXXFLAGS += -fcoroutines
}
```
In other words, when using MinGW, QMAKE_CXXFLAGS is the same on Windows and on Ubuntu.

## gRPC

Starting points: https://github.com/grpc/grpc, https://github.com/grpc/grpc/tree/master/src/cpp

Building gRPC using CMake with FetchContent, see https://github.com/grpc/grpc/tree/master/src/cpp#fetchcontent, did not work on my computer.

Rather, I used the instructions under https://github.com/grpc/grpc/tree/master/src/cpp#install-using-vcpkg-package

I cloned vcpkg.git into C:\local, giving C:\local\vcpkg.
```
git clone https://github.com/Microsoft/vcpkg.git
cd vcpkg
```
Note: this, of course, requires the installation of Git. If this is not yet the case, see https://gitforwindows.org/

Then:
```
./bootstrap-vcpkg.bat
./vcpkg install grpc
```
The execution of this last command took more than one hour on your computer (December 2026).
A prior installation in June 2023 took "only" about 30 minutes.

Finally, I added the following folders to my PATH:
```
C:\local\vcpkg\installed\x64-windows\tools\protobuf
C:\local\vcpkg\installed\x64-windows\tools\grpc
```
After installing gRPC, set the GRPC_INSTALLED flag to TRUE in the top-level CMakelists.txt file
if you want to build the gRPC examples in [grpc](./examples/grpc).

## ROS 2

I did not manage to install ROS 2 on Windows 11.
I tried to follow the instructions at https://docs.ros.org/en/humble/Installation/Windows-Install-Binary.html.
According to https://docs.ros.org/en/humble/Installation/Windows-Install-Binary.html#system-requirements, only Windows 10 is supported.

See below for an installation on Ubuntu 22.04 LTS.

## TAO

Starting point: https://download.dre.vanderbilt.edu/

Download the file ACE+TAO-7.1.1.zip and place it in a directory (e.g.) C:\local. 
This is the directory that already contains boost and vcpkg, see above.

Unzip the file. This will produce a directory ACE_wrappers.
Consequently, the full path is C:\local\ACE_wrappers.
I will refer to this directory as ...\ACE_wrappers from now on.

Open the file ...\ACE_wrappers\ACE-INSTALL.html in a web browser and navigate to the section 
"Building and Installing ACE on Windows" and, in case of the use of Visual Studio, to 
"Building and Installing ACE on Windows with Microsoft Visual Studio".

Follow the instructions in that section. In short:

In directory ...\ACE_wrappers\ace, create a file called config.h and enter the following line in this file:
```
#include "ace/config-win32.h"
```
Open the file ...\ACE_wrappers\ACE_vs2019.sln with Visual Studio 2019 or 2022 (or ACE_vs2017.sln with Visual Studio 2017).

Visual Studio 2022 reports the use of an earlier version of the Visual Studio platform toolset 
and proposes to upgrade the projects to target the latest Microsoft toolset. I upgraded to the latest toolset.

Build the solution. This builds ACE (The ADAPTIVE Communication Environment). We still have to build TAO (The ACE ORB).

Open the file ...\ACE_wrappers\TAO\TAO-INSTALL.html in a web browser and follow the instructions in section 
"On Windows NT and Windows 2000 and Windows XP". In short:

Open the file ...\ACE_wrappers\TAO\TAO_vs2019.sln with Visual Studio and build the solution.

Edit the Environment Variables and add the following directories to the Path variable:
```
C:\local\ACE_wrappers\lib
C:\local\ACE_wrappers\bin
C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\MSVC\<VERSION>\bin\Hostx64\x64
```
The VERSION changes with every upgrade of Visual Studio (2022).

The last line is needed if you want to run the TAO IDL compiler (tao_idl in C:\local\ACE_wrappers\bin) from the command line.
If the last line is not present, running tao_idl will fail with the message that CL.exe is not found.

After installing TAO, set the TAO_INSTALLED flag to TRUE in the top-level CMakelists.txt file
if you want to build the TAO examples in [tao](./examples/tao).

### Building with Visual Studio 2026

When building TAO with Visual Studio 2026 (instead of Visual Studio 2022, see above), the compiler generates the following errors:
```
C:\local\ACE_wrappers\ace\checked_iterator.h(40): error C2653: 'stdext': is not a class or namespace name
C:\local\ACE_wrappers\ace\checked_iterator.h(40): error C7568: argument list missing after assumed function template 'checked_array_iterator'
C:\local\ACE_wrappers\ace\checked_iterator.h(40): error C2062: type '<error>' unexpected
C:\local\ACE_wrappers\ace\checked_iterator.h(42): error C2143: syntax error: missing ';' before '{'
C:\local\ACE_wrappers\ace\checked_iterator.h(42): error C2447: '{': missing function header (old-style formal list?)
```
(other errors have been omitted).

Here is the related code fragment (from line 38 till line 45):
```c++
# if defined (_MSC_VER) && (!defined (_STLPORT_VERSION))
template <typename PTR>
stdext::checked_array_iterator<PTR>
ACE_make_checked_array_iterator (PTR buf, size_t len)
{
  return stdext::checked_array_iterator<PTR> (buf, len);
}
# else
```
Visual Studio 2026 follows the latest C++ standard more closely than Visual Studio 2022.
Because stdext is part of the standard, this definition conflicts with the one used by TAO.

TAO needs to be modified to remove this conflict.

## omniORB

There are two ways to install omniORB on Windows: use vcpkg or build from source.
Notice that the use of vcpkg is not mentioned in the omniORB documentation.

### Using vcpkg

https://vcpkg.io/en/package/omniorb.html and https://vcpkg.io/en/package/omniorb.html
describe how to install omniORB using vcpkg:
I cloned vcpkg.git (again) into C:\local2, giving C:\local2\vcpkg:
```
vcpkg install omniorb
I cloned vcpkg.git (again) into C:\local2, giving C:\local2\vcpkg:
```

In order to keep the installation of omniORB completely separate from the gRPC installation
(which is installed under C:\local\vcpkg),
I cloned vcpkg.git (again) into C:\local2, giving C:\local2\vcpkg:
```
git clone https://github.com/Microsoft/vcpkg.git
cd vcpkg
```
Note: this, of course, requires the installation of Git. If this is not yet the case, see https://gitforwindows.org/

Then:
```
./bootstrap-vcpkg.bat
./vcpkg install omniorb
```
The execution of this last command took 42 minutes on my computer.

I added
```
C:\local2\vcpkg\installed\x64-windows\tools\omniorb\bin
```
to my Path environment variable.

#### omniidl

When I tried to run omniidl (the IDL compiler), I got:
```
> omniidl
Could not find platform independent libraries <prefix>
WARN: Could not find the standard library directory! sys.prefix is set to C:\local2\vcpkg\installed\x64-windows\tools\omniorb\bin, is this correct?
Python path configuration:
  PYTHONHOME = (not set)
  PYTHONPATH = (not set)
  program name = 'python'
  isolated = 0
  environment = 1
  user site = 1
  safe_path = 0
  import site = 1
  is in build tree = 0
  stdlib dir = 'C:\local2\vcpkg\installed\x64-windows\tools\omniorb\bin\Lib'
  sys.path[0] = (not set)
  sys._base_executable = 'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin\\omniidl.exe'
  sys.base_prefix = 'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin'
  sys.base_exec_prefix = 'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin'
  sys.platlibdir = 'DLLs'
  sys.executable = 'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin\\omniidl.exe'
  sys.prefix = 'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin'
  sys.exec_prefix = 'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin'
  sys.path = [
    'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin\\python315.zip',
    'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin',
    'C:\\local2\\vcpkg\\installed\\x64-windows\\tools\\omniorb\\bin\\Lib',
  ]
Fatal Python error: Failed to import encodings module
Python runtime state: core initialized
ModuleNotFoundError: No module named 'encodings'

Current thread 0x00003af0 (most recent call first):
```
After setting PYTHONHOME and PYTHONPATH (to C:\Users\Johan\AppData\Local\Programs\Python\Python313 
and C:\Users\Johan\AppData\Local\Programs\Python\Python313\Lib, respectively), I got:
```
> omniidl


omniidl: ERROR!

omniidl: Could not open Python files for IDL compiler
omniidl: Please put them in directory C:\local2\vcpkg\installed\x64-windows\tools\omniorb\bin
omniidl: (or set the PYTHONPATH environment variable)

omniidl: (The error was 'No module named 'omniidl'')
```
The problem and solution are described in https://github.com/microsoft/vcpkg/issues/38195:
```
This lines are required in portfile.cmake

file(COPY
      "${CURRENT_BUILDTREES_DIR}/${TARGET_TRIPLET}-rel/lib/python/omniidl"
    DESTINATION
      "${CURRENT_PACKAGES_DIR}/tools/${PORT}/bin"
    )

file(COPY
    "${CURRENT_BUILDTREES_DIR}/${TARGET_TRIPLET}-rel/lib/python/omniidl_be"
  DESTINATION
    "${CURRENT_PACKAGES_DIR}/tools/${PORT}/bin"
  )
```
I did not update portfile.cmake (there are 3138 portfile.cmake files under C:\local2\vcpkg).
Instead I manually copied the folders
```
C:\local2\vcpkg\buildtrees\omniorb\x64-windows-rel\lib\python\omniidl
C:\local2\vcpkg\buildtrees\omniorb\x64-windows-rel\lib\python\omniidl_be
```
to
```
C:\local2\vcpkg\installed\x64-windows\tools\omniorb\bin
```
After these modifications, omniidl starts fine.
We need omniidl to generate stub and skeleton files from .idl files.

#### omniNames

Starting omniNames gives the following output:
```
...> omniNames
omniNames: (0) 2026-12-26 09:41:08.667000: Error: cannot open data file 'C:/local2/vcpkg/downloads/tools/msys2/067d36d12dce1ed5/var/omninames\omninames-DESKTOP-8IVUKRL.dat': No such file or directory
...>
```
This folder and file does not exist. To place omninames-DESKTOP-8IVUKRL.dat at a more convenient location,
I added an environment variable OMNINAMES_DATADIR with value C:\local2\omninames and I created the folder omninames at C:\local2.

Start omniNames to create the file omninames-DESKTOP-8IVUKRL.dat in $OMNINAMES_DATADIR:
```
omniNames -start
```

#### corolib examples

To use omniORB with corolib, set the OMNIORB_INSTALLED flag to TRUE in the top-level CMakelists.txt file
if you want to build the omniORB examples in [omniorb](./examples/omniorb).

I based the definitions in CMakeLists.txt in examples/omniorb/echo and examples/omniorb/ami
for Windows on those I used of Ubuntu.

However, when starting eg2_impl.exe, the application exited quietly without printing the IOR.
Adding a printf statement at first statement of main() showed that the application did not even reach this statement.

Starting the application from a Command Prompt instead of a Windows 11 Terminal or PowerShell displayed a pop-up window
stating that omniDynamic430_rt.dll was not found.

With this information I adapted the CMakeLists.txt files.

I also added C:\local2\vcpkg\installed\x64-windows\bin to the Path environment variable (this is a folder that contains omniDynamic430_rt.dll).
(Otherwise, omniDynamic430_rt.dll is not found at run-time.)

The applications now start, but there is a run-time error when running eg2_clt (after eg2_impl was started before).

### Building from source

Download omniORB-4.3.5.tar.bz2 (the latest version as of November 2026)
from https://sourceforge.net/projects/omniorb/files/latest/download

Unpack omniORB-4.3.5.tar.bz2. (I use 7-Zip. 7-Zip creates a folder with name omniORB-4.3.5.tar containing another folder, omniORB-4.3.5)

Follow the instructions in README.win32.txt.

Building omniORB requires the installation/presence of cygwin first (typically, in C:\cygwin64).

Then start (e.g.) 'x86 Native Tools Command Prompt for VS 2022'.

Set your path. To compile, go into the directory <top>\src and type 'make export'.

I did not manage to build omniORB this way yet. Compilation halts after a few seconds.

## libevent

The build instructions can be found here: https://github.com/libevent/libevent/blob/master/Documentation/Building.md#building-on-windows

Clone or download the source code for libevent from https://github.com/libevent/libevent.
I placed libevent in folder C:\local, leading to C:\local\libevent.
```
cd C:\local\libevent
md build
cd build
cmake -G "Visual Studio 17" ..
cmake --build . --config Release
```
Visual Studio 17 corresponds to Visual Studio 2022.

Edit the Environment Variables and add the following directory to the Path variable:
```
C:\local\libevent\build\bin\Release
```
After installing libevent, set the LIBEVENT_INSTALLED flag to TRUE in the top-level CMakelists.txt file
if you want to build the libevent examples in examples/libevent.

## curl

Download the source code of the latest release of curl from https://curl.se/download.html.
Early September 2024, I downloaded curl-8.9.1.zip.

I placed curl-8.9.1.zip in folder C:\local and unzipped it, leading to C:\local\curl-8.9.1.

Build curl as follows:
```
cd C:\local\curl-8.9.1
md build
cd build
cmake -G "Visual Studio 17" ..
cmake --build . --config Release
```
Visual Studio 17 corresponds to Visual Studio 2022.

Edit the Environment Variables and add the following directory to the Path variable:
```
C:\local\curl-8.9.1\build\bin\Release
```
After installing curl, set the CURL_INSTALLED flag to TRUE in the top-level CMakelists.txt file 
if you want to build the curl examples in [curl](./examples/curl).
