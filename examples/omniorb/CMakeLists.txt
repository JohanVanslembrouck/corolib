project (omniorbexamples)

if(CMAKE_CXX_COMPILER_ID MATCHES "MSVC")
    set(CMAKE_CXX_FLAGS "/await:strict /EHsc /D USE_CPP20SEMAPHORE=1 /D __OMNIORB4__ /D _REENTRANT /D __OSVERSION__=4")
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU")
    # -lstdc++ had to be added to build with gcc 13.3.0 on Ubuntu 24.04.
    # This link option is not necessary to build with gcc 11.4.0 on Ubuntu 22.04.
    set(CMAKE_CXX_FLAGS "-Wall -Wno-unused -fexceptions -D__OMNIORB4__ -D_REENTRANT -D__OSVERSION__=2")
else()
    message("Unsupported compiler")
endif()

add_subdirectory(echo)
add_subdirectory(ami)
