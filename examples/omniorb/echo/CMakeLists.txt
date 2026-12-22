cmake_minimum_required(VERSION 3.14)

project (corolib)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED True)

if(CMAKE_CXX_COMPILER_ID MATCHES "MSVC")
    message("Unsupported operating system")
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU")
    # -lstdc++ had to be added to build with gcc 13.3.0 on Ubuntu 24.04.
    # This link option is not necessary to build with gcc 11.4.0 on Ubuntu 22.04.
    set(CMAKE_CXX_FLAGS "-Wall -Wno-unused -fexceptions -D__OMNIORB4__ -D_REENTRANT -D__OSVERSION__=2")
else()
    message("Unsupported compiler")
endif()

set(OMNIORB_HOME $ENV{HOME}/omniORB-4.3.5)

if (WIN32)
    message("Unsupported operating system")
elseif (UNIX)
    set(OMNIORB_INCLUDE_DIRS ${CMAKE_CURRENT_BINARY_DIR} ${OMNIORB_HOME}/build/include ${OMNIORB_HOME}/include)
    set(OMNIORB_LIBRARY_DIR ${OMNIORB_HOME}/build/lib)
else()
    message("Unsupported operating system")
endif()

if (WIN32)
    message("Unsupported compiler")
elseif (UNIX)
     set(OMNIORB_LIBRARIES ${OMNIORB_LIBRARY_DIR}/libomniORB4.so
        ${OMNIORB_LIBRARY_DIR}/libomniDynamic4.so
        ${OMNIORB_LIBRARY_DIR}/libomnithread.so
     )
else()
    message("Unsupported operating system")
endif()

# omniidl -bcxx -Wba -Wbtp echo.idl

# IDL file
get_filename_component(idlfile "./echo.idl" ABSOLUTE)

add_custom_command(
      OUTPUT echo.hh echoSK.cc echoDynSK.cc
      COMMAND omniidl ARGS -bcxx -Wba -Wbtp "${idlfile}"
      DEPENDS "${idlfile}")
      
include_directories(${OMNIORB_INCLUDE_DIRS})

link_directories(${OMNIORB_LIBRARY_DIR})

add_executable(eg2_clt eg2_clt.cc echoSK.cc ../common/iorfile.cc)
target_link_libraries(eg2_clt ${OMNIORB_LIBRARIES})

add_executable(eg2_impl eg2_impl.cc echoSK.cc ../common/iorfile.cc)
target_link_libraries(eg2_impl ${OMNIORB_LIBRARIES})
