cmake_minimum_required(VERSION 3.14)

project (corolib)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED True)

if(CMAKE_CXX_COMPILER_ID MATCHES "MSVC")
    message("Unsupported operating system")
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU")
    # -lstdc++ had to be added to build with gcc 13.3.0 on Ubuntu 24.04.
    # This link option is not necessary to build with gcc 11.4.0 on Ubuntu 22.04.
    set(CMAKE_CXX_FLAGS "-Wall -fcoroutines -Wno-unused -fexceptions -D__OMNIORB4__ -D_REENTRANT -D__OSVERSION__=2")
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

# omniidl -bcxx -Wba -Wbami echo_ami.idl

# IDL file
get_filename_component(idlfile "./echo_ami.idl" ABSOLUTE)

add_custom_command(
      OUTPUT echo_ami.hh echo_amiSK.cc echo_amiDynSK.cc
      COMMAND omniidl ARGS -bcxx -Wba -Wbami "${idlfile}"
      DEPENDS "${idlfile}")
     
SET(COROLIB_ROOT_DIR ../../..)
include_directories(${COROLIB_ROOT_DIR}/include)

include_directories(${OMNIORB_INCLUDE_DIRS})

link_directories(${OMNIORB_LIBRARY_DIR})

add_executable(echo_callback echo_callback.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback ${OMNIORB_LIBRARIES})

add_executable(echo_callback_semaphore echo_callback_semaphore.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_semaphore ${OMNIORB_LIBRARIES})

add_executable(echo_callback_coroutine echo_callback_coroutine.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_coroutine ${OMNIORB_LIBRARIES} corolib)

add_executable(echo_callback_coroutine_eq echo_callback_coroutine_eq.cc echo_amiSK.cc ../common/iorfile.cc)
target_link_libraries(echo_callback_coroutine_eq ${OMNIORB_LIBRARIES} corolib)
