cmake_minimum_required(VERSION 3.14)

if (WIN32)
	set(OMNIORB_HOME C:/local2/vcpkg/installed/x64-windows)

	set(OMNIORB_INCLUDE_DIRS ${CMAKE_CURRENT_BINARY_DIR} ${OMNIORB_HOME}/include ${OMNIORB_HOME}/include/omniORB4)
	set(OMNIORB_LIBRARY_DIR ${OMNIORB_HOME}/lib ${OMNIORB_HOME}/bin)
elseif (UNIX)
	set(OMNIORB_HOME $ENV{HOME}/omniORB-4.3.5)
	
    set(OMNIORB_INCLUDE_DIRS ${CMAKE_CURRENT_BINARY_DIR} ${OMNIORB_HOME}/build/include ${OMNIORB_HOME}/include)
    set(OMNIORB_LIBRARY_DIR ${OMNIORB_HOME}/build/lib)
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

if (WIN32)
    set(OMNIORB_LIBRARIES PRIVATE omniDynamic430_rt omniORB4 omniDynamic4 omnithread)
elseif (UNIX)
    set(OMNIORB_LIBRARIES PRIVATE omniORB4 omniDynamic4 omnithread)
endif()

add_executable(eg2_clt eg2_clt.cc echoSK.cc ../common/iorfile.cc)
target_link_libraries(eg2_clt PRIVATE ${OMNIORB_LIBRARIES})

add_executable(eg2_impl eg2_impl.cc echoSK.cc ../common/iorfile.cc)
target_link_libraries(eg2_impl PRIVATE ${OMNIORB_LIBRARIES})
