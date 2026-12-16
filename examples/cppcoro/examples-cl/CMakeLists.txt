project (cppocoroexamplescl)

include_directories(../include ../../../include)

# USE_LAZY_START_TASKS=0

foreach(_target
    cd_server2_client2
    echo_server2_client2
    multiple_echo_server2_client2
    udp_server2_client2
  )
if(WIN32)
  add_executable(cle-${_target} ${_target}.cpp)
  target_compile_definitions(cle-${_target} PRIVATE USE_LAZY_START_TASKS=0)
  target_link_libraries(cle-${_target} cppcorolib corolib synchronization wsock32 ws2_32)
elseif(CMAKE_SYSTEM_NAME MATCHES "Linux")
  add_executable(cle-${_target} ${_target}.cpp)
  target_compile_definitions(cle-${_target} PRIVATE USE_LAZY_START_TASKS=0)
  target_link_libraries(cle-${_target} cppcorolib corolib)
endif()
endforeach()

foreach(_target
    cd_server2 cd_client2
    echo_server2 echo_client2
    multiple_echo_server2 multiple_echo_client2
    udp_server2 udp_client2
  )
if(WIN32)
  add_executable(cle-${_target} ${_target}.cpp addressfile.cpp)
  target_compile_definitions(cle-${_target} PRIVATE USE_LAZY_START_TASKS=0)
  target_link_libraries(cle-${_target} cppcorolib corolib synchronization wsock32 ws2_32)
elseif(CMAKE_SYSTEM_NAME MATCHES "Linux")
  add_executable(cle-${_target} ${_target}.cpp addressfile.cpp)
  target_compile_definitions(cle-${_target} PRIVATE USE_LAZY_START_TASKS=0)
  target_link_libraries(cle-${_target} cppcorolib corolib)
endif()
endforeach()

if(WIN32)
add_executable(cle-file_write_read2 file_write_read2.cpp)
target_compile_definitions(cle-file_write_read2 PRIVATE USE_LAZY_START_TASKS=0)
target_link_libraries(cle-file_write_read2 cppcorolib corolib synchronization ws2_32)
elseif(CMAKE_SYSTEM_NAME MATCHES "Linux")
add_executable(cle-file_write_read2 file_write_read2.cpp)
target_compile_definitions(cle-file_write_read2 PRIVATE USE_LAZY_START_TASKS=0)
target_link_libraries(cle-file_write_read2 cppcorolib corolib)
endif()

# USE_LAZY_START_TASKS=1

foreach(_target
    cd_server2_client2
    echo_server2_client2
    multiple_echo_server2_client2
    udp_server2_client2
  )
if(WIN32)
  add_executable(cll-${_target} ${_target}.cpp)
  target_compile_definitions(cll-${_target} PRIVATE USE_LAZY_START_TASKS=1)
  target_link_libraries(cll-${_target} cppcorolib corolib synchronization wsock32 ws2_32)
elseif(CMAKE_SYSTEM_NAME MATCHES "Linux")
  add_executable(cll-${_target} ${_target}.cpp)
  target_compile_definitions(cll-${_target} PRIVATE USE_LAZY_START_TASKS=1)
  target_link_libraries(cll-${_target} cppcorolib corolib)
endif()
endforeach()

foreach(_target
    cd_server2 cd_client2
    echo_server2 echo_client2
    multiple_echo_server2 multiple_echo_client2
    udp_server2 udp_client2
  )
if(WIN32)
  add_executable(cll-${_target} ${_target}.cpp addressfile.cpp)
  target_compile_definitions(cll-${_target} PRIVATE USE_LAZY_START_TASKS=1)
  target_link_libraries(cll-${_target} cppcorolib corolib synchronization wsock32 ws2_32)
elseif(CMAKE_SYSTEM_NAME MATCHES "Linux")
  add_executable(cll-${_target} ${_target}.cpp addressfile.cpp)
  target_compile_definitions(cll-${_target} PRIVATE USE_LAZY_START_TASKS=1)
  target_link_libraries(cll-${_target} cppcorolib corolib)
endif()
endforeach()

if(WIN32)
add_executable(cll-file_write_read2 file_write_read2.cpp)
target_compile_definitions(cll-file_write_read2 PRIVATE USE_LAZY_START_TASKS=1)
target_link_libraries(cll-file_write_read2 cppcorolib corolib synchronization ws2_32)
elseif(CMAKE_SYSTEM_NAME MATCHES "Linux")
add_executable(cll-file_write_read2 file_write_read2.cpp)
target_compile_definitions(cll-file_write_read2 PRIVATE USE_LAZY_START_TASKS=1)
target_link_libraries(cll-file_write_read2 cppcorolib corolib)
endif()
