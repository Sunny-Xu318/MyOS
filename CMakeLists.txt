cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(MyOS)

target_sources(app PRIVATE
  src/main.c
  src/myos.c
  src/event_queue.c
  src/myos_sync.c
  src/myos_baremetal.c
  src/myos_disk.c
  src/test_sync.c
)
