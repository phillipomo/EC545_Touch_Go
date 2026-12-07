# User C module "tagdet". Needs -D APRILTAG_DIR=<patched apriltag checkout>.
set(AT ${APRILTAG_DIR})

# The detector is its own static library. As plain usermod sources it would be compiled a
# second time into the .elf without the options below.
add_library(tagcore STATIC
    ${CMAKE_CURRENT_LIST_DIR}/tagcore.c
    ${AT}/apriltag.c ${AT}/apriltag_quad_thresh.c ${AT}/tag36h11.c
    ${AT}/common/g2d.c ${AT}/common/homography.c ${AT}/common/image_u8.c
    ${AT}/common/image_u8_parallel.c ${AT}/common/image_u8x3.c ${AT}/common/matd.c
    ${AT}/common/pam.c ${AT}/common/pjpeg.c ${AT}/common/pjpeg-idct.c ${AT}/common/pnm.c
    ${AT}/common/pthreads_cross.c ${AT}/common/string_util.c ${AT}/common/svd22.c
    ${AT}/common/time_util.c ${AT}/common/workerpool.c ${AT}/common/zarray.c
    ${AT}/common/zhash.c ${AT}/common/zmaxheap.c)
target_compile_options(tagcore PRIVATE -std=gnu11 -O3 -w -Wno-incompatible-pointer-types -mlongcalls
    -ffunction-sections -fdata-sections -fsingle-precision-constant
    -include ${CMAKE_CURRENT_LIST_DIR}/at_alloc.h)
target_include_directories(tagcore PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${AT} ${AT}/common)
target_link_libraries(tagcore PRIVATE idf::newlib idf::pthread idf::freertos idf::esp_common idf::heap)

add_library(usermod_tagdet INTERFACE)
target_sources(usermod_tagdet INTERFACE ${CMAKE_CURRENT_LIST_DIR}/modtagdet.c)
target_include_directories(usermod_tagdet INTERFACE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(usermod_tagdet INTERFACE tagcore)
target_link_libraries(usermod INTERFACE usermod_tagdet)
