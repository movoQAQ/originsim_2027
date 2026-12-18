
add_library(${PROJECT_NAME}.common
        timer/timer.cc
        utility.cpp
        )

target_link_libraries(${PROJECT_NAME}.common
        ${third_party_libs}
        )

